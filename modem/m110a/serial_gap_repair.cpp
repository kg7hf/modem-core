// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#include "modem/m110a/serial_gap_repair.hpp"

#include "modem/common/convert.hpp"

#if M110_BODY_RECEIVER_CIR_ENGINE

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <initializer_list>
#include <limits>
#include <memory>
#include <optional>
#include <ranges>
#include <span>
#include <utility>
#include <vector>

namespace modem::m110a
{

using ::modem::common::as_real;

namespace
{

struct ReplayWorkspace
{
    std::vector<::modem::common::IQSample> half_symbol_ring = std::vector<::modem::common::IQSample>(8192U);
    std::vector<::modem::common::IQSample> training_half_symbols = std::vector<::modem::common::IQSample>(2U * BodyReceiveStream::maximum_training_symbols);
    std::vector<::modem::common::IQSample> symbol_scratch = std::vector<::modem::common::IQSample>(BodyReceiveStream::maximum_training_symbols + 16U);
    std::vector<std::uint8_t> expected_tribits = std::vector<std::uint8_t>(BodyReceiveStream::maximum_training_symbols);
    std::vector<::modem::common::IQSample> frame_window = std::vector<::modem::common::IQSample>(160U);
    std::vector<::modem::common::IQSample> equalized_scratch = std::vector<::modem::common::IQSample>(64U);
    std::vector<std::int8_t> metric_bank = std::vector<std::int8_t>(2U * body_scratch_max.coded_bits);
    std::vector<std::uint64_t> viterbi_window = std::vector<std::uint64_t>(StreamingViterbiK7::default_traceback_depth);

    [[nodiscard]] BodyReceiveWorkspace view() noexcept
    {
        return {half_symbol_ring, training_half_symbols, symbol_scratch, expected_tribits, frame_window, equalized_scratch, metric_bank, viterbi_window};
    }
};

class ReplaySink final : public BodyReceiveEventSink
{
public:
    explicit ReplaySink(std::span<std::uint8_t> payload) noexcept : mPayload(payload) {}

    [[nodiscard]] Status on_event(const BodyReceiveEvent& event) noexcept override
    {
        switch (event.type)
        {
        case BodyReceiveEventType::dcd_asserted:
            if (!mStarted)
            {
                mStarted = true;
                mMode = event.mode;
            }
            break;
        case BodyReceiveEventType::decoded_data:
            if (mStarted && !mEnded)
            {
                if (event.size > mPayload.size() - mUsed)
                {
                    return {::modem::common::StatusCode::buffer_too_small, "gap replay payload exceeds its bound"};
                }
                std::copy_n(event.payload.begin(), event.size, mPayload.begin() + static_cast<std::ptrdiff_t>(mUsed));
                mUsed += event.size;
            }
            break;
        case BodyReceiveEventType::dcd_released:
            if (mStarted && !mEnded)
            {
                mEnded = true;
                mEomFound = event.fault == BodyReceiveFault::none;
            }
            break;
        default:
            break;
        }
        return Status::success();
    }

    [[nodiscard]] std::size_t used() const noexcept { return mUsed; }
    [[nodiscard]] bool eom_found() const noexcept { return mEomFound; }
    [[nodiscard]] BodyMode mode() const noexcept { return mMode; }

private:
    std::span<std::uint8_t> mPayload{};
    std::size_t mUsed{};
    BodyMode mMode{};
    bool mStarted{};
    bool mEnded{};
    bool mEomFound{};
};

} // namespace

Result<SerialGapStreamReplayResult> replay_serial_capture_gaps(SampleSpan captured, std::span<const SerialCaptureGapFill> gaps, std::size_t maximum_payload_octets)
{
    if (gaps.empty() || maximum_payload_octets == 0U)
    {
        return Status{::modem::common::StatusCode::invalid_argument, "gap replay parameters are invalid"};
    }
    std::size_t previous_marker{};
    for (const auto& gap : gaps)
    {
        if (gap.cut_sample_offset <= previous_marker || gap.cut_sample_offset >= captured.size() || gap.missing_frames == 0U || gap.missing_frames > body_audio_sample_rate_hz / 10U)
        {
            return Status{::modem::common::StatusCode::invalid_argument, "gap replay markers are invalid"};
        }
        previous_marker = gap.cut_sample_offset;
    }

    ReplayWorkspace storage{};
    auto stream = std::make_unique<BodyReceiveStream>();
    BodyReceiveStreamConfig config{};
    config.maximum_payload_octets = maximum_payload_octets;
    const auto initialized = stream->initialize(config, storage.view());
    if (!initialized.is_ok())
    {
        return initialized;
    }

    SerialGapStreamReplayResult result{};
    result.payload.resize(maximum_payload_octets);
    ReplaySink sink{result.payload};
    constexpr std::size_t callback_frames = 240U;
    std::size_t next_gap{};
    for (std::size_t offset = 0U; offset < captured.size();)
    {
        if (next_gap < gaps.size() && offset == gaps[next_gap].cut_sample_offset)
        {
            stream->notify_capture_gap(gaps[next_gap].missing_frames);
            ++next_gap;
        }
        const auto next_boundary = next_gap < gaps.size() ? gaps[next_gap].cut_sample_offset : captured.size();
        const auto count = std::min(callback_frames, next_boundary - offset);
        const auto processed = stream->process_audio_block(captured.subspan(offset, count), sink);
        if (!processed.is_ok())
        {
            return processed;
        }
        offset += count;
    }

    result.counters = stream->counters();
    result.mode = sink.mode();
    result.eom_found = sink.eom_found() && result.counters.capture_messages_completed != 0U;
    result.payload.resize(sink.used());
    if (!result.eom_found || result.counters.capture_relocks == 0U)
    {
        return Status{::modem::common::StatusCode::unavailable, "gap replay did not relock and reach EOM"};
    }
    return result;
}

Result<SerialGapStreamReplayResult> replay_serial_capture_gap(SampleSpan captured, std::size_t cut_sample_offset, std::uint32_t missing_frames, std::size_t maximum_payload_octets)
{
    const std::array<SerialCaptureGapFill, 1U> gaps{{{cut_sample_offset, missing_frames}}};
    return replay_serial_capture_gaps(captured, gaps, maximum_payload_octets);
}

namespace
{

// The captured audio with fill_samples of silence inserted at the cut.
void build_repaired_capture(SampleSpan captured, std::size_t cut_sample_offset, std::size_t fill_samples, std::vector<float>& repaired)
{
    const auto before = captured.first(cut_sample_offset);
    const auto after = captured.subspan(cut_sample_offset);
    repaired.clear();
    repaired.reserve(captured.size() + fill_samples);
    repaired.insert(repaired.end(), before.begin(), before.end());
    repaired.insert(repaired.end(), fill_samples, 0.0F);
    repaired.insert(repaired.end(), after.begin(), after.end());
}

// The largest fill any gap function inserts: one second of audio.
constexpr std::size_t maximum_gap_fill_samples = body_audio_sample_rate_hz;

// Appends the fills centre +- k x step for k up to half_width / step, within [1, limit]
// and not already listed, nearest first.
void append_fill_grid(std::vector<std::size_t>& fills, std::size_t centre, std::size_t half_width, std::size_t step, std::size_t limit)
{
    const auto add = [&](std::size_t fill)
    {
        if (fill >= 1U && fill <= limit && !std::ranges::contains(fills, fill))
        {
            fills.push_back(fill);
        }
    };
    const auto steps = step == 0U ? 0U : half_width / step;
    add(centre);
    for (std::size_t k = 1U; k <= steps; ++k)
    {
        const auto offset = k * step;
        if (centre <= std::numeric_limits<std::size_t>::max() - offset)
        {
            add(centre + offset);
        }
        if (centre > offset)
        {
            add(centre - offset);
        }
    }
}

// One hypothesis that decoded to an EOM: the decode, its mean probe residual over the
// burst, and, over the blocks after the cut (local_block_mean), the probe residual and
// the FEC's re-encode mismatch, each when the cut lies within the decoded blocks.
struct GapDecode
{
    SerialBurstDecodeResult decode{};
    float error{};
    float local_error{};
    bool have_local{};
    float local_mismatch{};
    bool have_mismatch{};
};

// The mean of a per-block figure over the block holding the cut (block 0 for a cut in
// the preamble) and the blocks beginning within local_window_symbols after it: where a
// wrong fill shows. The whole-burst decoder re-locks on later probes, so a decode
// misaligned by its fill still reaches an exact EOM, with garbage only in the span
// after the gap, and the burst mean dilutes that span by the burst's length (on the
// bench's item-77 render, a 12 s 600L burst at 7 dB over a 2 ms / 1 Hz fade, the exact
// fill's probe residual read 0.38 against 0.56 for one 250 samples off). A block is an
// interleaver block (4.8 s on the long interleavers, so the window is that one block;
// 0.6 s on the short, so three), and the fill itself (silence) lies in it for every
// hypothesis alike. Nothing when the cut falls past the decoded blocks, or the figure
// is not kept (the re-encode mismatch of the uncoded 4800 bps mode).
std::optional<float> local_block_mean(std::span<const float> values, const SerialBurstDecodeResult& decode, std::size_t cut_sample_offset) noexcept
{
    constexpr std::size_t local_window_symbols = 4800U; // two seconds

    if (decode.block_symbols == 0U || values.empty())
    {
        return std::nullopt;
    }

    const auto cut_symbol = cut_sample_offset / body_audio_samples_per_symbol;
    const auto first = cut_symbol > decode.first_body_symbol ? (cut_symbol - decode.first_body_symbol) / decode.block_symbols : 0U;

    if (first >= values.size())
    {
        return std::nullopt;
    }

    const auto count = std::min(values.size() - first, std::max<std::size_t>(1U, local_window_symbols / decode.block_symbols));
    return std::ranges::fold_left(values.subspan(first, count), 0.0F, std::plus<float>{}) / as_real(count);
}

// A decoded hypothesis with its figures, for the judgement.
GapDecode make_gap_decode(SerialBurstDecodeResult&& decoded, std::size_t cut_sample_offset)
{
    GapDecode entry{};
    entry.error = decoded.mean_probe_error;
    const auto local = local_block_mean(decoded.block_probe_errors, decoded, cut_sample_offset);
    entry.have_local = local.has_value();
    entry.local_error = local.value_or(0.0F);
    const auto mismatch = local_block_mean(decoded.block_coded_mismatch, decoded, cut_sample_offset);
    entry.have_mismatch = mismatch.has_value();
    entry.local_mismatch = mismatch.value_or(0.0F);
    entry.decode = std::move(decoded);
    return entry;
}

// Orders the EOM decodes: an exact EOM first (a decode misaligned by its fill does not
// reach one by chance, 2^-32 per position; only an alias a whole interleaver block off,
// which drops that block and finds the EOM at an earlier payload boundary, does), then
// the lower mean probe residual, a tie within probe_tie_tolerance going to the fewer
// EOM bit errors.
bool decode_beats(const GapDecode& candidate, const GapDecode& incumbent) noexcept
{
    constexpr float probe_tie_tolerance = 0.001F;
    const bool candidate_exact = candidate.decode.eom_bit_errors == 0U;
    const bool incumbent_exact = incumbent.decode.eom_bit_errors == 0U;

    if (candidate_exact != incumbent_exact)
    {
        return candidate_exact;
    }

    // Turbo decodes (SerialBurstDecodeOptions::turbo_payload) rank by the turbo
    // decoder's own re-encode mismatch after the cut: the walk's probe residual measures
    // the walk, not the decode that is emitted. On a 600S card at 7 dB with 3100 samples
    // cut, the residual preferred a fill 50 samples short whose turbo decode carried 35
    // byte errors. Within mismatch_tie_tolerance the lower residual determines the result.
    constexpr float mismatch_tie_tolerance = 0.0005F;

    if (candidate.decode.turbo_decoded && incumbent.decode.turbo_decoded && candidate.have_mismatch && incumbent.have_mismatch &&
        std::fabs(candidate.local_mismatch - incumbent.local_mismatch) > mismatch_tie_tolerance)
    {
        return candidate.local_mismatch < incumbent.local_mismatch;
    }

    return candidate.error < incumbent.error - probe_tie_tolerance ||
           (std::fabs(candidate.error - incumbent.error) <= probe_tie_tolerance && candidate.decode.eom_bit_errors < incumbent.decode.eom_bit_errors);
}

// Whether first can be edited into second with at most limit single-byte insertions,
// deletions or substitutions: the Levenshtein distance, computed on the band of limit
// cells about the diagonal (cells beyond it cannot be reached within limit edits) and
// abandoned as soon as a row of the band exceeds limit, so a comparison of two decodes
// that part for good ends a few rows past where they part. Two rows of the table are
// kept; the band's edges are set before each row and the stale cells beyond them are
// never read, because the band moves by at most one cell per row.
bool within_edit_distance(std::span<const std::uint8_t> first, std::span<const std::uint8_t> second, std::size_t limit)
{
    const auto rows = first.size();
    const auto columns = second.size();

    if ((rows > columns ? rows - columns : columns - rows) > limit)
    {
        return false;
    }

    const auto beyond = limit + 1U;
    std::vector<std::size_t> previous(columns + 1U, beyond);
    std::vector<std::size_t> current(columns + 1U, beyond);

    for (std::size_t column = 0U; column <= std::min(columns, limit); ++column)
    {
        previous[column] = column;
    }

    for (std::size_t row = 1U; row <= rows; ++row)
    {
        const auto low = row > limit ? row - limit : 1U;
        const auto high = std::min(columns, row + limit);
        current[low - 1U] = low == 1U ? row : beyond;
        auto row_minimum = current[low - 1U];

        for (std::size_t column = low; column <= high; ++column)
        {
            const auto substitute = previous[column - 1U] + (first[row - 1U] == second[column - 1U] ? 0U : 1U);
            const auto remove = previous[column] + 1U;
            const auto insert = current[column - 1U] + 1U;
            current[column] = std::min({substitute, remove, insert});
            row_minimum = std::min(row_minimum, current[column]);
        }

        if (high < columns)
        {
            current[high + 1U] = beyond;
        }

        if (row_minimum > limit)
        {
            return false;
        }

        std::swap(previous, current);
    }

    return previous[columns] <= limit;
}

// The judgement the gap functions share: best, the decode that outranks the others;
// runner, the best decode of a genuinely different payload, if any; resolved, whether
// best is the repair. The best must have reached an exact EOM. A competitor with an EOM
// error is separated by that. One with an exact EOM is a fill the decoder re-locked
// from (garbage after the gap, the EOM intact) or a block alias (it dropped a block, so
// it is shorter), and is outranked by the FEC's re-encode mismatch after the cut (the
// best's under 0.6 of its: a Viterbi path still fits a block whose deinterleaving a
// wrong fill scrambled to within 0.16-0.18 of the received code bits, against 0.06-0.09
// for a block decoded through the channel's errors at 7 dB, ratios 0.46-0.51 on the
// bench's item-77 render; the probes cannot see this, since the equalizer re-aligns on
// them within a frame while the block stays scrambled: there the host's
// inferred-plus-3200 seed garbles the block holding the cut, 365 of 512 bytes wrong, at
// a probe residual within 4-8% of the true fill's),
// by the probe residual after the cut (the best's under 0.75 of its: on that render at
// 7 dB the true fill against a fill 100 samples over read 0.59-0.65 with the cut in the
// preamble and 0.72 with it in the body, while the marginal 600S decodes, which must not
// resolve, read 0.83-1.12), by the burst mean (under half its), or, for the alias, by a
// longer payload with a better fit (under 0.9 of its residual: the bench's two-gap case
// holds the true repair at 0.0444 against its alias at 0.0513). No figure is judged
// against an absolute level: the residual follows the channel (0.03 on a clean capture,
// 0.35-0.55 on a 7 dB fade where the repair decodes exactly), and the absolute gate
// this replaces kept every repair off the air on such a fade.
struct GapJudgement
{
    std::size_t best{};
    bool have_runner{};
    std::size_t runner{};
    bool resolved{};
};

// The decode that outranks the others (decode_beats tolerates ties, so this is one pass,
// not a sort).
std::size_t rank_best(std::span<const GapDecode> decodes) noexcept
{
    std::size_t best = 0U;

    for (std::size_t index = 1U; index < decodes.size(); ++index)
    {
        if (decode_beats(decodes[index], decodes[best]))
        {
            best = index;
        }
    }

    return best;
}

// The best decode of a payload genuinely different from the best's, if there is one.
std::optional<std::size_t> rank_runner(std::span<const GapDecode> decodes, std::size_t best)
{
    std::optional<std::size_t> runner{};

    for (std::size_t index = 0U; index < decodes.size(); ++index)
    {
        if (index == best || !gap_payloads_disagree(decodes[index].decode.payload, decodes[best].decode.payload))
        {
            continue;
        }

        if (!runner || decode_beats(decodes[index], decodes[*runner]))
        {
            runner = index;
        }
    }

    return runner;
}

// Whether a best decode with an exact EOM stands against its competitor: the margins
// described above, any one of which resolves it.
bool outranks_competitor(const GapDecode& best, const GapDecode& runner) noexcept
{
    const bool exact_eom_separates = runner.decode.eom_bit_errors != 0U;
    const bool mismatch_margin = best.have_mismatch && runner.have_mismatch && best.local_mismatch < 0.6F * runner.local_mismatch;
    const bool local_margin = best.have_local && runner.have_local && best.local_error < 0.75F * runner.local_error;
    const bool strong_margin = best.error < 0.5F * runner.error;
    const bool later_exact_eom = best.decode.payload.size() > runner.decode.payload.size() && best.error < 0.9F * runner.error;
    return exact_eom_separates || mismatch_margin || local_margin || strong_margin || later_exact_eom;
}

GapJudgement judge_gap_decodes(std::span<const GapDecode> decodes)
{
    GapJudgement judgement{};

    if (decodes.empty())
    {
        return judgement;
    }

    judgement.best = rank_best(decodes);
    const auto runner = rank_runner(decodes, judgement.best);
    judgement.have_runner = runner.has_value();
    judgement.runner = runner.value_or(0U);
    const auto& best = decodes[judgement.best];
    judgement.resolved = best.decode.eom_bit_errors == 0U && (!runner || outranks_competitor(best, decodes[*runner]));
    return judgement;
}

// Records the runner-up and the verdict in a repair result (the inserted samples are the
// caller's, their type differing between the single- and multi-gap results).
template <typename Repair> void record_judgement(Repair& repair, std::span<const GapDecode> decodes, const GapJudgement& judgement)
{
    repair.runner_up_probe_error = judgement.have_runner ? decodes[judgement.runner].error : std::numeric_limits<float>::infinity();
    repair.runner_up_eom_bit_errors = judgement.have_runner ? decodes[judgement.runner].decode.eom_bit_errors : 0U;
    repair.runner_up_payload_octets = judgement.have_runner ? decodes[judgement.runner].decode.payload.size() : 0U;
    repair.phase_resolved = judgement.resolved;
}

// What a single-gap function accumulates: the capture and the cut it repairs, the
// decodes that reached an EOM and the fill of each, and the buffer the decodes share.
struct SingleGapSearch
{
    SampleSpan captured{};
    std::size_t cut_sample_offset{};
    const SerialBurstDecodeOptions* options{};
    std::vector<GapDecode> decodes{};
    std::vector<std::size_t> fills{};
    std::vector<float> repaired{};
};

// Decodes the capture with fill_samples inserted at the cut and keeps the decode when
// it reached an EOM with a finite residual.
void evaluate_single_gap_fill(SingleGapSearch& search, std::size_t fill_samples)
{
    build_repaired_capture(search.captured, search.cut_sample_offset, fill_samples, search.repaired);
    auto decoded = decode_serial_burst(search.repaired, *search.options);

    if (!decoded || !decoded.value().eom_found || !std::isfinite(decoded.value().mean_probe_error))
    {
        return;
    }

    search.decodes.push_back(make_gap_decode(std::move(decoded).value(), search.cut_sample_offset));
    search.fills.push_back(fill_samples);
}

// The repair from the judged hypotheses: the best decode, its fill, and the competitor's.
SerialGapRepairResult single_gap_repair(SingleGapSearch& search)
{
    const auto judgement = judge_gap_decodes(search.decodes);
    SerialGapRepairResult best{};
    best.inserted_samples = search.fills[judgement.best];
    best.runner_up_inserted_samples = judgement.have_runner ? search.fills[judgement.runner] : 0U;
    best.candidate_decoded = true;
    record_judgement(best, search.decodes, judgement);
    best.decode = std::move(search.decodes[judgement.best].decode);
    return best;
}

// The bounds of a search request (decode_serial_burst_gap_search).
Status validate_gap_search(SampleSpan captured, std::size_t cut_sample_offset, std::span<const std::size_t> seed_fill_samples, const SerialGapSearchOptions& search) noexcept
{
    constexpr std::size_t maximum_seeds = 8U;

    if (cut_sample_offset > captured.size() || seed_fill_samples.empty() || seed_fill_samples.size() > maximum_seeds || search.fine_step_samples == 0U ||
        search.coarse_step_samples < search.fine_step_samples || search.half_width_samples > maximum_gap_fill_samples || search.maximum_hypotheses == 0U)
    {
        return {StatusCode::invalid_argument, "capture gap search request is invalid"};
    }

    if (std::ranges::any_of(seed_fill_samples, [](std::size_t seed) { return seed == 0U || seed > maximum_gap_fill_samples; }))
    {
        return {StatusCode::invalid_argument, "capture gap search seed exceeds the bounded search"};
    }

    if (maximum_gap_fill_samples > std::numeric_limits<std::size_t>::max() - captured.size())
    {
        return {StatusCode::invalid_argument, "repaired capture would overflow its size"};
    }

    return Status::success();
}

// The bounds of a candidate-set request (decode_serial_burst_gap_candidate_sets): the
// number of fill combinations and the largest total fill, once the markers rise and
// the combinations fit the hypothesis budget.
struct GapSetBounds
{
    std::size_t hypothesis_count{};
    std::size_t maximum_total_fill{};
};

Result<GapSetBounds> validate_gap_sets(SampleSpan captured, std::span<const SerialGapCandidateSet> gaps, std::size_t maximum_hypotheses) noexcept
{
    if (gaps.empty())
    {
        return Status{StatusCode::invalid_argument, "capture gap set is empty"};
    }

    GapSetBounds bounds{1U, 0U};
    std::size_t previous_marker{};

    for (std::size_t index = 0U; index < gaps.size(); ++index)
    {
        const auto& gap = gaps[index];

        if (gap.cut_sample_offset > captured.size() || (index != 0U && gap.cut_sample_offset <= previous_marker) || gap.fill_samples.empty() ||
            gap.fill_samples.size() > maximum_hypotheses / bounds.hypothesis_count)
        {
            return Status{StatusCode::invalid_argument, "capture gap markers or hypothesis count are invalid"};
        }

        bounds.hypothesis_count *= gap.fill_samples.size();
        const auto largest = std::ranges::max(gap.fill_samples);

        if (largest > maximum_gap_fill_samples || largest > std::numeric_limits<std::size_t>::max() - bounds.maximum_total_fill)
        {
            return Status{StatusCode::invalid_argument, "capture gap fill exceeds the bounded search"};
        }

        bounds.maximum_total_fill += largest;
        previous_marker = gap.cut_sample_offset;
    }

    if (bounds.maximum_total_fill > std::numeric_limits<std::size_t>::max() - captured.size())
    {
        return Status{StatusCode::invalid_argument, "repaired capture would overflow its size"};
    }

    return bounds;
}

// The captured audio with each gap's fill (the one its index selects) inserted at its
// cut; selected receives those fills.
void build_multi_gap_capture(SampleSpan captured, std::span<const SerialGapCandidateSet> gaps, std::span<const std::size_t> indices, std::span<std::size_t> selected, std::vector<float>& repaired)
{
    repaired.clear();
    std::size_t cursor{};

    for (std::size_t gap_index = 0U; gap_index < gaps.size(); ++gap_index)
    {
        const auto marker = gaps[gap_index].cut_sample_offset;
        const auto fill = gaps[gap_index].fill_samples[indices[gap_index]];
        const auto segment = captured.subspan(cursor, marker - cursor);
        repaired.insert(repaired.end(), segment.begin(), segment.end());
        repaired.insert(repaired.end(), fill, 0.0F);
        selected[gap_index] = fill;
        cursor = marker;
    }

    const auto tail = captured.subspan(cursor);
    repaired.insert(repaired.end(), tail.begin(), tail.end());
}

// Steps the per-gap fill indices to the next combination, the last gap fastest.
void advance_gap_indices(std::span<std::size_t> indices, std::span<const SerialGapCandidateSet> gaps) noexcept
{
    for (std::size_t gap_index = gaps.size(); gap_index-- > 0U;)
    {
        if (++indices[gap_index] < gaps[gap_index].fill_samples.size())
        {
            break;
        }

        indices[gap_index] = 0U;
    }
}

} // namespace

// Whether two decodes disagree on the payload beyond what one burst's fills can change.
// The same bytes with residual bit errors (a fill within the decoder's tolerance on a
// marginal burst) are the same outcome: at most a byte in eight (or eight bytes) differs
// byte for byte. So is a decode the decoder healed within a block, which inserts or
// drops a few bytes and shifts the rest (the bench's item-77 render: the host's
// inferred-plus-3200 seed decodes 517 bytes against the true fill's 512 with five
// inserted and two wrong, exact to the EOM): within that many edits, insertions and
// deletions allowed, the decodes are one outcome. A fill off by more than the decoder
// tolerates leaves a garbage span of seconds of data between the bytes before the gap
// and those after the re-lock, beyond any such edit count, and that is a competitor.
bool gap_payloads_disagree(std::span<const std::uint8_t> first, std::span<const std::uint8_t> second)
{
    constexpr std::size_t minimum_disagreement_bytes = 8U;
    const auto shorter = std::min(first.size(), second.size());
    const auto longer = std::max(first.size(), second.size());
    const auto threshold = std::max(minimum_disagreement_bytes, longer / 8U);
    std::size_t differing = longer - shorter;

    for (std::size_t index = 0U; index < shorter; ++index)
    {
        differing += first[index] != second[index] ? 1U : 0U;
    }

    if (differing <= threshold)
    {
        return false;
    }

    return !within_edit_distance(first, second, threshold);
}

Result<SerialGapRepairResult> decode_serial_burst_gap_candidates(SampleSpan captured, std::size_t cut_sample_offset, std::span<const std::size_t> candidate_fill_samples,
                                                                 const SerialBurstDecodeOptions& options)
{
    constexpr std::size_t maximum_candidates = 8U;
    if (cut_sample_offset > captured.size() || candidate_fill_samples.empty() || candidate_fill_samples.size() > maximum_candidates)
    {
        return Status{StatusCode::invalid_argument, "capture gap candidates are invalid"};
    }

    SingleGapSearch search{captured, cut_sample_offset, &options};

    for (const auto fill_samples : candidate_fill_samples)
    {
        if (fill_samples > maximum_gap_fill_samples || fill_samples > std::numeric_limits<std::size_t>::max() - captured.size())
        {
            return Status{StatusCode::invalid_argument, "capture gap fill exceeds the bounded search"};
        }

        evaluate_single_gap_fill(search, fill_samples);
    }

    if (search.decodes.empty())
    {
        return Status{StatusCode::unavailable, "no capture gap hypothesis decoded to EOM"};
    }

    return single_gap_repair(search);
}

Result<SerialGapRepairResult> decode_serial_burst_gap_search(SampleSpan captured, std::size_t cut_sample_offset, std::span<const std::size_t> seed_fill_samples,
                                                             const SerialBurstDecodeOptions& options, const SerialGapSearchOptions& search)
{
    const auto valid = validate_gap_search(captured, cut_sample_offset, seed_fill_samples, search);

    if (!valid.is_ok())
    {
        return valid;
    }

    // The coarse grid around every seed, then the fine grid around the best.
    std::vector<std::size_t> coarse{};

    for (const auto seed : seed_fill_samples)
    {
        append_fill_grid(coarse, seed, search.half_width_samples, search.coarse_step_samples, maximum_gap_fill_samples);
    }

    if (coarse.size() > search.maximum_hypotheses)
    {
        return Status{StatusCode::invalid_argument, "capture gap search exceeds its hypothesis bound"};
    }

    SingleGapSearch state{captured, cut_sample_offset, &options};

    for (const auto fill : coarse)
    {
        evaluate_single_gap_fill(state, fill);
    }

    if (!state.decodes.empty())
    {
        // The fine grid around the best coarse hypothesis, nearest first, within what the
        // hypothesis budget has left after the coarse grid; a fine fill that is a coarse
        // point is already decoded.
        std::vector<std::size_t> fine{};
        append_fill_grid(fine, state.fills[judge_gap_decodes(state.decodes).best], search.coarse_step_samples, search.fine_step_samples, maximum_gap_fill_samples);
        auto budget = search.maximum_hypotheses - coarse.size();

        for (const auto fill : fine)
        {
            if (budget == 0U)
            {
                break;
            }

            if (!std::ranges::contains(coarse, fill))
            {
                evaluate_single_gap_fill(state, fill);
                --budget;
            }
        }
    }

    if (state.decodes.empty())
    {
        return Status{StatusCode::unavailable, "no capture gap hypothesis decoded to EOM"};
    }

    return single_gap_repair(state);
}

Result<SerialMultiGapRepairResult> decode_serial_burst_gap_candidate_sets(SampleSpan captured, std::span<const SerialGapCandidateSet> gaps, const SerialBurstDecodeOptions& options)
{
    constexpr std::size_t maximum_hypotheses = 64U;
    const auto bounds = validate_gap_sets(captured, gaps, maximum_hypotheses);

    if (!bounds)
    {
        return bounds.error();
    }

    std::vector<GapDecode> decodes{};
    std::vector<std::vector<std::size_t>> selections{};
    std::vector<std::size_t> indices(gaps.size(), 0U);
    std::vector<std::size_t> selected(gaps.size(), 0U);
    std::vector<float> repaired{};
    repaired.reserve(captured.size() + bounds.value().maximum_total_fill);

    for (std::size_t hypothesis = 0U; hypothesis < bounds.value().hypothesis_count; ++hypothesis)
    {
        build_multi_gap_capture(captured, gaps, indices, selected, repaired);
        auto decoded = decode_serial_burst(repaired, options);

        if (decoded && decoded.value().eom_found && std::isfinite(decoded.value().mean_probe_error))
        {
            // Judged after the first cut, whose position the earlier fills do not move.
            decodes.push_back(make_gap_decode(std::move(decoded).value(), gaps.front().cut_sample_offset));
            selections.push_back(selected);
        }

        advance_gap_indices(indices, gaps);
    }

    if (decodes.empty())
    {
        return Status{StatusCode::unavailable, "no capture gap combination decoded to EOM"};
    }

    const auto judgement = judge_gap_decodes(decodes);
    SerialMultiGapRepairResult best{};
    best.inserted_samples = std::move(selections[judgement.best]);
    if (judgement.have_runner)
    {
        best.runner_up_inserted_samples = std::move(selections[judgement.runner]);
    }
    record_judgement(best, decodes, judgement);
    best.decode = std::move(decodes[judgement.best].decode);
    return best;
}

Result<SerialMultiGapRepairResult> decode_serial_burst_gap_candidate_sets_staged(SampleSpan captured, std::span<const SerialGapCandidateSet> gaps, const SerialBurstDecodeOptions& options)
{
    const auto exhaustive = [&]() { return decode_serial_burst_gap_candidate_sets(captured, gaps, options); };

    auto plain_options = options;
    plain_options.data_aided_reanchor = false;
    plain_options.geometry_race = false;
    plain_options.sequence_detector = false;
    auto plain = decode_serial_burst_gap_candidate_sets(captured, gaps, plain_options);
    constexpr float clean_probe_limit = 0.03F;
    constexpr float clear_margin_ratio = 0.7F;
    if (!plain || !plain.value().phase_resolved || plain.value().decode.eom_bit_errors != 0U || plain.value().decode.mean_probe_error >= clean_probe_limit ||
        (std::isfinite(plain.value().runner_up_probe_error) && plain.value().decode.mean_probe_error >= clear_margin_ratio * plain.value().runner_up_probe_error))
    {
        return exhaustive();
    }

    const auto confirm = [&](const std::vector<std::size_t>& fills) -> Result<SerialMultiGapRepairResult>
    {
        if (fills.size() != gaps.size())
        {
            return Status{StatusCode::invalid_argument, "capture gap confirmation count is inconsistent"};
        }
        std::vector<SerialGapCandidateSet> selected(gaps.size());
        for (std::size_t index = 0U; index < gaps.size(); ++index)
        {
            selected[index] = {gaps[index].cut_sample_offset, std::span<const std::size_t>{&fills[index], 1U}};
        }
        return decode_serial_burst_gap_candidate_sets(captured, selected, options);
    };

    auto best = confirm(plain.value().inserted_samples);
    if (!best || !best.value().phase_resolved || best.value().decode.eom_bit_errors != 0U || best.value().decode.payload != plain.value().decode.payload)
    {
        return exhaustive();
    }

    float runner_error = std::numeric_limits<float>::infinity();
    std::size_t runner_eom_errors{};
    std::size_t runner_payload_octets{};
    if (!plain.value().runner_up_inserted_samples.empty())
    {
        const auto runner = confirm(plain.value().runner_up_inserted_samples);
        if (runner && runner.value().phase_resolved)
        {
            runner_error = runner.value().decode.mean_probe_error;
            runner_eom_errors = runner.value().decode.eom_bit_errors;
            runner_payload_octets = runner.value().decode.payload.size();
        }
    }

    const auto best_error = best.value().decode.mean_probe_error;
    const bool strong_margin = !std::isfinite(runner_error) || best_error < 0.5F * runner_error;
    const bool later_exact_eom = std::isfinite(runner_error) && best.value().decode.payload.size() > runner_payload_octets && best_error < 0.9F * runner_error;
    const bool exact_eom_separates_tied_probes = std::isfinite(runner_error) && runner_eom_errors != 0U && best_error <= runner_error + 0.001F;
    if (!(strong_margin || later_exact_eom || exact_eom_separates_tied_probes))
    {
        return exhaustive();
    }

    best.value().runner_up_probe_error = runner_error;
    best.value().runner_up_eom_bit_errors = runner_eom_errors;
    best.value().runner_up_payload_octets = runner_payload_octets;
    best.value().runner_up_inserted_samples = plain.value().runner_up_inserted_samples;
    return best;
}

Result<SerialMultiGapStreamRepairResult> replay_serial_capture_gap_candidate_sets(SampleSpan captured, std::span<const SerialGapCandidateSet> gaps, std::size_t maximum_payload_octets)
{
    constexpr std::size_t maximum_hypotheses = 64U;
    if (gaps.empty() || maximum_payload_octets == 0U)
    {
        return Status{StatusCode::invalid_argument, "streaming gap candidate set is empty"};
    }
    std::size_t hypothesis_count = 1U;
    std::size_t previous_marker{};
    for (const auto& gap : gaps)
    {
        if (gap.cut_sample_offset <= previous_marker || gap.cut_sample_offset >= captured.size() || gap.fill_samples.empty() || gap.fill_samples.size() > maximum_hypotheses / hypothesis_count ||
            std::ranges::any_of(gap.fill_samples, [](std::size_t fill) { return fill == 0U || fill > body_audio_sample_rate_hz / 10U; }))
        {
            return Status{StatusCode::invalid_argument, "streaming gap candidates are invalid"};
        }
        hypothesis_count *= gap.fill_samples.size();
        previous_marker = gap.cut_sample_offset;
    }

    SerialMultiGapStreamRepairResult best{};
    std::vector<std::size_t> indices(gaps.size(), 0U);
    std::vector<SerialCaptureGapFill> fills(gaps.size());
    for (std::size_t hypothesis = 0U; hypothesis < hypothesis_count; ++hypothesis)
    {
        for (std::size_t index = 0U; index < gaps.size(); ++index)
        {
            fills[index] = {gaps[index].cut_sample_offset, static_cast<std::uint32_t>(gaps[index].fill_samples[indices[index]])};
        }
        auto replay = replay_serial_capture_gaps(captured, fills, maximum_payload_octets);
        if (replay)
        {
            ++best.eom_hypotheses;
            if (best.eom_hypotheses == 1U)
            {
                best.replay = std::move(replay).value();
                best.inserted_samples.reserve(fills.size());
                for (const auto& fill : fills)
                {
                    best.inserted_samples.push_back(fill.missing_frames);
                }
            }
        }
        advance_gap_indices(indices, gaps);
    }
    if (best.eom_hypotheses == 0U)
    {
        return Status{StatusCode::unavailable, "no streaming gap combination relocked to EOM"};
    }
    best.phase_resolved = best.eom_hypotheses == 1U;
    return best;
}

} // namespace modem::m110a

#endif
