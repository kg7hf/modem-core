// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#include "modem/m141/rx/reception_decoder.hpp"

#include "modem/m141/orderwire/ale_lqa.hpp"
#include "modem/m141/orderwire/ale_orderwire.hpp"
#include "modem/m141/words/ale_address.hpp"
#include "modem/m141/words/ale_frame.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string_view>

namespace modem::m141
{

namespace
{

using ::modem::common::Status;
using ::modem::common::StatusCode;

constexpr auto word_samples = ale_symbols_per_word * ale_samples_per_symbol;
constexpr auto incomplete_gap_samples = ale_frame_gap_words * word_samples;
static_assert(Ale2GReceivedCommand::text_capacity > ale_max_element_characters);
static_assert(Ale2GReceptionDetails::command_capacity >= ale_max_frame_elements);

[[nodiscard]] Ale2GConclusion conclusion(const Ale2GFrameElement* origin) noexcept
{
    if (origin == nullptr)
    {
        return Ale2GConclusion::none;
    }

    switch (origin->type)
    {
    case Ale2GWordType::tis:
        return Ale2GConclusion::tis;
    case Ale2GWordType::twas:
        return Ale2GConclusion::twas;
    case Ale2GWordType::from:
        return Ale2GConclusion::from;
    default:
        return Ale2GConclusion::none;
    }
}

[[nodiscard]] std::string_view address_view(const Ale2GFrameElement* element) noexcept
{
    return element != nullptr ? element->view().substr(0U, ale_max_address_characters) : std::string_view{};
}

[[nodiscard]] bool address_complete(const Ale2GFrameElement* element) noexcept
{
    // A plausible Golay decode can leave a control character or a forbidden
    // special pattern in an otherwise intact chain. Keep the raw observation
    // but never admit that identity to a station, even in recovery mode.
    return element != nullptr && element->complete() && element->view().size() <= ale_max_address_characters && ale_classify_address(element->view()) != Ale2GAddressKind::invalid;
}

[[nodiscard]] bool address_too_long(const Ale2GFrameElement* element) noexcept
{
    return element != nullptr && element->view().size() > ale_max_address_characters;
}

[[nodiscard]] Ale2GPeerLqa peer_lqa(std::uint32_t word) noexcept
{
    const auto report = ale_lqa_word_report(word);
    Ale2GPeerLqa decoded{};
    decoded.report_requested = report.report_requested;
    if (ale_lqa_has_ber(report))
    {
        decoded.ber_code = report.ber;
    }

    if (ale_lqa_has_sinad(report))
    {
        decoded.sinad_db = report.sinad;
    }

    if (ale_lqa_has_multipath(report))
    {
        decoded.multipath_ms = report.multipath;
    }

    return decoded;
}

// An orderwire command, typed with the core's own checks. LQA keeps its report,
// with an unmeasured field absent rather than a value; AMD keeps its text; any
// other command keeps only its raw word, never coerced into text.
[[nodiscard]] Ale2GReceivedCommand received_command(const Ale2GFrameElement& element, bool complete_frame) noexcept
{
    Ale2GReceivedCommand result{};
    result.raw_word = element.lead_word;
    if (ale_is_lqa_word(result.raw_word))
    {
        result.kind = Ale2GCommandKind::lqa;
        result.valid = complete_frame && element.complete() && element.word_count == 1U;
        result.peer_lqa = peer_lqa(result.raw_word);
    }
    else if (ale_is_amd_character(ale_word_character(result.raw_word, 0U)))
    {
        result.kind = Ale2GCommandKind::amd;
        result.valid = complete_frame && element.complete() && ale_amd_text_valid(element.view());
        std::ranges::copy(element.view(), result.text.begin());
    }

    return result;
}

} // namespace

void Ale2GReceptionFramer::bind(Ale2GReceptionSink& sink) noexcept
{
    mAssembler.reset();
    mSink = &sink;
    mLastWord = {};
    mDetails = {};
    mVoteSum = 0U;
    mMissedWords = 0U;
    mHavePreviousSymbol = false;
    invalidate_snr_baseline();
    mPublishError = {};
    mEmittedAddressedAmd = false;
}

void Ale2GReceptionFramer::latch(const Status published) noexcept
{
    if (!published.is_ok() && published.code != StatusCode::busy)
    {
        mPublishError = published;
    }
}

void Ale2GReceptionFramer::accept_word(const Ale2GReceivedWord& word, Ale2GSamplePosition position, bool include_snr) noexcept
{
    // Reacquisition restarts the tracker's symbol index. Two indices can
    // look adjacent across a fade even though the input clock proves they
    // cannot be neighbours. Close the prefix before the new word can
    // confirm a shortened address or continue its text.
    constexpr auto adjacent_samples = ale_adjacent_word_limit_symbols * ale_samples_per_symbol;
    if (mHavePreviousSymbol && (word.symbol_index > mPreviousSymbol) && (word.symbol_index - mPreviousSymbol <= ale_adjacent_word_limit_symbols) &&
        (position.sample_index - mLastWord.sample_index > adjacent_samples))
    {
        flush();
    }

    const bool ended_previous = mAssembler.add(word);

    if (ended_previous)
    {
        emit_frame(false);
    }

    // A spacing wider than a word period inside one transmission is words the receiver could not
    // decode, and A.5.4.1.1 counts each as 48. The word that ended the previous frame belongs to the
    // next one, so it has no spacing to measure.
    if (mHavePreviousSymbol && !ended_previous)
    {
        mMissedWords += ale_missing_words_between(mPreviousSymbol, word.symbol_index);
    }

    mPreviousSymbol = word.symbol_index;
    mHavePreviousSymbol = true;

    if (mDetails.raw_word_count == 0U)
    {
        mDetails.first_sample = position.sample_index;
    }

    if (mDetails.raw_word_count == mDetails.raw_words.size())
    {
        ++mDetails.raw_words_omitted;
    }
    else
    {
        mDetails.raw_words[mDetails.raw_word_count] = word.word; // below raw_words.size(): checked above
        ++mDetails.raw_word_count;
    }

    mLastWord = position;
    mVoteSum += word.vote_disagreements;
    if (include_snr && word.tone_snr)
    {
        add_snr(*word.tone_snr);
    }
}

void Ale2GReceptionFramer::add_snr(const Ale2GToneSnr& estimate) noexcept
{
    if (!std::isfinite(estimate.signal_plus_noise_power) || estimate.signal_plus_noise_power < 0.0 || !std::isfinite(estimate.noise_power) || estimate.noise_power <= 0.0 ||
        estimate.baseline_symbols == 0U || estimate.signal_symbols == 0U || estimate.signal_symbols > std::numeric_limits<std::size_t>::max() - mSnr.signal_symbols)
    {
        return;
    }

    // Weight both powers over the same accepted signal intervals. The number
    // of quiet baseline symbols describes evidence, so it is not a weight.
    const auto weight = static_cast<double>(estimate.signal_symbols);
    mSnr.signal_plus_noise += estimate.signal_plus_noise_power * weight;
    mSnr.noise += estimate.noise_power * weight;
    mSnr.minimum_baseline_symbols = mSnr.signal_symbols == 0U ? estimate.baseline_symbols : std::min(mSnr.minimum_baseline_symbols, estimate.baseline_symbols);
    mSnr.signal_symbols += estimate.signal_symbols;
}

std::optional<Ale2GEstimatedSnr> Ale2GReceptionFramer::estimate_snr() const noexcept
{
    const auto signal = mSnr.signal_plus_noise - mSnr.noise;
    if (signal <= 0.0 || mSnr.noise <= 0.0 || !std::isfinite(signal) || !std::isfinite(mSnr.noise))
    {
        return {};
    }
    const auto db = 10.0 * (std::log10(signal) - std::log10(mSnr.noise));
    return Ale2GEstimatedSnr{db, mSnr.signal_symbols, mSnr.minimum_baseline_symbols};
}

bool Ale2GReceptionFramer::advance(Ale2GSamplePosition position) noexcept
{
    // A concluded frame uses the station's one-word silence window. An
    // incomplete chain gets the assembler's longer gap budget.
    const bool concluded = mAssembler.current().concluded;
    const auto silence_samples = concluded ? word_samples : incomplete_gap_samples;
    if (mDetails.raw_word_count != 0U && position.sample_index - mLastWord.sample_index > silence_samples)
    {
        mEmittedAddressedAmd = false;
        flush();
        return concluded && mEmittedAddressedAmd;
    }
    return false;
}

void Ale2GReceptionFramer::flush() noexcept
{
    if (mAssembler.flush())
    {
        emit_frame(false);
    }
}

void Ale2GReceptionFramer::discontinuity(Ale2GSamplePosition next_position) noexcept
{
    if (mAssembler.flush())
    {
        emit_frame(true);
    }

    mAssembler.reset();
    invalidate_snr_baseline();
    latch(mSink->on_discontinuity(next_position));
}

// The frame's identities and integrity, from the assembled elements.
void Ale2GReceptionFramer::describe_frame(const Ale2GReceivedFrame& frame) noexcept
{
    const auto* origin = frame.origin();
    const auto* destination = frame.destination();
    mDetails.conclusion = conclusion(origin);
    // An unpadded final address may be a lost-tail prefix. Soundings need
    // an observed end before publishing a station identity. The final
    // origin of an addressed reply can legitimately have no end marker.
    mDetails.origin_complete = address_complete(origin) && (!frame.is_sounding() || !origin->end_unconfirmed);
    // A destination always has a following element. TO K3X and a gap
    // could be a call to K3XYZ, even after several scanning repeats.
    mDetails.destination_complete = address_complete(destination) && !destination->end_unconfirmed;
    mDetails.chain_broken = std::ranges::any_of(frame.view(), &Ale2GFrameElement::chain_broken);
    mDetails.truncated = frame.overflow_elements != 0U || std::ranges::any_of(frame.view(), &Ale2GFrameElement::truncated) || address_too_long(origin) || address_too_long(destination);
    mDetails.acquired_mid_chain = frame.acquired_mid_chain;
    mDetails.invites_response = frame.invites_response;
    mDetails.group_call = frame.group_call;
}

// The frame's commands. True when it carried complete, valid AMD that may
// release the receiver's alignment (an intact addressed frame ending in TIS; a
// recovered leading repeat counts even though its display validity is unconfirmed).
bool Ale2GReceptionFramer::decode_commands(const Ale2GReceivedFrame& frame, bool complete, bool can_release) noexcept
{
    bool addressed_amd = false;
    for (const auto& element : frame.view())
    {
        if (element.type != Ale2GWordType::cmd)
        {
            continue;
        }

        // A frame holds at most ale_max_frame_elements elements, and commands
        // has room for that many (the static_assert above).
        auto& command = mDetails.commands[mDetails.command_count];
        command = received_command(element, complete);
        ++mDetails.command_count;
        if (can_release && command.kind == Ale2GCommandKind::amd && element.complete() && ale_amd_text_valid(element.view()))
        {
            addressed_amd = true;
        }
    }

    return addressed_amd;
}

// Intact: concluded, every address whole (a sounding has no destination),
// nothing broken or cut short, and not interrupted by a gap. Complete: intact
// and heard from its start - or an intact sounding. A sounding is one identity
// repeated, so joining it mid-chain drops only an orphan continuation, and the
// origin is complete only from a chain heard whole after it. Joining mid-chain
// is possible when tuning onto an existing sounding or acquiring after its start.
// A call stays partial: what came before the orphan may have been a destination.
Ale2GReceptionFramer::Verdict Ale2GReceptionFramer::judge(const Ale2GReceivedFrame& frame, bool interrupted) const noexcept
{
    const bool addresses = mDetails.origin_complete && (frame.is_sounding() || mDetails.destination_complete);
    const bool intact = !interrupted && frame.concluded && addresses && !mDetails.chain_broken && !mDetails.truncated;
    const bool from_start = !mDetails.acquired_mid_chain || frame.is_sounding();
    return {intact, intact && from_start, intact && mDetails.conclusion == Ale2GConclusion::tis && !frame.is_sounding()};
}

// The frame's own vote quality and SNR.
void Ale2GReceptionFramer::measure() noexcept
{
    const auto word_count = mDetails.raw_word_count + mDetails.raw_words_omitted;
    if (word_count != 0U)
    {
        const auto measured = word_count + mMissedWords;
        mDetails.local_quality = Ale2GLocalQuality{(mVoteSum + (ale_uncorrectable_word_votes * mMissedWords)) / measured, word_count, mMissedWords};
    }
    mDetails.estimated_snr = estimate_snr();
}

// One reception for the frame just assembled. Its raw words and quality are the
// frame's own: the word that completed it has reached the assembler but is
// counted only after this publication. Incomplete identities stay partials.
void Ale2GReceptionFramer::emit_frame(bool interrupted) noexcept
{
    const auto& frame = mAssembler.completed();
    describe_frame(frame);
    const Verdict verdict = judge(frame, interrupted);
    mEmittedAddressedAmd = decode_commands(frame, verdict.complete, verdict.can_release);
    measure();

    // An intact frame that is not complete is an addressed frame that lost only
    // its leading repeat (judge): a legitimate recovery for an opted-in protocol
    // consumer. The display rules above and the frame's own flags are untouched.
    const bool recovered = verdict.intact && !verdict.complete && mSink->accept_recovered_leading_repeat();
    auto kind = Ale2GReceptionKind::partial_frame;
    if (verdict.complete)
    {
        kind = frame.is_sounding() ? Ale2GReceptionKind::sounding : Ale2GReceptionKind::call;
    }

    latch(mSink->on_reception({kind, mLastWord, address_view(frame.origin()), address_view(frame.destination()), &frame, &mDetails, verdict.complete || recovered}));
    mDetails = {};
    mVoteSum = 0U;
    mMissedWords = 0U;
    mHavePreviousSymbol = false;
    invalidate_snr_baseline();
}

Status Ale2GReceptionDecoder::open(Ale2GReceptionSink& sink, std::uint64_t segment) noexcept
{
    if (mOpen || segment == 0U)
    {
        return {StatusCode::invalid_argument, "ALE reception decoder needs a closed stream and a nonzero segment"};
    }

    const auto opened = mReceiver.open({}, this);
    if (!opened.is_ok())
    {
        return opened;
    }

    mFramer.bind(sink);
    mPosition = {segment, 0U};
    mStagedCount = 0U;
    mOpen = true;
    mMixedGainSymbol = false;
    return Status::success();
}

// A fixed symbol-sized staging block gives the word and silence decisions the
// same sample clock whatever the caller's block size.
Status Ale2GReceptionDecoder::process_audio(std::span<const float> samples) noexcept
{
    if (!mOpen)
    {
        return {StatusCode::unavailable, "Open the ALE reception decoder before feeding it"};
    }

    if (samples.size() > maximum_input_samples || samples.size() + mStagedCount > std::numeric_limits<std::uint64_t>::max() - mPosition.sample_index)
    {
        return {StatusCode::invalid_argument, "ALE audio block or source position outside limits"};
    }

    while (!samples.empty())
    {
        const auto count = std::min(samples.size(), mStaged.size() - mStagedCount);
        std::ranges::copy(samples.first(count), std::span{mStaged}.subspan(mStagedCount, count).begin());
        mStagedCount += count;
        samples = samples.subspan(count);
        if (mStagedCount == mStaged.size())
        {
            process_staged();
        }
    }

    return mFramer.status();
}

void Ale2GReceptionDecoder::process_staged() noexcept
{
    mPosition.sample_index += mStagedCount;
    mReceiver.process_audio(std::span{mStaged}.first(mStagedCount));
    mStagedCount = 0U;
    if (mMixedGainSymbol)
    {
        // A partial symbol held when the level changed contains mixed-gain
        // PCM. Decode it normally, but discard its measurement evidence.
        mReceiver.invalidate_snr_baseline();
        mMixedGainSymbol = false;
    }
    if (mFramer.advance(mPosition))
    {
        // Release the old alignment so a rapid unlink after addressed AMD can
        // be acquired before the tracker's three-miss budget (1176 ms).
        // Routine calls and soundings keep the tracker's ordinary recovery.
        mReceiver.release_alignment();
    }
}

void Ale2GReceptionDecoder::on_word(const Ale2GReceivedWord& word) noexcept
{
    mFramer.accept_word(word, mPosition, !mMixedGainSymbol);
}

// 50K view: End sample continuity explicitly so frames cannot span missing audio.
// Detailed view: Validate a nondecreasing segment and a forward position within
// one segment, including staged input. Process old staging, report the framer's
// discontinuity, reset receiver history and SNR, then adopt next_position. Sink
// failure remains in the returned framer status; it is not converted into success.
// 5th-grade view: Finish handling sound already received, mark the break, and start
// fresh at the supplied position instead of joining the two sides of the gap.
Status Ale2GReceptionDecoder::notify_gap(Ale2GSamplePosition next_position) noexcept
{
    if (!mOpen || next_position.segment < mPosition.segment || (next_position.segment == mPosition.segment && next_position.sample_index < mPosition.sample_index + mStagedCount))
    {
        return {StatusCode::invalid_argument, "ALE discontinuity needs an open stream and a forward offset or a new segment"};
    }

    process_staged();
    mFramer.discontinuity(next_position);
    mReceiver.reset();
    mPosition = next_position;
    return mFramer.status();
}

Status Ale2GReceptionDecoder::finish() noexcept
{
    if (mOpen)
    {
        process_staged();
        mFramer.flush();
        mOpen = false;
    }

    return mFramer.status();
}

void Ale2GReceptionDecoder::invalidate_snr_baseline() noexcept
{
    if (mOpen)
    {
        mMixedGainSymbol = mStagedCount != 0U;
        mReceiver.invalidate_snr_baseline();
        mFramer.invalidate_snr_baseline();
    }
}

bool Ale2GReceptionDecoder::export_snr_baseline(Ale2GToneSnrBaselineSeed& out) noexcept
{
    if (!mOpen)
    {
        return false;
    }
    if (mStagedCount != 0U)
    {
        process_staged();
    }
    return mReceiver.export_snr_baseline_seed(out);
}

bool Ale2GReceptionDecoder::import_snr_baseline(const Ale2GToneSnrBaselineSeed& seed) noexcept
{
    // On arrival only: nothing of the new visit may be staged yet.
    return mOpen && mStagedCount == 0U && mReceiver.import_snr_baseline_seed(seed);
}

void Ale2GReceptionDecoder::clear_snr_baseline_seed() noexcept
{
    if (mOpen)
    {
        mReceiver.clear_snr_baseline_seed();
    }
}

} // namespace modem::m141
