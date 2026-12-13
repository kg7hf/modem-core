// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// reencode_screen - see reencode_screen.hpp.
#include "modem/m110a/reencode_screen.hpp"

#include "modem/common/convert.hpp"

#include <algorithm>
#include <numbers>

namespace modem::m110a
{

using ::modem::common::as_double;
using ::modem::common::IQSample;
using ::modem::common::widen;

namespace
{

constexpr double pi = std::numbers::pi;
constexpr std::size_t maximum_chunk_frames = 16U; // chunks of at most 16 frames that divide a block
constexpr int maximum_lag = 3;                    // each chunk's lag within +-3 of the previous one's
constexpr std::size_t probeless_frame_symbols = 32U;
constexpr std::size_t taps_beyond_spread = 3U;
constexpr std::size_t minimum_taps = 4U;
constexpr std::size_t maximum_taps = 16U;

[[nodiscard]] std::size_t frame_symbols_of(const BodyBlockPlan& plan) noexcept
{
    return plan.frame_symbols() != 0U ? plan.frame_symbols() : probeless_frame_symbols;
}

[[nodiscard]] std::size_t taps_for(const ReencodeScreenOptions& options, std::size_t delay_spread_symbols) noexcept
{
    return options.taps != 0U ? options.taps : std::clamp(delay_spread_symbols + taps_beyond_spread, minimum_taps, maximum_taps);
}

// One block's measures.
struct BlockMeasure
{
    double c_data{};
    double fit_data{};
    TrackedCorrelation track{}; // the tracked frame-coherent agreements and the alignment's walk over the block
};

// The row masks of one block: every symbol, the data symbols, the probes, and the rows the
// channel fit may use (the probe rows whose regressors are all probes; every row for a mode
// without probes). Set for the block and cleared after it, so the whole-burst arrays stay
// one block's work.
void set_block_rows(ReencodeScreenWorkspace& workspace, std::size_t first, std::size_t count, bool probes) noexcept
{
    for (std::size_t k = first; k < first + count; ++k)
    {
        const auto known = workspace.reference.known[k];
        workspace.rows_all[k] = 1U;
        workspace.rows_data[k] = known != 0U ? 0U : 1U;
        workspace.rows_probe[k] = known;
        workspace.rows_fit[k] = probes ? workspace.known_regressors[k] : 1U;
    }
}

void clear_block_rows(ReencodeScreenWorkspace& workspace, std::size_t first, std::size_t count) noexcept
{
    for (std::size_t k = first; k < first + count; ++k)
    {
        workspace.rows_all[k] = 0U;
        workspace.rows_data[k] = 0U;
        workspace.rows_probe[k] = 0U;
        workspace.rows_fit[k] = 0U;
    }
}

// The whole-burst arrays for `symbols` body symbols: the acquisition's carrier taken out
// (the tapped symbols sit at the front end's fixed carrier, so the per-block ramp estimate
// sees only the residual), the masks sized, the probe rows the fit may use, and the
// alignment track over the burst. Returns the chunks a block holds.
[[nodiscard]] std::size_t prepare_burst(ReencodeScreenWorkspace& workspace, Symbols on_time, float training_frequency_hz, ChannelFitOptions fit_options) noexcept
{
    const auto symbols = on_time.size();
    const auto& plan = workspace.reference.plan;
    workspace.carrier_corrected.assign(symbols, IQSample{});
    const PhaseRamp acquired_carrier{widen<double>(training_frequency_hz) * 2.0 * pi / as_double(body_symbol_rate_baud), 0.0};
    remove_phase_ramp(on_time, acquired_carrier, workspace.carrier_corrected);
    workspace.flat.assign(symbols, IQSample{});
    workspace.rows_all.assign(symbols, 0U);
    workspace.rows_data.assign(symbols, 0U);
    workspace.rows_probe.assign(symbols, 0U);
    workspace.rows_fit.assign(symbols, 0U);
    const Rows known{workspace.reference.known.data(), symbols};
    known_rows(known, fit_options, workspace.known_regressors);

    const auto frame_symbols = frame_symbols_of(plan);
    const auto frames_per_block = plan.transmitted_symbols / frame_symbols;
    const auto chunk_frames = chunk_frames_for(frames_per_block, maximum_chunk_frames);
    track_alignment(Symbols{workspace.carrier_corrected}, Symbols{workspace.reference.symbols.data(), symbols}, known, frame_symbols, chunk_frames, maximum_lag, workspace.track);
    return frames_per_block / chunk_frames;
}

// Block `block` of the burst: its carrier ramp (read on the probes where the mode has them)
// taken out into the flat copy, then the correlations and the probe-fitted channel.
[[nodiscard]] BlockMeasure measure_block(ReencodeScreenWorkspace& workspace, ChannelFitOptions fit_options, std::size_t block, std::size_t chunks_per_block) noexcept
{
    const auto count = workspace.reference.plan.transmitted_symbols;
    const auto first = block * count;
    const bool probes = workspace.reference.known_symbols != 0U;
    const Symbols received{workspace.carrier_corrected};
    const Symbols expected{workspace.reference.symbols.data(), received.size()};
    set_block_rows(workspace, first, count, probes);

    BlockMeasure measured;
    const auto block_received = received.subspan(first, count);
    const auto block_expected = expected.subspan(first, count);
    const Rows ramp_rows = probes ? Rows{workspace.rows_probe}.subspan(first, count) : Rows{};
    const auto ramp = estimate_phase_ramp(block_received, block_expected, ramp_rows, workspace.ramp_workspace);
    remove_phase_ramp(block_received, ramp, std::span<IQSample>{workspace.flat}.subspan(first, count));
    const Symbols flat{workspace.flat};
    measured.c_data = normalized_correlation(flat, expected, workspace.rows_data);
    // Frame-coherent with the alignment tracked (the screen's figure): the track is one over
    // the whole burst, read here for this block's chunks.
    measured.track = aggregate_tracked(std::span<const ChunkAgreement>{workspace.track}.subspan(block * chunks_per_block, chunks_per_block));
    fit_channel(flat, expected, fit_options, workspace.rows_fit, workspace.fit, workspace.fit_workspace);
    measured.fit_data = workspace.fit.solved ? 1.0 - residual_fraction(flat, expected, workspace.fit, workspace.rows_data) : 0.0;
    clear_block_rows(workspace, first, count);
    return measured;
}

[[nodiscard]] double sorted_minimum(std::vector<double>& values) noexcept
{
    std::ranges::sort(values);
    return values.empty() ? 0.0 : values.front();
}

[[nodiscard]] double sorted_median(const std::vector<double>& sorted) noexcept
{
    return sorted.empty() ? 0.0 : sorted[sorted.size() / 2U];
}

} // namespace

ReencodeScreenResult screen_reencoded(std::span<const IQSample> on_time_body_symbols, BodyMode mode, std::span<const std::uint8_t> octets, float training_frequency_hz,
                                      std::size_t delay_spread_symbols, const ReencodeScreenOptions& options, ReencodeScreenWorkspace& workspace) noexcept
{
    ReencodeScreenResult result{};

    if (octets.empty())
    {
        result.error = "no octets";
        return result;
    }

    if (!make_burst_reference(mode, octets, workspace.reference, workspace.reference_scratch).is_ok())
    {
        result.error = "the octets do not fit the mode";
        return result;
    }

    const auto block_symbols = workspace.reference.plan.transmitted_symbols;
    const auto blocks_held = on_time_body_symbols.size() / block_symbols;

    if (blocks_held == 0U)
    {
        result.error = "no body symbols";
        return result;
    }

    if (workspace.reference.blocks > blocks_held + 1U)
    {
        result.error = "the octets need more blocks than the body symbols hold";
        return result;
    }

    result.blocks = std::min(workspace.reference.blocks, blocks_held);
    const auto symbols = result.blocks * block_symbols;
    const ChannelFitOptions fit_options{options.first_lag, taps_for(options, delay_spread_symbols)};
    const auto chunks_per_block = prepare_burst(workspace, on_time_body_symbols.first(symbols), training_frequency_hz, fit_options);
    workspace.c_data_values.clear();
    workspace.c_frames_values.clear();
    workspace.c_probe_frames_values.clear();
    result.fit_data_min = 1.0;
    int lag_first = 0;
    int lag_last = 0;

    for (std::size_t block = 0U; block < result.blocks; ++block)
    {
        const auto measured = measure_block(workspace, fit_options, block, chunks_per_block);
        result.fit_data_min = std::min(result.fit_data_min, measured.fit_data);
        workspace.c_data_values.push_back(measured.c_data);
        workspace.c_frames_values.push_back(measured.track.data);
        workspace.c_probe_frames_values.push_back(measured.track.probe);
        lag_first = block == 0U ? measured.track.lag_first : lag_first;
        lag_last = measured.track.lag_last;
    }

    result.c_data_min = sorted_minimum(workspace.c_data_values);
    result.c_data_median = sorted_median(workspace.c_data_values);
    result.c_frames_min = sorted_minimum(workspace.c_frames_values);
    result.c_frames_median = sorted_median(workspace.c_frames_values);
    result.c_probe_frames_min = sorted_minimum(workspace.c_probe_frames_values);
    // The alignment's walk over the burst, the capture clock against the transmitter's: the
    // last block's last lag less the first block's first lag, in symbols and in parts per
    // million of the span.
    result.clock_walk_symbols = lag_last - lag_first;
    result.clock_walk_ppm = as_double(result.clock_walk_symbols) / as_double(symbols) * 1.0e6;
    result.consistent = result.blocks != 0U && result.c_frames_min >= widen<double>(options.threshold);
    result.measured = true;
    return result;
}

} // namespace modem::m110a
