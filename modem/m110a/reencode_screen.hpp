// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// reencode_screen - is a decode consistent with the symbols it was read from?
// -----------------------------------------------------------------------------
// The decoded octets framed and encoded again (burst_reference) are held against
// the receiver's on-time body symbols, block by block: the acquisition's carrier is
// taken out as a phase ramp, each block's residual ramp is read on its probes and
// taken out, the symbol alignment is tracked over the burst in chunks (a body start
// a symbol off the tap, a clock offset walking the stream), and the frame-coherent
// agreement of the data symbols at the tracked lag is the screen's figure: a wrong
// decode still agrees with the probes (half of every 600 bps frame), never with
// the data symbols. Beside it, the gain-only data correlation, the probes' own
// frame-coherent agreement (the sync check) and the fraction of the data symbols'
// power a channel fitted on the probe rows alone explains.
// The screen is the campaign tools' re-encode measurement (P33 step 3a), in the
// core so a decode lane can rank and gate its own output; its threshold was frozen
// at 0.45 on the live-capture bank. Host-only (M110_BODY_RECEIVER_CIR_ENGINE). No
// printing, no I/O, no allocation after the workspace's first use of a size.
// =============================================================================
#pragma once

#include "modem/common/types.hpp"
#include "modem/m110a/body_waveform.hpp"
#include "modem/m110a/burst_reference.hpp"
#include "modem/m110a/channel_fit.hpp"

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace modem::m110a
{

// The consistency line: a candidate whose worst block's frame-coherent figure reads under
// it is suspect (the P33 step-3 tools' reading of the 24+5 live window).
inline constexpr float reencode_consistency_line = 0.45F;

struct ReencodeScreenOptions
{
    std::size_t taps{0U}; // 0 = clamp(delay_spread + 3, 4, 16)
    int first_lag{-2};    // two precursor taps, as the receiver's geometry allows
    float threshold{reencode_consistency_line};
};

struct ReencodeScreenResult
{
    bool measured{};            // false with an error below
    const char* error{nullptr}; // e.g. "the octets do not fit the mode" / "no body symbols"
    std::size_t blocks{};       // blocks measured (received blocks)
    double c_frames_min{};      // the tracked frame-coherent data agreement, min over blocks (the screen's figure)
    double c_frames_median{};
    double c_probe_frames_min{}; // the probes' frame-coherent agreement, min over blocks (the "probe fit" for ranking); 0 for a mode without probes
    double c_data_min{};         // the gain-only data correlation per block, after the block's ramp
    double c_data_median{};
    double fit_data_min{}; // 1 - the residual fraction of the probe-fitted channel on the data symbols, min over blocks
    int clock_walk_symbols{};
    double clock_walk_ppm{};
    bool consistent{}; // c_frames_min >= threshold and blocks != 0
};

// The scratch of a screen, kept by the caller: the reference, the masks, the
// carrier-corrected copy and the fit's buffers grow to the largest burst screened
// and stay there, so repeated calls do not allocate after the first.
struct ReencodeScreenWorkspace
{
    BurstReference reference;
    BurstReferenceScratch reference_scratch;
    std::vector<::modem::common::IQSample> carrier_corrected;
    std::vector<::modem::common::IQSample> flat;
    std::vector<std::uint8_t> known_regressors;
    std::vector<std::uint8_t> rows_all;
    std::vector<std::uint8_t> rows_data;
    std::vector<std::uint8_t> rows_probe;
    std::vector<std::uint8_t> rows_fit;
    std::vector<ChunkAgreement> track;
    PhaseRampWorkspace ramp_workspace;
    ChannelFit fit;
    ChannelFitWorkspace fit_workspace;
    std::vector<double> c_data_values;
    std::vector<double> c_frames_values;
    std::vector<double> c_probe_frames_values;
};

// on_time_body_symbols: the lane's on-time symbols from its first body symbol, in order, one
//   per symbol, in the receiver's gain domain (a gain step inside the burst applied to the
//   symbols before it, as the burst tap's on_input_gain says); the measures are gain-free.
//   The blocks measured are the whole blocks the symbols hold, at most the octets' count; the
//   symbols may stop short inside the octets' last block (a stream releases a burst at its
//   EOM), never earlier: a decode of more blocks than were received is an error.
// mode / octets: the lane's decode. Empty octets are an error.
// training_frequency_hz: the acquisition's carrier to remove first (0 if unknown: then the
//   per-block ramp alone, whose range is +-37 Hz);
// delay_spread_symbols: the lane's estimate (0 = unknown -> 4 taps' default).
[[nodiscard]] ReencodeScreenResult screen_reencoded(std::span<const ::modem::common::IQSample> on_time_body_symbols, BodyMode mode, std::span<const std::uint8_t> octets, float training_frequency_hz,
                                                    std::size_t delay_spread_symbols, const ReencodeScreenOptions& options, ReencodeScreenWorkspace& workspace) noexcept;

} // namespace modem::m110a
