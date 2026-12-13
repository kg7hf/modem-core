// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// channel_fit - how well a received symbol stream agrees with the symbols it
// should carry (the re-encode screen), and the channel that relates them.
// -----------------------------------------------------------------------------
// received[k] is the receiver's on-time symbol for body symbol k (the burst tap's
// stream after the front end's mix at the acquired carrier and its symbol timing,
// before any equalizer); expected[k] is the transmitted symbol (burst_reference).
// Every measure takes a rows mask: symbol k counts only where rows is empty or
// rows[k] is set, so a block, a frame, the data symbols or the probes alone are
// one mask away.
//   normalized_correlation: |sum y x*| / (|y| |x|), the gain-only agreement; 1 for
//     a scaled copy, about 1/sqrt(n) for unrelated sequences, 1/sqrt(1 + 1/SNR) for
//     a flat channel in white noise.
//   estimate_phase_ramp / remove_phase_ramp: y x* carries the channel's phase; a
//     residual carrier error turns it into a ramp, measured from the lag-1 product
//     of consecutive rows and taken out before the fit.
//   fit_channel: least squares y_k ~ sum_l h_l x_{k - l} over the lags
//     first_lag .. first_lag + taps - 1 (a negative lag is a precursor), on the rows
//     whose every regressor exists; residual_fraction says what the fit leaves.
//   residual_fraction: |y - X h|^2 / |y|^2 of a given fit over other rows: a channel
//     measured on the probes, tried on the data symbols, is the re-encode measure
//     that a wrong decode cannot pass by matching the probes.
// All arithmetic is double; the symbols arrive as the core's float IQSample.
// Host-only (M110_BODY_RECEIVER_CIR_ENGINE): it came out of the campaign tools
// with the re-encode screen (reencode_screen.hpp).
// =============================================================================
#pragma once

#include "modem/common/types.hpp"

#include <complex>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <vector>

namespace modem::m110a
{

using Symbols = std::span<const ::modem::common::IQSample>;
using Rows = std::span<const std::uint8_t>;

[[nodiscard]] double normalized_correlation(Symbols received, Symbols expected, Rows rows = {}) noexcept;

// The frame-coherent agreement: |sum y x*| taken over each frame of frame_symbols symbols
// with its own phase, the magnitudes summed over the frames, divided by |y| |x| over all the
// rows. A fading channel turns its phase inside a 4.8 s long-interleave block, which
// collapses the block-coherent correlation on a burst the receiver decoded exactly; within
// one 40-symbol frame (17 ms) the phase holds. Unrelated sequences give about 1 / sqrt(n)
// for n selected symbols per frame (0.22 for 20 data symbols), a scaled copy 1.
[[nodiscard]] double frame_coherent_correlation(Symbols received, Symbols expected, std::size_t frame_symbols, Rows rows = {}) noexcept;

// The frame-coherent agreement with the symbol alignment tracked chunk by chunk: a burst's body
// start can sit a symbol off the tapped stream, and a transmit clock offset walks the stream
// against the transmitter by a symbol every few seconds (a 19 s 600L burst lost its agreement
// in its third block), which the receiver's own decode follows and a fixed alignment does not.
// For each chunk of chunk_frames frames the lag within maximum_lag of the previous chunk's
// (of 0 for the first) with the best probe agreement is taken (the data agreement where the
// mode has no probes) and the data and probe agreements are accumulated at it; the window walks
// with the lag, so a capture clock hundreds of ppm off is followed. lag_first / lag_last are
// the chunks' lags at the two ends, the clock's walk over the span.
struct ChunkAgreement
{
    int lag{};
    double data_numerator{};
    double data_received_power{};
    double data_expected_power{};
    double probe_numerator{};
    double probe_received_power{};
    double probe_expected_power{};
};

struct TrackedCorrelation
{
    double data{};
    double probe{};
    int lag_first{};
    int lag_last{};
    int lag_minimum{};
    int lag_maximum{};
    std::size_t chunks{};
};

// The track over a whole span, one record per chunk; the caller aggregates the chunks of a block
// (or of the whole span) with aggregate_tracked. Tracking once over the burst and reading it per
// block is what keeps the window on a lag that has walked past +-maximum_lag by the last block.
// The first form writes into a vector the caller keeps (cleared first), so a repeated screen
// allocates once.
void track_alignment(Symbols received, Symbols expected, Rows known, std::size_t frame_symbols, std::size_t chunk_frames, int maximum_lag, std::vector<ChunkAgreement>& chunks) noexcept;
[[nodiscard]] std::vector<ChunkAgreement> track_alignment(Symbols received, Symbols expected, Rows known, std::size_t frame_symbols, std::size_t chunk_frames, int maximum_lag) noexcept;
[[nodiscard]] TrackedCorrelation aggregate_tracked(std::span<const ChunkAgreement> chunks) noexcept;
[[nodiscard]] TrackedCorrelation tracked_frame_correlation(Symbols received, Symbols expected, Rows known, std::size_t frame_symbols, std::size_t chunk_frames, int maximum_lag) noexcept;
// The largest chunk of at most maximum_frames frames that divides a block's frames, so chunks
// never straddle a block.
[[nodiscard]] std::size_t chunk_frames_for(std::size_t frames_per_block, std::size_t maximum_frames) noexcept;

struct PhaseRamp
{
    double radians_per_symbol{};
    double phase_radians{}; // at symbol 0 of the arrays
};

// The segment means the estimate is read from, kept by a caller that estimates block after
// block so only the first estimate allocates.
struct PhaseRampWorkspace
{
    std::vector<std::complex<double>> means;
    std::vector<double> centers;
};

[[nodiscard]] PhaseRamp estimate_phase_ramp(Symbols received, Symbols expected, Rows rows, PhaseRampWorkspace& workspace) noexcept;
[[nodiscard]] PhaseRamp estimate_phase_ramp(Symbols received, Symbols expected, Rows rows = {}) noexcept;
// out[k] = received[k] * exp(-j (phase + radians_per_symbol * k)); out may alias received.
void remove_phase_ramp(Symbols received, PhaseRamp ramp, std::span<::modem::common::IQSample> out) noexcept;

struct ChannelFitOptions
{
    int first_lag{-2};
    std::size_t taps{8U};
    // The alignment the track settled on (track_alignment's lag): received[k] carries
    // expected[k - alignment_lag], so the regressors are expected[k - alignment_lag -
    // first_lag - i]. 0 for a stream whose alignment is known.
    int alignment_lag{0};
    // The rows the fit and the residual may use, [first_row, last_row) of the received
    // span: a window of the burst, so a caller fits one short span at a time without a
    // mask the size of the burst. Both default to the whole span. known_rows ignores them.
    std::size_t first_row{0U};
    std::size_t last_row{std::numeric_limits<std::size_t>::max()};
};

struct ChannelFit
{
    int first_lag{};
    int alignment_lag{};
    std::vector<std::complex<double>> taps; // taps[i] is the lag first_lag + i
    std::size_t rows{};                     // rows the fit used
    double residual_fraction{1.0};          // over the fit's own rows
    bool solved{};
};

// The normal equations' buffers, kept by a caller that fits burst after burst.
struct ChannelFitWorkspace
{
    std::vector<std::complex<double>> gram;
    std::vector<std::complex<double>> cross;
};

// A fit tried on rows: the received power, the model's power and what the model leaves,
// summed over the rows, with their count. A caller reads the noise of a window from the
// residual on the rows just outside it (out of sample), and the signal from the model.
struct ResidualPower
{
    double received{};
    double model{};
    double residual{};
    std::size_t rows{};
};

// The first form fits into a ChannelFit and a workspace the caller keeps, so a repeated
// fit of the same geometry allocates once; the second is the one-off convenience.
void fit_channel(Symbols received, Symbols expected, ChannelFitOptions options, Rows rows, ChannelFit& fit, ChannelFitWorkspace& workspace) noexcept;
[[nodiscard]] ChannelFit fit_channel(Symbols received, Symbols expected, ChannelFitOptions options, Rows rows = {}) noexcept;
[[nodiscard]] ResidualPower residual_power(Symbols received, Symbols expected, const ChannelFit& fit, Rows rows = {}, std::size_t first_row = 0U,
                                           std::size_t last_row = std::numeric_limits<std::size_t>::max()) noexcept;
[[nodiscard]] double residual_fraction(Symbols received, Symbols expected, const ChannelFit& fit, Rows rows = {}, std::size_t first_row = 0U,
                                       std::size_t last_row = std::numeric_limits<std::size_t>::max()) noexcept;
// The rows whose symbol and every regressor the fit reaches are known: the probe rows a
// channel fit can use without touching a data symbol. The first form writes into a vector
// the caller keeps (sized to known).
void known_rows(Rows known, ChannelFitOptions options, std::vector<std::uint8_t>& rows) noexcept;
[[nodiscard]] std::vector<std::uint8_t> known_rows(Rows known, ChannelFitOptions options) noexcept;

} // namespace modem::m110a
