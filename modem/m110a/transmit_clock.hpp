// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// transmit_clock - the transmit sample clock, measured against a rebuilt burst.
// =============================================================================
// Measure the transmit clock from the capture and a reconstructed reference.
// The search compares timing at separated points in the burst.
// The capture and a reference the host rebuilt from pass 1's
// decoded bytes are both taken to complex baseband: the 1800 Hz mix, the front end's
// root-raised-cosine matched filter (the reference through the filter's whole response,
// past its last sample: a burst ends a 0.24 s window exactly, and that window is measured
// only when the filtered burst reaches past it), unit mean power. The reference's start is
// found in the capture by correlating half a second of its preamble, noncoherently over
// 20 ms chunks. Then, per 0.24 s window of the reference, a power-delay profile against the
// capture: twelve chunks correlated coherently and summed in power, so a few hertz of
// carrier offset or Doppler do no harm. The host names where the reference's start may lie,
// within one preamble segment (CoarseWindow). The clock is the straight line through the burst
// whose profiles, each shifted by the line, stack to the sharpest peak: multipath ridges
// are parallel, so every path votes for the same slope and the fit never picks a path.
// The line is searched 5 ppm coarse and 0.1 ppm fine; with no clock to start from, either
// once over +-1500 ppm or from a grid of starting clocks every 250 ppm, each scored on
// every fourth window (every window when the stride leaves fewer than four). The reading
// is trusted (converged) only when it is not at the outer end of the search and its fit
// found a line. Explainer: modem/m110a/two-pass-receiver-explainer.md.
//
// Host-only, like the turbo engine: the unit compiles to nothing unless
// M110_BODY_RECEIVER_CIR_ENGINE is set, and the embedded build leaves it off. The
// measurement allocates once per burst, in its workspace; it runs in float (the
// estimation-grade FFT) with the clock itself in double, since a part in ten million is a
// float's last bit at 1. Double precision in the correlations was tried and changed no
// estimate (measured when the reference's ring-out was added), so they stay in float.
// =============================================================================
#pragma once

#include "modem/common/dsp/fft.hpp"
#include "modem/common/status.hpp"
#include "modem/m110a/body_waveform.hpp"

#include <complex>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace modem::m110a
{

#if M110_BODY_RECEIVER_CIR_ENGINE

inline constexpr double parts_per_million = 1.0e6;

// One power-delay profile per 0.24 s window of the reference; ClockEstimate::windows counts
// the ones the fit stacked.
inline constexpr std::size_t profile_window_samples = 11520U;

// Received samples per reference sample: 1 when the two sample clocks agree, below 1 when
// the transmitter's runs fast (its burst arrives in fewer samples). error_ppm() is the
// transmit clock's error in the batteries' convention: positive when it runs fast. Double
// on purpose: the clock resolves 0.1 ppm, a float's last bit at 1.
struct ClockRatio
{
    double value{1.0};

    [[nodiscard]] constexpr double error_ppm() const noexcept { return (1.0 / value - 1.0) * parts_per_million; }
    [[nodiscard]] static constexpr ClockRatio from_error_ppm(double ppm) noexcept { return {1.0 / (1.0 + ppm / parts_per_million)}; }
};

enum class ClockSearch : std::uint8_t
{
    // One search over +-1500 ppm from the nominal clock, 5 ppm coarse then 0.1 ppm fine (the
    // search the harness ran on its battery of 250 to 1000 ppm clocks).
    fine_1500,
    // Starting clocks every 250 ppm out to +-grid_limit_ppm, each scored on every fourth
    // window over +-125 ppm, then the fine search +-250 ppm around the best (the harness
    // ran it to 7000 for clocks out to +-6000 ppm, and to 1000 for realistic clocks).
    grid
};

// The grid's reach by default: real hardware is within a few hundred ppm
// for the default search; the robustness tests go to 7000 ppm.
inline constexpr std::uint32_t default_grid_limit_ppm = 1000U;

// Where the coarse alignment looks for the reference's first live sample: capture indices
// [first_sample, first_sample + span_samples). The host anchors it on the burst's preamble
//, and every caller names it: there is no default.
struct CoarseWindow
{
    std::size_t first_sample{};
    std::size_t span_samples{};
};

// The widest window the measurement accepts: one preamble segment (0.2 s). The preamble
// repeats its sync pattern each segment, so a wider window can hold two of its peaks and
// align on the wrong one (a five-second search found 600L bursts one segment late).
inline constexpr std::size_t maximum_coarse_span_samples = body_preamble_segment_symbols * body_audio_samples_per_symbol;

struct ClockSearchOptions
{
    ClockSearch search{ClockSearch::grid};
    std::uint32_t grid_limit_ppm{default_grid_limit_ppm};
    // A pass-1 clock to search +-600 ppm around is designed but not implemented: the
    // product's own reading is not trustworthy without an independent reference. A seed makes
    // the measurement return unavailable; it is never ignored.
    std::optional<ClockRatio> seed{};
};

struct ClockEstimate
{
    ClockRatio ratio{};
    float quality{};                 // the stacked profile's peak over its mean, per window
    std::size_t windows{};           // profile windows the fit stacked
    std::int64_t reference_offset{}; // the capture index of the reference's first live sample
    // False when the reading is not trusted: fewer than four windows (ratio is the search's
    // start), a reading at the search's outer end, or a fit that found no line (quality).
    bool converged{};
};

// Every buffer the measurement needs, sized once per burst by prepare(); the measurement
// then allocates nothing. prepared_for() returns whether prepare() ran for these inputs.
class TransmitClockWorkspace
{
public:
    // The workspace serves a window's span; where the window starts is the measurement's.
    void prepare(std::size_t reference_samples, std::size_t capture_samples, const CoarseWindow& window, const ClockSearchOptions& options);
    [[nodiscard]] bool prepared_for(std::size_t reference_samples, std::size_t capture_samples, const CoarseWindow& window, const ClockSearchOptions& options) const noexcept;

private:
    friend class TransmitClockMeasurement;

    std::size_t mReferenceSamples{};
    std::size_t mCaptureSamples{};
    ClockSearch mSearch{ClockSearch::grid};
    std::uint32_t mGridLimitPpm{};
    std::size_t mCoarseSpanSamples{};
    std::vector<float> mTaps;
    std::vector<std::complex<float>> mReference;
    std::vector<std::complex<float>> mCapture;
    ::modem::common::FftPlan mPlan;
    std::vector<std::complex<float>> mSegment;
    std::vector<std::complex<float>> mChunk;
    std::vector<float> mCoarseTotal;
    std::vector<float> mRows;
    std::vector<double> mTimes;
    std::vector<double> mStack;
};

// The transmit clock of the burst in `capture_audio`, measured against `reference_audio`
// (the burst rebuilt by the transmitter, at the nominal clock), both 48 kHz mono, its start
// searched in `window`. The workspace must be prepared for these lengths, the window's span
// and the options (invalid_configuration otherwise); a seed returns unavailable; a
// reference with no signal, an empty window or one wider than maximum_coarse_span_samples,
// or a capture too short for the alignment, is invalid_argument.
[[nodiscard]] ::modem::common::Result<ClockEstimate> measure_transmit_clock(std::span<const float> reference_audio, std::span<const float> capture_audio, const CoarseWindow& window,
                                                                            const ClockSearchOptions& options, TransmitClockWorkspace& workspace) noexcept;

#endif // M110_BODY_RECEIVER_CIR_ENGINE

} // namespace modem::m110a
