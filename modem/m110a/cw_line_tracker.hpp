// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

// =============================================================================
// cw_line_tracker.hpp - one CW line tracked through a window: key state and amplitude
// =============================================================================
// The tracking canceller estimates tone amplitude and keying probability.
// The tracker combines a keying posterior, amplitude smoothing and
// an initial noise estimate.
// Module explainer:
// modem/m110a/cw-canceller-and-input-stage-explainer.md.
//
// A line is a target with a frequency, a fading complex amplitude c and a key state (down
// or up). The window's audio is mixed down by the line's frequency, low-passed with a
// zero-phase Blackman-windowed sinc and decimated to a measurement step in one of three
// bands, +-100 Hz at 1 kHz, +-200 Hz at 2 kHz or +-400 Hz at 4 kHz, the narrowest that
// resolves the track's estimated key-down dwell. Then three rounds of: the amplitude by
// a complex random-walk Kalman filter and RTS smoother, each measurement weighted by the
// probability the key is down; the key state by a two-state hidden Markov model, forward
// and backward, with its transition rates re-estimated (Baum-Welch); the band's noise, the
// burst plus the line noise, by the EM update over every step. The dwell times carry to the next
// window, smoothed, and select its band. The reconstruction is 2 Re{P(down) c e^{j w n}} at
// 48 kHz by linear interpolation; the residual is the expected power the subtraction leaves,
// 2 (p (1 - p) |c|^2 + p var(c)), for the decoder's per-symbol weighting later (no receiver
// reads it yet).
//
// Double throughout; buffers reused across calls. Host-only: compiled under
// M110_CW_TONE_CANCELLER (cmake/PublicM110Sources.cmake).
// =============================================================================

#include "modem/m110a/cw_numeric.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace modem::m110a::cw
{

// The prototype's constants: three rounds of amplitude, key state and noise per window;
// 2401-tap low-pass filters (a group delay of 1200 samples, 25 ms); the estimated dwells held
// to 1 ms to 2 s key-down and 1 ms to 5 s key-up; the noise from the 10th percentile of |z|^2
// and the amplitude's scale from the 90th; floors under a transition probability (1e-6), a
// variance (1e-12) and a power (1e-30).
inline constexpr std::size_t tracker_rounds = 3U;
inline constexpr double spread_hz = 2.0;                // the fading rate the amplitude walk allows
inline constexpr double initial_down_ms = 5.0;          // a new track starts in the widest band ...
inline constexpr double initial_up_ms = 8.0;            // ... and narrows as its dwell is learned
inline constexpr double band_resolution_hz_ms = 2000.0; // a band of half-width B resolves key-downs of this / B ms
inline constexpr std::size_t lowpass_tap_count = 2401U;
inline constexpr double dwell_floor_ms = 1.0;
inline constexpr double down_ceiling_ms = 2000.0;
inline constexpr double up_ceiling_ms = 5000.0;
inline constexpr double key_weight_floor = 1.0e-3; // a step below this P(down) only predicts
inline constexpr double transition_floor = 1.0e-6;
inline constexpr double variance_guard = 1.0e-12;
inline constexpr double power_floor = 1.0e-30;
inline constexpr double down_threshold_ratio = 4.0; // the first key guess: |z|^2 over this times the noise
inline constexpr double noise_percentile = 10.0;
inline constexpr double power_percentile = 90.0;
inline constexpr double edge_low_fraction = 0.5; // the band's edge, for the noise estimate
inline constexpr double edge_high_fraction = 0.85;

// A measurement band: its half-width and the decimation that samples it.
struct TrackerBand
{
    double half_width_hz{};
    std::size_t decimation{};
};

inline constexpr std::array<TrackerBand, 3U> tracker_bands{TrackerBand{100.0, 48U}, TrackerBand{200.0, 24U}, TrackerBand{400.0, 12U}};

// The narrowest band whose filter resolves a key-down of down_ms (the widest when none does).
[[nodiscard]] TrackerBand band_for(double down_ms) noexcept;

// What a track carries between windows: the prototype's Track, less its report history.
struct CwTrack
{
    double hz{};
    double born_s{};
    double last_seen_s{};
    double excess_db{};
    double down_ms{initial_down_ms};
    double up_ms{initial_up_ms};
    double duty{};
    double tone_power{}; // the reconstruction's power at 48 kHz, from the last run
    std::uint32_t blocks{};
};

class CwLineTracker
{
public:
    CwLineTracker();

    // cw_fixed_lag._track: the line through the window x, which starts at stream sample
    // `start`; its reconstruction and residual power at 48 kHz (both x.size()). Updates the
    // track's dwell, duty and tone power.
    void track(std::span<const double> x, std::uint64_t start, CwTrack& track, std::span<double> reconstruction, std::span<double> residual);

private:
    // The band's noise before the tracker has a key state: the smaller of the quiet-step and
    // the band-edge estimates (cw_fixed_lag.initial_noise).
    [[nodiscard]] double initial_noise(const TrackerBand& band);

    // The Kalman filter and RTS smoother over the measurements, into mC and mPc.
    void amplitude_smoother(double noise, double power, std::size_t decimation);

    // The forward-backward key posterior into mPDown, and the re-estimated transitions.
    void key_posterior(double noise);

    std::array<ZeroPhaseFilter, tracker_bands.size()> mFilters;
    AnyLengthDft mDft;

    std::vector<Complex> mMixed; // x e^{-j w n}, then its low-passed form
    std::vector<Complex> mFiltered;
    std::vector<Complex> mZ;     // the decimated measurements
    std::vector<double> mZPower; // |z|^2 as numpy forms it: the magnitude, squared
    std::vector<double> mPDown;
    std::vector<Complex> mC;
    std::vector<double> mPc;
    std::vector<Complex> mCPrior;
    std::vector<double> mPPrior;
    std::vector<Complex> mCPost;
    std::vector<double> mPPost;
    std::vector<double> mLikeUp;
    std::vector<double> mLikeDown;
    std::vector<double> mForwardUp;
    std::vector<double> mForwardDown;
    std::vector<double> mBackwardUp;
    std::vector<double> mBackwardDown;
    std::vector<Complex> mSpectrum;
    std::vector<double> mSoftReal;
    std::vector<double> mSoftImag;
    std::vector<double> mStepResidual;
    std::vector<double> mInterpolated;
    std::array<std::array<double, 2U>, 2U> mTransitions{}; // [from up, from down][to up, to down]
};

} // namespace modem::m110a::cw
