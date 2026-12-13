// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// cw_line_tracker.cpp - tone amplitude and key-state tracking; see the header.
// The numerical calculations use double precision. To square a complex magnitude,
// the implementation takes the
// magnitude first and squares it; this fixes the rounding order. Compiled under
// M110_CW_TONE_CANCELLER (cmake/PublicM110Sources.cmake).
// =============================================================================
#include "modem/m110a/cw_line_tracker.hpp"

#include "modem/common/convert.hpp"
#include "modem/common/status.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace modem::m110a::cw
{

using ::modem::common::as_double;
using ::modem::common::critical_error;
using ::modem::common::Status;
using ::modem::common::StatusCode;

namespace
{

constexpr double sample_rate = 48000.0;
constexpr double milliseconds_per_second = 1000.0;
constexpr double exponential_p10 = 0.10536051565782628; // -ln(0.9): the 10th percentile of an exponential variable over its mean
constexpr double half_probability = 0.5;

// |value|^2 as numpy forms np.abs(z) ** 2: the magnitude, then its square.
[[nodiscard]] double squared_magnitude(Complex value) noexcept
{
    const double magnitude = std::abs(value);
    return magnitude * magnitude;
}

// -----------------------------------------------------------------------------
// transitions_of  (the prototype's trans_of: the key model's transitions from the dwells)
// -----------------------------------------------------------------------------
// 50K view: The per-step switching probabilities of the two-state key model, from the track's
//   mean key-down and key-up dwells and the measurement step.
// Detailed view: P(up to down) = step_ms / up_ms and P(down to up) = step_ms / down_ms, each at
//   most one half, so a step never switches more often than it stays; the stay probabilities
//   are their complements. Rows are [from up, from down], columns [to up, to down]. A new track
//   (5 ms down, 8 ms up) at the widest band's 0.25 ms step starts at 0.05 down to up and 0.03125
//   up to down.
// 5th-grade view: If a key stays down about 60 ms on average and each step is 1 ms, there is
//   about a 1-in-60 chance at each step that it comes up.
// -----------------------------------------------------------------------------
[[nodiscard]] std::array<std::array<double, 2U>, 2U> transitions_of(double down_ms, double up_ms, double step_ms) noexcept
{
    const double up_to_down = std::min(half_probability, step_ms / up_ms);
    const double down_to_up = std::min(half_probability, step_ms / down_ms);
    return {{{1.0 - up_to_down, up_to_down}, {down_to_up, 1.0 - down_to_up}}};
}

// The arithmetic mean, summed in order (the caller's span is never empty).
[[nodiscard]] double mean_of(std::span<const double> values) noexcept
{
    double sum = 0.0;
    for (const double value : values)
    {
        sum += value;
    }
    return sum / as_double(values.size());
}

} // namespace

// -----------------------------------------------------------------------------
// band_for  (the prototype's band_for: the measurement band for a key-down dwell)
// -----------------------------------------------------------------------------
// 50K view: Selects the narrowest of the three measurement bands whose filter still resolves
//   the track's key-down dwell.
// Detailed view: The bands are tried narrowest first, +-100 Hz, +-200 Hz, +-400 Hz; a band of
//   half-width B resolves key-downs of 2000 / B ms or longer (band_resolution_hz_ms), so the
//   thresholds are 20, 10 and 5 ms. A dwell under 5 ms gets the widest band too. A new track
//   (initial_down_ms = 5) starts in the +-400 Hz band and narrows as its dwell estimate grows.
// 5th-grade view: Listen through a narrow window for slow keying and a wider one for fast
//   keying, so the quick on-off edges are not smeared away.
// -----------------------------------------------------------------------------
TrackerBand band_for(double down_ms) noexcept
{
    for (const auto& band : tracker_bands)
    {
        if (down_ms >= band_resolution_hz_ms / band.half_width_hz)
        {
            return band;
        }
    }
    return tracker_bands.back();
}

// -----------------------------------------------------------------------------
// CwLineTracker::CwLineTracker  (the three bands' low-pass filters)
// -----------------------------------------------------------------------------
// 50K view: Prepares one zero-phase low-pass filter per measurement band, the tracker's only
//   setup.
// Detailed view: Each filter has 2401 taps (lowpass_tap_count, a group delay of 1200 samples)
//   with its cutoff at its band's half-width: 100, 200 and 400 Hz. Their spectra are computed
//   per fft size on first use (ZeroPhaseFilter::spectrum_for).
// 5th-grade view: Set out three sieves of different sizes before the work starts.
// -----------------------------------------------------------------------------
CwLineTracker::CwLineTracker()
{
    for (std::size_t i = 0U; i < tracker_bands.size(); ++i)
    {
        mFilters[i].prepare(tracker_bands[i].half_width_hz, lowpass_tap_count);
    }
}

// -----------------------------------------------------------------------------
// CwLineTracker::initial_noise  (cw_fixed_lag.initial_noise: the noise before a key state)
// -----------------------------------------------------------------------------
// 50K view: The noise in the measurement band before the tracker has a key state: the smaller of
//   a quiet-step estimate and a band-edge estimate.
// Detailed view: The quiet estimate is the 10th percentile of |z|^2 over -ln(0.9) (0.10536, the
//   10th percentile of an exponential variable over its mean; |z|^2 of complex Gaussian noise is
//   exponential), which reads the noise off the key-up steps when there are enough of them. The
//   edge estimate reads the DFT of z (AnyLengthDft; bins at k / (n d) with d = decimation /
//   48000, negative past the middle, numpy's fftfreq): the mean power of the bins between 0.5
//   and 0.85 of the half-width, times the count of bins inside the half-width. The burst is flat
//   across the band and a faded or slowly keyed tone has little energy at the band's edge, so
//   that density times the band's width is the noise even when the key is always down. With no
//   edge bins the quiet estimate stands. The smaller of the two, plus 1e-12, is returned.
// 5th-grade view: Guess how loud the hiss is two ways, from the quietest moments and from the
//   edges of the listening window where the whistle does not reach, and keep the smaller guess.
// -----------------------------------------------------------------------------
double CwLineTracker::initial_noise(const TrackerBand& band)
{
    const std::size_t n = mZ.size();
    const double quiet = percentile_linear(mZPower, noise_percentile) / exponential_p10;
    // The band's edge: the burst is flat across the band, a faded or slowly keyed tone has
    // little energy at its edge, so the edge's density times the band's width is the noise.
    mSpectrum.resize(n);
    mDft.forward(mZ, mSpectrum);
    const double length_squared = as_double(n) * as_double(n);
    // numpy.fft.fftfreq(n, d) with d = decimation / fs: k / (n d), negative past the middle.
    const double d = as_double(band.decimation) / sample_rate;
    const double unit = 1.0 / (as_double(n) * d);
    const std::size_t positive_count = (n - 1U) / 2U + 1U;
    double edge_sum = 0.0;
    std::size_t edge_count = 0U;
    std::size_t inside_count = 0U;
    for (std::size_t k = 0U; k < n; ++k)
    {
        const double signed_index = k < positive_count ? as_double(k) : as_double(k) - as_double(n);
        const double hz = std::fabs(signed_index * unit);
        if (hz > edge_low_fraction * band.half_width_hz && hz < edge_high_fraction * band.half_width_hz)
        {
            edge_sum += squared_magnitude(mSpectrum[k]) / length_squared;
            ++edge_count;
        }
        if (hz < band.half_width_hz)
        {
            ++inside_count;
        }
    }
    const double edge_estimate = edge_count > 0U ? (edge_sum / as_double(edge_count)) * as_double(inside_count) : quiet;
    return std::min(quiet, edge_estimate) + variance_guard;
}

// -----------------------------------------------------------------------------
// CwLineTracker::amplitude_smoother  (cw_fixed_lag.amplitude_smoother: Kalman filter and RTS)
// -----------------------------------------------------------------------------
// 50K view: Estimates the line's fading complex amplitude c at every step: a random-walk Kalman
//   filter forward, weighted by the key state, then the Rauch-Tung-Striebel smoother backward, so
//   each step's estimate draws on the whole window, its look-ahead included.
// Detailed view: The walk per step is 2 pi 2 Hz (spread_hz) times decimation / 48000, and the
//   process noise is q = power walk^2, with power the 90th percentile of |z|^2 (the tone's level
//   when down). The filter starts at c = 0 with variance p_steady + power, p_steady = (q +
//   sqrt(q^2 + 4 q noise)) / 2 being the scalar steady-state prior variance (the DARE). A step
//   with P(down) above 1e-3 (key_weight_floor) updates with gain p / (p + noise / P(down)), so a
//   step half likely down counts as one with twice the noise; a step below it only predicts.
//   The smoother runs back from the last posterior with gain = posterior variance over the next
//   step's prior variance. A prior variance of zero (a window of digital silence) gives a gain of
//   zero, not 0 / 0: with a track alive when a host fed exact zeros, 0 / 0 sent non-finite
//   samples to every receiver. On any live window the prior is positive and the formula is
//   the prototype's.
// 5th-grade view: Follow how loud the whistle is and where it is in its swing, step by step,
//   trusting a step more when the key is surely down; then walk back over the steps and improve
//   each guess with what came after it.
// -----------------------------------------------------------------------------
void CwLineTracker::amplitude_smoother(double noise, double power, std::size_t decimation)
{
    const std::size_t n = mZ.size();
    const double walk = 2.0 * std::numbers::pi * spread_hz * as_double(decimation) / sample_rate;
    const double q = power * (walk * walk);
    const double p_steady = half_probability * (q + std::sqrt(q * q + 4.0 * q * noise)); // the scalar DARE
    mCPrior.resize(n);
    mPPrior.resize(n);
    mCPost.resize(n);
    mPPost.resize(n);
    Complex c{};
    double p = p_steady + power;
    for (std::size_t k = 0U; k < n; ++k)
    {
        mCPrior[k] = c;
        mPPrior[k] = p;
        const double weight = mPDown[k];
        if (weight > key_weight_floor)
        {
            const double gain = p / (p + noise / weight);
            c = c + gain * (mZ[k] - c);
            p = (1.0 - gain) * p;
        }
        mCPost[k] = c;
        mPPost[k] = p;
        p = p + q;
    }
    // The RTS smoother, backwards from the last posterior.
    mC.assign(mCPost.begin(), mCPost.end());
    mPc.assign(mPPost.begin(), mPPost.end());
    for (std::size_t k = n - 1U; k-- > 0U;)
    {
        // A prior variance of zero (a window of digital silence, where the power percentile is
        // zero and with it the walk) leaves nothing to smooth: the gain is zero, not 0 / 0. On
        // any live window the prior is positive and the formula is the prototype's.
        const double prior = mPPrior[k + 1U];
        const double g = prior > 0.0 ? mPPost[k] / prior : 0.0;
        mC[k] = mCPost[k] + g * (mC[k + 1U] - mCPrior[k + 1U]);
        mPc[k] = mPPost[k] + g * g * (mPc[k + 1U] - mPPrior[k + 1U]);
    }
}

// -----------------------------------------------------------------------------
// CwLineTracker::key_posterior  (cw_fixed_lag.key_posterior: forward-backward and Baum-Welch)
// -----------------------------------------------------------------------------
// 50K view: The probability the key is down at every step, from the measurements and the
//   amplitude estimate, and the key model's transitions re-estimated from the same pass.
// Detailed view: Key down, z is complex Gaussian around c with variance noise + Pc; key up,
//   around zero with variance noise. The log-likelihoods -ln(var) - |z - mean|^2 / var (the
//   common pi left out) are shifted by their maximum before the exponential, so the larger is
//   exactly 1 and the pair never underflows together. The forward pass starts at one half each
//   and normalises every step; the backward pass starts at one and normalises likewise; P(down)
//   is the normalised product. The expected transition counts (forward at k - 1, transition,
//   likelihood and backward at k, normalised per step) are summed from one pseudo-count each, so
//   a short window cannot zero a transition, and each row of mTransitions becomes its counts
//   over their sum.
// 5th-grade view: At every tiny step, weigh "is the key down?" against "is it up?" using what
//   came before and what comes after; then count how often it switched, to update how often it
//   tends to switch.
// -----------------------------------------------------------------------------
void CwLineTracker::key_posterior(double noise)
{
    const std::size_t n = mZ.size();
    mLikeUp.resize(n);
    mLikeDown.resize(n);
    const double log_noise = std::log(noise);
    for (std::size_t k = 0U; k < n; ++k)
    {
        const double var_down = noise + mPc[k];
        const double ll_down = -std::log(var_down) - squared_magnitude(mZ[k] - mC[k]) / var_down;
        const double ll_up = -log_noise - mZPower[k] / noise;
        const double m = std::max(ll_down, ll_up);
        mLikeUp[k] = std::exp(ll_up - m);
        mLikeDown[k] = std::exp(ll_down - m);
    }
    const auto& t = mTransitions;
    // Forward, each step normalised.
    mForwardUp.resize(n);
    mForwardDown.resize(n);
    double f_up = half_probability;
    double f_down = half_probability;
    for (std::size_t k = 0U; k < n; ++k)
    {
        const double next_up = (f_up * t[0][0] + f_down * t[1][0]) * mLikeUp[k];
        const double next_down = (f_up * t[0][1] + f_down * t[1][1]) * mLikeDown[k];
        const double sum = next_up + next_down;
        f_up = next_up / sum;
        f_down = next_down / sum;
        mForwardUp[k] = f_up;
        mForwardDown[k] = f_down;
    }
    // Backward, likewise.
    mBackwardUp.resize(n);
    mBackwardDown.resize(n);
    double b_up = 1.0;
    double b_down = 1.0;
    for (std::size_t k = n; k-- > 0U;)
    {
        mBackwardUp[k] = b_up;
        mBackwardDown[k] = b_down;
        const double v_up = mLikeUp[k] * b_up;
        const double v_down = mLikeDown[k] * b_down;
        const double next_up = t[0][0] * v_up + t[0][1] * v_down;
        const double next_down = t[1][0] * v_up + t[1][1] * v_down;
        const double sum = next_up + next_down;
        b_up = next_up / sum;
        b_down = next_down / sum;
    }
    // The posterior P(key down), and the expected transition counts for Baum-Welch: one
    // pseudo-count each, so a short window cannot zero a transition.
    mPDown.resize(n);
    std::array<std::array<double, 2U>, 2U> counts{{{1.0, 1.0}, {1.0, 1.0}}};
    for (std::size_t k = 0U; k < n; ++k)
    {
        const double post_up = mForwardUp[k] * mBackwardUp[k];
        const double post_down = mForwardDown[k] * mBackwardDown[k];
        mPDown[k] = post_down / (post_up + post_down);
        if (k == 0U)
        {
            continue;
        }
        const double to_up = mLikeUp[k] * mBackwardUp[k];
        const double to_down = mLikeDown[k] * mBackwardDown[k];
        std::array<std::array<double, 2U>, 2U> xi{
            {{(mForwardUp[k - 1U] * t[0][0]) * to_up, (mForwardUp[k - 1U] * t[0][1]) * to_down}, {(mForwardDown[k - 1U] * t[1][0]) * to_up, (mForwardDown[k - 1U] * t[1][1]) * to_down}}};
        const double total = ((xi[0][0] + xi[0][1]) + xi[1][0]) + xi[1][1];
        for (auto& row : xi)
        {
            for (auto& value : row)
            {
                value /= total;
            }
        }
        for (std::size_t i = 0U; i < 2U; ++i)
        {
            for (std::size_t j = 0U; j < 2U; ++j)
            {
                counts[i][j] += xi[i][j];
            }
        }
    }
    for (std::size_t i = 0U; i < 2U; ++i)
    {
        const double row_sum = counts[i][0] + counts[i][1];
        mTransitions[i][0] = counts[i][0] / row_sum;
        mTransitions[i][1] = counts[i][1] / row_sum;
    }
}

// -----------------------------------------------------------------------------
// CwLineTracker::track  (cw_fixed_lag._track: one line through one window)
// -----------------------------------------------------------------------------
// 50K view: Runs one line through one window of audio: mixes it to 0 Hz, measures it in its
//   band, estimates its key state and fading amplitude in three rounds, and returns its
//   reconstruction and the residual power it leaves, at 48 kHz. Updates the track's dwells, duty
//   and tone power.
// Detailed view:
//   - The band comes from band_for(down_ms); w = 2 pi hz / 48000. x[i] is multiplied by
//     e^{-j w (start + i)}, the angle taken from the absolute stream index so the mix (and the
//     reconstruction) keep one phase reference from window to window; then the band's zero-phase
//     low-pass and every decimation-th sample: ceil(length / decimation) measurements z (8000,
//     4000 or 2000 for a 2 s window).
//   - power = the 90th percentile of |z|^2 and noise = initial_noise; the first key guess is
//     down where |z|^2 > 4 noise (down_threshold_ratio). The transitions start from the track's
//     dwells at the band's step (0.25, 0.5 or 1 ms).
//   - Three rounds (tracker_rounds) of amplitude_smoother, key_posterior and the EM noise update:
//     the mean over every step of P(down) (|z - c|^2 + Pc) + (1 - P(down)) |z|^2, plus 1e-12.
//   - The dwells the last transitions give (the step over P(down to up), and over P(up to down),
//     each probability floored at 1e-6) are averaged half and half with the track's and clamped
//     to 1 ms to 2 s down and 1 ms to 5 s up; duty = the mean P(down).
//   - soft = P(down) c per step; tone_power = 2 mean |soft|^2 (a real tone of amplitude A has
//     |c| = A / 2, so a tone always down gives its power A^2 / 2); the residual per step is
//     2 (P (1 - P) |c|^2 + P Pc), the expected power the subtraction leaves. Both are interpolated
//     to 48 kHz, and the reconstruction is 2 Re{soft e^{j w n}}.
//   Empty or mismatched spans are a precondition trap (critical_error).
// 5th-grade view: Tune a narrow radio to the whistle, listen to how it fades and when it is
//   keyed, and draw a copy of it that can be subtracted from the recording.
// -----------------------------------------------------------------------------
void CwLineTracker::track(std::span<const double> x, std::uint64_t start, CwTrack& track, std::span<double> reconstruction, std::span<double> residual)
{
    const std::size_t length = x.size();
    if (length == 0U || reconstruction.size() != length || residual.size() != length)
    {
        critical_error(Status{StatusCode::invalid_argument, "CwLineTracker: the spans do not match"});
    }
    const TrackerBand band = band_for(track.down_ms);
    std::size_t band_index = 0U;
    while (tracker_bands[band_index].decimation != band.decimation)
    {
        ++band_index;
    }
    const double w = 2.0 * std::numbers::pi * track.hz / sample_rate;

    // The measurement: mixed down by the line, low-passed, decimated.
    mMixed.resize(length);
    for (std::size_t i = 0U; i < length; ++i)
    {
        const double angle = w * as_double(start + i);
        mMixed[i] = {x[i] * std::cos(angle), -(x[i] * std::sin(angle))};
    }
    mFiltered.resize(length);
    mFilters[band_index].apply(mMixed, mFiltered);
    const std::size_t steps = (length + band.decimation - 1U) / band.decimation;
    mZ.resize(steps);
    mZPower.resize(steps);
    for (std::size_t k = 0U; k < steps; ++k)
    {
        mZ[k] = mFiltered[k * band.decimation];
        mZPower[k] = squared_magnitude(mZ[k]);
    }

    const double power = percentile_linear(mZPower, power_percentile);
    double noise = initial_noise(band);
    mPDown.resize(steps);
    for (std::size_t k = 0U; k < steps; ++k)
    {
        mPDown[k] = mZPower[k] > down_threshold_ratio * noise ? 1.0 : 0.0;
    }
    const double step_ms = as_double(band.decimation) * milliseconds_per_second / sample_rate;
    mTransitions = transitions_of(track.down_ms, track.up_ms, step_ms);
    for (std::size_t round = 0U; round < tracker_rounds; ++round)
    {
        amplitude_smoother(noise, power, band.decimation);
        key_posterior(noise);
        // The band's noise (the burst plus the line noise): the EM update over every step, key down and
        // key up, so a tone that is always down (a faded carrier) does not leave it at the fades' depth.
        double sum = 0.0;
        for (std::size_t k = 0U; k < steps; ++k)
        {
            sum += mPDown[k] * (squared_magnitude(mZ[k] - mC[k]) + mPc[k]) + (1.0 - mPDown[k]) * mZPower[k];
        }
        noise = sum / as_double(steps) + variance_guard;
    }

    // The learned dwell times carry to the next window, smoothed, so one window cannot swing the band.
    const double down_ms = step_ms / std::max(mTransitions[1][0], transition_floor);
    const double up_ms = step_ms / std::max(mTransitions[0][1], transition_floor);
    track.down_ms = std::clamp(half_probability * track.down_ms + half_probability * down_ms, dwell_floor_ms, down_ceiling_ms);
    track.up_ms = std::clamp(half_probability * track.up_ms + half_probability * up_ms, dwell_floor_ms, up_ceiling_ms);
    track.duty = mean_of(mPDown);

    // The reconstruction at 48 kHz: the soft amplitude P(down) c interpolated to every sample
    // and put back on the carrier; a real tone of amplitude A has |c| = A / 2.
    mSoftReal.resize(steps);
    mSoftImag.resize(steps);
    mStepResidual.resize(steps);
    double tone_sum = 0.0;
    for (std::size_t k = 0U; k < steps; ++k)
    {
        const double p = mPDown[k];
        const Complex soft{p * mC[k].real(), p * mC[k].imag()};
        mSoftReal[k] = soft.real();
        mSoftImag[k] = soft.imag();
        tone_sum += squared_magnitude(soft);
        mStepResidual[k] = 2.0 * ((p * (1.0 - p)) * squared_magnitude(mC[k]) + p * mPc[k]);
    }
    track.tone_power = 2.0 * (tone_sum / as_double(steps));
    mInterpolated.resize(length);
    interpolate_steps(mSoftReal, band.decimation, mInterpolated);
    for (std::size_t i = 0U; i < length; ++i)
    {
        reconstruction[i] = mInterpolated[i];
    }
    interpolate_steps(mSoftImag, band.decimation, mInterpolated);
    for (std::size_t i = 0U; i < length; ++i)
    {
        const double angle = w * as_double(start + i);
        reconstruction[i] = 2.0 * (reconstruction[i] * std::cos(angle) - mInterpolated[i] * std::sin(angle));
    }
    interpolate_steps(mStepResidual, band.decimation, residual);
}

} // namespace modem::m110a::cw
