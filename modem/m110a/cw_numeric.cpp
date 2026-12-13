// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// cw_numeric.cpp - see the header. Each routine keeps numpy's formula and its order of
// operations, so the C++ canceller lands on the prototype's values to rounding. Host-only:
// compiled under M110_CW_TONE_CANCELLER (cmake/PublicM110Sources.cmake).
// =============================================================================
#include "modem/m110a/cw_numeric.hpp"

#include "modem/common/convert.hpp"
#include "modem/common/status.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace modem::m110a::cw
{

using ::modem::common::as_double;
using ::modem::common::critical_error;
using ::modem::common::fft_size_for;
using ::modem::common::Status;
using ::modem::common::StatusCode;

namespace
{

constexpr double sinc_zero_guard = 1.0e-20; // numpy.sinc reads x = 0 as this
constexpr double half = 0.5;
constexpr double blackman_a0 = 0.42;
constexpr double blackman_a1 = 0.5;
constexpr double blackman_a2 = 0.08;
constexpr double tenths = 10.0;
constexpr double twice = 2.0;

// numpy's symmetric window argument: n = 1 - count + 2 i over count - 1, times pi.
[[nodiscard]] double window_angle(std::size_t i, std::size_t count) noexcept
{
    const double n = 1.0 - as_double(count) + twice * as_double(i);
    return std::numbers::pi * n / (as_double(count) - 1.0);
}

} // namespace

// -----------------------------------------------------------------------------
// hanning_window  (numpy.hanning: the symmetric Hann window)
// -----------------------------------------------------------------------------
// 50K view: The Hann window the line detector puts on each Welch segment and on the whole
//   analysis window before its zero-padded transform, value for value as numpy builds it.
// Detailed view: out[i] = 0.5 + 0.5 cos(pi n / (count - 1)) with n = 1 - count + 2 i, the
//   symmetric form (0 at both ends, 1 at the centre of an odd count), the argument formed by
//   window_angle in numpy's order. A window of one sample is 1.0, as numpy returns it.
// 5th-grade view: A smooth hill that starts at zero, rises to one in the middle and falls back
//   to zero, so the cut edges of a slice of sound do not show up as sound of their own.
// -----------------------------------------------------------------------------
void hanning_window(std::span<double> out) noexcept
{
    const std::size_t count = out.size();
    if (count == 1U)
    {
        out[0] = 1.0;
        return;
    }
    for (std::size_t i = 0U; i < count; ++i)
    {
        out[i] = half + half * std::cos(window_angle(i, count));
    }
}

// -----------------------------------------------------------------------------
// blackman_window  (numpy.blackman: the symmetric Blackman window)
// -----------------------------------------------------------------------------
// 50K view: The Blackman window under the tracker's low-pass taps (ZeroPhaseFilter::prepare),
//   value for value as numpy builds it.
// Detailed view: out[i] = 0.42 + 0.5 cos(pi n / (count - 1)) + 0.08 cos(2 pi n / (count - 1))
//   with the same n = 1 - count + 2 i as the Hann window, so both ends come to 0.42 - 0.5 +
//   0.08 = 0 (to rounding). The three coefficients are the standard Blackman window's, as numpy
//   uses them. A window of one sample is 1.0, as numpy returns it.
// 5th-grade view: Another smooth hill, with steeper sides than the Hann one, that tapers the
//   filter's recipe to nothing at both ends.
// -----------------------------------------------------------------------------
void blackman_window(std::span<double> out) noexcept
{
    const std::size_t count = out.size();
    if (count == 1U)
    {
        out[0] = 1.0;
        return;
    }
    for (std::size_t i = 0U; i < count; ++i)
    {
        const double n = 1.0 - as_double(count) + twice * as_double(i);
        const double denominator = as_double(count) - 1.0;
        out[i] = blackman_a0 + blackman_a1 * std::cos(std::numbers::pi * n / denominator) + blackman_a2 * std::cos(twice * std::numbers::pi * n / denominator);
    }
}

// -----------------------------------------------------------------------------
// sinc  (numpy.sinc, the normalized sinc)
// -----------------------------------------------------------------------------
// 50K view: sin(pi x) / (pi x) for the tracker's low-pass taps, with numpy's own handling of
//   x = 0.
// Detailed view: numpy does not branch to 1 at x = 0; it replaces x = 0 by 1e-20 and divides,
//   which comes to 1.0 in double. The port does the same, so the centre tap is formed by the
//   same operations as the prototype's.
// 5th-grade view: The ripple shape behind an ideal "keep only the slow wiggles" filter; at the
//   very middle it is exactly one.
// -----------------------------------------------------------------------------
double sinc(double x) noexcept
{
    const double y = std::numbers::pi * (x == 0.0 ? sinc_zero_guard : x);
    return std::sin(y) / y;
}

// -----------------------------------------------------------------------------
// percentile_linear  (numpy.percentile, the default linear method)
// -----------------------------------------------------------------------------
// 50K view: The q-th percentile of a set of values as numpy computes it, for the tracker's
//   quiet level (the 10th percentile of |z|^2) and its power level (the 90th).
// Detailed view: The values are copied and sorted; the virtual index is (q / 100) (n - 1), its
//   floor selects the lower neighbour a and the next one b (both clamped to the last value), and
//   gamma is the fraction past the floor. numpy's _lerp forms a + (b - a) gamma below one half
//   and b - (b - a) (1 - gamma) from one half on, so both ends land exactly on a value; the port
//   keeps that split. An empty set is a precondition trap (critical_error). The sorted copy
//   allocates on every call.
// 5th-grade view: Line everyone up by height and point at the spot q percent of the way along
//   the line; if the spot falls between two people, take the height in between.
// -----------------------------------------------------------------------------
double percentile_linear(std::span<const double> values, double q)
{
    if (values.empty())
    {
        critical_error(Status{StatusCode::invalid_argument, "percentile of nothing"});
    }
    std::vector<double> sorted(values.begin(), values.end());
    std::ranges::sort(sorted);
    const std::size_t n = sorted.size();
    // numpy: the virtual index q / 100 (n - 1), its floor and the fraction past it.
    const double virtual_index = (q / 100.0) * as_double(n - 1U);
    const double previous = std::floor(virtual_index);
    const double gamma = virtual_index - previous;
    const auto lower = std::min(::modem::common::floor_to<std::size_t>(previous), n - 1U);
    const auto upper = std::min(lower + 1U, n - 1U);
    const double a = sorted[lower];
    const double b = sorted[upper];
    // numpy's _lerp: a + (b - a) t, read from b's side when t >= 0.5 so the end points are exact.
    const double difference = b - a;
    return gamma >= half ? b - difference * (1.0 - gamma) : a + difference * gamma;
}

// -----------------------------------------------------------------------------
// interpolate_steps  (numpy.interp on an evenly stepped grid)
// -----------------------------------------------------------------------------
// 50K view: Brings the tracker's per-step values (the soft amplitude and the residual power,
//   one every `step` samples) back to one value per 48 kHz sample.
// Detailed view: Point k sits at sample k * step. A sample on a point takes its value; a sample
//   between points k and k + 1 takes slope (i - k step) + values[k], with slope = (values[k + 1]
//   - values[k]) / step, numpy's formula in its order; a sample on or past the last point holds
//   the last value, as numpy holds the end. No points, or a zero step, writes zeros.
// 5th-grade view: Dots every few steps, joined with a ruler; after the last dot the line stays
//   flat.
// -----------------------------------------------------------------------------
void interpolate_steps(std::span<const double> values, std::size_t step, std::span<double> out) noexcept
{
    const std::size_t points = values.size();
    if (points == 0U || step == 0U)
    {
        std::ranges::fill(out, 0.0);
        return;
    }
    const std::size_t last_step = (points - 1U) * step;
    for (std::size_t i = 0U; i < out.size(); ++i)
    {
        if (i >= last_step)
        {
            out[i] = values[points - 1U]; // past (or on) the last point: held, as numpy holds
            continue;
        }
        const std::size_t k = i / step;
        const std::size_t past = i - k * step;
        if (past == 0U)
        {
            out[i] = values[k];
            continue;
        }
        // numpy: slope (x - x_k) + y_k, with the slope over the exact step.
        const double slope = (values[k + 1U] - values[k]) / as_double(step);
        out[i] = slope * as_double(past) + values[k];
    }
}

// -----------------------------------------------------------------------------
// round_tenth  (Python's round(x, 1))
// -----------------------------------------------------------------------------
// 50K view: Rounds the excess and the share to a tenth of a dB, as the prototype reports them.
//   The prototype orders the lines by the rounded excess and compares the rounded share with its
//   floors, so the port rounds the same way to reach the same births and refusals.
// Detailed view: Python rounds the exact value of the double to one decimal, ties to even. x
//   times ten needs at most 57 significant bits, so it is exact in the 80-bit long double of the
//   x86-64 GCC and Clang builds and the tie test is exact there; nearbyint in the default mode
//   rounds to nearest, ties to even, and the quotient of that integer by ten is then the nearest
//   double, as Python's is. Where long double is the 64-bit double, the product rounds first.
// 5th-grade view: Round to one decimal place; when a number sits exactly halfway, go to the even
//   neighbour, the way Python does.
// -----------------------------------------------------------------------------
double round_tenth(double x) noexcept
{
    const long double scaled = static_cast<long double>(x) * static_cast<long double>(tenths);
    return static_cast<double>(std::nearbyint(scaled)) / tenths;
}

double round_half_even(double x) noexcept
{
    return std::nearbyint(x); // the default rounding mode: to nearest, ties to even
}

// ---- AnyLengthDft ----------------------------------------------------------------------

// -----------------------------------------------------------------------------
// AnyLengthDft::chirp_for  (the Bluestein chirp and its kernel's transform, per length)
// -----------------------------------------------------------------------------
// 50K view: Returns the cached chirp for a transform length, building it the first time: the
//   canceller transforms windows of a few recurring lengths, so each length costs its setup once.
// Detailed view: For length N the convolution runs at the first fft size at or past 2 N - 1.
//   chirp[n] = exp(-i pi n^2 / N), with n^2 reduced modulo 2 N before the angle is formed (the
//   phase repeats every 2 N in n^2), so the angle stays under 2 pi and no sine of a large
//   argument enters. The kernel is conj(chirp[n]) at n and at fft_size - n (the negative lags of
//   the circular convolution), transformed once with the radix-2 plan, which is prepared up to
//   the largest size seen. The cache is a list searched by length; each new length allocates and
//   stays until the object goes.
// 5th-grade view: A recipe card for each size of job, written the first time that size comes up
//   and kept in a drawer for next time.
// -----------------------------------------------------------------------------
const AnyLengthDft::Chirp& AnyLengthDft::chirp_for(std::size_t length)
{
    for (const auto& known : mChirps)
    {
        if (known.length == length)
        {
            return known;
        }
    }
    Chirp chirp;
    chirp.length = length;
    chirp.fft_size = fft_size_for(2U * length - 1U);
    chirp.chirp.resize(length);
    chirp.transformed_chirp.assign(chirp.fft_size, Complex{});
    // exp(-i pi n^2 / N) with n^2 reduced modulo 2 N first, so the angle never grows past 2 pi
    // and the sine of a large argument plays no part.
    const std::size_t modulus = 2U * length;
    for (std::size_t n = 0U; n < length; ++n)
    {
        const std::size_t reduced = (n * n) % modulus;
        const double angle = -std::numbers::pi * as_double(reduced) / as_double(length);
        chirp.chirp[n] = {std::cos(angle), std::sin(angle)};
    }
    // The convolution kernel: conj(chirp[n]) at n and at fft_size - n.
    for (std::size_t n = 0U; n < length; ++n)
    {
        const Complex value = std::conj(chirp.chirp[n]);
        chirp.transformed_chirp[n] = value;
        if (n > 0U)
        {
            chirp.transformed_chirp[chirp.fft_size - n] = value;
        }
    }
    if (mPlan.size() < chirp.fft_size)
    {
        mPlan.prepare(chirp.fft_size);
    }
    mPlan.forward(chirp.transformed_chirp);
    mChirps.push_back(std::move(chirp));
    return mChirps.back();
}

// -----------------------------------------------------------------------------
// AnyLengthDft::forward  (an N-point DFT of any N, by Bluestein's chirp-z)
// -----------------------------------------------------------------------------
// 50K view: numpy.fft.fft for the lengths the canceller needs (2 s windows and their decimated
//   measurements), which are not powers of two.
// Detailed view: With k n = (k^2 + n^2 - (k - n)^2) / 2, X[k] = chirp[k] times the sum over n of
//   (x[n] chirp[n]) conj(chirp[k - n]). So x times the chirp, zero-padded to the convolution
//   size, is transformed, multiplied by the kernel's transform and inverted (the plan's inverse
//   carries the 1 / size), and the first N values times the chirp are the DFT: two radix-2
//   transforms per call once the length's chirp exists. An empty input or mismatched spans is a
//   precondition trap (critical_error).
// 5th-grade view: A trick that turns an awkward-size job into a standard-size one: twist the
//   numbers, do the standard job, untwist the answer.
// -----------------------------------------------------------------------------
void AnyLengthDft::forward(std::span<const Complex> values, std::span<Complex> out)
{
    const std::size_t length = values.size();
    if (length == 0U || out.size() != length)
    {
        critical_error(Status{StatusCode::invalid_argument, "AnyLengthDft: the spans do not match"});
    }
    const Chirp& chirp = chirp_for(length);
    mWork.assign(chirp.fft_size, Complex{});
    for (std::size_t n = 0U; n < length; ++n)
    {
        mWork[n] = values[n] * chirp.chirp[n];
    }
    mPlan.forward(mWork);
    for (std::size_t n = 0U; n < chirp.fft_size; ++n)
    {
        mWork[n] *= chirp.transformed_chirp[n];
    }
    mPlan.inverse(mWork);
    for (std::size_t k = 0U; k < length; ++k)
    {
        out[k] = mWork[k] * chirp.chirp[k];
    }
}

// ---- ZeroPhaseFilter -------------------------------------------------------------------

// -----------------------------------------------------------------------------
// ZeroPhaseFilter::prepare  (canceller.lowpass_taps: a Blackman-windowed sinc)
// -----------------------------------------------------------------------------
// 50K view: Builds the low-pass taps for one tracker band and drops any cached tap spectra, so
//   the next apply() transforms the new taps.
// Detailed view: canceller.lowpass_taps: 2 fc / fs sinc(2 fc t) blackman(t), with fc = cutoff_hz
//   and t the tap's time from the middle tap at the 48 kHz sample step, then divided by the taps'
//   sum so the gain at 0 Hz is exactly 1 (a line mixed down to 0 Hz passes at its own amplitude).
//   The tracker builds one per band, at the band's half-width, with count = 2401
//   (lowpass_tap_count), so the taps are symmetric about tap 1200. It allocates (the taps and the
//   window); the tracker calls it once per band, at construction.
// 5th-grade view: A recipe for a smoothing filter that keeps the slow wiggles below the cutoff
//   and drops the fast ones, scaled so a steady value comes out unchanged.
// -----------------------------------------------------------------------------
void ZeroPhaseFilter::prepare(double cutoff_hz, std::size_t count)
{
    constexpr double sample_rate = 48000.0;
    mTaps.assign(count, 0.0);
    std::vector<double> window(count);
    blackman_window(window);
    const double centre = (as_double(count) - 1.0) / twice;
    double sum = 0.0;
    for (std::size_t i = 0U; i < count; ++i)
    {
        const double t = (as_double(i) - centre) / sample_rate;
        mTaps[i] = twice * cutoff_hz / sample_rate * sinc(twice * cutoff_hz * t) * window[i];
        sum += mTaps[i];
    }
    for (auto& tap : mTaps)
    {
        tap /= sum;
    }
    mSpectra.clear();
}

// -----------------------------------------------------------------------------
// ZeroPhaseFilter::spectrum_for  (the taps' transform at one fft size, cached)
// -----------------------------------------------------------------------------
// 50K view: Returns the taps' spectrum at an fft size, transforming it the first time that size
//   comes up; the tracker's windows come in a few lengths, so each size costs one transform.
// Detailed view: The taps sit at the start of a zero buffer of fft_size points (tap 0 at index
//   0, the causal form) and are transformed with the plan, prepared up to the largest size seen;
//   apply() removes the centring delay afterwards by reading from the group delay on. The cache
//   is a list searched by size; prepare() clears it.
// 5th-grade view: The filter's fingerprint for each size of job, worked out once and kept.
// -----------------------------------------------------------------------------
const ZeroPhaseFilter::TapSpectrum& ZeroPhaseFilter::spectrum_for(std::size_t fft_size)
{
    for (const auto& known : mSpectra)
    {
        if (known.fft_size == fft_size)
        {
            return known;
        }
    }
    TapSpectrum spectrum;
    spectrum.fft_size = fft_size;
    spectrum.values.assign(fft_size, Complex{});
    for (std::size_t i = 0U; i < mTaps.size(); ++i)
    {
        spectrum.values[i] = {mTaps[i], 0.0};
    }
    if (mPlan.size() < fft_size)
    {
        mPlan.prepare(fft_size);
    }
    mPlan.forward(spectrum.values);
    mSpectra.push_back(std::move(spectrum));
    return mSpectra.back();
}

// -----------------------------------------------------------------------------
// ZeroPhaseFilter::apply  (canceller.fft_filter: the zero-phase FIR by transform)
// -----------------------------------------------------------------------------
// 50K view: Filters a window of complex samples with the centred taps, so out[n] lines up with
//   x[n] (no delay): the tracker's low-pass after the mix-down.
// Detailed view: The fft size is the first at or past x.size() + taps, so the circular
//   convolution holds the whole linear one. x is zero-padded, transformed, multiplied by the
//   taps' spectrum and inverted; the output is read from index (taps - 1) / 2 on (1200 for the
//   tracker's 2401 taps), which removes the taps' delay. The samples within that many of either
//   end of the window are filtered against the zeros past it. An unprepared filter or mismatched
//   spans is a precondition trap (critical_error); a size not seen before allocates.
// 5th-grade view: Smooth the whole recording at once by working on its frequencies, then slide
//   the answer back so it lines up with the original.
// -----------------------------------------------------------------------------
void ZeroPhaseFilter::apply(std::span<const Complex> x, std::span<Complex> out)
{
    if (mTaps.empty() || out.size() != x.size())
    {
        critical_error(Status{StatusCode::invalid_argument, "ZeroPhaseFilter: not prepared, or the spans do not match"});
    }
    const std::size_t fft_size = fft_size_for(x.size() + mTaps.size());
    const TapSpectrum& spectrum = spectrum_for(fft_size);
    mWork.assign(fft_size, Complex{});
    std::ranges::copy(x, mWork.begin());
    mPlan.forward(mWork);
    for (std::size_t n = 0U; n < fft_size; ++n)
    {
        mWork[n] *= spectrum.values[n];
    }
    mPlan.inverse(mWork);
    const std::size_t group_delay = (mTaps.size() - 1U) / 2U;
    const auto aligned = std::span<const Complex>{mWork}.subspan(group_delay, x.size());
    std::ranges::copy(aligned, out.begin());
}

} // namespace modem::m110a::cw
