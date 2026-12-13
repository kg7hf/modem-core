// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

// =============================================================================
// cw_numeric.hpp - numerical routines for the CW canceller
// =============================================================================
// The tracking canceller evaluates its numerical primitives in double precision.
// These helpers keep window, interpolation and percentile conventions explicit.
// The formulas below specify those conventions
// and use double precision throughout:
// the symmetric Hann and Blackman windows, the sinc, the linear percentile, the
// linear interpolation, the rounding to a tenth, a transform of any length (numpy's rfft and
// fft take any size; here Bluestein's chirp-z over the radix-2 plan gives the same values to
// rounding), and the zero-phase FIR by transform. Module explainer:
// modem/m110a/cw-canceller-and-input-stage-explainer.md.
//
// Host-only: compiled under M110_CW_TONE_CANCELLER (cmake/PublicM110Sources.cmake); the M33 build does
// not compile it.
// =============================================================================

#include "modem/common/dsp/fft.hpp"

#include <complex>
#include <cstddef>
#include <span>
#include <vector>

namespace modem::m110a::cw
{

using Complex = std::complex<double>;

// numpy.hanning(count): 0.5 + 0.5 cos(pi n / (count - 1)) for n = 1 - count, 3 - count, ..., count - 1.
void hanning_window(std::span<double> out) noexcept;

// numpy.blackman(count): 0.42 + 0.5 cos(pi n / (count - 1)) + 0.08 cos(2 pi n / (count - 1)), same n.
void blackman_window(std::span<double> out) noexcept;

// numpy.sinc: sin(pi x) / (pi x), with x = 0 read as 1e-20 (numpy's own guard).
[[nodiscard]] double sinc(double x) noexcept;

// numpy.percentile(values, q), the default linear method: the values sorted (a copy), the
// virtual index q / 100 (n - 1), and numpy's lerp between its neighbours. q in [0, 100].
[[nodiscard]] double percentile_linear(std::span<const double> values, double q);

// numpy.interp(local, steps, values) for local = 0, 1, ..., out.size() - 1 and steps = k * step:
// linear between the points, held at the last value past them (numpy's formula, in its order).
void interpolate_steps(std::span<const double> values, std::size_t step, std::span<double> out) noexcept;

// Python's round(x, 1) for the figures the prototype reports and compares rounded (excess
// and share in dB): the nearest tenth, ties to even.
[[nodiscard]] double round_tenth(double x) noexcept;

// numpy.round: the nearest integer, ties to even.
[[nodiscard]] double round_half_even(double x) noexcept;

// numpy.fft.fft(x) of any length, in double, through Bluestein's chirp-z algorithm over the
// radix-2 plan: three transforms of the first fft size at or past 2 n - 1. The chirp and its
// transform are kept per length, so a length that recurs costs two transforms.
class AnyLengthDft
{
public:
    // X[k] = sum over n of x[n] exp(-2 pi i k n / N), N = values.size() = out.size().
    void forward(std::span<const Complex> values, std::span<Complex> out);

private:
    struct Chirp
    {
        std::size_t length{};
        std::size_t fft_size{};
        std::vector<Complex> chirp;             // exp(-i pi n^2 / N) for n < N
        std::vector<Complex> transformed_chirp; // the FFT of the conjugate chirp, wrapped
    };

    const Chirp& chirp_for(std::size_t length);

    std::vector<Chirp> mChirps;
    ::modem::common::FftPlanDouble mPlan;
    std::vector<Complex> mWork;
};

// canceller.fft_filter: the zero-phase FIR (centred taps, odd count) applied by transform at
// the first fft size at or past x.size() + taps.size(); out[n] lines up with x[n]. The taps'
// transform is kept per size, so the three bands' filters cost one forward and one inverse
// transform per call.
class ZeroPhaseFilter
{
public:
    // The taps are the prototype's lowpass_taps(cutoff_hz): a Blackman-windowed sinc of
    // `count` taps, unit sum.
    void prepare(double cutoff_hz, std::size_t count);

    [[nodiscard]] std::size_t tap_count() const noexcept { return mTaps.size(); }

    // out.size() == x.size(); allocates on a size not seen before.
    void apply(std::span<const Complex> x, std::span<Complex> out);

private:
    struct TapSpectrum
    {
        std::size_t fft_size{};
        std::vector<Complex> values;
    };

    const TapSpectrum& spectrum_for(std::size_t fft_size);

    std::vector<double> mTaps;
    std::vector<TapSpectrum> mSpectra;
    ::modem::common::FftPlanDouble mPlan;
    std::vector<Complex> mWork;
};

} // namespace modem::m110a::cw
