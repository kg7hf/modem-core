// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

// =============================================================================
// fft.hpp - the radix-2 complex FFT the host-side detectors and estimators share.
// =============================================================================
// In-place iterative radix-2 Cooley-Tukey transforms over a power-of-two span, in two
// grades:
//  - fft_in_place(): the std::complex<float> transform the CW tone canceller shipped
//    with (modem/m110a/cw_tone_canceller.cpp), moved here unchanged. Each stage advances
//    its twiddle by one complex multiplication per butterfly, so a little rounding
//    accrues over the largest stage (about 6e-4 of the magnitudes at 32768 points):
//    detection-grade, a peak search over a floor. Since the canceller became the port of
//    its prototype no unit of the library calls it; fft_tests checks it against a
//    direct DFT.
//  - BasicFftPlan<Real>: the same butterflies with every twiddle read from a table of
//    exactly reduced angles, each correct to the last bit of Real at any size, with the
//    inverse. Estimation-grade. FftPlan (float) serves the two-pass receiver's clock
//    measurement (modem/m110a/transmit_clock.hpp: 2^14 points for a coarse window of one
//    preamble segment, 2^11 and up for the delay profiles, by the residual searched and
//    the burst's length) and the band-limiting pre-filter (modem/m110a/receive_band_limit.hpp,
//    4096 points). FftPlanDouble serves the CW canceller's line detector and numpy
//    routines (modem/m110a/cw_line_detector.hpp, modem/m110a/cw_numeric.hpp). The table is
//    the plan's one allocation, made when it is prepared for a size.
// Host-only: modem/CMakeLists.txt compiles fft.cpp under M110_BODY_RECEIVER_CIR_ENGINE,
// M110_CW_TONE_CANCELLER or M110_RECEIVE_BAND_LIMIT, the options of the units that use it;
// the M33 build has none of them, and nothing here reaches it.
// Explainer: modem/common/shared-fec-and-modulator-explainer.md, "The shared FFT".
// =============================================================================

#include <complex>
#include <concepts>
#include <cstddef>
#include <span>
#include <vector>

namespace modem::common
{

// The sizes the transforms take: a power of two, at least two.
[[nodiscard]] constexpr bool is_fft_size(std::size_t n) noexcept
{
    return n >= 2U && (n & (n - 1U)) == 0U;
}

// -----------------------------------------------------------------------------
// fft_size_for  (the smallest fft size that holds n values)
// -----------------------------------------------------------------------------
// 50K view: The smallest fft size that holds `n` values: the length a caller zero-pads to.
// Detailed view: Doubles from 2 until the size is at least n, so the result is the least
//   power of two at or above n and never below 2, the smallest size is_fft_size accepts
//   (0, 1 and 2 all give 2; 960 gives 1024). constexpr, so a size can be fixed at compile
//   time.
// 5th-grade view: Start with a box for two and keep doubling it until everything fits.
// -----------------------------------------------------------------------------
[[nodiscard]] constexpr std::size_t fft_size_for(std::size_t n) noexcept
{
    std::size_t size = 2U;
    while (size < n)
    {
        size <<= 1U;
    }
    return size;
}

// The canceller's original forward transform, in place: X[k] = sum over n of
// x[n] exp(-2 pi i k n / N). values.size() must be an fft size (critical_error otherwise).
void fft_in_place(std::span<std::complex<float>> values) noexcept;

// The estimation-grade transform: prepare() builds the twiddle table once for a size, and
// forward() and inverse() (scaled by 1 / N, so inverse(forward(x)) is x to rounding) then
// allocate nothing. The table serves every fft size up to the prepared one (a stage reads
// every (prepared / stage)-th twiddle); a larger span, or a plan never prepared, is
// critical_error.
// One template for the two precisions the host units need: FftPlan (float) serves the
// two-pass receiver and the band-limiting pre-filter, and computes byte for byte what the
// float class did before it became a template; FftPlanDouble is the CW canceller's,
// whose tracker follows a float64 prototype to rounding (modem/m110a/cw_tone_canceller.hpp).
template <std::floating_point Real> class BasicFftPlan
{
public:
    using Value = std::complex<Real>;

    // Sizes the plan for transforms up to `size` (an fft size); the one allocation.
    void prepare(std::size_t size);
    [[nodiscard]] std::size_t size() const noexcept { return mSize; }

    // X[k] = sum over n of x[n] exp(-2 pi i k n / N), in place.
    void forward(std::span<Value> values) const noexcept;
    // x[n] = (1 / N) sum over k of X[k] exp(+2 pi i k n / N), in place.
    void inverse(std::span<Value> values) const noexcept;

private:
    void transform(std::span<Value> values) const noexcept;

    std::size_t mSize{};
    std::vector<Value> mTwiddles; // exp(-2 pi i k / prepared) for k < prepared / 2
};

using FftPlan = BasicFftPlan<float>;
using FftPlanDouble = BasicFftPlan<double>;

extern template class BasicFftPlan<float>;
extern template class BasicFftPlan<double>;

} // namespace modem::common
