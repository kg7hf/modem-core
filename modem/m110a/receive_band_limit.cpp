// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// receive_band_limit.cpp - see the header.
// =============================================================================
#include "modem/m110a/receive_band_limit.hpp"

#include "modem/common/convert.hpp"
#include "modem/common/status.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace modem::m110a
{

using ::modem::common::as_double;
using ::modem::common::critical_error;
using ::modem::common::Status;
using ::modem::common::StatusCode;
using ::modem::common::widen;

namespace
{

constexpr double pi = std::numbers::pi;
constexpr double twice = 2.0;
// The power series of the modified Bessel function I0 converges fast for the arguments the
// Kaiser window takes (at most beta); the term bound ends it well before this.
constexpr std::size_t bessel_terms = 200U;
constexpr double bessel_term_floor = 1.0e-17;

// I0(x) = sum over k of ((x / 2)^k / k!)^2: the modified Bessel function of the first kind,
// order zero, by its power series.
[[nodiscard]] double bessel_i0(double x) noexcept
{
    const double quarter_square = x * x / 4.0;
    double term = 1.0;
    double sum = 1.0;
    for (std::size_t k = 1U; k < bessel_terms; ++k)
    {
        const double count = as_double(k);
        term *= quarter_square / (count * count);
        sum += term;
        if (term < sum * bessel_term_floor)
        {
            break;
        }
    }
    return sum;
}

// sin(pi x) / (pi x), 1 at 0.
[[nodiscard]] double sinc(double x) noexcept
{
    if (x == 0.0)
    {
        return 1.0;
    }
    return std::sin(pi * x) / (pi * x);
}

} // namespace

void ReceiveBandLimit::prepare()
{
    // The ideal bandpass (the difference of two lowpass sincs, in cycles per sample) under the
    // Kaiser window, then scaled so the band's centre passes at unit gain: the taps of
    // scipy.signal.firwin(2001, [230, 3370], window=("kaiser", 8), pass_zero=False, fs=48000),
    // which the oracle on ran.
    const double low = low_edge_hz / sample_rate_hz;
    const double high = high_edge_hz / sample_rate_hz;
    const double half_span = as_double(group_delay_samples);
    const double window_scale = 1.0 / bessel_i0(kaiser_beta);
    std::vector<double> taps(tap_count);
    double gain_at_centre = 0.0;
    for (std::size_t n = 0U; n < tap_count; ++n)
    {
        const double m = as_double(n) - half_span;
        const double ideal = twice * high * sinc(twice * high * m) - twice * low * sinc(twice * low * m);
        const double ratio = m / half_span;
        const double window = bessel_i0(kaiser_beta * std::sqrt(1.0 - ratio * ratio)) * window_scale;
        taps[n] = ideal * window;
        gain_at_centre += taps[n] * std::cos(pi * m * (low + high)); // cos(2 pi fc m), fc the centre
    }
    mTaps.resize(tap_count);
    for (std::size_t n = 0U; n < tap_count; ++n)
    {
        mTaps[n] = static_cast<float>(taps[n] / gain_at_centre);
    }

    mPlan.prepare(fft_size);
    mWork.assign(fft_size, std::complex<float>{});
    for (std::size_t n = 0U; n < tap_count; ++n)
    {
        mWork[n] = std::complex<float>{mTaps[n], 0.0F};
    }
    mPlan.forward(mWork);
    mTapSpectrum = mWork;
    mHistory.assign(tap_count - 1U, 0.0F);
}

void ReceiveBandLimit::reset() noexcept
{
    std::ranges::fill(mHistory, 0.0F);
}

void ReceiveBandLimit::process(std::span<const float> in, std::span<float> out) noexcept
{
    if (!prepared() || in.size() != out.size() || in.size() > maximum_block_samples)
    {
        critical_error(Status{StatusCode::invalid_argument, "ReceiveBandLimit: not prepared, or the block is not within maximum_block_samples"});
    }
    const std::size_t history = tap_count - 1U;
    // The transform's input: the history, the block, zeros to the end. The circular
    // convolution's values from index `history` on are the linear convolution's, so the
    // block's outputs are read there.
    for (std::size_t i = 0U; i < history; ++i)
    {
        mWork[i] = std::complex<float>{mHistory[i], 0.0F};
    }
    for (std::size_t i = 0U; i < in.size(); ++i)
    {
        mWork[history + i] = std::complex<float>{in[i], 0.0F};
    }
    std::ranges::fill(std::span<std::complex<float>>{mWork}.subspan(history + in.size()), std::complex<float>{});
    mPlan.forward(mWork);
    for (std::size_t k = 0U; k < fft_size; ++k)
    {
        mWork[k] *= mTapSpectrum[k];
    }
    mPlan.inverse(mWork);
    for (std::size_t i = 0U; i < in.size(); ++i)
    {
        out[i] = mWork[history + i].real();
    }
    // The history becomes the last `history` samples of (history, block).
    if (in.size() >= history)
    {
        std::ranges::copy(in.last(history), mHistory.begin());
    }
    else
    {
        const std::size_t kept = history - in.size();
        std::ranges::copy(std::span<const float>{mHistory}.last(kept), mHistory.begin());
        std::ranges::copy(in, std::ranges::next(mHistory.begin(), ::modem::common::to_offset(kept)));
    }
}

} // namespace modem::m110a
