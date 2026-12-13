// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// clock_resampler_tests - the windowed-sinc re-sampler (modem/m110a/clock_resampler.hpp):
// the identity at ratio 1, the round trip, the passband's flatness and the ends.
// =============================================================================

#include "modem/m110a/clock_resampler.hpp"

#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstddef>
#include <numbers>
#include <vector>

using ::modem::m110a::ClockRatio;
using ::modem::m110a::resample_on_clock;

namespace
{

constexpr double sample_rate_hz = 48000.0;
constexpr std::size_t samples = 48000U;
constexpr std::size_t guard = 100U; // the window's reach at either end, left out of the comparisons

std::vector<float> tone(double frequency_hz, std::size_t count, double ratio = 1.0)
{
    std::vector<float> out(count);
    for (std::size_t n = 0U; n < count; ++n)
    {
        out[n] = static_cast<float>(std::sin(2.0 * std::numbers::pi * frequency_hz * ratio * static_cast<double>(n) / sample_rate_hz));
    }
    return out;
}

double rms(const std::vector<float>& values, std::size_t first, std::size_t last)
{
    double sum = 0.0;
    for (std::size_t n = first; n < last; ++n)
    {
        sum += static_cast<double>(values[n]) * static_cast<double>(values[n]);
    }
    return std::sqrt(sum / static_cast<double>(last - first));
}

double largest_difference(const std::vector<float>& a, const std::vector<float>& b, std::size_t first, std::size_t last)
{
    double worst = 0.0;
    for (std::size_t n = first; n < last; ++n)
    {
        worst = std::max(worst, std::fabs(static_cast<double>(a[n]) - static_cast<double>(b[n])));
    }
    return worst;
}

} // namespace

TEST_CASE("At ratio 1 the re-sampler is the identity", "[two_pass][resampler]")
{
    const auto input = tone(1000.0, samples);
    std::vector<float> output(samples);
    resample_on_clock(input, ClockRatio{1.0}, output);
    CHECK(largest_difference(input, output, guard, samples - guard) < 1.0e-6);
}

TEST_CASE("A tone re-sampled onto a clock is that tone at the clock's frequency, at its amplitude", "[two_pass][resampler]")
{
    for (const double frequency : {300.0, 1000.0, 2000.0, 3000.0})
    {
        const auto ratio = ClockRatio::from_error_ppm(1000.0); // the burst arrived compressed: it is stretched back
        const auto input = tone(frequency, samples);
        std::vector<float> output(samples);
        resample_on_clock(input, ratio, output);
        const auto expected = tone(frequency, samples, ratio.value);
        CHECK(largest_difference(expected, output, guard, samples - guard) < 2.0e-3);
        CHECK(std::fabs(rms(output, guard, samples - guard) / rms(input, guard, samples - guard) - 1.0) < 1.0e-3);
    }
}

TEST_CASE("Re-sampling onto a clock and back returns the signal", "[two_pass][resampler]")
{
    std::vector<float> input(samples);
    for (std::size_t n = 0U; n < samples; ++n)
    {
        const auto t = static_cast<double>(n) / sample_rate_hz;
        input[n] = static_cast<float>(0.5 * std::sin(2.0 * std::numbers::pi * 700.0 * t) + 0.3 * std::sin(2.0 * std::numbers::pi * 1800.0 * t + 1.0) +
                                      0.2 * std::sin(2.0 * std::numbers::pi * 2900.0 * t + 2.0));
    }
    std::vector<float> onto(samples);
    std::vector<float> back(samples);
    const auto ratio = ClockRatio::from_error_ppm(-2000.0);
    resample_on_clock(input, ratio, onto);
    resample_on_clock(onto, ClockRatio{1.0 / ratio.value}, back);
    CHECK(largest_difference(input, back, 2U * guard, samples - 2U * guard) < 2.0e-3);
}

TEST_CASE("Past the input's end the output is silence, and the output's length is the caller's", "[two_pass][resampler]")
{
    const auto input = tone(1000.0, samples);
    std::vector<float> output(samples + 2000U);
    resample_on_clock(input, ClockRatio{1.0}, output);
    // Output sample m reads input m: beyond the input nothing but the window's tail.
    CHECK(std::fabs(output[samples + 100U]) < 1.0e-6F);
    CHECK(std::fabs(output[samples - 1U]) <= 1.0F);
}
