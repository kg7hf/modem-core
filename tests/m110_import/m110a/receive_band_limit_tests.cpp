// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// receive_band_limit_tests - the band-limiting pre-filter
// =============================================================================
// The taps are the oracle's (a 2001-tap Kaiser-windowed sinc, 230 to 3370 Hz, beta 8, unit
// gain at 1800 Hz): symmetric, and with the response the SME computed (flat within 0.001 dB
// over 350 to 3250 Hz, -1.7 dB at 3350 Hz, -38 dB at 3415 Hz, -90 dB at 3500 Hz, -46 dB at
// 180 Hz), measured here by a direct transform of the taps. The overlap-save stream equals
// the direct convolution whatever the block sizes, a reset starts a run over, and a tone in
// the band comes out at its own amplitude 1000 samples later while one at the RTTY tone's
// place does not come out at all.
// =============================================================================

#include "modem/m110a/receive_band_limit.hpp"

#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <span>
#include <vector>

using ::modem::m110a::ReceiveBandLimit;

namespace
{

constexpr double pi = std::numbers::pi;
constexpr double sample_rate_hz = 48000.0;
constexpr std::uint32_t lcg_multiplier = 1664525U;
constexpr std::uint32_t lcg_increment = 1013904223U;
constexpr double lcg_range = 4294967296.0;

// |H(f)| in dB, by the taps' transform at one frequency.
double response_db(std::span<const float> taps, double hz)
{
    std::complex<double> sum{};
    for (std::size_t n = 0U; n < taps.size(); ++n)
    {
        const double angle = -2.0 * pi * hz * static_cast<double>(n) / sample_rate_hz;
        sum += static_cast<double>(taps[n]) * std::complex<double>{std::cos(angle), std::sin(angle)};
    }
    return 20.0 * std::log10(std::abs(sum));
}

std::vector<float> noise(std::size_t count, std::uint32_t seed)
{
    std::vector<float> samples(count);
    std::uint32_t state = seed;
    for (auto& sample : samples)
    {
        state = state * lcg_multiplier + lcg_increment;
        sample = static_cast<float>(static_cast<double>(state) / lcg_range - 0.5);
    }
    return samples;
}

std::vector<float> tone(std::size_t count, double hz, float amplitude)
{
    std::vector<float> samples(count);
    for (std::size_t n = 0U; n < count; ++n)
    {
        samples[n] = amplitude * static_cast<float>(std::sin(2.0 * pi * hz * static_cast<double>(n) / sample_rate_hz));
    }
    return samples;
}

// The causal convolution in double: y[n] = sum over k of h[k] x[n - k].
std::vector<double> direct(std::span<const float> taps, std::span<const float> x)
{
    std::vector<double> y(x.size());
    for (std::size_t n = 0U; n < x.size(); ++n)
    {
        double sum = 0.0;
        const std::size_t reach = std::min(n + 1U, taps.size());
        for (std::size_t k = 0U; k < reach; ++k)
        {
            sum += static_cast<double>(taps[k]) * static_cast<double>(x[n - k]);
        }
        y[n] = sum;
    }
    return y;
}

ReceiveBandLimit prepared()
{
    ReceiveBandLimit filter;
    filter.prepare();
    return filter;
}

} // namespace

TEST_CASE("band limit: the taps are symmetric with the oracle's response", "[band_limit]")
{
    const auto filter = prepared();
    const auto taps = filter.taps();
    REQUIRE(taps.size() == ReceiveBandLimit::tap_count);
    for (std::size_t n = 0U; n < ReceiveBandLimit::group_delay_samples; ++n)
    {
        REQUIRE(taps[n] == taps[ReceiveBandLimit::tap_count - 1U - n]);
    }
    // Unit gain at the band's centre, flat across the band (0.001 dB computed; 0.01 dB here for
    // the taps' float rounding).
    CHECK(std::abs(response_db(taps, 1800.0)) < 1.0e-3);
    for (const double hz : {350.0, 600.0, 1000.0, 2000.0, 3000.0, 3250.0})
    {
        CHECK(std::abs(response_db(taps, hz)) < 0.01);
    }
    // The transition band and the stopbands: the RTTY pair's lower tone at 3415 Hz, its
    // upper tone's side at 3500 Hz, and below the band.
    CHECK(std::abs(response_db(taps, 3350.0) + 1.7) < 0.2);
    CHECK(response_db(taps, 3415.0) < -37.5); // -37.9 dB measured (the oracle's rounded -38)
    CHECK(response_db(taps, 3500.0) < -85.0);
    CHECK(response_db(taps, 3585.0) < -85.0);
    CHECK(response_db(taps, 180.0) < -45.0);
    CHECK(response_db(taps, 60.0) < -60.0);
}

TEST_CASE("band limit: overlap-save equals the direct convolution across block sizes", "[band_limit]")
{
    auto filter = prepared();
    constexpr std::size_t count = 6000U;
    const auto x = noise(count, 106U);
    const auto reference = direct(filter.taps(), x);
    constexpr std::array<std::size_t, 5> blocks{240U, 480U, 1U, 300U, 17U};
    std::vector<float> y;
    y.reserve(count);
    std::vector<float> out(ReceiveBandLimit::maximum_block_samples);
    std::size_t choice = 0U;
    for (std::size_t first = 0U; first < count;)
    {
        const std::size_t block = std::min(blocks[choice % blocks.size()], count - first);
        ++choice;
        filter.process(std::span<const float>{x}.subspan(first, block), std::span<float>{out}.first(block));
        y.insert(y.end(), out.begin(), std::ranges::next(out.begin(), static_cast<std::ptrdiff_t>(block)));
        first += block;
    }
    REQUIRE(y.size() == count);
    // The transform runs in float on values within +-0.5: the error is at its last bits.
    constexpr double tolerance = 1.0e-5;
    double worst = 0.0;
    for (std::size_t n = 0U; n < count; ++n)
    {
        worst = std::max(worst, std::abs(static_cast<double>(y[n]) - reference[n]));
    }
    CHECK(worst < tolerance);
}

TEST_CASE("band limit: a reset starts a run over", "[band_limit]")
{
    auto filter = prepared();
    const auto x = noise(480U, 7U);
    std::vector<float> first(x.size());
    std::vector<float> second(x.size());
    filter.process(x, first);
    filter.process(x, second); // the history now holds the first block: a different answer
    bool differs = false;
    for (std::size_t n = 0U; n < x.size(); ++n)
    {
        differs = differs || first[n] != second[n];
    }
    CHECK(differs);
    filter.reset();
    filter.process(x, second);
    for (std::size_t n = 0U; n < x.size(); ++n)
    {
        REQUIRE(first[n] == second[n]);
    }
}

TEST_CASE("band limit: a tone in the band comes out at its amplitude a group delay later, the RTTY tone does not", "[band_limit]")
{
    auto filter = prepared();
    constexpr std::size_t count = 9600U;
    constexpr std::size_t block = 240U;
    constexpr float amplitude = 0.5F;
    constexpr std::size_t delay = ReceiveBandLimit::group_delay_samples;
    constexpr std::size_t settled = 2U * delay; // past the filter's start-up
    const auto in_band = tone(count, 1000.0, amplitude);
    const auto out_of_band = tone(count, 3585.0, amplitude);
    std::vector<float> y(count);
    for (std::size_t first = 0U; first < count; first += block)
    {
        filter.process(std::span<const float>{in_band}.subspan(first, block), std::span<float>{y}.subspan(first, block));
    }
    for (std::size_t n = settled; n < count; ++n)
    {
        REQUIRE(std::abs(y[n] - in_band[n - delay]) < 1.0e-3F);
    }
    filter.reset();
    for (std::size_t first = 0U; first < count; first += block)
    {
        filter.process(std::span<const float>{out_of_band}.subspan(first, block), std::span<float>{y}.subspan(first, block));
    }
    float worst = 0.0F;
    for (std::size_t n = settled; n < count; ++n)
    {
        worst = std::max(worst, std::abs(y[n]));
    }
    CHECK(worst < amplitude * 1.0e-4F); // 80 dB down
}
