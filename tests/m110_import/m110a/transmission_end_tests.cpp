// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// transmission_end_tests - where a burst's transmission ends in the captured audio
// (modem/m110a/transmission_end.hpp).
// -----------------------------------------------------------------------------
// The band energy passes the waveform's band and not much else; the end is told only
// after a run of quiet windows, so a fade does not end the burst early; and a line of
// digital silence still has a threshold.
// =============================================================================

#include "modem/m110a/transmission_end.hpp"

#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <optional>
#include <vector>

using modem::m110a::band_energy;
using modem::m110a::TransmissionEnd;

namespace
{

constexpr std::size_t sample_rate = 48000U;
constexpr std::size_t window = sample_rate / 4U;

std::vector<float> tone(float hertz, float amplitude, std::size_t samples)
{
    std::vector<float> out(samples);
    for (std::size_t index = 0U; index < samples; ++index)
    {
        out[index] = amplitude * std::cos(2.0F * std::numbers::pi_v<float> * hertz * static_cast<float>(index) / static_cast<float>(sample_rate));
    }
    return out;
}

// Deterministic white noise (xorshift32, uniform, variance amplitude^2 / 3).
std::vector<float> noise(float amplitude, std::size_t samples, std::uint32_t seed)
{
    std::vector<float> out(samples);
    auto state = seed;
    for (auto& value : out)
    {
        state ^= state << 13U;
        state ^= state >> 17U;
        state ^= state << 5U;
        value = amplitude * (static_cast<float>(state) / 2147483648.0F - 1.0F);
    }
    return out;
}

// Feeds the detector quarter-second windows of audio from first on; the window index at
// which it told the end, or -1.
int end_window(TransmissionEnd& end, const std::vector<float>& audio, std::size_t first)
{
    for (std::size_t index = 0U; first + (index + 1U) * window <= audio.size(); ++index)
    {
        const auto begin = audio.begin() + static_cast<std::ptrdiff_t>(first + index * window);
        if (end.observe(band_energy(std::vector<float>(begin, begin + static_cast<std::ptrdiff_t>(window)))))
        {
            return static_cast<int>(index);
        }
    }
    return -1;
}

} // namespace

TEST_CASE("The band energy passes the carrier and not a tone far from it", "[transmission_end]")
{
    // A tone at the carrier mixes down to a constant of half its amplitude (its image at
    // twice the carrier leaks a few percent through the one-symbol average).
    const auto in_band = band_energy(tone(1800.0F, 1.0F, window));
    CHECK(std::fabs(in_band - 0.25F) < 0.02F);
    // 10 kHz sits 8200 Hz from the carrier, past the symbol average's third null.
    CHECK(band_energy(tone(10000.0F, 1.0F, window)) < 0.02F * in_band);
    CHECK(band_energy({}) == 0.0F);
}

TEST_CASE("The threshold sits halfway in decibels, and never below a twentieth of the burst", "[transmission_end]")
{
    const TransmissionEnd noisy{1.0F, 9.0F, 8U};
    CHECK(std::fabs(noisy.threshold() - 3.0F) < 1.0e-5F);
    CHECK(noisy.usable());

    const TransmissionEnd silent{0.0F, 4.0F, 8U};
    CHECK(std::fabs(silent.threshold() - 0.2F) < 1.0e-6F);
    CHECK(silent.usable());

    // A burst under 2 dB above its line cannot be told from it.
    const TransmissionEnd buried{1.0F, 1.4F, 8U};
    CHECK(!buried.usable());

    // Without the line (a capture that starts with the burst): 3 dB under the burst.
    const TransmissionEnd unknown{std::nullopt, 4.0F, 8U};
    CHECK(std::fabs(unknown.threshold() - 2.0F) < 1.0e-6F);
    CHECK(unknown.usable());
}

TEST_CASE("The end is told only after a run of quiet windows", "[transmission_end]")
{
    TransmissionEnd end{1.0F, 9.0F, 3U};
    CHECK(!end.observe(9.0F));
    CHECK(!end.observe(1.0F));
    CHECK(!end.observe(1.0F));
    CHECK(!end.observe(9.0F)); // a loud window starts the run over
    CHECK(end.quiet_run() == 0U);
    CHECK(!end.observe(1.0F));
    CHECK(!end.observe(1.0F));
    CHECK(end.observe(1.0F));
    CHECK(end.quiet_run() == 3U);
}

TEST_CASE("A burst in noise ends where its signal stops, and a dip shorter than the run does not end it", "[transmission_end]")
{
    // Two seconds of line, five of burst (a carrier-band tone well over the noise in the
    // band), then four of line. The burst dips to nothing for 1.5 s in the middle, as a
    // deep fade: six quiet windows, two short of a run.
    const auto line = noise(0.3F, 2U * sample_rate, 1U);
    std::vector<float> audio = line;
    const auto signal = tone(1800.0F, 0.6F, 5U * sample_rate);
    const auto burst_noise = noise(0.3F, 5U * sample_rate, 2U);
    for (std::size_t index = 0U; index < signal.size(); ++index)
    {
        const bool fade = index >= sample_rate + sample_rate / 2U && index < 3U * sample_rate;
        audio.push_back(burst_noise[index] + (fade ? 0.0F : signal[index]));
    }
    const auto after = noise(0.3F, 4U * sample_rate, 3U);
    audio.insert(audio.end(), after.begin(), after.end());

    const auto line_energy = band_energy(line);
    const auto burst_energy = band_energy(std::vector<float>(audio.begin() + static_cast<std::ptrdiff_t>(2U * sample_rate), audio.begin() + static_cast<std::ptrdiff_t>(3U * sample_rate)));
    TransmissionEnd end{line_energy, burst_energy, 8U};
    REQUIRE(end.usable());

    // Watched from 2.5 s on (the release), the quiet run starts where the burst stopped,
    // at 7 s (window 18), and the end is told at the run's eighth window.
    const auto told = end_window(end, audio, 2U * sample_rate + sample_rate / 2U);
    REQUIRE(told >= 0);
    const auto first_quiet = (2U * sample_rate + sample_rate / 2U) + (static_cast<std::size_t>(told) + 1U - 8U) * window;
    CHECK(first_quiet == 7U * sample_rate);
}

TEST_CASE("A line of digital silence after the burst ends it", "[transmission_end]")
{
    std::vector<float> audio = tone(1800.0F, 0.5F, 2U * sample_rate);
    audio.resize(audio.size() + 3U * sample_rate, 0.0F);
    TransmissionEnd end{0.0F, band_energy(tone(1800.0F, 0.5F, window)), 8U};
    const auto told = end_window(end, audio, 0U);
    REQUIRE(told >= 0);
    CHECK(static_cast<std::size_t>(told + 1 - 8) * window == 2U * sample_rate);
}

TEST_CASE("Without a measured line, a burst followed by the noise it carried still ends where its signal stops", "[transmission_end]")
{
    // The capture began with the burst: no line before it. Three seconds of a carrier-band
    // tone about 5 dB over the noise in the band, then three of the same noise alone, the
    // way a real line carries on after a transmission (the burst's energy falls by about
    // 6 dB, past the 3 dB threshold).
    std::vector<float> audio;
    const auto signal = tone(1800.0F, 0.134F, 3U * sample_rate);
    const auto burst_noise = noise(0.3F, 3U * sample_rate, 4U);
    for (std::size_t index = 0U; index < signal.size(); ++index)
    {
        audio.push_back(burst_noise[index] + signal[index]);
    }
    const auto after = noise(0.3F, 3U * sample_rate, 5U);
    audio.insert(audio.end(), after.begin(), after.end());

    const auto burst_energy = band_energy(std::vector<float>(audio.begin(), audio.begin() + static_cast<std::ptrdiff_t>(sample_rate)));
    TransmissionEnd end{std::nullopt, burst_energy, 8U};
    REQUIRE(end.usable());
    const auto told = end_window(end, audio, sample_rate);
    REQUIRE(told >= 0);
    const auto first_quiet = sample_rate + (static_cast<std::size_t>(told) + 1U - 8U) * window;
    CHECK(first_quiet == 3U * sample_rate);
}
