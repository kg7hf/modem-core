// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// Modulation tests: 8-ary FSK tone synthesis (MIL-STD-188-141D A.5.1.2).
// These are the waveform checks - every tone frequency, every tone mapping,
// the exact symbol duration, phase continuity and spectral placement - measured on
// the rendered audio rather than asserted about the code that made it.
//
// Ported from the m141 test_support runner to Catch2 (m141_modulation_tests,
// discovered as "m141.modulation: ..."): the same checks in the same order, one test
// case per former section.

#include "modem/common/convert.hpp"
#include "modem/m141/modulation/tone_synth.hpp"
#include "modem/m141/profiles/ale_2g_profile.hpp"

#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <span>
#include <vector>

namespace
{

using ::modem::common::Result;
using ::modem::common::Status;
using ::modem::common::StatusCode;
using ::modem::m141::ale_audio_sample_rate_hz;
using ::modem::m141::ale_cycles_per_symbol;
using ::modem::m141::ale_render_symbol;
using ::modem::m141::ale_render_symbols;
using ::modem::m141::ale_samples_per_symbol;
using ::modem::m141::ale_tone_count;
using ::modem::m141::ale_tone_for_symbol;
using ::modem::m141::ale_tone_period_ms;

constexpr float test_amplitude = 0.5F;
constexpr double magnitude_tolerance = 1.0e-4;
constexpr float sample_tolerance = 1.0e-6F;

// A tone's normalized magnitude at its own frequency: amplitude / 2.
[[nodiscard]] double expected_magnitude() noexcept
{
    return ::modem::common::widen<double>(test_amplitude) / 2.0;
}

[[nodiscard]] bool nearly_equal(float lhs, float rhs, float tolerance) noexcept
{
    return std::fabs(lhs - rhs) <= tolerance;
}

// Normalized magnitude of one symbol's audio at a given ALE tone. Because every tone
// closes whole cycles in a symbol, the eight tones are exactly orthogonal over this
// window: a symbol carrying tone f reads amplitude/2 at f and ~0 at the other seven.
[[nodiscard]] double tone_magnitude(std::span<const float> audio, std::uint32_t tone_hz) noexcept
{
    const double cycles = static_cast<double>(ale_cycles_per_symbol(tone_hz));
    double real_part = 0.0;
    double imaginary_part = 0.0;

    for (std::size_t sample = 0U; sample < audio.size(); ++sample)
    {
        const double angle = (2.0 * std::numbers::pi_v<double> * cycles * static_cast<double>(sample)) / static_cast<double>(audio.size());
        real_part += ::modem::common::widen<double>(audio[sample]) * std::cos(angle);
        imaginary_part += ::modem::common::widen<double>(audio[sample]) * std::sin(angle);
    }

    return std::sqrt((real_part * real_part) + (imaginary_part * imaginary_part)) / static_cast<double>(audio.size());
}

} // namespace

TEST_CASE("Each tribit renders its own tone and only its own tone", "[m141][modulation]")
{
    std::array<float, ale_samples_per_symbol> symbol_audio{};

    for (std::uint8_t symbol = 0U; symbol < ale_tone_count; ++symbol)
    {
        const Status status = ale_render_symbol(symbol, test_amplitude, symbol_audio);
        CHECK(status.is_ok());
        const std::uint32_t expected_tone = ale_tone_for_symbol(symbol);
        // Spectral placement: full energy at the intended tone.
        CHECK(std::abs(tone_magnitude(symbol_audio, expected_tone) - expected_magnitude()) < magnitude_tolerance);

        // Orthogonality: nothing at any of the other seven tones.
        for (std::uint8_t other = 0U; other < ale_tone_count; ++other)
        {
            if (other != symbol)
            {
                CHECK(tone_magnitude(symbol_audio, ale_tone_for_symbol(other)) < magnitude_tolerance);
            }
        }

        // A.5.1.2: the symbol begins at a waveform maximum with zero slope, which is
        // what makes the tone-to-tone transition phase continuous.
        CHECK(nearly_equal(symbol_audio[0], test_amplitude, sample_tolerance));
        CHECK(symbol_audio[1] < symbol_audio[0]);                           // past the peak
        CHECK(symbol_audio[ale_samples_per_symbol - 1U] < symbol_audio[0]); // approaching it again

        // Never clipping the stated amplitude.
        for (const float sample : symbol_audio)
        {
            CHECK(std::abs(sample) <= test_amplitude + sample_tolerance);
        }
    }
}

TEST_CASE("A symbol sequence is the individual symbols back to back without a phase step", "[m141][modulation]")
{
    std::array<float, ale_samples_per_symbol> symbol_audio{};
    const std::array<std::uint8_t, 4U> symbols{{0U, 7U, 3U, 4U}};
    std::vector<float> audio(symbols.size() * ale_samples_per_symbol, 0.0F);
    const Result<std::size_t> written = ale_render_symbols(symbols, test_amplitude, audio);
    CHECK(written.has_value());
    CHECK(written.value() == symbols.size() * ale_samples_per_symbol);
    // Exact symbol duration: 384 samples == 8 ms at 48 kHz.
    CHECK(ale_samples_per_symbol * 1000U == ale_tone_period_ms * ale_audio_sample_rate_hz.hertz());

    for (std::size_t index = 0U; index < symbols.size(); ++index)
    {
        const auto slice = std::span<const float>{audio}.subspan(index * ale_samples_per_symbol, ale_samples_per_symbol);
        // The sequence is exactly the concatenation of the individual symbols.
        const Status status = ale_render_symbol(symbols[index], test_amplitude, symbol_audio);
        CHECK(status.is_ok());

        for (std::size_t sample = 0U; sample < ale_samples_per_symbol; ++sample)
        {
            CHECK(nearly_equal(slice[sample], symbol_audio[sample], sample_tolerance));
        }

        // Phase continuity across every boundary: each symbol resumes at the
        // maximum the previous one returned to - no phase step, whatever the tone.
        CHECK(nearly_equal(slice[0], test_amplitude, sample_tolerance));
        CHECK(std::abs(tone_magnitude(slice, ale_tone_for_symbol(symbols[index])) - expected_magnitude()) < magnitude_tolerance);
    }
}

TEST_CASE("Tone synthesis refuses a bad symbol and a buffer too small", "[m141][modulation]")
{
    std::array<float, ale_samples_per_symbol> buffer{};
    CHECK(ale_render_symbol(ale_tone_count, test_amplitude, buffer).code == StatusCode::invalid_argument);
    std::array<float, ale_samples_per_symbol - 1U> short_buffer{};
    CHECK(ale_render_symbol(0U, test_amplitude, short_buffer).code == StatusCode::buffer_too_small);
    const std::array<std::uint8_t, 2U> symbols{{0U, 1U}};
    std::array<float, ale_samples_per_symbol> too_small{};
    CHECK(ale_render_symbols(symbols, test_amplitude, too_small).error().code == StatusCode::buffer_too_small);
}
