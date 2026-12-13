// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// Profile tests: the executable form of MIL-STD-188-141D Appendix A A.5.1.2-A.5.1.4
// (the tone set, its tribit mapping and the timing) and A.5.2.2 (frame geometry).
// The header's static_asserts already prove the table's INTERNAL consistency at
// compile time; these checks pin its CONTENT to the standard's printed values so a
// self-consistent but wrong transcription cannot pass unnoticed.

#include "modem/common/units/sampling.hpp"
#include "modem/m141/profiles/ale_2g_profile.hpp"
#include "modem/m141/rx/tone_detector.hpp"
#include "tests/ale_import/m141/ale_2g_test_support.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>

namespace modem_test
{

using ::modem::common::Baud;
using ::modem::common::BitRate;
using ::modem::common::SampleRate;
using ::modem::m141::ale_amplitude_range_db;
using ::modem::m141::ale_audio_sample_rate_hz;
using ::modem::m141::ale_bit_rate_bps;
using ::modem::m141::ale_bits_per_symbol;
using ::modem::m141::ale_coded_bit_count;
using ::modem::m141::ale_cycles_per_symbol;
using ::modem::m141::ale_frame_bit_count;
using ::modem::m141::ale_goertzel_coefficients;
using ::modem::m141::ale_golay_codeword_bits;
using ::modem::m141::ale_highest_tone_hz;
using ::modem::m141::ale_invalid_symbol;
using ::modem::m141::ale_leading_redundant_word_ms;
using ::modem::m141::ale_lowest_tone_hz;
using ::modem::m141::ale_redundancy;
using ::modem::m141::ale_redundant_word_ms;
using ::modem::m141::ale_samples_per_symbol;
using ::modem::m141::ale_stuff_bit_value;
using ::modem::m141::ale_symbol_for_tone;
using ::modem::m141::ale_symbols_per_word;
using ::modem::m141::ale_timing_accuracy_ppm;
using ::modem::m141::ale_tone_accuracy_hz;
using ::modem::m141::ale_tone_count;
using ::modem::m141::ale_tone_for_symbol;
using ::modem::m141::ale_tone_period_ms;
using ::modem::m141::ale_tone_rate_sps;
using ::modem::m141::ale_tone_spacing_hz;

namespace
{

using namespace modem::m141;

struct ToneRow
{
    std::uint32_t tone_hz;
    std::uint8_t tribit;
    std::uint32_t cycles_per_symbol;
};

// A.5.1.2 as printed: tone -> tribit, read from the rendered figure page, plus the
// whole cycles each tone closes in one 8 ms symbol at 48 kHz.
constexpr std::array<ToneRow, 8U> tone_rows{{
    {750U, 0U, 6U},   // 000
    {1000U, 1U, 8U},  // 001
    {1250U, 3U, 10U}, // 011
    {1500U, 2U, 12U}, // 010
    {1750U, 6U, 14U}, // 110
    {2000U, 7U, 16U}, // 111
    {2250U, 5U, 18U}, // 101
    {2500U, 4U, 20U}, // 100
}};

} // namespace

void run_ale_2g_profile_tests() noexcept
{
    // --- Tone set and mapping (A.5.1.2) ------------------------------------------
    for (const auto& row : tone_rows)
    {
        CHECK(ale_symbol_for_tone(row.tone_hz) == row.tribit);
        CHECK(ale_tone_for_symbol(row.tribit) == row.tone_hz);
        CHECK(ale_cycles_per_symbol(row.tone_hz) == row.cycles_per_symbol);
    }

    CHECK(ale_tone_count == 8U);
    CHECK(ale_lowest_tone_hz == 750U);
    CHECK(ale_highest_tone_hz == 2500U);
    CHECK(ale_tone_spacing_hz == 250U);
    CHECK(ale_bits_per_symbol == 3U);
    // A frequency that is not one of the eight is reported, not silently mapped.
    CHECK(ale_symbol_for_tone(800U) == ale_invalid_symbol);
    CHECK(ale_symbol_for_tone(0U) == ale_invalid_symbol);
    CHECK(ale_symbol_for_tone(2750U) == ale_invalid_symbol);
    // --- Timing (A.5.1.3) ---------------------------------------------------------
    CHECK(ale_tone_rate_sps == Baud{125U});
    CHECK(ale_tone_period_ms == 8U);
    CHECK(ale_bit_rate_bps == BitRate{375U});
    CHECK(ale_redundant_word_ms == 392U);
    CHECK(ale_leading_redundant_word_ms == 784U);
    CHECK(ale_audio_sample_rate_hz == SampleRate{48000U});
    CHECK(ale_samples_per_symbol == 384U);
    // --- Accuracy (A.5.1.4) -------------------------------------------------------
    CHECK(nearly_equal(ale_tone_accuracy_hz.hertz_real(), 1.0F, 1.0e-6F));
    CHECK(nearly_equal(ale_amplitude_range_db.db(), 2.0F, 1.0e-6F));
    CHECK(ale_timing_accuracy_ppm == 10U);

    // --- Goertzel coefficients are pinned literals; re-derive every one ------------
    // They cannot be constexpr (std::cos is not, in C++23) and must not be a
    // dynamically-initialized static on an embedded path, so correctness is proven
    // here instead of in the receive path.
    constexpr double samples_per_symbol{ale_samples_per_symbol}; // 384, exact in double

    for (std::uint8_t symbol = 0U; symbol < ale_tone_count; ++symbol)
    {
        const double cycles = static_cast<double>(ale_cycles_per_symbol(ale_tone_for_symbol(symbol)));
        const double expected = 2.0 * std::cos((2.0 * std::numbers::pi_v<double> * cycles) / samples_per_symbol);
        CHECK(nearly_equal(ale_goertzel_coefficients[symbol], static_cast<float>(expected), 1.0e-6F));
    }

    // --- Frame geometry (A.5.2.2.3-.4) --------------------------------------------
    CHECK(ale_golay_codeword_bits == 24U);
    CHECK(ale_coded_bit_count == 48U);
    CHECK(ale_frame_bit_count == 49U);
    CHECK(ale_stuff_bit_value == 0U);
    CHECK(ale_redundancy == 3U);
    CHECK(ale_symbols_per_word == 49U);
}

} // namespace modem_test
