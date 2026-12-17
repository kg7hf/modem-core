// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

#include "modem/common/units/decibel.hpp"
#include "modem/common/units/frequency.hpp"
#include "modem/common/units/rates.hpp"
#include "modem/common/units/sampling.hpp"

#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>

// =============================================================================
// ale_2g_profile.hpp - MIL-STD-188-141D Appendix A 2G ALE waveform facts
// =============================================================================
// The geometry AUTHORITY for the 2G ALE family: the 8-ary FSK tone set and its
// tribit mapping, the tone/word/redundant-word timing, and the frame geometry every
// coding and modulation stage reads. Nothing downstream re-derives a size or a
// frequency; they come from here.
//
// Sources: MIL-STD-188-141D A.5.1.2-A.5.1.4 and A.5.2.2;
// FED-STD-1045A 5.1-5.2. Clauses beside the constants identify their source.
//
// The static_asserts at the foot of this header are the point of the file: they turn
// the standard's internal consistency into compile-time facts, so a transcription
// slip in the tone table or the timing cannot build. They check, among others:
//   - the tone set is exactly 750..2500 Hz in 250 Hz steps, each tone used once;
//   - the tone->tribit map is a GRAY code in frequency order (adjacent tones differ
//     in exactly one bit) - the property that makes a one-tone detector slip cost
//     one bit instead of three;
//   - every tone completes an INTEGER number of cycles in one 8 ms symbol at 48 kHz,
//     which is what lets the transmitter restart each symbol at phase 0 and still be
//     phase continuous with its transitions at waveform maxima (A.5.1.2).
//
// Timing that the standard states in prose as a non-integer number of milliseconds
// (Tw = 16-1/3 symbols, Tt = 8*Tw) is kept in SYMBOL units here; no float constants.
// =============================================================================

namespace modem::m141
{

// ---- modulation (A.5.1.2, printed p.55) -------------------------------------
inline constexpr std::uint32_t ale_tone_count = 8U;
inline constexpr std::uint32_t ale_lowest_tone_hz = 750U;
inline constexpr std::uint32_t ale_highest_tone_hz = 2500U;
inline constexpr std::uint32_t ale_tone_spacing_hz = 250U;
inline constexpr std::size_t ale_bits_per_symbol = 3U; // one tribit per tone

// ---- timing (A.5.1.3, printed p.55) ----------------------------------------
inline constexpr ::modem::common::Baud ale_tone_rate_sps{125U};      // tones (symbols) per second; "sps" is NOT samples per symbol
inline constexpr std::uint32_t ale_tone_period_ms = 8U;              // Ttone
inline constexpr ::modem::common::BitRate ale_bit_rate_bps{375U};    // 125 x 3
inline constexpr std::uint32_t ale_redundant_word_ms = 392U;         // Trw, an integral 49 symbols
inline constexpr std::uint32_t ale_leading_redundant_word_ms = 784U; // Tlrw = 2 x Trw

// Tdrw, the DETECT redundant word period, Table A-XV (printed p.113):
//   "Detect redundant word period: Tdrw = Trw + spare Trw = 784 ms"
// Numerically equal to Tlrw and conceptually unrelated: Tlrw is how long a LEADING
// word occupies the air, Tdrw is how long a scanning receiver must be given on a
// channel to be sure of detecting one. It is the per-channel term in the scan
// period, so it - not the 200/500 ms minimum dwell - is what a scanning call has to
// be sized against. Getting these two confused makes a call that is a third as long
// as it needs to be; see ale_scan_period_ms.
inline constexpr std::uint32_t ale_detect_redundant_word_ms = 784U;

// A.4.2.3 (printed p.44), the linking-probability test conditions: "The call shall
// not exceed 23 redundent words, the response three redundent words and the
// acknowledgment three redundent words." A ceiling on the whole calling cycle, not a
// target.
inline constexpr std::size_t ale_max_call_redundant_words = 23U;

// Tw is 16-1/3 symbols: a non-integer millisecond count the standard states in prose.
// Held as thirds of a symbol so the arithmetic stays exact and integral.
inline constexpr std::uint32_t ale_word_thirds_of_symbol = 49U; // 16-1/3 symbols = 49/3

// One-way propagation allowance Tp, 0-70 ms. The upper bound is what a timeout must
// budget for, so that is the value carried here.
inline constexpr std::uint32_t ale_propagation_allowance_ms = 70U;

// Tune time Tt = 8 x Tw = 392/3 symbols = 3136/3 ms, which is 1045.33... - not an
// integer. Rounded UP, because every use is a timeout budget and a budget that is
// short by a third of a millisecond is a timeout that can fire before the peer has
// finished doing what it was allowed to do.
inline constexpr std::uint32_t ale_tune_time_ms = 1046U;

// Wait-for-activity Twa (A.5.5.3.5.2, Table A-XV): how long an established link may carry no traffic
// before the station leaves it. Ale2GLinkTiming::wait_for_activity_ms starts from this value.
inline constexpr std::uint32_t ale_wait_for_activity_ms = 30000U;

// Maximum call time Tc: twelve redundant words.
inline constexpr std::uint32_t ale_maximum_call_ms = 4704U;

// The platform's millisecond tick is a free-running 32-bit counter that WRAPS (~49.7 days). The
// unsigned difference of two ticks is right across the wrap; read with its top bit as the sign it
// is the true signed interval for anything shorter than half the range (~24.8 days), which every
// ALE window is by orders of magnitude. A plain `now >= deadline` flips at the wrap instead.
inline constexpr std::uint32_t ale_tick_half_range_ms = std::uint32_t{1} << 31U;

// `now_ms` has reached `deadline_ms`: the wrapped difference is a non-negative signed interval.
[[nodiscard]] constexpr bool ale_tick_reached(std::uint32_t now_ms, std::uint32_t deadline_ms) noexcept
{
    return (now_ms - deadline_ms) < ale_tick_half_range_ms;
}

// ---- audio (project: the platform's common 48 kHz float path) ---------------
inline constexpr ::modem::common::SampleRate ale_audio_sample_rate_hz{48000U};
inline constexpr std::size_t ale_samples_per_symbol = ::modem::common::samples_per_symbol(ale_audio_sample_rate_hz, ale_tone_rate_sps); // 384

// ---- accuracy (A.5.1.4, printed p.55) --------------------------------------
inline constexpr ::modem::common::FrequencyDelta ale_tone_accuracy_hz{1.0, ::modem::common::Hz}; // baseband tones within +/-1.0 Hz (a tolerance: a difference)
inline constexpr ::modem::common::Db ale_amplitude_range_db{2.0F, ::modem::common::dB};          // RF tone amplitude range
inline constexpr std::uint32_t ale_timing_accuracy_ppm = 10U;                                    // symbol/bit/word timing

// ---- frame geometry (A.5.2.2.3-.4, printed pp.62-65) ------------------------
inline constexpr std::size_t ale_golay_codeword_bits = 24U;
inline constexpr std::size_t ale_coded_bit_count = 48U;  // two interleaved Golay codewords
inline constexpr std::size_t ale_frame_bit_count = 49U;  // + the S49 stuff bit
inline constexpr std::uint8_t ale_stuff_bit_value = 0U;  // S49 = 0 in all three copies
inline constexpr std::size_t ale_redundancy = 3U;        // each frame is sent three times
inline constexpr std::size_t ale_symbols_per_word = 49U; // (3 x 49) / 3 - the integral Trw

// ---- the tone table --------------------------------------------------------
// Indexed by TRIBIT VALUE (the symbol index), giving the tone in Hz. This is the
// inverse of the standard's tone->tribit table (750=000, 1000=001, 1250=011,
// 1500=010, 1750=110, 2000=111, 2250=101, 2500=100), which is a Gray code in
// frequency order - asserted below.
inline constexpr std::array<std::uint32_t, ale_tone_count> ale_tone_table{{
    750U,  // 0 = 000
    1000U, // 1 = 001
    1500U, // 2 = 010
    1250U, // 3 = 011
    2500U, // 4 = 100
    2250U, // 5 = 101
    1750U, // 6 = 110
    2000U, // 7 = 111
}};

[[nodiscard]] constexpr std::uint32_t ale_tone_for_symbol(std::uint8_t symbol) noexcept
{
    return ale_tone_table[symbol & 0x07U];
}

// The checked inverse: the tribit that selects this tone, or 0xFF when the frequency
// is not one of the eight (for a receiver reporting what it actually saw).
inline constexpr std::uint8_t ale_invalid_symbol = 0xFFU;

[[nodiscard]] constexpr std::uint8_t ale_symbol_for_tone(std::uint32_t tone_hz) noexcept
{
    for (std::uint8_t symbol = 0U; symbol < ale_tone_count; ++symbol)
    {
        if (ale_tone_table[symbol] == tone_hz)
        {
            return symbol;
        }
    }

    return ale_invalid_symbol;
}

// Whole cycles of this tone in one 8 ms symbol at 48 kHz. Exact for every ALE tone
// (asserted below), which is what makes per-symbol phase reset legitimate. Cycles per symbol is
// tone / symbol rate: tone x 384 / 48000 is the same quotient, because 48000 / 384 is exactly the
// 125 tones/s (asserted below), so both floor the same fraction for every input.
[[nodiscard]] constexpr std::uint32_t ale_cycles_per_symbol(std::uint32_t tone_hz) noexcept
{
    return tone_hz / ale_tone_rate_sps.value();
}

// ---- compile-time invariants ------------------------------------------------
namespace detail
{

// Every tone lowest + k*spacing, k = 0..7, appears exactly once in the table.
[[nodiscard]] consteval bool ale_tone_set_is_complete() noexcept
{
    for (std::uint32_t step = 0U; step < ale_tone_count; ++step)
    {
        const std::uint32_t expected = ale_lowest_tone_hz + (step * ale_tone_spacing_hz);
        std::size_t occurrences = 0U;

        for (const std::uint32_t tone : ale_tone_table)
        {
            if (tone == expected)
            {
                ++occurrences;
            }
        }

        if (occurrences != 1U)
        {
            return false;
        }
    }

    return true;
}

// Adjacent tones in FREQUENCY order carry tribits one bit apart (a Gray code).
[[nodiscard]] consteval bool ale_tone_map_is_gray() noexcept
{
    for (std::uint32_t step = 0U; step + 1U < ale_tone_count; ++step)
    {
        const std::uint32_t lower = ale_symbol_for_tone(ale_lowest_tone_hz + (step * ale_tone_spacing_hz));
        const std::uint32_t upper = ale_symbol_for_tone(ale_lowest_tone_hz + ((step + 1U) * ale_tone_spacing_hz));

        if (std::popcount(lower ^ upper) != 1)
        {
            return false;
        }
    }

    return true;
}

// Each tone closes an exact whole number of cycles in one symbol period.
[[nodiscard]] consteval bool ale_tones_close_whole_cycles() noexcept
{
    for (const std::uint32_t tone : ale_tone_table)
    {
        if ((tone % ale_tone_rate_sps.value()) != 0U) // tone x 384 is a multiple of 48000 exactly when tone is of 125
        {
            return false;
        }
    }

    return true;
}

} // namespace detail

static_assert(ale_bit_rate_bps.value() == ale_tone_rate_sps.value() * ale_bits_per_symbol, "A.5.1.3: 375 b/s is 125 tones/s x 3 bits per tone");
static_assert(ale_tone_period_ms * ale_tone_rate_sps.value() == 1000U, "A.5.1.3: 8 ms per tone at 125 tones/s");
static_assert(ale_samples_per_symbol * ale_tone_rate_sps.value() == ale_audio_sample_rate_hz.hertz(), "384 samples per symbol is exact at 48 kHz - no fractional symbol timing");
static_assert(ale_highest_tone_hz == ale_lowest_tone_hz + ((ale_tone_count - 1U) * ale_tone_spacing_hz), "A.5.1.2: eight tones 750..2500 Hz in 250 Hz steps");
static_assert(detail::ale_tone_set_is_complete(), "A.5.1.2: each of the eight tones is used exactly once");
static_assert(detail::ale_tone_map_is_gray(), "A.5.1.2: the tone->tribit map is a Gray code in frequency order");
static_assert(detail::ale_tones_close_whole_cycles(), "A.5.1.2: every tone closes whole cycles per symbol, so symbol starts are phase continuous at a maximum");
static_assert(ale_coded_bit_count == 2U * ale_golay_codeword_bits, "A.5.2.2.3: two interleaved Golay codewords");
static_assert(ale_frame_bit_count == ale_coded_bit_count + 1U, "A.5.2.2.3: the S49 stuff bit");
static_assert(ale_redundancy * ale_frame_bit_count == ale_symbols_per_word * ale_bits_per_symbol, "A.5.2.2.4: 3 x 49 bits is an integral 49 tribits");
static_assert(ale_symbols_per_word * ale_tone_period_ms == ale_redundant_word_ms, "A.5.1.3: Trw = 49 symbols = 392 ms");
static_assert(ale_leading_redundant_word_ms == 2U * ale_redundant_word_ms, "A.5.1.3: Tlrw = 2 x Trw");
static_assert(ale_detect_redundant_word_ms == 2U * ale_redundant_word_ms, "Table A-XV: Tdrw = Trw + spare Trw");
static_assert(ale_word_thirds_of_symbol == ale_frame_bit_count, "A.5.1.3: Tw = 16-1/3 symbols = one 49-bit frame");

// Tt = 8 x Tw = 8 x 49/3 symbols x 8 ms = 3136/3 ms. The rounding must go UP.
static_assert((ale_tune_time_ms * 3U) >= (8U * ale_word_thirds_of_symbol * ale_tone_period_ms), "A.5.1.3: Tt = 8 x Tw, rounded up to a whole millisecond");
static_assert((ale_tune_time_ms - 1U) * 3U < (8U * ale_word_thirds_of_symbol * ale_tone_period_ms), "A.5.1.3: Tt is rounded up by less than a whole millisecond");
static_assert(ale_maximum_call_ms == 12U * ale_redundant_word_ms, "A.5.1.3: Tc = 12 redundant words");

} // namespace modem::m141
