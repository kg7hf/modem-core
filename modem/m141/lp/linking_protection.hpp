// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

#include "modem/m141/lp/halfloop.hpp"
#include "modem/m141/words/ale_address.hpp"
#include "modem/m141/words/ale_word.hpp"

#include <cstddef>
#include <cstdint>
#include <span>

// =============================================================================
// linking_protection.hpp - 2G ALE linking-protection framing (MIL-STD-188-141D Appendix B)
// =============================================================================
// Appendix B is the framing around the LP cipher (halfloop.hpp): it says WHICH words are
// protected, and HOW the 64-bit seed is derived from time, frequency and a per-word count so
// that every word is encrypted differently and playback is defeated. The cipher itself is the
// scrambler; this module builds its seed and sequences the word numbers.
//
// SEED (B.5.2.3, figure B-3): 64 bits, most-significant bit first -
//   bits  1- 9  Date      = Month (4) + Day (5)
//   bits 10-20  Coarse time = minutes since midnight (11 bits)   \  the "TOD" (bits 1-26),
//   bits 21-26  Fine time   = seconds, a multiple of the PI (6)  /  monotonically non-decreasing
//   bits 27-34  Word number w (8)
//   bits 35-36  zero (2)
//   bits 37-64  Frequency = seven BCD digits, 100 MHz down to 100 Hz (28)
// The standard's worked seed (8 May, 15:57:34, w=0, 1755 kHz) is 54 3B D8 80 00 01 75 50 -
// which is exactly the seed the HALFLOOP-24 example (halfloop.cpp) uses, so the two check each
// other. For the unclassified level the fine-time field is all ones (B.5.3).
//
// APPLICATION LEVELS (B.3.1 / B.4.1.1): AL-0 unprotected; AL-1 unclassified (60 s protection
// interval, coarse time only); AL-2 unclassified-enhanced (2 s PI); AL-3 / AL-4 use NSA
// algorithms and are out of scope here. The protection interval sets wmax - the number of word
// numbers before the TOD advances (B.5.3.1): 2 for a 1 s PI, 5 for 2 s, 153 for 60 s.
//
// WORD NUMBERING (B.5.3.1): a leading call or response starts at w = 0 with the current TOD and
// increments w for each word; after w = wmax the TOD advances by one PI and w resets to 0. (The
// scanning-call w = 0 / w = 1 alternation and the receiver's multi-seed search are higher-level
// protocol steps, noted in the .cpp.)
// =============================================================================

namespace modem::m141
{

class Ale2GFrame; // words/ale_frame.hpp - protected/unprotected in place by the frame overloads below.

// B.3.1 / B.4.1.1: the linking-protection application levels.
enum class Ale2GLpApplicationLevel : std::uint8_t
{
    al0_unprotected,          // no LP
    al1_unclassified,         // 60 s PI, coarse time only
    al2_unclassified_enhanced // 2 s PI
    // AL-3 / AL-4 use NSA-controlled algorithms and are not modelled here.
};

// The protection interval, in seconds, for an application level (B.4.1.1). AL-0 has none (0).
[[nodiscard]] constexpr std::uint8_t ale_lp_pi_seconds(Ale2GLpApplicationLevel level) noexcept
{
    switch (level)
    {
    case Ale2GLpApplicationLevel::al1_unclassified:
        return 60U;

    case Ale2GLpApplicationLevel::al2_unclassified_enhanced:
        return 2U;

    case Ale2GLpApplicationLevel::al0_unprotected:
        return 0U;
    }

    return 0U;
}

// wmax, the highest word number before the TOD advances (B.5.3.1.c): 2 for a 1 s PI, 5 for 2 s,
// 153 for 60 s. Any other PI (including 0) yields 0.
[[nodiscard]] constexpr std::uint8_t ale_lp_wmax(std::uint8_t pi_seconds) noexcept
{
    switch (pi_seconds)
    {
    case 1U:
        return 2U;

    case 2U:
        return 5U;

    case 60U:
        return 153U;

    default:
        return 0U;
    }
}

// The all-ones fine-time value (B.5.3): used for the unclassified level and whenever time is
// known no better than to the minute.
inline constexpr std::uint32_t ale_lp_fine_time_unknown = 0x3FU; // 6 bits

// The seed's fields (figure B-3), before packing. Held in one wide working type so the TOD
// arithmetic never narrows; ale_lp_build_seed masks each to its figure B-3 width on the wire.
struct Ale2GLpSeedFields
{
    std::uint32_t month{};          // 1..12 (4-bit field)
    std::uint32_t day{};            // 1..31 (5-bit field)
    std::uint32_t coarse_minutes{}; // minutes since midnight, 0..1439 (11-bit field)
    std::uint32_t fine_seconds{};   // 0..59 (a multiple of the PI), or ale_lp_fine_time_unknown (6-bit field)
    std::uint32_t word{};           // word number w, 0..255 (8-bit field)
    std::uint32_t frequency_hz{};   // transmit frequency; stored as seven BCD digits of 100 Hz units
};

// Pack the fields into the 64-bit seed of figure B-3, most-significant bit first.
[[nodiscard]] Ale2GHalfloopSeed ale_lp_build_seed(const Ale2GLpSeedFields& fields) noexcept;

// Protect / unprotect one 24-bit ALE word with HALFLOOP-24 (B.4.3 / B.4.4) using the seed built
// from `fields` and the 128-bit LP key. Unprotect inverts protect for the same key and fields.
[[nodiscard]] std::uint32_t ale_lp_protect_word(std::uint32_t word24, const Ale2GHalfloopKey& key, const Ale2GLpSeedFields& fields) noexcept;
[[nodiscard]] std::uint32_t ale_lp_unprotect_word(std::uint32_t word24, const Ale2GHalfloopKey& key, const Ale2GLpSeedFields& fields) noexcept;

// Advance the seed to the next word within a leading call or response (B.5.3.1.c): increment the
// word number, and when it passes `wmax` reset it to 0 and advance the TOD by `pi_seconds` (fine
// time rolling into coarse time, coarse rolling at midnight into the date). A PI of 60 s advances
// the coarse time by one minute and leaves fine time all-ones.
void ale_lp_advance_word(Ale2GLpSeedFields& fields, std::uint8_t pi_seconds, std::uint8_t wmax) noexcept;

// -----------------------------------------------------------------------------
// Whole-transmission protection (B.5.3.1): protect / unprotect every 24-bit word of a
// transmission in place, sequencing the seed across the frame so each word encrypts differently.
//
// `fields` supplies the base TOD (date, coarse time, fine time) and frequency; the word numbers
// are managed here and `fields.word` is ignored. `pi_seconds` is ale_lp_pi_seconds(level).
//
// `tsc_words` counts the leading SCANNING-CALL / sounding words (B.5.3.1.a): those alternate
// w = 0 / w = 1 with the base TOD held, ending on w = 1 (so they start at w = 1 when tsc_words is
// odd, else w = 0). The remaining words are the leading call, message and conclusion (B.5.3.1.b-d):
// they run w = 0, 1, ... wmax with the base TOD, and after wmax the TOD advances by one PI and w
// resets to 0 (exactly ale_lp_advance_word). For a reply / response, which has no scanning call,
// pass tsc_words = 0 (B.5.3.1.d).
//
// unprotect walks the identical sequence and inverts protect for the same key, fields, PI and
// tsc_words. TOD is held fixed through the scanning call (an interpretation for this pure slice:
// exactly correct at AL-1's 60 s PI and within one PI at AL-2's 2 s PI; the receiver's +/-1 PI
// search absorbs the boundary). The receiver's six/eight-seed acquisition search (B.5.3.2) is a
// separate, streaming-receiver slice and is not built here.
void ale_lp_protect_words(std::span<std::uint32_t> words, const Ale2GHalfloopKey& key, const Ale2GLpSeedFields& fields, std::uint8_t pi_seconds, std::size_t tsc_words) noexcept;
void ale_lp_unprotect_words(std::span<std::uint32_t> words, const Ale2GHalfloopKey& key, const Ale2GLpSeedFields& fields, std::uint8_t pi_seconds, std::size_t tsc_words) noexcept;

// Thin Ale2GFrame overloads: protect / unprotect the frame's words in place (see the span forms).
void ale_lp_protect_frame(Ale2GFrame& frame, const Ale2GHalfloopKey& key, const Ale2GLpSeedFields& fields, std::uint8_t pi_seconds, std::size_t tsc_words) noexcept;
void ale_lp_unprotect_frame(Ale2GFrame& frame, const Ale2GHalfloopKey& key, const Ale2GLpSeedFields& fields, std::uint8_t pi_seconds, std::size_t tsc_words) noexcept;

// -----------------------------------------------------------------------------
// Receiver-side seed search (B.5.3.2). The pieces below are the pure, stateless helpers the
// streaming LP receiver (lp/lp_receiver.hpp) composes; they carry no state so they stay testable
// in isolation. A protected receiver has no supplied word seed, so it must DECRYPT a candidate
// word under each of a small set of seed hypotheses and accept the one whose plaintext is a legal
// ALE word (B.4.4), then track the transmitter's word-number progression (figure B-4).
// -----------------------------------------------------------------------------

// Where in a transmission a word sits, for word-number tracking (B.5.3.1): the scanning call
// alternates w = 0/1 (Tsc); the leading call and body run w = 0..wmax (Tlc).
enum class Ale2GLpPhase : std::uint8_t
{
    scanning_call, // Tsc: w alternates 0/1, TOD held
    leading_call   // Tlc: w = 0..wmax, then TOD advances and w resets
};

// Whether a decrypted 24-bit word is a plausible ALE address/calling-cycle word (B.4.4/B.4.5): its
// three characters must all lie in the Basic-38 address alphabet. Under a wrong seed the 21-bit
// field is ~uniform, so all three landing in a 38-of-128 subset has probability ~0.026 - which,
// confirmed across two words, is the whole acquisition filter. (A message-section CMD widens the
// alphabet to ASCII-64; that is a later refinement once a CMD has opened the message section.)
[[nodiscard]] constexpr bool ale_lp_word_plausible(std::uint32_t word24) noexcept
{
    for (std::uint32_t index = 0U; index < ale_characters_per_word; ++index)
    {
        if (!ale_is_basic38(ale_word_character(word24, index)))
        {
            return false;
        }
    }

    return true;
}

// A tracked receiver hypothesis: a seed (TOD + word number w in `fields.word`) and the phase it is
// in. Figure B-4's node "N/w" is (fields TOD = N, fields.word = w).
struct Ale2GLpHypothesis
{
    Ale2GLpSeedFields fields{};
    Ale2GLpPhase phase{Ale2GLpPhase::scanning_call};
};

// The acquisition seed set (B.5.3.2): the current TOD and the adjacent (+/-1) PIs, each with
// w = 0 and w = 1 - six seeds. A station that answers coarse-time requests adds the coarse-only TOD
// (fine time all-ones) with w = 0/1 - eight. `base` supplies the TOD hypothesis and frequency;
// `out` must hold at least ale_lp_acquisition_capacity. Returns the seed count (6 or 8).
inline constexpr std::size_t ale_lp_acquisition_capacity = 8U;
[[nodiscard]] std::size_t ale_lp_acquisition_seeds(const Ale2GLpSeedFields& base, std::uint8_t pi_seconds, bool accept_coarse_time, std::span<Ale2GLpSeedFields> out) noexcept;

// The permissible successors of a synced hypothesis (figure B-4), so a tracked state narrows to its
// (<=3) legal next states instead of re-running the whole acquisition set. Tsc: (N,0)->(N,1);
// (N,1)->{(N,0),(N+1,0)} staying in Tsc, or (N,2) crossing into Tlc. Tlc: (N,w<wmax)->(N,w+1);
// (N,wmax)->(N+1,0). `out` must hold at least ale_lp_successor_capacity. Returns the successor count.
inline constexpr std::size_t ale_lp_successor_capacity = 3U;
[[nodiscard]] std::size_t ale_lp_successors(const Ale2GLpHypothesis& state, std::uint8_t pi_seconds, std::span<Ale2GLpHypothesis> out) noexcept;

} // namespace modem::m141
