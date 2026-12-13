// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#include "modem/m141/lp/linking_protection.hpp"

#include "modem/m141/words/ale_frame.hpp"

#include <array>

// =============================================================================
// linking_protection.cpp - Appendix B seed and word-number framing
// =============================================================================
// The cipher (halfloop.cpp) is the scrambler; this file is the LP control module's job of
// building the seed (figure B-3) and sequencing word numbers (B.5.3.1) so each word is
// encrypted differently. Two protocol steps that belong ABOVE a per-word helper are left to
// the caller and noted here: the scanning-call w=0/w=1 alternation (B.5.3.1.a) and the
// receiver's search over the current/adjacent PIs and w=0/1 - six or eight seed combinations -
// to acquire word sync (B.5.3.2). Both are driven by the ALE protocol phase, not by the seed
// arithmetic, so they live with the link state machine when LP is wired into the word path.
// =============================================================================

namespace modem::m141
{
namespace
{

// Days in a month, indexed 1..12. February is given 29 so a day count is never rejected; the
// exact leap-year rule needs a year, which the seed does not carry (a higher-layer concern, and
// a midnight date rollover inside a seconds-long transmission is a corner of a corner).
[[nodiscard]] constexpr std::uint32_t days_in_month(std::uint32_t month) noexcept
{
    constexpr std::array<std::uint32_t, 13> table{0U, 31U, 29U, 31U, 30U, 31U, 30U, 31U, 31U, 30U, 31U, 30U, 31U};
    return (month >= 1U && month <= 12U) ? table[month] : 31U;
}

// Advance the date by one day (B.5.3: at midnight the date and month fields are updated).
constexpr void advance_date(Ale2GLpSeedFields& fields) noexcept
{
    if (fields.day < days_in_month(fields.month))
    {
        ++fields.day;
        return;
    }

    fields.day = 1U;
    fields.month = (fields.month % 12U) + 1U;
}

// Advance the TOD (coarse/fine time) by one PI, rolling fine into coarse and coarse into the date.
constexpr void advance_tod(Ale2GLpSeedFields& fields, std::uint8_t pi_seconds) noexcept
{
    if (pi_seconds == 60U)
    {
        // A 60 s PI counts whole minutes; fine time stays all ones (B.5.3).
        fields.coarse_minutes = (fields.coarse_minutes + 1U) % 1440U;
        fields.fine_seconds = ale_lp_fine_time_unknown;

        if (fields.coarse_minutes == 0U)
        {
            advance_date(fields);
        }

        return;
    }

    if (pi_seconds == 0U)
    {
        return;
    }

    std::uint32_t fine = fields.fine_seconds + pi_seconds;

    if (fine >= 60U) // fine time is modulo 60; a rollover bumps coarse time (B.5.3)
    {
        fine -= 60U;
        fields.coarse_minutes = (fields.coarse_minutes + 1U) % 1440U;

        if (fields.coarse_minutes == 0U)
        {
            advance_date(fields);
        }
    }

    fields.fine_seconds = fine;
}

// Retreat the date by one day (the inverse of advance_date), for the receiver's N-1 PI hypothesis.
constexpr void retreat_date(Ale2GLpSeedFields& fields) noexcept
{
    if (fields.day > 1U)
    {
        --fields.day;
        return;
    }

    fields.month = (fields.month <= 1U) ? 12U : (fields.month - 1U);
    fields.day = days_in_month(fields.month);
}

// Retreat the TOD by one PI, the inverse of advance_tod - the "past" adjacent seed (B.5.3.2).
constexpr void retreat_tod(Ale2GLpSeedFields& fields, std::uint8_t pi_seconds) noexcept
{
    if (pi_seconds == 0U)
    {
        return;
    }

    if (pi_seconds == 60U)
    {
        // Whole minutes; fine time stays all ones (B.5.3).
        if (fields.coarse_minutes == 0U)
        {
            retreat_date(fields);
        }

        fields.coarse_minutes = (fields.coarse_minutes + 1439U) % 1440U;
        fields.fine_seconds = ale_lp_fine_time_unknown;
        return;
    }

    if (fields.fine_seconds >= pi_seconds)
    {
        fields.fine_seconds -= pi_seconds;
        return;
    }

    // Underflow: borrow a minute (60 s) from coarse time, retreating the date at midnight.
    if (fields.coarse_minutes == 0U)
    {
        retreat_date(fields);
    }

    fields.coarse_minutes = (fields.coarse_minutes + 1439U) % 1440U;
    fields.fine_seconds = (fields.fine_seconds + 60U) - pi_seconds;
}

// One PI step of the TOD, forward (+1) or back (-1), returned as a fresh copy.
[[nodiscard]] constexpr Ale2GLpSeedFields tod_stepped(const Ale2GLpSeedFields& base, std::uint8_t pi_seconds, int direction) noexcept
{
    Ale2GLpSeedFields stepped = base;

    if (direction > 0)
    {
        advance_tod(stepped, pi_seconds);
    }
    else if (direction < 0)
    {
        retreat_tod(stepped, pi_seconds);
    }

    return stepped;
}

} // namespace

Ale2GHalfloopSeed ale_lp_build_seed(const Ale2GLpSeedFields& fields) noexcept
{
    const std::uint64_t date = ((fields.month & 0x0FU) << 5U) | (fields.day & 0x1FU); // 9 bits
    const std::uint64_t coarse = fields.coarse_minutes & 0x07FFU;                     // 11 bits
    const std::uint64_t fine = fields.fine_seconds & 0x3FU;                           // 6 bits
    const std::uint64_t word = fields.word & 0xFFU;                                   // 8 bits

    // Frequency: seven binary-coded-decimal digits in units of 100 Hz, most-significant digit
    // (100 MHz) first (figure B-3, field d).
    std::uint32_t units = fields.frequency_hz / 100U;
    std::uint64_t frequency = 0U;

    for (std::uint32_t digit = 0U; digit < 7U; ++digit)
    {
        frequency |= (units % 10U) << (4U * digit); // at most 9 << 24: fits the 32-bit digit arithmetic
        units /= 10U;
    }

    // Fields packed most-significant-bit first (bit 1 = MSB): Date[1-9], Coarse[10-20],
    // Fine[21-26], Word[27-34], zero[35-36], Frequency[37-64].
    const std::uint64_t seed = (date << 55U) | (coarse << 44U) | (fine << 38U) | (word << 30U) | frequency;

    Ale2GHalfloopSeed bytes{};

    for (std::size_t index = 0U; index < ale_halfloop_seed_bytes; ++index)
    {
        bytes[index] = (seed >> (56U - (8U * index))) & 0xFFU;
    }

    return bytes;
}

std::uint32_t ale_lp_protect_word(std::uint32_t word24, const Ale2GHalfloopKey& key, const Ale2GLpSeedFields& fields) noexcept
{
    return ale_halfloop24_encrypt(word24, key, ale_lp_build_seed(fields));
}

std::uint32_t ale_lp_unprotect_word(std::uint32_t word24, const Ale2GHalfloopKey& key, const Ale2GLpSeedFields& fields) noexcept
{
    return ale_halfloop24_decrypt(word24, key, ale_lp_build_seed(fields));
}

void ale_lp_advance_word(Ale2GLpSeedFields& fields, std::uint8_t pi_seconds, std::uint8_t wmax) noexcept
{
    if (fields.word < wmax)
    {
        ++fields.word;
        return;
    }

    // Past wmax: the TOD advances by one PI and the word number resets (B.5.3.1.c).
    fields.word = 0U;
    advance_tod(fields, pi_seconds);
}

namespace
{

// The single walk shared by protect and unprotect so the two can never diverge: sequence the
// per-word seed across a transmission (B.5.3.1) and transform each word in place. `encrypt`
// selects protect vs unprotect - the sequencing is identical, only the cipher direction differs.
// The unclassified application level (AL-1, PI = 60 s) requires the fine-time field to be all ones
// regardless of the caller's time quality (B.5.2.3 / B.5.3); force it so a spec-compliant AL-1 peer
// builds the same seed. AL-2 (2 s PI) carries the real fine time.
[[nodiscard]] constexpr Ale2GLpSeedFields unclassified_clamped(const Ale2GLpSeedFields& base, std::uint8_t pi_seconds) noexcept
{
    Ale2GLpSeedFields clamped = base;

    if (pi_seconds == 60U)
    {
        clamped.fine_seconds = ale_lp_fine_time_unknown;
    }

    return clamped;
}

void lp_walk(std::span<std::uint32_t> words, const Ale2GHalfloopKey& key, const Ale2GLpSeedFields& base, std::uint8_t pi_seconds, std::size_t tsc_words, bool encrypt) noexcept
{
    const std::uint8_t wmax = ale_lp_wmax(pi_seconds);
    const std::size_t tsc = (tsc_words < words.size()) ? tsc_words : words.size();
    const Ale2GLpSeedFields effective = unclassified_clamped(base, pi_seconds);

    std::size_t index = 0U;

    // Scanning call / sounding (B.5.3.1.a): alternate w = 0 / w = 1, base TOD held, ending on
    // w = 1. Start at w = 1 when tsc is odd so the last Tsc word is w = 1.
    std::uint32_t w = (tsc % 2U == 1U) ? 1U : 0U;

    for (; index < tsc; ++index)
    {
        Ale2GLpSeedFields fields = effective;
        fields.word = w;
        words[index] = encrypt ? ale_lp_protect_word(words[index], key, fields) : ale_lp_unprotect_word(words[index], key, fields);
        w ^= 1U;
    }

    // Leading call, message and conclusion (B.5.3.1.b-d): w = 0, 1, ... wmax from the base TOD,
    // then the TOD advances and w resets.
    Ale2GLpSeedFields body = effective;
    body.word = 0U;

    for (; index < words.size(); ++index)
    {
        words[index] = encrypt ? ale_lp_protect_word(words[index], key, body) : ale_lp_unprotect_word(words[index], key, body);
        ale_lp_advance_word(body, pi_seconds, wmax);
    }
}

} // namespace

void ale_lp_protect_words(std::span<std::uint32_t> words, const Ale2GHalfloopKey& key, const Ale2GLpSeedFields& fields, std::uint8_t pi_seconds, std::size_t tsc_words) noexcept
{
    lp_walk(words, key, fields, pi_seconds, tsc_words, true);
}

void ale_lp_unprotect_words(std::span<std::uint32_t> words, const Ale2GHalfloopKey& key, const Ale2GLpSeedFields& fields, std::uint8_t pi_seconds, std::size_t tsc_words) noexcept
{
    lp_walk(words, key, fields, pi_seconds, tsc_words, false);
}

void ale_lp_protect_frame(Ale2GFrame& frame, const Ale2GHalfloopKey& key, const Ale2GLpSeedFields& fields, std::uint8_t pi_seconds, std::size_t tsc_words) noexcept
{
    ale_lp_protect_words(frame.mutable_words(), key, fields, pi_seconds, tsc_words);
}

void ale_lp_unprotect_frame(Ale2GFrame& frame, const Ale2GHalfloopKey& key, const Ale2GLpSeedFields& fields, std::uint8_t pi_seconds, std::size_t tsc_words) noexcept
{
    ale_lp_unprotect_words(frame.mutable_words(), key, fields, pi_seconds, tsc_words);
}

std::size_t ale_lp_acquisition_seeds(const Ale2GLpSeedFields& base, std::uint8_t pi_seconds, bool accept_coarse_time, std::span<Ale2GLpSeedFields> out) noexcept
{
    // AL-1 (60 s PI) fixes the fine-time field all-ones (B.5.3), so the receiver's TOD hypotheses do
    // too - otherwise it would build seeds a spec-compliant AL-1 transmitter never used.
    const Ale2GLpSeedFields anchor = unclassified_clamped(base, pi_seconds);

    // Three adjacent TODs (current, past, future), each with w = 0 and w = 1 (B.5.3.2).
    const std::array<Ale2GLpSeedFields, 3> tods{anchor, tod_stepped(anchor, pi_seconds, -1), tod_stepped(anchor, pi_seconds, +1)};

    std::size_t count = 0U;

    for (const Ale2GLpSeedFields& tod : tods)
    {
        for (std::uint32_t word = 0U; word <= 1U; ++word)
        {
            if (count >= out.size())
            {
                return count;
            }

            Ale2GLpSeedFields seed = tod;
            seed.word = word;
            out[count] = seed;
            ++count;
        }
    }

    // A station accepting coarse-time requests also tries the coarse-only TOD (fine time all ones),
    // w = 0/1 - eight seeds total (B.5.3.2 / B.5.5.2.2).
    if (accept_coarse_time)
    {
        for (std::uint32_t word = 0U; word <= 1U; ++word)
        {
            if (count >= out.size())
            {
                return count;
            }

            Ale2GLpSeedFields seed = base;
            seed.fine_seconds = ale_lp_fine_time_unknown;
            seed.word = word;
            out[count] = seed;
            ++count;
        }
    }

    return count;
}

std::size_t ale_lp_successors(const Ale2GLpHypothesis& state, std::uint8_t pi_seconds, std::span<Ale2GLpHypothesis> out) noexcept
{
    const std::uint8_t wmax = ale_lp_wmax(pi_seconds);
    std::size_t count = 0U;

    const auto emit = [&](const Ale2GLpSeedFields& fields, std::uint32_t word, Ale2GLpPhase phase) noexcept
    {
        if (count >= out.size())
        {
            return;
        }

        Ale2GLpHypothesis next{};
        next.fields = fields;
        next.fields.word = word;
        next.phase = phase;
        out[count] = next;
        ++count;
    };

    switch (state.phase)
    {
    case Ale2GLpPhase::scanning_call:
        if (state.fields.word == 0U)
        {
            // Tsc N/0 -> N/1 (the alternation holds the TOD).
            emit(state.fields, 1U, Ale2GLpPhase::scanning_call);
        }
        else
        {
            // Tsc N/1 -> N/0 or (N+1)/0 (still scanning), or N/2 crossing into the leading call.
            emit(state.fields, 0U, Ale2GLpPhase::scanning_call);
            emit(tod_stepped(state.fields, pi_seconds, +1), 0U, Ale2GLpPhase::scanning_call);
            emit(state.fields, 2U, Ale2GLpPhase::leading_call);
        }

        return count;

    case Ale2GLpPhase::leading_call:
        if (state.fields.word < wmax)
        {
            emit(state.fields, state.fields.word + 1U, Ale2GLpPhase::leading_call);
        }
        else
        {
            // Past wmax the TOD advances by one PI and w resets (B.5.3.1.c).
            emit(tod_stepped(state.fields, pi_seconds, +1), 0U, Ale2GLpPhase::leading_call);
        }

        return count;
    }

    return count;
}

} // namespace modem::m141
