// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// message_end_tests - where a decoded burst's message ends (modem/m110a/message_end.hpp).
// -----------------------------------------------------------------------------
// The bursts are framed by the core's own transmitter step
// (append_body_eom_and_flush: payload, EOM word, zeros to the block end), then
// damaged the way a decode is: bits flipped in the EOM word, in the flush, or a
// whole decode replaced by coin flips.
// =============================================================================

#include "modem/m110a/message_end.hpp"

#include "modem/m110a/body_waveform.hpp"

#include <catch2/catch_test_macros.hpp>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace
{

using modem::m110a::body_eom_bits;
using modem::m110a::body_flush_bits;
using modem::m110a::find_tolerant_message_end;

constexpr std::size_t short_block_bits = 360U; // 600 bps, short interleaver
constexpr std::size_t long_block_bits = 2880U; // 600 bps, long interleaver

// Deterministic coin flips (xorshift32), so a failure reproduces.
std::vector<std::uint8_t> coin_flips(std::size_t count, std::uint32_t seed)
{
    std::vector<std::uint8_t> bits(count);
    auto state = seed;
    for (auto& bit : bits)
    {
        state ^= state << 13U;
        state ^= state >> 17U;
        state ^= state << 5U;
        bit = static_cast<std::uint8_t>(state & 1U);
    }
    return bits;
}

// The payload framed as the transmitter sends it: the EOM word, then zeros to
// the end of the block holding the last coder flush bit.
std::vector<std::uint8_t> framed(const std::vector<std::uint8_t>& payload, std::size_t block_bits)
{
    std::vector<std::uint8_t> bits(payload.size() + body_eom_bits + body_flush_bits + block_bits);
    const auto written = modem::m110a::append_body_eom_and_flush(payload, block_bits, bits);
    REQUIRE(written.has_value());
    bits.resize(written.value());
    return bits;
}

void flip(std::vector<std::uint8_t>& bits, std::size_t first, std::size_t count)
{
    for (std::size_t bit = first; bit < first + count; ++bit)
    {
        bits[bit] ^= 1U;
    }
}

} // namespace

TEST_CASE("An exact EOM and its flush end the message where the EOM starts", "[message_end]")
{
    const auto payload = coin_flips(4096U, 1U);
    const auto bits = framed(payload, long_block_bits);
    REQUIRE(bits.size() == 2U * long_block_bits);

    const auto end = find_tolerant_message_end(bits, long_block_bits);
    REQUIRE(end.has_value());
    CHECK(end->eom_bit == payload.size());
    CHECK(end->eom_errors == 0U);
    CHECK(end->flush_ones == 0U);
    CHECK(end->flush_bits == bits.size() - payload.size() - body_eom_bits);
}

TEST_CASE("An EOM word with up to six wrong bits ends the message at its start", "[message_end]")
{
    for (std::size_t offset = 0U; offset + 6U <= body_eom_bits; offset += 2U)
    {
        const auto payload = coin_flips(4096U, static_cast<std::uint32_t>(2U + offset));
        auto bits = framed(payload, offset % 4U == 0U ? short_block_bits : long_block_bits);
        flip(bits, payload.size() + offset, 6U);
        const auto end = find_tolerant_message_end(bits, offset % 4U == 0U ? short_block_bits : long_block_bits);
        REQUIRE(end.has_value());
        CHECK(end->eom_bit == payload.size());
        CHECK(end->eom_errors == 6U);
    }
}

TEST_CASE("A word damaged further ends the message within four octets or not at all", "[message_end]")
{
    // From about seven wrong bits the word can match a shift of itself as well as
    // its own position; a start before it reads its tail and the zero fill after
    // it as a flush. Neither may move the end by more than the word's length.
    // Past eight wrong bits the end is found only beside a start that qualifies.
    for (std::uint32_t seed = 70U; seed < 130U; ++seed)
    {
        const auto block_bits = seed % 2U == 0U ? short_block_bits : long_block_bits;
        const auto payload = coin_flips(4096U, seed);
        auto bits = framed(payload, block_bits);
        const auto wrong = 7U + seed % 6U; // seven to twelve wrong bits
        flip(bits, payload.size() + seed % 20U, wrong);
        const auto end = find_tolerant_message_end(bits, block_bits);
        if (wrong <= modem::m110a::tolerant_eom_maximum_errors)
        {
            REQUIRE(end.has_value());
        }
        if (end)
        {
            CHECK(end->eom_bit + body_eom_bits > payload.size());
            CHECK(end->eom_bit < payload.size() + body_eom_bits);
        }
    }
}

TEST_CASE("A long zero fill read with errors does not move the end", "[message_end]")
{
    // A start inside the fill reads zeros with a few errors as its word: four of
    // them on the word's ones bring it within twelve bits of the EOM, but not
    // within eight, and the end stays where the word starts.
    for (std::uint32_t seed = 200U; seed < 230U; ++seed)
    {
        const auto payload = coin_flips(4096U, seed);
        auto bits = framed(payload, long_block_bits);
        const auto noise = coin_flips(bits.size(), seed + 1000U);
        const auto chance = coin_flips(bits.size(), seed + 2000U);
        for (auto bit = payload.size() + body_eom_bits; bit + 5U < bits.size(); ++bit)
        {
            // about one bit in 32 wrong: five coin flips all ones
            bits[bit] ^= static_cast<std::uint8_t>(noise[bit] & chance[bit] & noise[bit + 1U] & chance[bit + 1U] & noise[bit + 2U]);
        }
        const auto end = find_tolerant_message_end(bits, long_block_bits);
        REQUIRE(end.has_value());
        CHECK(end->eom_bit == payload.size());
    }
}

TEST_CASE("The flush must read as zeros to the end of its block", "[message_end]")
{
    const auto payload = coin_flips(1000U, 3U);
    auto bits = framed(payload, short_block_bits);
    flip(bits, payload.size(), 2U); // the EOM word took two errors
    const auto flush_first = payload.size() + body_eom_bits;
    const auto flush_bits = bits.size() - flush_first;

    // A sixth of the flush and fill wrong still reads as zeros.
    for (std::size_t bit = flush_first; bit < bits.size(); bit += 6U)
    {
        bits[bit] = 1U;
    }
    const auto end = find_tolerant_message_end(bits, short_block_bits);
    REQUIRE(end.has_value());
    CHECK(end->eom_bit == payload.size());
    CHECK(end->flush_bits == flush_bits);

    // A quarter does not.
    for (std::size_t bit = flush_first; bit < bits.size(); bit += 4U)
    {
        bits[bit] = 1U;
    }
    CHECK(!find_tolerant_message_end(bits, short_block_bits).has_value());
}

TEST_CASE("A look-alike earlier in the payload never cuts the message short", "[message_end]")
{
    // The payload's first block ends in the EOM word (three bits wrong) followed by
    // zeros to the block end, as a decode's look-alike would; the message goes on.
    auto payload = coin_flips(2U * short_block_bits + 100U, 4U);
    std::vector<std::uint8_t> look_alike(short_block_bits);
    const auto lead = short_block_bits - body_eom_bits - body_flush_bits;
    REQUIRE(modem::m110a::append_body_eom_and_flush(std::vector<std::uint8_t>(lead, 0U), short_block_bits, look_alike).has_value());
    flip(look_alike, lead, 3U);
    std::copy(look_alike.begin() + static_cast<std::ptrdiff_t>(lead), look_alike.end(), payload.begin() + static_cast<std::ptrdiff_t>(lead));
    auto bits = framed(payload, short_block_bits);
    flip(bits, payload.size() + 4U, 5U); // the true EOM took five errors

    const auto end = find_tolerant_message_end(bits, short_block_bits);
    REQUIRE(end.has_value());
    CHECK(end->eom_bit == payload.size());
    CHECK(end->eom_errors == 5U);
}

TEST_CASE("A decode of coin flips holds no message end", "[message_end]")
{
    for (std::uint32_t seed = 10U; seed < 20U; ++seed)
    {
        const auto bits = coin_flips(2U * long_block_bits, seed);
        CHECK(!find_tolerant_message_end(bits, long_block_bits).has_value());
    }
}

TEST_CASE("A run of zeros in the payload is not an EOM", "[message_end]")
{
    // Zeros cannot read as the EOM word (16 of its 32 bits are ones), so a payload
    // of zeros to the end of its blocks has no end until the transmitter's EOM.
    const std::vector<std::uint8_t> zeros(3U * short_block_bits, 0U);
    CHECK(!find_tolerant_message_end(zeros, short_block_bits).has_value());

    auto bits = framed(zeros, short_block_bits);
    flip(bits, zeros.size() + 31U, 1U);
    const auto end = find_tolerant_message_end(bits, short_block_bits);
    REQUIRE(end.has_value());
    CHECK(end->eom_bit == zeros.size());
}

TEST_CASE("The EOM word shifted against the bits around it does not move the end", "[message_end]")
{
    // Three bits on, against the zeros after it, the word differs from the EOM in
    // only seven bits; seventeen bits back it matches its own last fifteen bits.
    // The end stays where the word starts.
    for (std::uint32_t seed = 30U; seed < 60U; ++seed)
    {
        const auto payload = coin_flips(800U + seed, seed);
        auto bits = framed(payload, short_block_bits);
        flip(bits, payload.size() + (seed % 32U), 1U + seed % 4U); // one to four errors in the word
        const auto end = find_tolerant_message_end(bits, short_block_bits);
        REQUIRE(end.has_value());
        CHECK(end->eom_bit == payload.size());
    }
}

TEST_CASE("A flush cut short of its block end cannot be judged", "[message_end]")
{
    const auto payload = coin_flips(500U, 5U);
    auto bits = framed(payload, short_block_bits);
    flip(bits, payload.size(), 1U);
    REQUIRE(find_tolerant_message_end(bits, short_block_bits).has_value());

    bits.resize(bits.size() - 1U);
    CHECK(!find_tolerant_message_end(bits, short_block_bits).has_value());
    CHECK(!find_tolerant_message_end(bits, 0U).has_value());
}

TEST_CASE("The flush after an exact EOM reads as zeros over at least a quarter of it", "[message_end]")
{
    std::vector<std::uint8_t> bits(body_flush_bits, 0U);
    CHECK(modem::m110a::flush_follows(bits, 0U));
    CHECK(modem::m110a::flush_follows(bits, body_flush_bits - body_flush_bits / 4U));
    CHECK(!modem::m110a::flush_follows(bits, body_flush_bits - body_flush_bits / 4U + 1U));

    // 24 ones in 144 read as zeros, 29 (over a fifth) do not.
    for (std::size_t bit = 0U; bit < body_flush_bits; bit += 6U)
    {
        bits[bit] = 1U;
    }
    CHECK(modem::m110a::flush_follows(bits, 0U));
    for (std::size_t bit = 1U; bit < 6U; ++bit)
    {
        bits[bit] = 1U;
    }
    CHECK(!modem::m110a::flush_follows(bits, 0U));
}
