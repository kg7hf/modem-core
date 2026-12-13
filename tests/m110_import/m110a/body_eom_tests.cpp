// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// body_eom_tests - the EOM search and the LSB-first payload packing
// (modem/m110a/body_waveform.hpp), ported to Catch2 from the portable suite's
// phase 6 group with step 2c (the 20% rule's one-suite port).
// =============================================================================
//: the EOM search and the LSB-first payload packing every m110_rx_decode
// verdict used (its find_eom / extract_payload) live in the core for the burst decoder
// and the application. The search reports the earliest best match of the MSB-first EOM
// word and stops at an exact one; the payload extent under a tolerance is the bits
// before an accepted EOM or every bit without one; the packing is the DTE byte order
// (first decoded bit = bit 0 of the octet) and refuses octets the bits do not cover.
// =============================================================================

#include "modem/common/bits.hpp"
#include "modem/common/status.hpp"
#include "modem/m110a/body_waveform.hpp"
#include "tests/m110_import/support/impairments.hpp"

#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

using ::modem::common::low_bits;
using ::modem::common::StatusCode;
using ::modem::m110a::append_body_eom_and_flush;
using ::modem::m110a::body_eom_bits;
using ::modem::m110a::body_eom_errors_at;
using ::modem::m110a::body_eom_word;
using ::modem::m110a::body_flush_bits;
using ::modem::m110a::body_payload_bits;
using ::modem::m110a::find_body_eom;
using ::modem::m110a::pack_body_payload;
using ::modem_test::DeterministicRng;

namespace
{

constexpr std::size_t payload_bits = 200U;
constexpr std::size_t block_information_bits = 360U;
constexpr std::uint64_t payload_seed = 0xE0E0E0ULL;

struct FramedPayload
{
    std::array<std::uint8_t, 720U> payload{};
    std::array<std::uint8_t, 720U> framed{};
    std::size_t framed_bits{};

    [[nodiscard]] std::span<const std::uint8_t> bits() const { return std::span<const std::uint8_t>{payload}.first(payload_bits); }
    [[nodiscard]] std::span<const std::uint8_t> stream() const { return std::span<const std::uint8_t>{framed}.first(framed_bits); }
};

// Two hundred random payload bits, framed with the EOM and the flush as the transmitter frames them.
[[nodiscard]] FramedPayload frame_random_payload()
{
    FramedPayload made{};
    DeterministicRng rng{payload_seed};
    for (auto& bit : made.payload)
    {
        bit = low_bits<1>(rng.next_u64());
    }
    const auto framed = append_body_eom_and_flush(made.bits(), block_information_bits, made.framed);
    REQUIRE(framed.error().is_ok());
    REQUIRE(framed.value() >= payload_bits + body_eom_bits + body_flush_bits);
    REQUIRE(framed.value() <= made.framed.size());
    made.framed_bits = framed.value();
    return made;
}

} // namespace

TEST_CASE("The transmitter's framing is the word the EOM search looks for", "[body_eom]")
{
    const auto made = frame_random_payload();
    const auto stream = made.stream();
    CHECK(body_eom_errors_at(stream, payload_bits) == 0U);
    CHECK(body_eom_errors_at(stream, stream.size() - body_eom_bits + 1U) == body_eom_bits + 1U);
    const auto match = find_body_eom(stream);
    CHECK(match.first_bit == payload_bits);
    CHECK(match.bit_errors == 0U);
    CHECK(body_payload_bits(stream, match, 0U) == payload_bits);
}

TEST_CASE("Two corrupted EOM bits are still the best match, within a tolerance of two and outside one", "[body_eom]")
{
    auto made = frame_random_payload();
    made.framed[payload_bits + 5U] ^= 1U;
    made.framed[payload_bits + 20U] ^= 1U;
    const auto stream = made.stream();
    const auto match = find_body_eom(stream);
    CHECK(match.first_bit == payload_bits);
    CHECK(match.bit_errors == 2U);
    CHECK(body_payload_bits(stream, match, 2U) == payload_bits);
    CHECK(body_payload_bits(stream, match, 1U) == stream.size());
}

TEST_CASE("The search reports the earliest of the smallest distance, and an exact match wins over an earlier near one", "[body_eom]")
{
    const auto made = frame_random_payload();
    const auto stream = made.stream();
    // A one-error copy of the word framed 100 bits before the exact one is reported only
    // once the exact one is corrupted.
    std::array<std::uint8_t, 720U> twice{};
    for (std::size_t index = 0U; index < stream.size(); ++index)
    {
        twice[index] = stream[index];
    }
    for (std::size_t bit = 0U; bit < body_eom_bits; ++bit)
    {
        twice[100U + bit] = low_bits<1>(body_eom_word >> (body_eom_bits - bit - 1U));
    }
    twice[100U + 7U] ^= 1U;
    const auto twice_stream = std::span<const std::uint8_t>{twice}.first(stream.size());
    auto match = find_body_eom(twice_stream);
    CHECK(match.first_bit == payload_bits);
    CHECK(match.bit_errors == 0U);
    twice[payload_bits + 3U] ^= 1U;
    match = find_body_eom(twice_stream);
    CHECK(match.first_bit == 100U);
    CHECK(match.bit_errors == 1U);
}

TEST_CASE("A stream too short for one window has no match, and the extent is everything", "[body_eom]")
{
    const auto made = frame_random_payload();
    const auto stream = made.stream().first(body_eom_bits - 1U);
    const auto match = find_body_eom(stream);
    CHECK(match.first_bit == body_eom_bits - 1U);
    CHECK(match.bit_errors == body_eom_bits + 1U);
    CHECK(body_payload_bits(stream, match, 2U) == body_eom_bits - 1U);
}

TEST_CASE("The payload packs LSB first, at an offset, and refuses octets the bits do not cover", "[body_eom]")
{
    const auto made = frame_random_payload();
    const auto bits = made.bits();
    std::array<std::uint8_t, 90U> octets{};
    REQUIRE(pack_body_payload(bits, 0U, std::span<std::uint8_t>{octets}.first(payload_bits / 8U)).is_ok());
    std::size_t mismatches{};
    for (std::size_t index = 0U; index < payload_bits / 8U; ++index)
    {
        unsigned expected{};
        for (std::size_t bit = 0U; bit < 8U; ++bit)
        {
            expected |= (made.payload[index * 8U + bit] & 1U) << bit;
        }
        mismatches += octets[index] == expected ? 0U : 1U;
    }
    CHECK(mismatches == 0U);

    std::array<std::uint8_t, 2U> tail{};
    REQUIRE(pack_body_payload(bits, 23U, tail).is_ok());
    CHECK(tail[0] == octets[23]);
    CHECK(tail[1] == octets[24]);
    CHECK(pack_body_payload(bits, 24U, tail).code == StatusCode::buffer_too_small);
    CHECK(pack_body_payload(bits, 26U, std::span<std::uint8_t>{tail}.first(0U)).code == StatusCode::buffer_too_small);
    CHECK(pack_body_payload(bits, 25U, std::span<std::uint8_t>{tail}.first(0U)).is_ok());

    const std::array<std::uint8_t, 8U> one_then_zero{1U, 0U, 0U, 0U, 0U, 0U, 0U, 0U};
    const std::array<std::uint8_t, 8U> zero_then_one{0U, 0U, 0U, 0U, 0U, 0U, 0U, 1U};
    REQUIRE(pack_body_payload(one_then_zero, 0U, std::span<std::uint8_t>{tail}.first(1U)).is_ok());
    CHECK(tail[0] == 0x01U);
    REQUIRE(pack_body_payload(zero_then_one, 0U, std::span<std::uint8_t>{tail}.first(1U)).is_ok());
    CHECK(tail[0] == 0x80U);
}
