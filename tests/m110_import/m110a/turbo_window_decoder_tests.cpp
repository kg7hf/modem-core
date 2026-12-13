// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// turbo_window_decoder_tests - interior-block streaming (modem/m110a/turbo_window_decoder.hpp):
// the window geometry, what of a window is payload, and the LSB-first octet packer.
// The window decode itself is proved end to end by the terminal's stored-card sets.
// =============================================================================

#include "modem/m110a/turbo_window_decoder.hpp"

#include "modem/m110a/body_waveform.hpp"

#include <catch2/catch_test_macros.hpp>

#include <cstddef>
#include <cstdint>
#include <vector>

using modem::m110a::body_eom_bits;
using modem::m110a::body_eom_word;
using modem::m110a::LsbOctetPacker;
using modem::m110a::next_window;
using modem::m110a::next_window_first;
using modem::m110a::window_back_guard;
using modem::m110a::window_emit_blocks;
using modem::m110a::window_emit_range;
using modem::m110a::window_front_guard;
using modem::m110a::WindowSpan;

namespace
{

constexpr std::size_t info = 100U; // information bits a block, for the range cases

std::vector<std::uint8_t> zeros(std::size_t bits)
{
    return std::vector<std::uint8_t>(bits, 0U);
}

// Writes the EOM word MSB-first at `at` (the transmitter's framing) with `errors` of its first bits flipped.
void write_eom(std::vector<std::uint8_t>& bits, std::size_t at, std::size_t errors)
{
    for (std::size_t i = 0U; i < body_eom_bits; ++i)
    {
        auto bit = static_cast<std::uint8_t>((body_eom_word >> (body_eom_bits - 1U - i)) & 1U);
        bits[at + i] = i < errors ? static_cast<std::uint8_t>(bit ^ 1U) : bit;
    }
}

} // namespace

TEST_CASE("window 0 starts at the preamble; later windows carry one block of run-in")
{
    const auto first = next_window(0U);
    CHECK(first.first == 0U);
    CHECK(first.emit_start == 0U);
    CHECK(first.emit_end == window_emit_blocks);
    CHECK(first.last == window_emit_blocks + window_back_guard);

    const auto second = next_window(first.emit_end);
    CHECK(second.first == first.emit_end - window_front_guard);
    CHECK(second.emit_start == first.emit_end);
    CHECK(second.last - second.first == window_front_guard + window_emit_blocks + window_back_guard);
    // The carry is taken at the block the next window starts its decode at.
    CHECK(next_window_first(first) == second.first);
}

TEST_CASE("a window without a message end emits its emitted blocks whole")
{
    const WindowSpan window{7U, 8U, 16U, 17U};
    const auto bits = zeros(10U * info);
    const auto range = window_emit_range(bits, info, window, bits.size(), false, false, 0U, false);
    CHECK(range.first_bit == info);
    CHECK(range.last_bit == 9U * info);
    CHECK_FALSE(range.message_ended);
}

TEST_CASE("the decode's exact EOM and flush end the message, never before the emitted span")
{
    const WindowSpan window{7U, 8U, 16U, 17U};
    const auto bits = zeros(10U * info);
    const auto range = window_emit_range(bits, info, window, 450U, true, false, 0U, false);
    CHECK(range.last_bit == 450U);
    CHECK(range.message_ended);
    // An EOM inside the run-in block clamps to the emitted span's start: nothing is emitted.
    const auto early = window_emit_range(bits, info, window, 40U, true, false, 0U, false);
    CHECK(early.last_bit == early.first_bit);
    CHECK(early.message_ended);
}

TEST_CASE("the receiver's message end bounds a decode that did not read the EOM (#28)")
{
    const WindowSpan window{7U, 8U, 16U, 17U};
    const auto bits = zeros(10U * info);
    // The receiver's message is 1234 bits from the burst's first body bit; the window starts at bit 700.
    const auto range = window_emit_range(bits, info, window, bits.size(), false, false, 1234U, false);
    CHECK(range.last_bit == 1234U - 700U);
    CHECK(range.message_ended);
    // A receiver end beyond this window leaves it whole.
    const auto later = window_emit_range(bits, info, window, bits.size(), false, false, 5000U, false);
    CHECK(later.last_bit == 9U * info);
    CHECK_FALSE(later.message_ended);
}

TEST_CASE("only at the burst's end is an EOM read with bit errors accepted (#28)")
{
    const WindowSpan window{0U, 0U, 8U, 9U};
    auto bits = zeros(9U * info);
    write_eom(bits, 300U, 3U); // three bit errors, zeros after it to the end
    const auto running = window_emit_range(bits, info, window, bits.size(), false, false, 0U, false);
    CHECK_FALSE(running.message_ended);
    const auto final = window_emit_range(bits, info, window, bits.size(), false, false, 0U, true);
    CHECK(final.message_ended);
    REQUIRE(final.tolerant.has_value());
    CHECK(final.last_bit == final.tolerant.value_or(modem::m110a::TolerantMessageEnd{}).eom_bit);
}

TEST_CASE("the octet packer carries a partial octet across windows, LSB first")
{
    LsbOctetPacker packer;
    std::vector<std::uint8_t> octets;
    const std::vector<std::uint8_t> bits{1, 0, 1, 1, 0, 0, 0, 0, 1, 1, 1, 1};
    packer.pack(bits, 0U, 5U, octets); // 5 bits: no octet yet
    CHECK(octets.empty());
    packer.pack(bits, 5U, 12U, octets); // 7 more: one octet, 4 bits held
    REQUIRE(octets.size() == 1U);
    CHECK(octets[0] == 0x0DU);          // bits 1,0,1,1,0,0,0,0 LSB first
    packer.pack(bits, 8U, 12U, octets); // 4 more: the second octet completes
    REQUIRE(octets.size() == 2U);
    CHECK(octets[1] == 0xFFU);
    packer.reset();
    packer.pack(bits, 0U, 100U, octets); // a range past the bits stops at their end
    CHECK(octets.size() == 3U);
}
