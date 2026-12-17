// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// Slot-timing tests: the A.5.5.4.1 TDMA slotted-response arithmetic. Ported to
// Catch2 from the m141 test_support runner; the checks are the same, in the same order.
//
// The standard works TWO numeric examples, and both are reproduced here - they are the
// clean-room oracle for the formula:
//
//   * FIGURE A-33 (A.5.5.4.1.4): caller SAM, responders JOE and BOB, all one-word,
//     no message. Tswt(1)=14, Tswt(2)=28 Tw; Twrn=Tswt(3)=42 Tw; Twan=48 Tw.
//   * THE STAR-GROUP EXAMPLE (A.5.5.4.3.7): caller JOE (one word), responders SAMUEL
//     and EDGAR (two words each) then BOB (one word). Tswt=14, 31, 48 Tw for slots
//     1..3, and JOE acknowledges after Twrn = Tswt(4) = 62 Tw. This one exercises the
//     per-slot extension for a called station's longer address.

#include "modem/m141/link/slot_timing.hpp"
#include "modem/m141/profiles/ale_2g_profile.hpp"

#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace
{

using namespace ::modem::m141;

// The first n responders of a slot list: those before slot n + 1.
[[nodiscard]] std::span<const std::size_t> preceding(const std::span<const std::size_t> called, std::size_t n) noexcept
{
    return called.first(n);
}

} // namespace

// FIGURE A-33: two one-word responders, one-word caller, no message.
TEST_CASE("Figure A-33: one-word caller and responders, no message", "[m141][slot_timing]")
{
    CHECK(ale_slot_wait_tw_uniform(1U, 1U, 0U, 1U) == 14U);
    CHECK(ale_slot_wait_tw_uniform(2U, 1U, 0U, 1U) == 28U);
    CHECK(ale_wait_for_reply_tw_uniform(2U, 1U, 0U, 1U) == 42U); // Twrn = Tswt(3)
    CHECK(ale_wait_for_ack_tw_uniform(2U, 1U, 0U, 1U) == 48U);   // Twan = Twrn + Tdrw

    // The individual slot widths are each 14 Tw (A.5.5.4.1.1).
    CHECK((ale_slot_wait_tw_uniform(1U, 1U, 0U, 1U) - 0U) == 14U);                                       // Tslot0
    CHECK((ale_slot_wait_tw_uniform(2U, 1U, 0U, 1U) - ale_slot_wait_tw_uniform(1U, 1U, 0U, 1U)) == 14U); // Tslot1

    // The general (per-slot) form agrees with the uniform form here.
    const std::array<std::size_t, 2U> ones{1U, 1U};
    CHECK(ale_slot_wait_tw(1U, 1U, 0U, preceding(ones, 0U)) == 14U);
    CHECK(ale_slot_wait_tw(2U, 1U, 0U, preceding(ones, 1U)) == 28U);
    CHECK(ale_slot_wait_tw(3U, 1U, 0U, std::span<const std::size_t>{ones}) == 42U);
}

// STAR-GROUP example (A.5.5.4.3.7): caller JOE (1 word); slot 1 SAMUEL (2), slot 2 EDGAR (2),
// slot 3 BOB (1). Mixed address lengths, so the summation of preceding responder lengths matters.
TEST_CASE("The star-group example: mixed responder address lengths", "[m141][slot_timing]")
{
    const std::array<std::size_t, 3U> called{2U, 2U, 1U}; // SAMUEL, EDGAR, BOB
    // Tswt(1): no preceding responders.
    CHECK(ale_slot_wait_tw(1U, 1U, 0U, preceding(called, 0U)) == 14U);
    // Tswt(2): SAMUEL's two-word address widens slot 1 to 17 Tw, so Tswt(2) = 14 + 17 = 31.
    CHECK(ale_slot_wait_tw(2U, 1U, 0U, preceding(called, 1U)) == 31U);
    // Tswt(3): + EDGAR's two-word slot (17 Tw) -> 48.
    CHECK(ale_slot_wait_tw(3U, 1U, 0U, preceding(called, 2U)) == 48U);
    // Twrn = Tswt(NS+1) = Tswt(4), three slots: JOE acknowledges after 62 Tw.
    CHECK(ale_slot_wait_tw(4U, 1U, 0U, std::span<const std::size_t>{called}) == 62U);

    // The individual slot widths the example calls out: slot 1 is 17 Tw (SAMUEL, two words).
    CHECK((ale_slot_wait_tw(2U, 1U, 0U, preceding(called, 1U)) - ale_slot_wait_tw(1U, 1U, 0U, preceding(called, 0U))) == 17U);
}

// A.5.5.4.1.2 slot-width extensions.
TEST_CASE("Slot-width extensions for a longer caller and a message section", "[m141][slot_timing]")
{
    // A caller address longer than one word extends EVERY slot by 2 Trw (6 Tw) per extra word.
    // With a two-word caller and one-word responders, each slot is 14 + 6 = 20 Tw.
    const std::size_t slot0_two_word_caller = ale_slot_wait_tw_uniform(1U, 2U, 0U, 1U);
    const std::size_t slot1_two_word_caller = ale_slot_wait_tw_uniform(2U, 2U, 0U, 1U) - slot0_two_word_caller;
    CHECK(slot1_two_word_caller == 20U);

    // A message section extends every slot by 1 Trw (3 Tw) per message word.
    CHECK((ale_slot_wait_tw_uniform(2U, 1U, 1U, 1U) - ale_slot_wait_tw_uniform(1U, 1U, 1U, 1U)) == 17U);

    // A called station's longer address extends only ITS slot by 1 Trw (3 Tw) per extra word:
    // the star-group slot 1 (SAMUEL, two words) is 14 + 3 = 17 Tw, checked above.
}

TEST_CASE("Tw converts to milliseconds", "[m141][slot_timing]")
{
    // One Tw is 392/3 ms; a redundant word Trw = 3 Tw = 392 ms; Tdrw = 6 Tw = 784 ms.
    CHECK(ale_tw_to_ms(ale_tw_per_redundant_word) == ale_redundant_word_ms); // 3 Tw -> 392 ms
    CHECK(ale_tw_to_ms(ale_tdrw_tw) == ale_detect_redundant_word_ms);        // 6 Tw -> 784 ms
    CHECK(ale_tw_to_ms(14U) == 1829U);                                       // base slot ~1.8 s (A.5.5.4.1.1)
    CHECK(ale_tw_to_ms(0U) == 0U);
}
