// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

#include "modem/common/convert.hpp"
#include "modem/m141/profiles/ale_2g_profile.hpp"

#include <cstddef>
#include <cstdint>
#include <span>

// =============================================================================
// slot_timing.hpp - 2G ALE one-to-many (TDMA) slotted-response timing
// =============================================================================
// A one-to-many call (net, group, All/AnyCall, wildcard) cannot use the plain
// three-way handshake, because the responders would collide. Instead each responder
// transmits in an assigned or derived TIME SLOT (A.5.5.4.1, printed pp.120-122). This
// header is the PURE arithmetic of that scheme - the slot-wait time a responder waits
// before it transmits, the caller's wait-for-reply timeout, and the responder's
// wait-for-ack timeout. No state, no I/O; the responder state machine (a later
// increment) drives its deadlines from these.
//
// UNIT. The base is Tw, the basic word time (16-1/3 symbols; `ale_word_thirds_of_symbol`
// carries it exactly). A word on the air is a redundant word Trw = 3 Tw =
// `ale_redundant_word_ms` (392 ms); the detection word Tdrw = 2 Trw = 6 Tw. Address and
// message lengths in the formula count WHOLE WORDS, each worth one Trw = 3 Tw. Slot times
// are exact integers in Tw but not in milliseconds (Tw = 392/3 ms), so callers compute in
// Tw and convert once, with `ale_tw_to_ms`, when arming a deadline.
//
// The A.5.5.4.1.3 slot-wait formula, for a selected slot number SN:
//
//   Tswt(SN) = SN * (5 Tw + 2*Ta(caller) + Tmsg) + Ta(caller) + sum_{m=1..SN-1} Ta(called m)
//
// where Ta(x) is an address length in Tw (whole words * 3 Tw), Tmsg is the response
// message-section length (same for every slot, present only if the call requested one), and
// Ta(called m) is the address length of the responder in slot m. Slot 0's width uses the
// caller's address length. The caller's wait-for-reply timeout is Twrn = Tswt(NS+1) (NS
// slots, +1 for slot zero); the responder's wait-for-ack timeout is Twan = Twrn + Tdrw.
//
// All of it is checked against the standard's own worked example (figure A-33, A.5.5.4.1.4:
// caller SAM, responders JOE and BOB, all one-word) by the static_asserts at the foot.
// =============================================================================

namespace modem::m141
{

// A word on the air (Trw) is three basic word times; the detection word Tdrw is two Trw
// (figure A-33: Twan - Twrn = 6 Tw).
inline constexpr std::size_t ale_tw_per_redundant_word = 3U;
inline constexpr std::size_t ale_tdrw_tw = 2U * ale_tw_per_redundant_word; // 6 Tw

// The fixed per-slot overhead ("5 Tw") in the A.5.5.4.1.3 formula.
inline constexpr std::size_t ale_slot_overhead_tw = 5U;

// An address (or message) length of `words` whole words, expressed in Tw: one word is one
// redundant word Trw = 3 Tw.
[[nodiscard]] constexpr std::size_t ale_address_words_to_tw(std::size_t words) noexcept
{
    return words * ale_tw_per_redundant_word;
}

// Convert a Tw count to milliseconds. Trw = ale_redundant_word_ms (392 ms) = 3 Tw, so one Tw is
// 392/3 ms; slot times are exact in Tw but not in ms, so this rounds down by integer division.
// The one crossing from the slot arithmetic (counts, size_t) into the 32-bit millisecond tick;
// every slot time is a few thousand Tw at most, so the checked narrow never fires.
[[nodiscard]] constexpr std::uint32_t ale_tw_to_ms(std::size_t tw) noexcept
{
    return ::modem::common::narrow<std::uint32_t>((tw * ale_redundant_word_ms) / ale_tw_per_redundant_word);
}

// The part of each slot every responder shares (A.5.5.4.1.3): the 5 Tw overhead, the caller's
// address twice and the response message section.
[[nodiscard]] constexpr std::size_t ale_per_slot_tw(std::size_t caller_words, std::size_t message_words) noexcept
{
    return ale_slot_overhead_tw + (2U * ale_address_words_to_tw(caller_words)) + ale_address_words_to_tw(message_words);
}

// Slots are numbered from 1 (the first responder); there is no slot 0.
constexpr void ale_require_slot_number(std::size_t slot_number) noexcept
{
    if (slot_number == 0U)
    {
        ::modem::common::convert_detail::violated("slot wait: slot numbers start at 1");
    }
}

// Tswt(SN), the slot-wait time (Tw) before the responder in slot `slot_number` (>= 1) transmits.
// `caller_words` is the caller's address word count (>= 1). `message_words` is the response
// message-section length in whole words (0 when the call requested none), the same for every slot.
// `preceding_called_words[i]` is the address word count of the responder in slot (i+1); only the
// first (slot_number - 1) entries are read, and a missing entry counts as one word (the minimum
// legal address), so a caller that cannot see every preceding responder gets a lower bound.
[[nodiscard]] constexpr std::size_t ale_slot_wait_tw(std::size_t slot_number, std::size_t caller_words, std::size_t message_words, std::span<const std::size_t> preceding_called_words) noexcept
{
    ale_require_slot_number(slot_number);
    const std::size_t per_slot = ale_per_slot_tw(caller_words, message_words);
    std::size_t summation = 0U;

    for (std::size_t slot = 1U; slot < slot_number; ++slot)
    {
        const std::size_t words = ((slot - 1U) < preceding_called_words.size()) ? preceding_called_words[slot - 1U] : 1U;
        summation += ale_address_words_to_tw(words);
    }

    return (slot_number * per_slot) + ale_address_words_to_tw(caller_words) + summation;
}

// Tswt for the UNIFORM case: every responder shares one address word count (e.g. a net whose
// members all use single-word addresses). Equivalent to `ale_slot_wait_tw` with every preceding
// entry equal to `member_words`. `slot_number` >= 1, as there.
[[nodiscard]] constexpr std::size_t ale_slot_wait_tw_uniform(std::size_t slot_number, std::size_t caller_words, std::size_t message_words, std::size_t member_words) noexcept
{
    ale_require_slot_number(slot_number);
    const std::size_t per_slot = ale_per_slot_tw(caller_words, message_words);
    const std::size_t summation = (slot_number - 1U) * ale_address_words_to_tw(member_words);
    return (slot_number * per_slot) + ale_address_words_to_tw(caller_words) + summation;
}

// The caller's wait-for-reply-and-tune timeout Twrn = Tswt(NS+1), for `num_slots` responders
// that all share one address word count (uniform case).
[[nodiscard]] constexpr std::size_t ale_wait_for_reply_tw_uniform(std::size_t num_slots, std::size_t caller_words, std::size_t message_words, std::size_t member_words) noexcept
{
    return ale_slot_wait_tw_uniform(num_slots + 1U, caller_words, message_words, member_words);
}

// The responder's wait-for-ack timeout Twan = Twrn + Tdrw (uniform case).
[[nodiscard]] constexpr std::size_t ale_wait_for_ack_tw_uniform(std::size_t num_slots, std::size_t caller_words, std::size_t message_words, std::size_t member_words) noexcept
{
    return ale_wait_for_reply_tw_uniform(num_slots, caller_words, message_words, member_words) + ale_tdrw_tw;
}

// A.5.5.4.5 AnyCall: a responder has no preassigned or derived slot, so it picks a RANDOM slot
// 1..16 with a FIXED slot width - 20 Tw, or 23 Tw when the caller requested LQA responses. The
// fixed width means the slots are uniform, so the start of slot SN is simply SN * width.
inline constexpr std::size_t ale_anycall_slots = 16U;
inline constexpr std::size_t ale_anycall_slot_width_tw = 20U;
inline constexpr std::size_t ale_anycall_slot_width_lqa_tw = 23U;

// Tswt for the fixed-width AnyCall scheme: uniform slots, so slot SN begins at SN * width.
[[nodiscard]] constexpr std::size_t ale_anycall_slot_wait_tw(std::size_t slot_number, std::size_t slot_width_tw) noexcept
{
    return slot_number * slot_width_tw;
}

// Twan for the fixed-width AnyCall scheme: the caller waits Twrn = Tswt(slots + 1) before its ack,
// and the responder waits Twan = Twrn + Tdrw.
[[nodiscard]] constexpr std::size_t ale_anycall_wait_for_ack_tw(std::size_t slot_width_tw) noexcept
{
    return ale_anycall_slot_wait_tw(ale_anycall_slots + 1U, slot_width_tw) + ale_tdrw_tw;
}

// Figure A-33 (A.5.5.4.1.4), checked at compile time: caller SAM and responders JOE, BOB are all
// one-word addresses, no message section, two slots.
static_assert(ale_slot_wait_tw_uniform(1U, 1U, 0U, 1U) == 14U, "figure A-33: Tswt(1) = 14 Tw");
static_assert(ale_slot_wait_tw_uniform(2U, 1U, 0U, 1U) == 28U, "figure A-33: Tswt(2) = 28 Tw");
static_assert(ale_wait_for_reply_tw_uniform(2U, 1U, 0U, 1U) == 42U, "figure A-33: Twrn = Tswt(3) = 42 Tw");
static_assert(ale_wait_for_ack_tw_uniform(2U, 1U, 0U, 1U) == 48U, "figure A-33: Twan = Twrn + Tdrw = 48 Tw");

// A.5.5.4.5 AnyCall fixed-width slots: slot 1 begins at 20 Tw, and the responder's wait-for-ack
// spans all 16 slots plus slot 0 (17 * 20 Tw) plus Tdrw.
static_assert(ale_anycall_slot_wait_tw(1U, ale_anycall_slot_width_tw) == 20U, "AnyCall slot 1 at 20 Tw");
static_assert(ale_anycall_wait_for_ack_tw(ale_anycall_slot_width_tw) == 346U, "AnyCall Twan = 17*20 + 6 Tw");

} // namespace modem::m141
