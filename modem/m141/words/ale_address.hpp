// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

#include <cstddef>
#include <cstdint>
#include <string_view>

// =============================================================================
// ale_address.hpp - 2G ALE address types, wildcards and special calls
// =============================================================================
// The ADDRESS ALGEBRA of 2G ALE: given the address a caller put in a frame's calling
// cycle, determine what KIND of call it is and whether it PERTAINS to a given station.
// This is the gate every call funnels through - individual, net, group, AllCall,
// AnyCall, wildcard, null and in-link all differ only in the address that is sent and
// in who therefore answers. Implements MIL-STD-188-141D Appendix A section A.5.2.4
// (printed pp. 73-78) and Table A-XI (printed p.77).
//
// The Basic-38 subset (A.5.2.4.4.1) is the 36 alphanumerics A-Z and 0-9 plus two
// special characters:
//   - '@' (1000000) is the STUFF character (Table A-XI): trailing fill that pads a
//     short address to a whole word, e.g. the standard's own "MISSISSIPPI" example
//     ends "DATA PI@". It also carries positional meaning in the special patterns.
//   - '?' (0111111) is the WILDCARD (A.5.2.4.9): it substitutes for any one of the 36
//     alphanumerics in the same position of a self address.
//
// Table A-XI enumerates every legal three-character special pattern. The classifier
// below reproduces it exactly, including the two NOT-PERMITTED patterns:
//   @?@ global AllCall     @A@ selective AllCall
//   @@? global AnyCall     @@A selective AnyCall     @AB double-selective AnyCall
//   @@@ null               ?@? in-link
//   @?B, @?? NOT PERMITTED (use the selective / global AnyCall respectively)
//
// PURE, constexpr and allocation-free, like ale_word.hpp: it is a property of the
// standard's tables, not of any one program. The RESPONSE side (slotted TDMA replies
// for net/group/AnyCall, A.5.5.4) is a higher layer and deliberately not modelled
// here - this header answers only "who is addressed, and does the call invite a reply".
// =============================================================================

namespace modem::m141
{

// The two non-alphanumeric members of the Basic-38 subset (A.5.2.4).
inline constexpr char ale_address_stuff = '@';    // Table A-XI "stuff"/fill; also positional in specials
inline constexpr char ale_address_wildcard = '?'; // A.5.2.4.9 wildcard, 0111111

// A.5.2.4.4.1: the 36 alphanumerics a real address (callsign) is built from.
[[nodiscard]] constexpr bool ale_is_basic38_alnum(char value) noexcept
{
    return ((value >= 'A') && (value <= 'Z')) || ((value >= '0') && (value <= '9'));
}

// A.5.2.4: a character belongs to the Basic-38 subset iff it is one of the 36
// alphanumerics or one of the two special characters (stuff, wildcard).
[[nodiscard]] constexpr bool ale_is_basic38(char value) noexcept
{
    return ale_is_basic38_alnum(value) || (value == ale_address_stuff) || (value == ale_address_wildcard);
}

// The special/selective call patterns of Table A-XI. An ordinary destination is
// `individual` (a real address, possibly with trailing stuff) or `wildcard` (it
// carries a '?'); the rest are the one-to-many and housekeeping patterns.
enum class Ale2GAddressKind : std::uint8_t
{
    individual,               // ABC / EDW... : a real address, exact match
    wildcard,                 // AB?, ?BC, ??? (A.5.2.4.9): matches many individual addresses
    global_allcall,           // @?@ (A.5.2.4.7): stop and listen, no response
    selective_allcall,        // @A@ (A.5.2.4.7): last-character subset, no response
    global_anycall,           // @@? (A.5.2.4.8): requests slotted responses from all
    selective_anycall,        // @@A (A.5.2.4.8): last-character subset, requests responses
    double_selective_anycall, // @AB / @A? (A.5.2.4.8): last-two-character subset
    null,                     // @@@ (A.5.2.4.11): addressed to nobody
    inlink,                   // ?@? (A.5.2.4.12): every member of the established link
    invalid                   // a NOT-PERMITTED Table A-XI pattern, or a non-Basic-38 character
};

// The three fixed global special addresses, for a caller building these frames.
inline constexpr std::string_view ale_global_allcall_address = "@?@";
inline constexpr std::string_view ale_global_anycall_address = "@@?";
inline constexpr std::string_view ale_null_address = "@@@";
inline constexpr std::string_view ale_inlink_address = "?@?";

// The significant characters of an address: the field with trailing '@' stuff/fill
// removed. Only meaningful for ordinary (individual/wildcard) addresses - the special
// patterns are classified on their raw three characters before any stripping.
[[nodiscard]] constexpr std::string_view ale_address_significant(std::string_view address) noexcept
{
    std::size_t length = address.size();

    while ((length > 0U) && (address[length - 1U] == ale_address_stuff))
    {
        --length;
    }

    return std::string_view{address.begin(),
                            address.begin() + length}; // not substr (no out_of_range path for -fno-exceptions builds), and not data() (clang-tidy bugprone-suspicious-stringview-data-usage)
}

// Classify a calling-cycle address per Table A-XI. Every special pattern is a single
// three-character word led by the stuff '@', or the exact in-link pattern "?@?".
[[nodiscard]] constexpr Ale2GAddressKind ale_classify_address(std::string_view address) noexcept
{
    for (const char value : address)
    {
        if (!ale_is_basic38(value))
        {
            return Ale2GAddressKind::invalid;
        }
    }

    if (address.size() == 3U)
    {
        if (address == ale_inlink_address)
        {
            return Ale2GAddressKind::inlink;
        }

        const char first = address[0];
        const char middle = address[1];
        const char last = address[2];

        if (first == ale_address_stuff)
        {
            if (middle == ale_address_stuff)
            {
                if (last == ale_address_stuff)
                {
                    return Ale2GAddressKind::null; // @@@
                }

                return (last == ale_address_wildcard) ? Ale2GAddressKind::global_anycall     // @@?
                                                      : Ale2GAddressKind::selective_anycall; // @@A
            }

            if (middle == ale_address_wildcard)
            {
                return (last == ale_address_stuff) ? Ale2GAddressKind::global_allcall // @?@
                                                   : Ale2GAddressKind::invalid;       // @?B, @??
            }

            // middle is alphanumeric
            return (last == ale_address_stuff) ? Ale2GAddressKind::selective_allcall         // @A@
                                               : Ale2GAddressKind::double_selective_anycall; // @AB, @A?
        }
    }

    for (const char value : address)
    {
        if (value == ale_address_wildcard)
        {
            return Ale2GAddressKind::wildcard;
        }
    }

    return Ale2GAddressKind::individual;
}

// A.5.2.4.9: a wildcard call matches a self address when the significant lengths are
// equal, every '?' aligns with one of the 36 alphanumerics, and every other character
// matches exactly.
[[nodiscard]] constexpr bool ale_wildcard_matches(std::string_view called, std::string_view self) noexcept
{
    const std::string_view call = ale_address_significant(called);
    const std::string_view own = ale_address_significant(self);

    if (call.size() != own.size())
    {
        return false;
    }

    for (std::size_t index = 0U; index < call.size(); ++index)
    {
        if (call[index] == ale_address_wildcard)
        {
            if (!ale_is_basic38_alnum(own[index]))
            {
                return false;
            }
        }
        else if (call[index] != own[index])
        {
            return false;
        }
    }

    return true;
}

// A.5.2.4.7/.8: a selective All/AnyCall names the required LAST character(s) of a
// matching station's address. The selective suffix is the pattern with its leading and
// trailing '@' stuff removed (so @A@ and @@A both name a one-character suffix "A",
// @AB a two-character "AB"); it must equal the trailing characters of the self
// address, '?' matching any alphanumeric.
//
// NOTE: the selective AllCall pattern @A@ carries its selector in the MIDDLE position
// while the prose (A.5.2.4.7) calls it the "last single character"; the AnyCall family
// puts the selector last (@@A). The position is only how the standard tells the All-
// from the Any-call family apart - the semantics are the same required-last-character
// rule. Recorded as STD-ED-003 in standard-interpretations.md.
[[nodiscard]] constexpr bool ale_selective_matches(std::string_view called, std::string_view self) noexcept
{
    std::size_t begin = 0U;

    while ((begin < called.size()) && (called[begin] == ale_address_stuff))
    {
        ++begin;
    }

    std::string_view suffix = called;
    suffix.remove_prefix(begin); // begin <= size: no substr, no out_of_range path

    while (!suffix.empty() && (suffix.back() == ale_address_stuff))
    {
        suffix.remove_suffix(1U);
    }

    if (suffix.empty())
    {
        return false;
    }

    const std::string_view own = ale_address_significant(self);

    if (own.size() < suffix.size())
    {
        return false;
    }

    std::string_view tail = own;
    tail.remove_prefix(own.size() - suffix.size()); // checked above: no substr, no out_of_range path

    for (std::size_t index = 0U; index < suffix.size(); ++index)
    {
        if (suffix[index] == ale_address_wildcard)
        {
            if (!ale_is_basic38_alnum(tail[index]))
            {
                return false;
            }
        }
        else if (suffix[index] != tail[index])
        {
            return false;
        }
    }

    return true;
}

// Does a call addressed to `called` pertain to a station holding the self address
// `self`? Global All/AnyCalls pertain to everyone; a null pertains to no one; the
// in-link address pertains only while linked. Net and group calls carry ordinary
// individual addresses, so a net/group member matches through the `individual` path on
// whichever of its self addresses was named.
[[nodiscard]] constexpr bool ale_address_pertains(std::string_view called, std::string_view self, bool linked) noexcept
{
    switch (ale_classify_address(called))
    {
    case Ale2GAddressKind::individual:
        return ale_address_significant(called) == ale_address_significant(self);

    case Ale2GAddressKind::wildcard:
        return ale_wildcard_matches(called, self);

    case Ale2GAddressKind::global_allcall:
    case Ale2GAddressKind::global_anycall:
        return true;

    case Ale2GAddressKind::selective_allcall:
    case Ale2GAddressKind::selective_anycall:
    case Ale2GAddressKind::double_selective_anycall:
        return ale_selective_matches(called, self);

    case Ale2GAddressKind::inlink:
        return linked;

    case Ale2GAddressKind::null:
    case Ale2GAddressKind::invalid:
        return false;
    }

    return false;
}

// A.5.2.4.7/.8, A.5.5.4.4/.6: an AllCall and a null request no response; an AnyCall,
// a wildcard call, and an ordinary (individual/net/group) call do. The frame's
// conclusion (TIS invites, TWAS rejects) is combined with this by the caller; a null
// or invalid address is never answered regardless of conclusion.
[[nodiscard]] constexpr bool ale_call_requests_response(Ale2GAddressKind kind) noexcept
{
    switch (kind)
    {
    case Ale2GAddressKind::individual:
    case Ale2GAddressKind::wildcard:
    case Ale2GAddressKind::global_anycall:
    case Ale2GAddressKind::selective_anycall:
    case Ale2GAddressKind::double_selective_anycall:
        return true;

    case Ale2GAddressKind::global_allcall:
    case Ale2GAddressKind::selective_allcall:
    case Ale2GAddressKind::null:
    case Ale2GAddressKind::inlink:
    case Ale2GAddressKind::invalid:
        return false;
    }

    return false;
}

// Table A-XI, locked at compile time: the canonical patterns classify as the table says.
static_assert(ale_classify_address("ABC") == Ale2GAddressKind::individual, "ABC is a standard address");
static_assert(ale_classify_address("AB@") == Ale2GAddressKind::individual, "trailing stuff is still individual");
static_assert(ale_classify_address("AB?") == Ale2GAddressKind::wildcard, "WILD-1");
static_assert(ale_classify_address("???") == Ale2GAddressKind::wildcard, "WILD-3");
static_assert(ale_classify_address("@?@") == Ale2GAddressKind::global_allcall, "global AllCall");
static_assert(ale_classify_address("@A@") == Ale2GAddressKind::selective_allcall, "selective AllCall");
static_assert(ale_classify_address("@@?") == Ale2GAddressKind::global_anycall, "global AnyCall");
static_assert(ale_classify_address("@@A") == Ale2GAddressKind::selective_anycall, "selective AnyCall");
static_assert(ale_classify_address("@AB") == Ale2GAddressKind::double_selective_anycall, "double-selective AnyCall");
static_assert(ale_classify_address("@A?") == Ale2GAddressKind::double_selective_anycall, "DSA with a wildcard");
static_assert(ale_classify_address("@@@") == Ale2GAddressKind::null, "null address");
static_assert(ale_classify_address("?@?") == Ale2GAddressKind::inlink, "in-link address");
static_assert(ale_classify_address("@?B") == Ale2GAddressKind::invalid, "NOT PERMITTED - use selective AnyCall");
static_assert(ale_classify_address("@??") == Ale2GAddressKind::invalid, "NOT PERMITTED - use global AnyCall");

} // namespace modem::m141
