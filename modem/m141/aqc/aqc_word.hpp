// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

#include "modem/m141/words/ale_address.hpp"
#include "modem/m141/words/ale_word.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <string_view>
#include <utility>

// =============================================================================
// aqc_word.hpp - the MIL-STD-188-141D Appendix A AQC-ALE 24-bit word (A.5.8, optional)
// =============================================================================
// AQC-ALE ("Alternative Quick Call") is an OPTIONAL 2G ALE variant (A.5.8) that packs
// shorter linking transmissions by carrying a whole three-character address chunk in a
// 16-bit base-40 number rather than three 7-bit ASCII characters. It shares the baseline
// 8-FSK / Golay(24,12) / triple-redundancy word path unchanged (A.5.8.1): only the
// 24-bit word's data field is encoded differently.
//
//   bit:  23 22 21 | 20  | 19 ................ 4 | 3 2 1 0
//         P3 P2 P1 | FLG | packed address (16)   | DE (4)
//         (W1..3)  |(W4) | (W5 .. W20)           | (W21..24)
//
// - Preamble (W1..3): the SAME three-bit codes as baseline (Table A-XXXVII == Table
//   A-VIII values), so `Ale2GWordType` is reused. AQC adds two named roles on shared
//   codes: PART2 (== FROM, 100) carries the second half of an address, and INLINK
//   (== THRU, 001) marks an in-link transaction.
// - Flag (W4, A.5.8.1.1.2): a COPY of the most significant bit of the 16-bit packed
//   address. This is load-bearing, not redundant: the copy guarantees that no legal
//   AQC-ALE word is a legal baseline word and vice versa, which is how a receiver tells
//   the two apart (A.5.8.1.1.2).
// - Packed address (W5..20, A.5.8.1.1.1): three characters of the 38-character ASCII
//   subset mapped to base-40 ordinals (table A-XXXVI) and packed as
//   1600*ord(c1) + 40*ord(c2) + ord(c3).
// - Data Exchange (W21..24, A.5.8.1.5): a 4-bit field whose meaning is set by the word's
//   position in the frame (DE(1)..DE(9)). Carried here as a raw nibble; the frame layer
//   assigns it.
//
// Every value here is checked against the standard's own worked examples (table A-XXXVI): the
// address "ABC" packs to 21375, the smallest legal "000" to 1641, the largest "ZZZ" to
// 62358 - reproduced as static_asserts at the foot so a transcription error cannot pass.
// =============================================================================

namespace modem::m141
{

// AQC reuses the baseline three-bit preamble codes (Table A-XXXVII), with two roles that
// ride on shared codes. Named here so AQC call sites read in AQC terms.
inline constexpr Ale2GWordType aqc_part2 = Ale2GWordType::from;  // 100: second half of an AQC address
inline constexpr Ale2GWordType aqc_inlink = Ale2GWordType::thru; // 001: in-link transaction

// AQC packs THREE characters per packed field; a full address is two words (A.5.8.1.3.4).
inline constexpr std::size_t aqc_chars_per_word = 3U;
inline constexpr std::size_t aqc_words_per_address = 2U;
inline constexpr std::size_t aqc_max_address_characters = 6U; // A.5.8.1.3.1

// The three characters of one AQC word, and the up to six of a reassembled address.
using AqcWordCharacters = std::array<char, aqc_chars_per_word>;
using AqcAddressCharacters = std::array<char, aqc_max_address_characters>;

// The '@' stuff character completes an address shorter than six characters (A.5.8.1.3.4).
inline constexpr char aqc_stuff_character = '@';

// The base-40 place weights (table A-XXXVI): character 1 * 1600 + character 2 * 40 + 3.
inline constexpr std::uint32_t aqc_char1_weight = 1600U;
inline constexpr std::uint32_t aqc_char2_weight = 40U;
inline constexpr std::uint32_t aqc_char3_weight = 1U;
inline constexpr std::uint32_t aqc_radix = 40U;

// Field widths / positions inside the 24-bit word.
inline constexpr std::uint32_t aqc_flag_shift = 20U;
inline constexpr std::uint32_t aqc_packed_shift = 4U;
inline constexpr std::uint32_t aqc_packed_bits = 16U;
inline constexpr std::uint32_t aqc_packed_mask = 0xFFFFU;
inline constexpr std::uint32_t aqc_de_bits = 4U;
inline constexpr std::uint32_t aqc_de_mask = 0x0FU;

// The legal packed-address range, from the standard's worked examples (table A-XXXVI):
// "000" is the smallest legal address and "ZZZ" the largest.
inline constexpr std::uint32_t aqc_packed_min_legal = 1641U;  // "000"
inline constexpr std::uint32_t aqc_packed_max_legal = 62358U; // "ZZZ"

// The base-40 mapped set (table A-XXXVI), indexed by ordinal: '*' = 0, '0'..'9' = 1..10,
// '?' = 11, '@' = 12, 'A'..'Z' = 13..38, '_' = 39. '*' and '_' are NOT part of the standard
// ASCII-38 address set and must not appear in addresses that interoperate with baseline
// 2G ALE; they are mapped only so the arithmetic is total. One table serves both directions,
// so the two mappings cannot disagree.
inline constexpr std::string_view aqc_alphabet = "*0123456789?@ABCDEFGHIJKLMNOPQRSTUVWXYZ_";
static_assert(aqc_alphabet.size() == aqc_radix, "table A-XXXVI maps exactly 40 characters");

// What aqc_char_ordinal returns for a character outside the mapped set: one past the last
// ordinal, so it can never be mistaken for a mapped character.
inline constexpr std::uint32_t aqc_no_ordinal = aqc_radix;

// The base-40 ordinal of an address character (table A-XXXVI), or aqc_no_ordinal if the
// character is not a member of the mapped set.
[[nodiscard]] constexpr std::uint32_t aqc_char_ordinal(char character) noexcept
{
    for (std::uint32_t ordinal = 0U; ordinal < aqc_radix; ++ordinal)
    {
        if (aqc_alphabet[ordinal] == character)
        {
            return ordinal;
        }
    }

    return aqc_no_ordinal;
}

// The address character for a base-40 ordinal 0..39, the inverse of aqc_char_ordinal.
// Out-of-range ordinals return '@' (the stuff character) rather than an undefined value.
[[nodiscard]] constexpr char aqc_ordinal_character(std::uint32_t ordinal) noexcept
{
    return (ordinal < aqc_radix) ? aqc_alphabet[ordinal] : aqc_stuff_character;
}

// The ordinal a character packs as: its own, or 0 for a character outside the mapped set.
[[nodiscard]] constexpr std::uint32_t aqc_packable_ordinal(char character) noexcept
{
    const std::uint32_t ordinal = aqc_char_ordinal(character);
    return (ordinal == aqc_no_ordinal) ? 0U : ordinal;
}

// Pack three address characters into a 16-bit base-40 number (A.5.8.1.1.1). A character
// outside the mapped set is treated as ordinal 0, so callers that care must validate with
// aqc_char_ordinal first (aqc_pack_address does).
[[nodiscard]] constexpr std::uint32_t aqc_pack_chars(char character1, char character2, char character3) noexcept
{
    return (aqc_packable_ordinal(character1) * aqc_char1_weight) + (aqc_packable_ordinal(character2) * aqc_char2_weight) + (aqc_packable_ordinal(character3) * aqc_char3_weight);
}

// Unpack a 16-bit base-40 number back into its three characters (out[0] is character 1).
constexpr void aqc_unpack_chars(std::uint32_t packed, AqcWordCharacters& out) noexcept
{
    const std::uint32_t value = packed & aqc_packed_mask;
    out[0] = aqc_ordinal_character(value / aqc_char1_weight);
    out[1] = aqc_ordinal_character((value / aqc_char2_weight) % aqc_radix);
    out[2] = aqc_ordinal_character(value % aqc_radix);
}

// Build a 24-bit AQC-ALE word from a preamble, a 16-bit packed address and a 4-bit Data
// Exchange nibble. The flag bit (W4) is set to a copy of the packed address MSB, per
// A.5.8.1.1.2 - the caller never supplies it.
[[nodiscard]] constexpr std::uint32_t aqc_pack_word(Ale2GWordType preamble, std::uint32_t packed, std::uint32_t data_exchange) noexcept
{
    const std::uint32_t flag = (packed >> (aqc_packed_bits - 1U)) & 0x1U;

    return ((std::to_underlying(preamble) & 0x07U) << 21U) | (flag << aqc_flag_shift) | ((packed & aqc_packed_mask) << aqc_packed_shift) | (data_exchange & aqc_de_mask);
}

[[nodiscard]] constexpr Ale2GWordType aqc_word_preamble(std::uint32_t word24) noexcept
{
    return ale_word_type(word24);
}

[[nodiscard]] constexpr std::uint32_t aqc_word_flag(std::uint32_t word24) noexcept
{
    return (word24 >> aqc_flag_shift) & 0x1U;
}

[[nodiscard]] constexpr std::uint32_t aqc_word_packed(std::uint32_t word24) noexcept
{
    return (word24 >> aqc_packed_shift) & aqc_packed_mask;
}

[[nodiscard]] constexpr std::uint32_t aqc_word_data_exchange(std::uint32_t word24) noexcept
{
    return word24 & aqc_de_mask;
}

// Whether a 24-bit word is well-formed as an AQC word: its flag (W4) equals the MSB of its
// packed address (A.5.8.1.1.2). This is the property that keeps legal AQC and baseline
// words disjoint, so a receiver uses it to route a word to the AQC decoder rather than the
// baseline one.
[[nodiscard]] constexpr bool aqc_word_is_well_formed(std::uint32_t word24) noexcept
{
    return aqc_word_flag(word24) == ((aqc_word_packed(word24) >> (aqc_packed_bits - 1U)) & 0x1U);
}

// Reassemble the two-word over-the-air address (A.5.8.1.3.4) back into a string. `first_word24`
// carries characters 1-3 (under TO / TIS / TWAS / INLINK), `part2_word24` characters 4-6 (under
// PART2); the characters are written to `out` and the length returned.
//
// The trailing-'@' handling matches the baseline lead-word rule (rx/frame_assembler.cpp): '@' is
// FILL for an ordinary individual/wildcard address and is stripped, but it is POSITIONAL in the
// Table A-XI special patterns (@?@ global AllCall, @A@ selective AllCall, @@@ null, @@? global
// AnyCall, ...). AQC sends a special as its 3-character pattern in BOTH words (figures A-55/A-56),
// so when the LEAD three characters classify as a special the address IS that 3-character pattern
// and the PART2 word (fill or a replicated copy) is discarded, keeping the pattern intact for the
// call classifier. For an individual/wildcard lead the full six-character reassembly is kept and
// only the trailing '@' fill stripped. (The one ambiguity this leaves - a genuine six-character
// individual address whose first three characters happen to form a special pattern - cannot be
// represented in AQC's fixed two-word form and is read as the special; the standard uses these
// patterns for broadcast addressing, so that reading is the useful one.)
[[nodiscard]] constexpr std::size_t aqc_decode_address(std::uint32_t first_word24, std::uint32_t part2_word24, AqcAddressCharacters& out) noexcept
{
    AqcWordCharacters first{};
    AqcWordCharacters second{};
    aqc_unpack_chars(aqc_word_packed(first_word24), first);
    aqc_unpack_chars(aqc_word_packed(part2_word24), second);

    out[0] = first[0];
    out[1] = first[1];
    out[2] = first[2];
    out[3] = second[0];
    out[4] = second[1];
    out[5] = second[2];

    const Ale2GAddressKind lead_kind = ale_classify_address(std::string_view{out.data(), aqc_chars_per_word});

    // A genuine 3-character Table A-XI special (AllCall / AnyCall / null / in-link) IS the address;
    // keep it intact. An individual, wildcard, or `invalid` lead is treated as an ordinary address
    // (the invalid case may be the first three characters of a longer wildcard such as "@?BCDE"),
    // so keep the full six-character reassembly and strip only the trailing '@' fill.
    const bool special = (lead_kind != Ale2GAddressKind::individual) && (lead_kind != Ale2GAddressKind::wildcard) && (lead_kind != Ale2GAddressKind::invalid);

    if (special)
    {
        return aqc_chars_per_word;
    }

    std::size_t length = aqc_max_address_characters;

    while ((length > 1U) && (out[length - 1U] == aqc_stuff_character))
    {
        --length;
    }

    return length;
}

// Whether a 24-bit word should be routed to the AQC receive path: it is a well-formed AQC word
// (A.5.8.1.1.2), its packed address is in the legal range, and its preamble is one an AQC address
// word carries (a lead TO/TIS/TWAS/INLINK or a PART2). The well-formed flag alone is disjoint from
// baseline only for ADDRESS words (A.5.8.1.1.2); the range and preamble tests reject a baseline
// CMD/orderwire word that happens to pass the flag test, so routing is on this full predicate.
[[nodiscard]] constexpr bool aqc_is_address_word(std::uint32_t word24) noexcept
{
    if (!aqc_word_is_well_formed(word24))
    {
        return false;
    }

    const std::uint32_t packed = aqc_word_packed(word24);

    if ((packed < aqc_packed_min_legal) || (packed > aqc_packed_max_legal))
    {
        return false;
    }

    const Ale2GWordType type = aqc_word_preamble(word24);
    return (type == Ale2GWordType::to) || (type == Ale2GWordType::tis) || (type == Ale2GWordType::twas) || (type == aqc_inlink) || (type == aqc_part2);
}

// Table A-XXXVI worked examples, locked at compile time.
static_assert(aqc_pack_chars('A', 'B', 'C') == 21375U, "table A-XXXVI: ABC packs to 21375");
static_assert(aqc_pack_chars('0', '0', '0') == aqc_packed_min_legal, "table A-XXXVI: 000 is the smallest legal");
static_assert(aqc_pack_chars('Z', 'Z', 'Z') == aqc_packed_max_legal, "table A-XXXVI: ZZZ is the largest legal");
static_assert(aqc_char_ordinal('A') == 13, "A maps to 13");
static_assert(aqc_char_ordinal('Z') == 38, "Z maps to 38");
static_assert(aqc_char_ordinal('0') == 1, "0 maps to 1");
static_assert(aqc_char_ordinal('@') == 12, "@ maps to 12");
static_assert(aqc_ordinal_character(13U) == 'A', "13 maps back to A");
static_assert(aqc_ordinal_character(12U) == '@', "12 maps back to @");

} // namespace modem::m141
