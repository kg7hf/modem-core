// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

#include "modem/common/convert.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <utility>

// =============================================================================
// ale_word.hpp - the MIL-STD-188-141D Appendix A 24-bit ALE word
// =============================================================================
// The semantic unit of 2G ALE signaling: a 3-bit preamble naming one of eight
// word types, plus a 21-bit data field that is normally three 7-bit ASCII
// characters. Implements MIL-STD-188-141D A.5.2.3.1 and Table A-VIII.
//
//   bit:  23 22 21 | 20 .. 14 | 13 .. 7  | 6 .. 0
//         P3 P2 P1 | Char 1   | Char 2   | Char 3
//         (W1..W3) | (W4-W10) | (W11-W17)| (W18-W24)
//
// W1 is the MSB and is transmitted first. There is no sync/flag word: every ALE
// word is self-delimiting on valid word phase, so a receiver may acquire at any
// point after the start of a transmission.
//
// This header is pure, constexpr and allocation-free; the orderwire content that
// CMD words carry is a higher layer and deliberately not modelled here.
// =============================================================================

namespace modem::m141
{

// Table A-VIII (printed p.67): the 3-bit preamble P3 P2 P1 IS the enumerator value,
// so packing is a plain shift and a decoded preamble looks its type up in ale_word_types.
enum class Ale2GWordType : std::uint8_t
{
    data = 0U, // 000 extends the previous word's data field, or carries CMD-defined info
    thru = 1U, // 001 multiple/indirect routing (group calls)
    to = 2U,   // 010 direct routing - individual/net destination
    twas = 3U, // 011 terminator + ID, REJECTS responses
    from = 4U, // 100 identification without termination
    tis = 5U,  // 101 terminator + ID, INVITES responses
    cmd = 6U,  // 110 orderwire control and status
    rep = 7U   // 111 duplicates the previous preamble with a changed data field
};

// The eight word types in preamble order: entry p is the type whose 3-bit preamble is p. Decoding
// a preamble is a lookup here, so no integer is ever turned into an Ale2GWordType.
inline constexpr std::array<Ale2GWordType, 8U> ale_word_types = {Ale2GWordType::data, Ale2GWordType::thru, Ale2GWordType::to,  Ale2GWordType::twas,
                                                                 Ale2GWordType::from, Ale2GWordType::tis,  Ale2GWordType::cmd, Ale2GWordType::rep};

// True for the two terminator types, which carry the sender's own identity and indicate
// whether the frame invites an answer (A.5.2.3.3). A sounding (A.5.3) is nothing but a
// repeated conclusion.
//
// It lives beside the enum it tests rather than in rx/frame_assembler.hpp, where it used
// to be: it is a property of a word type, not of reassembly, and CALLERS CONFIGURE a
// conclusion now - a scanning station choosing how its soundings end - so they need to
// reject a bad one where it is set rather than where it is used.
[[nodiscard]] constexpr bool ale_is_conclusion(Ale2GWordType type) noexcept
{
    return (type == Ale2GWordType::tis) || (type == Ale2GWordType::twas);
}

inline constexpr std::uint32_t ale_word_bit_count = 24U;
inline constexpr std::uint32_t ale_word_mask = 0x00FFFFFFU;
inline constexpr std::uint32_t ale_preamble_bit_count = 3U;
inline constexpr std::uint32_t ale_data_field_bit_count = 21U;
inline constexpr std::uint32_t ale_character_bit_count = 7U; // 7-bit ASCII
inline constexpr std::uint32_t ale_characters_per_word = 3U;
inline constexpr std::uint32_t ale_character_mask = 0x7FU;

// The char boundary. Text arrives as std::string_view / char, whose signedness is the
// platform's; an ALE character is its 7-bit code. std::char_traits is the standard's own
// char <-> int conversion (to_int_type reads the char as unsigned char, 0..255), so no code
// here depends on whether char is signed, and no site spells the conversion by hand.
[[nodiscard]] constexpr std::uint32_t ascii_code(char character) noexcept
{
    return ::modem::common::to_unsigned(std::char_traits<char>::to_int_type(character));
}

// The char for a 7-bit character code (masked, so 0..127 always round-trips).
[[nodiscard]] constexpr char ascii_char(std::uint32_t code) noexcept
{
    return std::char_traits<char>::to_char_type(::modem::common::narrow<int>(code & ale_character_mask));
}

// ASCII upper case; anything outside 'a'..'z' is returned unchanged.
[[nodiscard]] constexpr char ascii_upper(char character) noexcept
{
    return ((character >= 'a') && (character <= 'z')) ? ascii_char(ascii_code(character) - (ascii_code('a') - ascii_code('A'))) : character;
}

// Build a 24-bit basic word from a word type and three 7-bit ASCII characters.
// Characters are masked to 7 bits; the caller is responsible for using only the
// ASCII subset the protocol allows (address/alphabet rules are a higher layer).
[[nodiscard]] constexpr std::uint32_t ale_pack_word(Ale2GWordType type, char character1, char character2, char character3) noexcept
{
    return ((std::to_underlying(type) & 0x07U) << 21U) | ((ascii_code(character1) & ale_character_mask) << 14U) | ((ascii_code(character2) & ale_character_mask) << 7U) |
           (ascii_code(character3) & ale_character_mask);
}

// Build a 24-bit word from a type and a 21-bit unformatted data field (the
// optional non-ASCII form of the data field, A.5.2.3.1).
[[nodiscard]] constexpr std::uint32_t ale_pack_word_raw(Ale2GWordType type, std::uint32_t data21) noexcept
{
    return ((std::to_underlying(type) & 0x07U) << 21U) | (data21 & 0x001FFFFFU);
}

[[nodiscard]] constexpr Ale2GWordType ale_word_type(std::uint32_t word24) noexcept
{
    return ale_word_types[(word24 >> 21U) & 0x07U];
}

// The table is in preamble order: packing each entry puts its own index in the preamble.
[[nodiscard]] consteval bool ale_word_types_in_preamble_order() noexcept
{
    for (std::uint32_t preamble = 0U; preamble < ale_word_types.size(); ++preamble)
    {
        if (ale_pack_word_raw(ale_word_types[preamble], 0U) != (preamble << 21U))
        {
            return false;
        }
    }

    return true;
}

static_assert(ale_word_types_in_preamble_order(), "Table A-VIII: ale_word_types[p] has preamble p");

// Table A-VIII's mnemonic for a word type, and its inverse.
//
// Here rather than in each tool because it is a property of the standard's table, not
// of any one program's output format - and it was written out three separate times
// across the ALE tools before it lived here, which is three chances for a log to
// disagree with a command line about what a word type is called.
[[nodiscard]] constexpr std::string_view ale_word_type_name(Ale2GWordType type) noexcept
{
    switch (type)
    {
    case Ale2GWordType::data:
        return "DATA";

    case Ale2GWordType::thru:
        return "THRU";

    case Ale2GWordType::to:
        return "TO";

    case Ale2GWordType::twas:
        return "TWAS";

    case Ale2GWordType::from:
        return "FROM";

    case Ale2GWordType::tis:
        return "TIS";

    case Ale2GWordType::cmd:
        return "CMD";

    case Ale2GWordType::rep:
        return "REP";
    }

    return "?";
}

// Parse a mnemonic, case-insensitively for ASCII. Returns false and leaves `type`
// untouched when the text names no word type.
[[nodiscard]] constexpr bool ale_parse_word_type(std::string_view text, Ale2GWordType& type) noexcept
{
    for (const Ale2GWordType candidate : ale_word_types)
    {
        const std::string_view name = ale_word_type_name(candidate);

        if (name.size() != text.size())
        {
            continue;
        }

        bool matches = true;

        for (std::size_t index = 0U; index < name.size(); ++index)
        {
            if (ascii_upper(text[index]) != name[index])
            {
                matches = false;
                break;
            }
        }

        if (matches)
        {
            type = candidate;
            return true;
        }
    }

    return false;
}

[[nodiscard]] constexpr std::uint32_t ale_word_data_field(std::uint32_t word24) noexcept
{
    return word24 & 0x001FFFFFU;
}

// Character 0 is the leading character (W4-W10), 2 the trailing (W18-W24).
//
// `index` is MASKED to the three characters a word actually has. Without it, index 3
// computes `14 - 21` in unsigned arithmetic, which wraps to 4294967289 and makes the
// shift UNDEFINED - not a wrong answer, an undefined one, in a constexpr function on
// the decode path. Masking matches `ale_tone_for_symbol` in the profile header, which
// defends its own index the same way; the convention should be applied in both places
// or neither.
[[nodiscard]] constexpr char ale_word_character(std::uint32_t word24, std::size_t index) noexcept
{
    const std::size_t position = index % ale_characters_per_word;
    const std::size_t shift = 14U - (position * ale_character_bit_count);
    return ascii_char(word24 >> shift);
}

} // namespace modem::m141
