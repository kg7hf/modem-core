// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// Word-coding tests: the executable form of MIL-STD-188-141D Appendix A
// A.5.2.2.3-.4 and A.5.2.3.1, validated against the two complete worked frames in
// core/MIL-STD-188-141D/M110-141D-2G-ALE-standards-facts.md section 7.2 - a full ALE word
// carried all the way to its 49 on-air tribits, and back.

#include "modem/common/bits.hpp"
#include "modem/m141/fec/word_coding.hpp"
#include "modem/m141/words/ale_word.hpp"
#include "tests/ale_import/m141/ale_2g_test_support.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>
#include <utility>

namespace modem_test
{

using ::modem::m141::Ale2GDecodedWord;
using ::modem::m141::Ale2GEncodedWord;
using ::modem::m141::Ale2GWordType;
using ::modem::m141::ale_bits_per_symbol;
using ::modem::m141::ale_coded_bit_count;
using ::modem::m141::ale_decode_word;
using ::modem::m141::ale_encode_word;
using ::modem::m141::ale_frame_bit_count;
using ::modem::m141::ale_pack_word;
using ::modem::m141::ale_pack_word_raw;
using ::modem::m141::ale_stuff_bit_value;
using ::modem::m141::ale_symbols_per_word;
using ::modem::m141::ale_word_character;
using ::modem::m141::ale_word_data_field;
using ::modem::m141::ale_word_type;

namespace
{

using namespace modem::m141;

// TO 'ABC' (standards-facts 6.2): word 0x506143, wordA 0x506AB7, wordB 0x143BAE.
constexpr std::uint32_t to_abc_word = 0x506143U;
constexpr std::uint32_t to_abc_word_a = 0x506AB7U;
constexpr std::uint32_t to_abc_word_b = 0x143BAEU;
constexpr std::string_view to_abc_interleaved{"001000110001000000101101110011011100111001111110"};
constexpr std::array<std::uint8_t, ale_symbols_per_word> to_abc_symbols{{
    1U, 0U, 6U, 1U, 0U, 0U, 5U, 5U, 6U, 3U, 3U, 4U, 7U, 1U, 7U, 6U, 0U, 4U, 3U, 0U, 4U, 0U, 2U, 6U, 7U, 1U, 5U, 6U, 3U, 4U, 7U, 7U, 0U, 2U, 1U, 4U, 2U, 0U, 1U, 3U, 3U, 4U, 6U, 7U, 1U, 6U, 3U, 7U, 4U,
}};

// TIS 'K7A' (standards-facts 6.2): word 0xB2DBC1, wordA 0xB2DA2C, wordB 0xBC1B32.
constexpr std::uint32_t tis_k7a_word = 0xB2DBC1U;
constexpr std::uint32_t tis_k7a_word_a = 0xB2DA2CU;
constexpr std::uint32_t tis_k7a_word_b = 0xBC1B32U;
constexpr std::array<std::uint8_t, ale_symbols_per_word> tis_k7a_symbols{{
    6U, 3U, 6U, 5U, 4U, 2U, 4U, 3U, 6U, 3U, 2U, 0U, 6U, 6U, 4U, 4U, 3U, 1U, 7U, 2U, 6U, 1U, 2U, 1U, 7U, 1U, 5U, 0U, 3U, 3U, 2U, 2U, 1U, 4U, 7U, 5U, 3U, 0U, 5U, 0U, 7U, 4U, 6U, 4U, 1U, 5U, 5U, 1U, 0U,
}};

// Flip one frame-bit position inside one of the three transmitted copies, by
// reaching into the symbol that carries it (copies are 49 bits, symbols 3 bits,
// so a copy boundary can fall inside a symbol - hence the arithmetic).
void flip_copy_bit(std::span<std::uint8_t, ale_symbols_per_word> symbols, std::size_t copy, std::size_t frame_index) noexcept
{
    const std::size_t stream_index = (copy * ale_frame_bit_count) + frame_index;
    const std::size_t symbol = stream_index / ale_bits_per_symbol;
    const std::size_t bit_in_symbol = stream_index % ale_bits_per_symbol;
    symbols[symbol] = ::modem::common::low_bits<8U>(symbols[symbol] ^ (1U << (ale_bits_per_symbol - 1U - bit_in_symbol)));
}

void check_golden_frame(std::uint32_t word, std::uint32_t expected_a, std::uint32_t expected_b, const std::array<std::uint8_t, ale_symbols_per_word>& expected_symbols) noexcept
{
    const Ale2GEncodedWord encoded = ale_encode_word(word);
    CHECK(encoded.word_a == expected_a);
    CHECK(encoded.word_b == expected_b);
    CHECK(encoded.frame[ale_coded_bit_count] == ale_stuff_bit_value); // S49 = 0

    for (std::size_t index = 0U; index < ale_symbols_per_word; ++index)
    {
        CHECK(encoded.symbols[index] == expected_symbols[index]);
    }

    // Clean round trip: the word comes back with no corrections and no disagreement.
    const Ale2GDecodedWord decoded = ale_decode_word(std::span<const std::uint8_t, ale_symbols_per_word>{encoded.symbols});
    CHECK(decoded.valid);
    CHECK(decoded.word == word);
    CHECK(decoded.errors_a == 0U);
    CHECK(decoded.errors_b == 0U);
    CHECK(decoded.vote_disagreements == 0U);
}

} // namespace

void run_ale_2g_word_coding_tests() noexcept
{
    // --- Word packing (A.5.2.3.1) -------------------------------------------------
    CHECK(ale_pack_word(Ale2GWordType::to, 'A', 'B', 'C') == to_abc_word);
    CHECK(ale_pack_word(Ale2GWordType::tis, 'K', '7', 'A') == tis_k7a_word);
    CHECK(ale_word_type(to_abc_word) == Ale2GWordType::to);
    CHECK(ale_word_type(tis_k7a_word) == Ale2GWordType::tis);
    CHECK(ale_word_character(to_abc_word, 0U) == 'A');
    CHECK(ale_word_character(to_abc_word, 1U) == 'B');
    CHECK(ale_word_character(to_abc_word, 2U) == 'C');
    CHECK(ale_word_character(tis_k7a_word, 0U) == 'K');
    CHECK(ale_word_character(tis_k7a_word, 1U) == '7');
    CHECK(ale_word_character(tis_k7a_word, 2U) == 'A');
    // Every word type's preamble is its enumerator value (Table A-VIII).
    CHECK(std::to_underlying(Ale2GWordType::data) == 0U);
    CHECK(std::to_underlying(Ale2GWordType::thru) == 1U);
    CHECK(std::to_underlying(Ale2GWordType::to) == 2U);
    CHECK(std::to_underlying(Ale2GWordType::twas) == 3U);
    CHECK(std::to_underlying(Ale2GWordType::from) == 4U);
    CHECK(std::to_underlying(Ale2GWordType::tis) == 5U);
    CHECK(std::to_underlying(Ale2GWordType::cmd) == 6U);
    CHECK(std::to_underlying(Ale2GWordType::rep) == 7U);
    // --- The two complete golden frames -------------------------------------------
    check_golden_frame(to_abc_word, to_abc_word_a, to_abc_word_b, to_abc_symbols);
    check_golden_frame(tis_k7a_word, tis_k7a_word_a, tis_k7a_word_b, tis_k7a_symbols);
    // --- The 48 interleaved bits of TO 'ABC', A1 B1 A2 B2 ... ---------------------
    {
        const Ale2GEncodedWord encoded = ale_encode_word(to_abc_word);
        CHECK(to_abc_interleaved.size() == ale_coded_bit_count);

        for (std::size_t index = 0U; index < ale_coded_bit_count; ++index)
        {
            CHECK(encoded.frame[index] == (::modem::m141::ascii_code(to_abc_interleaved[index]) - ::modem::m141::ascii_code('0')));
        }
    }
    // --- Majority vote: one whole copy destroyed, word still recovered -------------
    // Symbols 0..15 carry exactly the 48 coded bits of copy 0; XOR 7 flips all of them.
    {
        Ale2GEncodedWord encoded = ale_encode_word(to_abc_word);

        for (std::size_t symbol = 0U; symbol < 16U; ++symbol)
        {
            encoded.symbols[symbol] = encoded.symbols[symbol] ^ 0x07U;
        }

        const Ale2GDecodedWord decoded = ale_decode_word(std::span<const std::uint8_t, ale_symbols_per_word>{encoded.symbols});
        CHECK(decoded.valid);
        CHECK(decoded.word == to_abc_word);
        CHECK(decoded.errors_a == 0U);
        CHECK(decoded.errors_b == 0U);
        CHECK(decoded.vote_disagreements == ale_coded_bit_count); // all 48 votes split 2-1
    }
    // --- Golay correction behind a beaten vote: 3 errors corrected ----------------
    // Corrupting the SAME bit in two copies outvotes the third, so the error reaches
    // the Golay decoder. Three even positions put three errors into half A; t = 3 is
    // the most the code can correct, and it does.
    {
        Ale2GEncodedWord encoded = ale_encode_word(to_abc_word);
        const std::array<std::size_t, 3U> positions{{0U, 2U, 4U}}; // even -> word A

        for (const std::size_t position : positions)
        {
            flip_copy_bit(std::span<std::uint8_t, ale_symbols_per_word>{encoded.symbols}, 0U, position);
            flip_copy_bit(std::span<std::uint8_t, ale_symbols_per_word>{encoded.symbols}, 1U, position);
        }

        const Ale2GDecodedWord decoded = ale_decode_word(std::span<const std::uint8_t, ale_symbols_per_word>{encoded.symbols});
        CHECK(decoded.valid);
        CHECK(decoded.word == to_abc_word);
        CHECK(decoded.errors_a == 3U);
        CHECK(decoded.errors_b == 0U);
    }
    // --- Four errors in one half: detected, never silently miscorrected ------------
    {
        Ale2GEncodedWord encoded = ale_encode_word(to_abc_word);
        const std::array<std::size_t, 4U> positions{{0U, 2U, 4U, 6U}};

        for (const std::size_t position : positions)
        {
            flip_copy_bit(std::span<std::uint8_t, ale_symbols_per_word>{encoded.symbols}, 0U, position);
            flip_copy_bit(std::span<std::uint8_t, ale_symbols_per_word>{encoded.symbols}, 1U, position);
        }

        const Ale2GDecodedWord decoded = ale_decode_word(std::span<const std::uint8_t, ale_symbols_per_word>{encoded.symbols});
        CHECK(!decoded.valid);
        CHECK(decoded.errors_a == 4U);
    }

    // --- Exhaustive: every word type and a sweep of data fields round-trips --------
    for (const Ale2GWordType type : ale_word_types)
    {
        for (std::uint32_t data = 0U; data < 0x200000U; data += 0x3331U)
        {
            const std::uint32_t word = ale_pack_word_raw(type, data);
            const Ale2GEncodedWord encoded = ale_encode_word(word);
            const Ale2GDecodedWord decoded = ale_decode_word(std::span<const std::uint8_t, ale_symbols_per_word>{encoded.symbols});
            CHECK(decoded.valid);
            CHECK(decoded.word == word);

            // The unformatted 21-bit field survives the round trip and reads back
            // through its own accessor, not just through the packed word.
            CHECK(ale_word_data_field(decoded.word) == data);
        }
    }

    // --- The unformatted data field is not a hypothetical: a real vector carries one -
    // A.5.2.3.1 allows a word's 21 bits to be an unformatted field instead of three
    // 7-bit characters, and `ale_word_data_field` is the accessor for it. ION2G's LQA
    // orderwire word from the checked-in interop vector is exactly that case: read as
    // characters it is 'a' followed by two 0x7F (DEL), which is not text. Anything
    // displaying it as three characters is misreading it - which is why the rx tool
    // sanitizes non-printables for DISPLAY while the library keeps the bytes.
    {
        constexpr std::uint32_t ion2g_lqa_word = 0xD87FFFU;
        CHECK(ale_word_type(ion2g_lqa_word) == Ale2GWordType::cmd);
        CHECK(ale_word_data_field(ion2g_lqa_word) == 0x187FFFU);

        // Two of its three "characters" are DEL, so the field is binary, not ASCII.
        CHECK(ale_word_character(ion2g_lqa_word, 0U) == 'a');
        CHECK(ale_word_character(ion2g_lqa_word, 1U) == '\x7F');
        CHECK(ale_word_character(ion2g_lqa_word, 2U) == '\x7F');

        // And the raw packer is its exact inverse.
        CHECK(ale_pack_word_raw(Ale2GWordType::cmd, 0x187FFFU) == ion2g_lqa_word);
    }
}

} // namespace modem_test
