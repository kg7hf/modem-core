// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// DBM tests (A.5.7.4): the block-code / geometry codec checked against tables A-XXXIV/A-XXXV and figures
// A-50/A-51, the CMD DBM word layout, the uncoded-field build (message + '1' stuff + CRC), and the
// Golay per-row interleaver with its exact inverse - including per-row error correction and full
// BASIC binary/ASCII round-trips. No test asserts a DBM CRC value: the standard gives none, so the
// CRC convention is exercised for round-trip and corruption detection only (STD-AMB-003).

#include "modem/common/bits.hpp"
#include "modem/m141/fec/golay.hpp"
#include "modem/m141/fec/word_coding.hpp"
#include "modem/m141/orderwire/ale_dbm.hpp"
#include "modem/m141/words/ale_word.hpp"
#include "tests/ale_import/m141/ale_2g_test_support.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

namespace modem_test
{

using ::modem::common::Result;
using ::modem::m141::Ale2GDbmArq;
using ::modem::m141::Ale2GDbmControl;
using ::modem::m141::Ale2GDbmMode;
using ::modem::m141::Ale2GDecodedWord;
using ::modem::m141::Ale2GWordType;
using ::modem::m141::ale_build_dbm_arq_word;
using ::modem::m141::ale_build_dbm_null_word;
using ::modem::m141::ale_build_dbm_word;
using ::modem::m141::ale_character_bit_count;
using ::modem::m141::ale_dbm_announced_symbol_count;
using ::modem::m141::ale_dbm_arq_of_word;
using ::modem::m141::ale_dbm_ascii_characters;
using ::modem::m141::ale_dbm_basic_bc_for_bits;
using ::modem::m141::ale_dbm_basic_data_bits;
using ::modem::m141::ale_dbm_basic_depth;
using ::modem::m141::ale_dbm_bc_arq;
using ::modem::m141::ale_dbm_build_field;
using ::modem::m141::ale_dbm_capture_block;
using ::modem::m141::ale_dbm_decode_basic;
using ::modem::m141::ale_dbm_deinterleave;
using ::modem::m141::ale_dbm_emit_basic_binary;
using ::modem::m141::ale_dbm_emit_symbol_count;
using ::modem::m141::ale_dbm_encode_basic_ascii;
using ::modem::m141::ale_dbm_encode_basic_binary;
using ::modem::m141::ale_dbm_extended_bc_for_bits;
using ::modem::m141::ale_dbm_extended_data_bits;
using ::modem::m141::ale_dbm_extract_field;
using ::modem::m141::ale_dbm_field_bits;
using ::modem::m141::ale_dbm_interleave;
using ::modem::m141::ale_dbm_interleaver_depth;
using ::modem::m141::ale_dbm_mode_of_bc;
using ::modem::m141::ale_dbm_symbol_count;
using ::modem::m141::ale_dbm_word_block_code;
using ::modem::m141::ale_dbm_word_control;
using ::modem::m141::ale_decode_word;
using ::modem::m141::ale_is_dbm_arq_word;
using ::modem::m141::ale_is_dbm_null_word;
using ::modem::m141::ale_is_dbm_word;
using ::modem::m141::ale_pack_word;
using ::modem::m141::ale_symbols_per_word;
using ::modem::m141::ale_word_character;
using ::modem::m141::ale_word_type;

namespace
{

using namespace modem::m141;

[[nodiscard]] bool bit_at(std::span<const std::uint8_t> bits, std::size_t index) noexcept
{
    return ((bits[index >> 3U] >> (7U - (index & 7U))) & 1U) != 0U;
}

void test_dbm_block_code_codec() noexcept
{
    // Mode classification across table A-XXXIV boundaries.
    CHECK(ale_dbm_mode_of_bc(0U) == Ale2GDbmMode::null_word);
    CHECK(ale_dbm_mode_of_bc(1U) == Ale2GDbmMode::extended);
    CHECK(ale_dbm_mode_of_bc(445U) == Ale2GDbmMode::extended);
    CHECK(ale_dbm_mode_of_bc(446U) == Ale2GDbmMode::reserved);
    CHECK(ale_dbm_mode_of_bc(447U) == Ale2GDbmMode::reserved);
    CHECK(ale_dbm_mode_of_bc(448U) == Ale2GDbmMode::basic);
    CHECK(ale_dbm_mode_of_bc(1020U) == Ale2GDbmMode::basic);
    CHECK(ale_dbm_mode_of_bc(1021U) == Ale2GDbmMode::arq);
    CHECK(ale_dbm_mode_of_bc(1022U) == Ale2GDbmMode::reserved);
    CHECK(ale_dbm_mode_of_bc(1023U) == Ale2GDbmMode::reserved);

    // Interleaver depth, field bits and tone count (figure A-51).
    CHECK(ale_dbm_interleaver_depth(1U) == 49U);
    CHECK(ale_dbm_interleaver_depth(2U) == 98U);
    CHECK(ale_dbm_interleaver_depth(445U) == 21805U);
    CHECK(ale_dbm_interleaver_depth(448U) == 49U);
    CHECK(ale_dbm_interleaver_depth(0U) == 0U);
    CHECK(ale_dbm_interleaver_depth(1021U) == 0U);
    CHECK(ale_dbm_field_bits(49U) == 588U);
    CHECK(ale_dbm_symbol_count(49U) == 392U);
    CHECK(ale_dbm_symbol_count(98U) == 784U);

    // EXTENDED binary data = 12*ID - 16 (table A-XXXIV; corrects figure A-50 note 6).
    CHECK(ale_dbm_extended_data_bits(1U) == 572U);
    CHECK(ale_dbm_extended_data_bits(2U) == 1160U);
    CHECK(ale_dbm_extended_data_bits(445U) == 261644U);

    // BASIC exact sizing: BC = 448 + n.
    CHECK(ale_dbm_basic_bc_for_bits(0U).value() == 448U);
    CHECK(ale_dbm_basic_bc_for_bits(572U).value() == 1020U);
    CHECK(!ale_dbm_basic_bc_for_bits(573U).has_value());
    CHECK(ale_dbm_basic_data_bits(448U) == 0U);
    CHECK(ale_dbm_basic_data_bits(1020U) == 572U);

    // EXTENDED smallest block for a bit count: capacity = 588*BC - 16 (CRC subtracted ONCE from the
    // whole field, "by 588" per table A-XXXIV), so the selector is ceil((bits+16)/588).
    CHECK(ale_dbm_extended_bc_for_bits(1U).value() == 1U);
    CHECK(ale_dbm_extended_bc_for_bits(572U).value() == 1U); // BC=1 holds exactly 572
    CHECK(ale_dbm_extended_bc_for_bits(573U).value() == 2U);
    CHECK(ale_dbm_extended_bc_for_bits(1145U).value() == 2U); // was off-by-one to 3 (per-block CRC bug)
    CHECK(ale_dbm_extended_bc_for_bits(1160U).value() == 2U); // BC=2 holds exactly 1160
    CHECK(ale_dbm_extended_bc_for_bits(1161U).value() == 3U);
    CHECK(ale_dbm_extended_bc_for_bits(261644U).value() == 445U); // the maximum, previously unencodable
    CHECK(!ale_dbm_extended_bc_for_bits(261645U).has_value());    // one past the maximum

    // The selector agrees with the capacity helper for every BC it returns.
    for (const std::size_t bits : {std::size_t{1U}, std::size_t{572U}, std::size_t{573U}, std::size_t{1145U}, std::size_t{1160U}, std::size_t{261644U}})
    {
        const std::size_t bc = ale_dbm_extended_bc_for_bits(bits).value();
        CHECK(ale_dbm_extended_data_bits(bc) >= bits);                     // the chosen block holds the data
        CHECK((bc == 1U) || (ale_dbm_extended_data_bits(bc - 1U) < bits)); // and is smallest
    }
}

void test_dbm_word_layout() noexcept
{
    // The CMD DBM word: CMD preamble, C1 = 'b', KB4..KB1, BC10..BC1 (table A-XXXV).
    const Ale2GDbmControl control{true, false, true, false}; // KB4=1, KB3=0, KB2=1, KB1=0
    const std::uint32_t word = ale_build_dbm_word(control, 700U);
    CHECK(ale_word_type(word) == Ale2GWordType::cmd);
    CHECK(ale_word_character(word, 0U) == 'b');
    CHECK(ale_is_dbm_word(word));
    CHECK(ale_dbm_word_block_code(word) == 700U);
    const Ale2GDbmControl decoded = ale_dbm_word_control(word);
    CHECK(decoded.arq && !decoded.ascii && decoded.message && !decoded.sequence);

    // A DTM word ('d') is not a DBM word.
    CHECK(!ale_is_dbm_word(ale_pack_word(Ale2GWordType::cmd, 'd', '0', '0')));
}

void test_dbm_field_build_extract() noexcept
{
    // Build a BASIC field from a 100-bit message, then verify and extract it.
    std::array<std::uint8_t, 13U> message{};
    for (std::size_t index = 0U; index < message.size(); ++index)
    {
        message[index] = ::modem::common::low_bits<8U>(0xA5U ^ (index * 7U));
    }
    const std::size_t message_bits = 100U;

    std::array<std::uint8_t, 74U> field{}; // ceil(588/8)
    const Result<std::size_t> built = ale_dbm_build_field(message, message_bits, ale_dbm_basic_depth, field);
    CHECK(built.has_value());
    CHECK(built.value() == 588U);

    // Stuff bits between the message and the CRC are '1' (figure A-50 note 2).
    CHECK(bit_at(field, message_bits));
    CHECK(bit_at(field, 588U - 16U - 1U));

    std::array<std::uint8_t, 13U> recovered{};
    const Result<std::size_t> extracted = ale_dbm_extract_field(field, ale_dbm_basic_depth, message_bits, recovered);
    CHECK(extracted.has_value());
    CHECK(extracted.value() == message_bits);
    for (std::size_t bit = 0U; bit < message_bits; ++bit)
    {
        CHECK(bit_at(recovered, bit) == bit_at(message, bit));
    }

    // A corrupted field bit fails the CRC.
    std::array<std::uint8_t, 74U> tampered = field;
    tampered[0] ^= 0x80U;
    CHECK(!ale_dbm_extract_field(tampered, ale_dbm_basic_depth, message_bits, recovered).has_value());

    // A message with no room for the CRC is rejected.
    std::array<std::uint8_t, 74U> guard{};
    CHECK(!ale_dbm_build_field(message, ale_dbm_field_bits(ale_dbm_basic_depth) - 8U, ale_dbm_basic_depth, guard).has_value());
}

void test_dbm_interleaver_roundtrip() noexcept
{
    // A clean interleave -> deinterleave restores the field exactly, at ID=49 and one EXTENDED depth.
    constexpr std::size_t widest_depth = 2U * ale_dbm_basic_depth;
    constexpr std::size_t spare_bits = ale_dbm_crc_bits + 8U; // room for the CRC and a few stuff bits
    for (const std::size_t depth : {ale_dbm_basic_depth, widest_depth})
    {
        const std::size_t m = ale_dbm_field_bits(depth);
        std::array<std::uint8_t, 144U> message{}; // ceil((98*12 - 24)/8) = 144 octets: the widest depth's whole message
        static_assert(message.size() * 8U >= ale_dbm_field_bits(widest_depth) - spare_bits);
        for (std::size_t index = 0U; index < message.size(); ++index)
        {
            message[index] = ::modem::common::low_bits<8U>((index * 31U) + 5U);
        }

        std::array<std::uint8_t, 147U> field{}; // ceil(98*12/8) = 147
        static_assert(field.size() * 8U >= ale_dbm_field_bits(widest_depth));
        const std::size_t message_bits = m - spare_bits;
        CHECK(ale_dbm_build_field(std::span<const std::uint8_t>{message}.first((message_bits + 7U) / 8U), message_bits, depth, field).has_value());

        std::array<std::uint8_t, 784U> symbols{}; // 8*98
        static_assert(symbols.size() >= ale_dbm_symbol_count(widest_depth));
        const Result<std::size_t> tones = ale_dbm_interleave(field, depth, symbols);
        CHECK(tones.has_value());
        CHECK(tones.value() == ale_dbm_symbol_count(depth));

        // Every tone is a legal tribit (0..7).
        for (std::size_t tone = 0U; tone < tones.value(); ++tone)
        {
            CHECK(symbols[tone] < 8U);
        }

        std::array<std::uint8_t, 147U> recovered{};
        static_assert(recovered.size() == field.size());
        std::size_t corrected = 0U;
        std::size_t uncorrectable = 0U;
        const Result<std::size_t> back = ale_dbm_deinterleave(std::span<const std::uint8_t>{symbols}.first(tones.value()), depth, recovered, corrected, uncorrectable);
        CHECK(back.has_value());
        CHECK(back.value() == m);
        CHECK(corrected == 0U);
        CHECK(uncorrectable == 0U);
        for (std::size_t byte = 0U; byte < (m + 7U) / 8U; ++byte)
        {
            CHECK(recovered[byte] == field[byte]);
        }
    }
}

void test_dbm_error_correction() noexcept
{
    // The deep interleave spreads a burst across rows so per-row Golay (t=3) can correct it.
    std::array<std::uint8_t, 72U> message{};
    for (std::size_t index = 0U; index < message.size(); ++index)
    {
        message[index] = ::modem::common::low_bits<8U>(0x3CU + index);
    }
    std::array<std::uint8_t, 74U> field{};
    const std::size_t message_bits = 400U;
    CHECK(ale_dbm_build_field(message, message_bits, ale_dbm_basic_depth, field).has_value());

    std::array<std::uint8_t, 392U> symbols{};
    CHECK(ale_dbm_interleave(field, ale_dbm_basic_depth, symbols).has_value());

    // Corrupt several consecutive tones (a burst). Consecutive tones are consecutive readout
    // positions, which land in the SAME column across different rows, so each affected row takes
    // only a bit or two - within Golay's correction radius.
    for (std::size_t tone = 10U; tone < 16U; ++tone)
    {
        symbols[tone] = symbols[tone] ^ 0x7U;
    }

    std::array<std::uint8_t, 74U> recovered{};
    std::size_t corrected = 0U;
    std::size_t uncorrectable = 0U;
    CHECK(ale_dbm_deinterleave(symbols, ale_dbm_basic_depth, recovered, corrected, uncorrectable).has_value());
    CHECK(corrected > 0U);      // errors were present and corrected
    CHECK(uncorrectable == 0U); // the burst was spread thin enough to correct every row
    for (std::size_t byte = 0U; byte < (588U + 7U) / 8U; ++byte)
    {
        CHECK(recovered[byte] == field[byte]);
    }
}

void test_dbm_basic_binary_roundtrip() noexcept
{
    const std::array<std::uint8_t, 20U> payload = {0xDE, 0xAD, 0xBE, 0xEF, 0x01, 0x23, 0x45, 0x67, 0x89, 0xAB, 0xCD, 0xEF, 0xFE, 0xDC, 0xBA, 0x98, 0x76, 0x54, 0x32, 0x10};
    const std::size_t bit_count = 155U;

    std::uint32_t cmd_word = 0U;
    std::array<std::uint8_t, 392U> symbols{};
    const Ale2GDbmControl control{false, false, false, true};
    const Result<std::size_t> encoded = ale_dbm_encode_basic_binary(payload, bit_count, control, cmd_word, symbols);
    CHECK(encoded.has_value());
    CHECK(encoded.value() == 392U);
    CHECK(ale_is_dbm_word(cmd_word));
    CHECK(ale_dbm_mode_of_bc(ale_dbm_word_block_code(cmd_word)) == Ale2GDbmMode::basic);
    CHECK(!ale_dbm_word_control(cmd_word).ascii);
    CHECK(ale_dbm_basic_data_bits(ale_dbm_word_block_code(cmd_word)) == bit_count);

    std::array<std::uint8_t, 20U> out{};
    std::size_t decoded_bits = 0U;
    bool crc_ok = false;
    const Result<std::size_t> decoded = ale_dbm_decode_basic(cmd_word, symbols, out, decoded_bits, crc_ok);
    CHECK(decoded.has_value());
    CHECK(decoded_bits == bit_count);
    CHECK(crc_ok);
    for (std::size_t bit = 0U; bit < bit_count; ++bit)
    {
        CHECK(bit_at(out, bit) == bit_at(payload, bit));
    }

    // A corrupted block beyond Golay's reach still decodes but reports a bad CRC. The deep
    // interleave spreads a burst across rows so Golay corrects it, so to defeat one row's Golay
    // (t=3) the corruption is CONCENTRATED: flip five columns of row 0 (five errors in one
    // codeword), which the row cannot correct, so its data comes out wrong and the CRC fails.
    std::array<std::uint8_t, 392U> broken = symbols;
    for (std::size_t column = 0U; column < 5U; ++column)
    {
        const std::size_t position = (column * ale_dbm_basic_depth) + 0U; // row 0, columns 0..4
        const std::size_t tone = position / 3U;
        const std::size_t shift = 2U - (position % 3U);
        broken[tone] = ::modem::common::low_bits<8U>(broken[tone] ^ (1U << shift));
    }
    std::size_t broken_bits = 0U;
    bool broken_crc = true;
    CHECK(ale_dbm_decode_basic(cmd_word, broken, out, broken_bits, broken_crc).has_value());
    CHECK(!broken_crc);
}

void test_dbm_basic_ascii_roundtrip() noexcept
{
    const std::string_view text = "THE QUICK BROWN FOX JUMPS OVER THE LAZY DOG";
    std::uint32_t cmd_word = 0U;
    std::array<std::uint8_t, 392U> symbols{};
    const Ale2GDbmControl control{false, true, false, false};
    const Result<std::size_t> encoded = ale_dbm_encode_basic_ascii(text, control, cmd_word, symbols);
    CHECK(encoded.has_value());
    CHECK(encoded.value() == 392U);
    CHECK(ale_dbm_word_control(cmd_word).ascii);
    CHECK(ale_dbm_basic_data_bits(ale_dbm_word_block_code(cmd_word)) == ale_character_bit_count * text.size());

    std::array<std::uint8_t, 64U> out{};
    std::size_t decoded_bits = 0U;
    bool crc_ok = false;
    CHECK(ale_dbm_decode_basic(cmd_word, symbols, out, decoded_bits, crc_ok).has_value());
    CHECK(crc_ok);
    CHECK(ale_dbm_ascii_characters(decoded_bits) == text.size());

    // Unpack the 7-bit characters back to text.
    std::array<char, 64U> chars{};
    for (std::size_t index = 0U; index < text.size(); ++index)
    {
        std::uint32_t value = 0U;
        for (std::size_t bit = 0U; bit < ale_character_bit_count; ++bit)
        {
            value = (value << 1U) | (bit_at(out, (ale_character_bit_count * index) + bit) ? 1U : 0U);
        }
        chars[index] = ::modem::m141::ascii_char(value);
    }
    CHECK(std::string_view(chars.data(), text.size()) == text);

    // Guards: empty and over-long ASCII.
    CHECK(!ale_dbm_encode_basic_ascii("", control, cmd_word, symbols).has_value());
    char too_long[82];
    for (char& character : too_long)
    {
        character = 'A';
    }
    CHECK(!ale_dbm_encode_basic_ascii(std::string_view{too_long, sizeof(too_long)}, control, cmd_word, symbols).has_value());
}

void test_dbm_arq_null_words() noexcept
{
    for (std::uint8_t bits = 0U; bits < 16U; ++bits)
    {
        const Ale2GDbmArq arq{(bits & 0x8U) != 0U, (bits & 0x4U) != 0U, (bits & 0x2U) != 0U, (bits & 0x1U) != 0U};
        const std::uint32_t word = ale_build_dbm_arq_word(arq);
        CHECK(ale_is_dbm_arq_word(word));
        CHECK(ale_dbm_word_block_code(word) == ale_dbm_bc_arq); // 1021
        const Ale2GDbmArq back = ale_dbm_arq_of_word(word);
        CHECK((back.nak == arq.nak) && (back.pause == arq.pause));
        CHECK((back.message == arq.message) && (back.sequence == arq.sequence));
    }

    const std::uint32_t null_word = ale_build_dbm_null_word(Ale2GDbmControl{true, true, false, false});
    CHECK(ale_is_dbm_null_word(null_word));
    CHECK(ale_dbm_mode_of_bc(ale_dbm_word_block_code(null_word)) == Ale2GDbmMode::null_word);
}

void test_dbm_emit_and_capture() noexcept
{
    // Emit a BASIC block: 49 CMD tones + 392 block tones = 441; the first 49 decode to the CMD word,
    // and capture recovers the message.
    const std::array<std::uint8_t, 20U> payload = {0xDE, 0xAD, 0xBE, 0xEF, 0x01, 0x23, 0x45, 0x67, 0x89, 0xAB, 0xCD, 0xEF, 0xFE, 0xDC, 0xBA, 0x98, 0x76, 0x54, 0x32, 0x10};
    const std::size_t bit_count = 155U;

    std::array<std::uint8_t, 512U> symbols{};
    const Ale2GDbmControl control{false, false, false, true};
    const Result<std::size_t> emitted = ale_dbm_emit_basic_binary(payload, bit_count, control, symbols);
    CHECK(emitted.has_value());
    CHECK(emitted.value() == 441U);
    CHECK(ale_dbm_emit_symbol_count(ale_dbm_basic_bc_for_bits(bit_count).value()) == 441U);

    // The first 49 tones decode back to the CMD DBM word.
    std::array<std::uint8_t, ale_symbols_per_word> cmd_symbols{};
    for (std::size_t index = 0U; index < ale_symbols_per_word; ++index)
    {
        cmd_symbols[index] = symbols[index];
    }
    const Ale2GDecodedWord decoded_cmd = ale_decode_word(std::span<const std::uint8_t, ale_symbols_per_word>{cmd_symbols});
    CHECK(decoded_cmd.valid);
    CHECK(ale_is_dbm_word(decoded_cmd.word));
    CHECK(ale_dbm_announced_symbol_count(decoded_cmd.word) == 392U);

    // Capture the block tones after the CMD word.
    std::array<std::uint8_t, 20U> out{};
    std::size_t out_bits = 0U;
    bool crc_ok = false;
    std::size_t corrected = 0U;
    std::size_t uncorrectable = 0U;
    const Result<std::size_t> captured =
        ale_dbm_capture_block(decoded_cmd.word, std::span<const std::uint8_t>{symbols.data() + ale_symbols_per_word, 392U}, out, out_bits, crc_ok, corrected, uncorrectable);
    CHECK(captured.has_value());
    CHECK(out_bits == bit_count);
    CHECK(crc_ok);
    for (std::size_t bit = 0U; bit < bit_count; ++bit)
    {
        const std::uint32_t in_bit = (payload[bit / 8U] >> (7U - (bit % 8U))) & 0x1U;
        const std::uint32_t out_bit = (out[bit / 8U] >> (7U - (bit % 8U))) & 0x1U;
        CHECK(in_bit == out_bit);
    }

    // A NULL/ARQ word carries no block and is rejected by capture.
    CHECK(!ale_dbm_capture_block(ale_build_dbm_arq_word(Ale2GDbmArq{}), std::span<const std::uint8_t>{symbols.data(), 0U}, out, out_bits, crc_ok, corrected, uncorrectable).has_value());
}

} // namespace

void run_ale_2g_dbm_tests() noexcept
{
    test_dbm_block_code_codec();
    test_dbm_word_layout();
    test_dbm_field_build_extract();
    test_dbm_interleaver_roundtrip();
    test_dbm_error_correction();
    test_dbm_basic_binary_roundtrip();
    test_dbm_basic_ascii_roundtrip();
    test_dbm_arq_null_words();
    test_dbm_emit_and_capture();
}

} // namespace modem_test
