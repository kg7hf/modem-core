// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#include "modem/m141/orderwire/ale_dbm.hpp"

#include "modem/common/bits.hpp"
#include "modem/m141/fec/word_coding.hpp"

#include <array>

// =============================================================================
// ale_dbm.cpp - DBM (A.5.7.4) codec: BC/mode codec, CMD DBM word, field build, Golay interleaver.
// =============================================================================
// The geometry is checked against figures A-50/A-51 and tables A-XXXIV/A-XXXV. The interleaver walks the
// ID x 24 matrix once per row (one golay_encode per row), scattering each codeword's 24 bits to
// their column-major readout positions, so it needs no temporary matrix buffer; deinterleave is the
// exact inverse. See the CRC caveat in the header.
// =============================================================================

namespace modem::m141
{
namespace
{

// The DBM data CRC generator (A.5.6.1): X^16 + X^12 + X^5 + 1.
inline constexpr std::uint32_t dbm_crc_polynomial = 0x1021U;

// The 16 bits of the CRC register, held in a std::uint32_t.
inline constexpr std::uint32_t dbm_crc_register_mask = 0xFFFFU;

[[nodiscard]] constexpr bool get_bit(std::span<const std::uint8_t> bits, std::size_t index) noexcept
{
    return ((bits[index >> 3U] >> (7U - (index & 7U))) & 1U) != 0U;
}

constexpr void set_bit(std::span<std::uint8_t> bits, std::size_t index, bool value) noexcept
{
    bits[index >> 3U] = ::modem::common::with_bit(bits[index >> 3U], 7U - (index & 7U), value); // MSB first
}

[[nodiscard]] constexpr std::size_t bytes_for_bits(std::size_t bits) noexcept
{
    return (bits + 7U) / 8U;
}

// The 16-bit FCS stored as the last 16 field bits (X15..X0, MSB first).
[[nodiscard]] std::uint32_t stored_fcs(std::span<const std::uint8_t> field, std::size_t m) noexcept
{
    std::uint32_t fcs = 0U;

    for (std::size_t j = 0U; j < ale_dbm_crc_bits; ++j)
    {
        fcs = (fcs << 1U) | (get_bit(field, (m - ale_dbm_crc_bits) + j) ? 1U : 0U);
    }

    return fcs;
}

[[nodiscard]] bool field_crc_ok(std::span<const std::uint8_t> field, std::size_t m) noexcept
{
    return ale_dbm_fcs(field, m - ale_dbm_crc_bits) == stored_fcs(field, m);
}

// Encode the block from a caller-supplied field, once the CMD word has been formed.
[[nodiscard]] ::modem::common::Result<std::size_t> encode_basic_bits(std::span<const std::uint8_t> message, std::size_t bit_count, Ale2GDbmControl control, std::size_t block_code,
                                                                     std::uint32_t& cmd_word_out, std::span<std::uint8_t> symbols_out) noexcept
{
    cmd_word_out = ale_build_dbm_word(control, block_code);

    std::array<std::uint8_t, bytes_for_bits(ale_dbm_basic_field_bits)> field{};
    const ::modem::common::Result<std::size_t> built = ale_dbm_build_field(message, bit_count, ale_dbm_basic_depth, field);

    if (!built.has_value())
    {
        return built.error();
    }

    return ale_dbm_interleave(field, ale_dbm_basic_depth, symbols_out);
}

} // namespace

// -----------------------------------------------------------------------------
// BC / geometry codec checked against tables A-XXXIV / A-XXXV (figures A-50 / A-51).
// -----------------------------------------------------------------------------
static_assert(ale_dbm_mode_of_bc(0U) == Ale2GDbmMode::null_word, "BC 0 is NULL");
static_assert(ale_dbm_mode_of_bc(1U) == Ale2GDbmMode::extended, "BC 1 is EXTENDED");
static_assert(ale_dbm_mode_of_bc(445U) == Ale2GDbmMode::extended, "BC 445 is EXTENDED");
static_assert(ale_dbm_mode_of_bc(446U) == Ale2GDbmMode::reserved, "BC 446 is reserved");
static_assert(ale_dbm_mode_of_bc(447U) == Ale2GDbmMode::reserved, "BC 447 is reserved");
static_assert(ale_dbm_mode_of_bc(448U) == Ale2GDbmMode::basic, "BC 448 is BASIC");
static_assert(ale_dbm_mode_of_bc(1020U) == Ale2GDbmMode::basic, "BC 1020 is BASIC");
static_assert(ale_dbm_mode_of_bc(1021U) == Ale2GDbmMode::arq, "BC 1021 is ARQ");
static_assert(ale_dbm_mode_of_bc(1022U) == Ale2GDbmMode::reserved, "BC 1022 is reserved");
static_assert(ale_dbm_mode_of_bc(1023U) == Ale2GDbmMode::reserved, "BC 1023 is reserved");
static_assert(ale_dbm_interleaver_depth(1U) == 49U, "table A-XXXIV: EXTENDED BC=1 -> ID 49");
static_assert(ale_dbm_interleaver_depth(445U) == 21805U, "table A-XXXIV: EXTENDED BC=445 -> ID 21805");
static_assert(ale_dbm_interleaver_depth(448U) == 49U, "table A-XXXIV: BASIC -> ID 49");
static_assert(ale_dbm_field_bits(49U) == 588U, "figure A-51: ID 49 -> 588 field bits");
static_assert(ale_dbm_symbol_count(49U) == 392U, "figure A-51: ID 49 -> 392 tones");
static_assert(ale_dbm_extended_data_bits(1U) == 572U, "table A-XXXIV: EXTENDED BC=1 -> 572 binary bits");
static_assert(ale_dbm_extended_data_bits(445U) == 261644U, "table A-XXXIV: EXTENDED BC=445 -> 261644 binary bits");
static_assert(ale_dbm_basic_bc_for_bits(0U).value() == 448U, "table A-XXXIV: BASIC 0 bits -> BC 448");
static_assert(ale_dbm_basic_bc_for_bits(572U).value() == 1020U, "table A-XXXIV: BASIC 572 bits -> BC 1020");
static_assert(ale_dbm_basic_data_bits(448U) == 0U, "table A-XXXIV: BC 448 -> 0 bits");
static_assert(ale_dbm_basic_data_bits(1020U) == 572U, "table A-XXXIV: BC 1020 -> 572 bits");
static_assert(ale_is_dbm_word(ale_build_dbm_word(Ale2GDbmControl{}, 448U)), "a built DBM word is a DBM word");
static_assert(ale_dbm_word_block_code(ale_build_dbm_word(Ale2GDbmControl{}, 448U)) == 448U, "BC survives the round trip");
static_assert(ale_is_dbm_arq_word(ale_build_dbm_arq_word(Ale2GDbmArq{true, false, false, true})), "ARQ word (BC=1021)");
static_assert(ale_is_dbm_null_word(ale_build_dbm_null_word(Ale2GDbmControl{})), "NULL word (BC=0)");
static_assert(ale_dbm_emit_symbol_count(448U) == 441U, "BASIC emit = 49 + 392 tones");
static_assert(ale_dbm_announced_symbol_count(ale_build_dbm_word(Ale2GDbmControl{}, 448U)) == 392U, "BASIC block = 392 tones");

std::uint32_t ale_dbm_fcs(std::span<const std::uint8_t> bits, std::size_t bit_count) noexcept
{
    std::uint32_t crc = dbm_crc_register_mask; // register all ones (A.5.6.1)

    for (std::size_t index = 0U; index < bit_count; ++index)
    {
        const bool input = get_bit(bits, index);
        const bool top = (crc & 0x8000U) != 0U;
        crc = (crc << 1U) & dbm_crc_register_mask;

        if (input != top)
        {
            crc ^= dbm_crc_polynomial;
        }
    }

    return ~crc & dbm_crc_register_mask; // one's complement
}

::modem::common::Result<std::size_t> ale_dbm_build_field(std::span<const std::uint8_t> message, std::size_t message_bits, std::size_t depth, std::span<std::uint8_t> field_out) noexcept
{
    const std::size_t m = ale_dbm_field_bits(depth);

    if (message_bits + ale_dbm_crc_bits > m)
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_dbm_build_field: message leaves no room for the CRC"};
    }

    if (message.size() < bytes_for_bits(message_bits))
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_dbm_build_field: message shorter than message_bits"};
    }

    if (field_out.size() < bytes_for_bits(m))
    {
        return ::modem::common::Status{::modem::common::StatusCode::buffer_too_small, "ale_dbm_build_field: field output too small"};
    }

    for (std::size_t byte = 0U; byte < bytes_for_bits(m); ++byte)
    {
        field_out[byte] = 0U;
    }

    for (std::size_t bit = 0U; bit < message_bits; ++bit)
    {
        set_bit(field_out, bit, get_bit(message, bit));
    }

    // Stuff bits are '1' (figure A-50 note 2), between the message and the trailing CRC.
    for (std::size_t bit = message_bits; bit < (m - ale_dbm_crc_bits); ++bit)
    {
        set_bit(field_out, bit, true);
    }

    const std::uint32_t fcs = ale_dbm_fcs(field_out, m - ale_dbm_crc_bits);

    for (std::size_t j = 0U; j < ale_dbm_crc_bits; ++j)
    {
        set_bit(field_out, (m - ale_dbm_crc_bits) + j, ((fcs >> (15U - j)) & 0x1U) != 0U);
    }

    return m;
}

::modem::common::Result<std::size_t> ale_dbm_extract_field(std::span<const std::uint8_t> field, std::size_t depth, std::size_t message_bits, std::span<std::uint8_t> message_out) noexcept
{
    const std::size_t m = ale_dbm_field_bits(depth);

    if ((message_bits + ale_dbm_crc_bits > m) || (field.size() < bytes_for_bits(m)))
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_dbm_extract_field: bad depth/message length"};
    }

    if (message_out.size() < bytes_for_bits(message_bits))
    {
        return ::modem::common::Status{::modem::common::StatusCode::buffer_too_small, "ale_dbm_extract_field: message output too small"};
    }

    if (!field_crc_ok(field, m))
    {
        return ::modem::common::Status{::modem::common::StatusCode::io_error, "ale_dbm_extract_field: CRC mismatch"};
    }

    for (std::size_t byte = 0U; byte < bytes_for_bits(message_bits); ++byte)
    {
        message_out[byte] = 0U;
    }

    for (std::size_t bit = 0U; bit < message_bits; ++bit)
    {
        set_bit(message_out, bit, get_bit(field, bit));
    }

    return message_bits;
}

::modem::common::Result<std::size_t> ale_dbm_interleave(std::span<const std::uint8_t> field, std::size_t depth, std::span<std::uint8_t> symbols_out) noexcept
{
    if (depth == 0U)
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_dbm_interleave: depth must be non-zero"};
    }

    const std::size_t m = ale_dbm_field_bits(depth);
    const std::size_t tones = ale_dbm_symbol_count(depth);

    if (field.size() < bytes_for_bits(m))
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_dbm_interleave: field too small"};
    }

    if (symbols_out.size() < tones)
    {
        return ::modem::common::Status{::modem::common::StatusCode::buffer_too_small, "ale_dbm_interleave: symbol output too small"};
    }

    for (std::size_t tone = 0U; tone < tones; ++tone)
    {
        symbols_out[tone] = 0U;
    }

    // One Golay encode per row; scatter its 24 coded bits to their column-major readout positions.
    for (std::size_t row = 0U; row < depth; ++row)
    {
        std::uint32_t data12 = 0U;

        for (std::size_t j = 0U; j < ale_dbm_row_data_bits; ++j)
        {
            data12 = (data12 << 1U) | (get_bit(field, (ale_dbm_row_data_bits * row) + j) ? 1U : 0U);
        }

        const std::uint32_t codeword = golay_encode(data12);

        for (std::size_t column = 0U; column < ale_dbm_row_coded_bits; ++column)
        {
            const std::uint32_t bit = (codeword >> (23U - column)) & 0x1U;
            const std::size_t position = (column * depth) + row; // column-major read-out
            const std::size_t tone = position / 3U;
            const std::size_t shift = 2U - (position % 3U);                                     // MSB first
            symbols_out[tone] = ::modem::common::with_bit(symbols_out[tone], shift, bit != 0U); // zeroed above: set or no-op
        }
    }

    return tones;
}

::modem::common::Result<std::size_t> ale_dbm_deinterleave(std::span<const std::uint8_t> symbols, std::size_t depth, std::span<std::uint8_t> field_out, std::size_t& corrected_errors,
                                                          std::size_t& uncorrectable_rows) noexcept
{
    corrected_errors = 0U;
    uncorrectable_rows = 0U;

    if (depth == 0U)
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_dbm_deinterleave: depth must be non-zero"};
    }

    const std::size_t m = ale_dbm_field_bits(depth);
    const std::size_t tones = ale_dbm_symbol_count(depth);

    if (symbols.size() < tones)
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_dbm_deinterleave: symbols too small"};
    }

    if (field_out.size() < bytes_for_bits(m))
    {
        return ::modem::common::Status{::modem::common::StatusCode::buffer_too_small, "ale_dbm_deinterleave: field output too small"};
    }

    for (std::size_t byte = 0U; byte < bytes_for_bits(m); ++byte)
    {
        field_out[byte] = 0U;
    }

    for (std::size_t row = 0U; row < depth; ++row)
    {
        std::uint32_t codeword = 0U;

        for (std::size_t column = 0U; column < ale_dbm_row_coded_bits; ++column)
        {
            const std::size_t position = (column * depth) + row;
            const std::size_t tone = position / 3U;
            const std::size_t shift = 2U - (position % 3U);
            const std::uint32_t bit = (symbols[tone] >> shift) & 0x1U;
            codeword |= bit << (23U - column);
        }

        const GolayDecode decoded = golay_decode(codeword);

        if (decoded.corrected)
        {
            corrected_errors += decoded.errors;
        }
        else
        {
            ++uncorrectable_rows;
        }

        for (std::size_t j = 0U; j < ale_dbm_row_data_bits; ++j)
        {
            const bool value = ((decoded.data >> (11U - j)) & 0x1U) != 0U;
            set_bit(field_out, (ale_dbm_row_data_bits * row) + j, value);
        }
    }

    return m;
}

::modem::common::Result<std::size_t> ale_dbm_encode_basic_binary(std::span<const std::uint8_t> data, std::size_t bit_count, Ale2GDbmControl control, std::uint32_t& cmd_word_out,
                                                                 std::span<std::uint8_t> symbols_out) noexcept
{
    const ::modem::common::Result<std::size_t> bc = ale_dbm_basic_bc_for_bits(bit_count);

    if (!bc.has_value())
    {
        return bc.error();
    }

    control.ascii = false;
    return encode_basic_bits(data, bit_count, control, bc.value(), cmd_word_out, symbols_out);
}

::modem::common::Result<std::size_t> ale_dbm_encode_basic_ascii(std::string_view text, Ale2GDbmControl control, std::uint32_t& cmd_word_out, std::span<std::uint8_t> symbols_out) noexcept
{
    const std::size_t max_characters = ale_dbm_basic_max_data_bits / ale_character_bit_count; // 81

    if (text.empty() || (text.size() > max_characters))
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_dbm_encode_basic_ascii: 1..81 characters"};
    }

    // Pack each character as 7 bits, MSB first (A.5.7.4: 7-bit ASCII).
    std::array<std::uint8_t, bytes_for_bits(ale_dbm_basic_max_data_bits)> packed{};
    const std::size_t bit_count = ale_character_bit_count * text.size();

    for (std::size_t index = 0U; index < text.size(); ++index)
    {
        const std::uint32_t value = ascii_code(text[index]) & ale_character_mask;

        for (std::size_t bit = 0U; bit < ale_character_bit_count; ++bit)
        {
            set_bit(packed, (ale_character_bit_count * index) + bit, ((value >> (6U - bit)) & 0x1U) != 0U);
        }
    }

    const ::modem::common::Result<std::size_t> bc = ale_dbm_basic_bc_for_bits(bit_count);

    if (!bc.has_value())
    {
        return bc.error();
    }

    control.ascii = true;
    return encode_basic_bits(packed, bit_count, control, bc.value(), cmd_word_out, symbols_out);
}

::modem::common::Result<std::size_t> ale_dbm_decode_basic(std::uint32_t cmd_word, std::span<const std::uint8_t> symbols, std::span<std::uint8_t> message_out, std::size_t& bit_count_out,
                                                          bool& crc_ok) noexcept
{
    bit_count_out = 0U;
    crc_ok = false;

    if (!ale_is_dbm_word(cmd_word) || (ale_dbm_mode_of_bc(ale_dbm_word_block_code(cmd_word)) != Ale2GDbmMode::basic))
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_dbm_decode_basic: not a BASIC CMD DBM word"};
    }

    const std::size_t n = ale_dbm_basic_data_bits(ale_dbm_word_block_code(cmd_word));

    if (message_out.size() < bytes_for_bits(n))
    {
        return ::modem::common::Status{::modem::common::StatusCode::buffer_too_small, "ale_dbm_decode_basic: message output too small"};
    }

    std::array<std::uint8_t, bytes_for_bits(ale_dbm_basic_field_bits)> field{};
    std::size_t corrected = 0U;
    std::size_t uncorrectable = 0U;
    const ::modem::common::Result<std::size_t> deinterleaved = ale_dbm_deinterleave(symbols, ale_dbm_basic_depth, field, corrected, uncorrectable);

    if (!deinterleaved.has_value())
    {
        return deinterleaved.error();
    }

    crc_ok = field_crc_ok(field, ale_dbm_basic_field_bits);

    for (std::size_t byte = 0U; byte < bytes_for_bits(n); ++byte)
    {
        message_out[byte] = 0U;
    }

    for (std::size_t bit = 0U; bit < n; ++bit)
    {
        set_bit(message_out, bit, get_bit(field, bit));
    }

    bit_count_out = n;
    return n;
}

::modem::common::Result<std::size_t> ale_dbm_emit_block(std::uint32_t cmd_word, std::span<const std::uint8_t> field, std::size_t depth, std::span<std::uint8_t> symbols_out) noexcept
{
    if (!ale_is_dbm_word(cmd_word) || (ale_dbm_interleaver_depth(ale_dbm_word_block_code(cmd_word)) != depth) || (depth == 0U))
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_dbm_emit_block: word/depth mismatch or no block"};
    }

    const std::size_t total = ale_symbols_per_word + ale_dbm_symbol_count(depth);

    if (symbols_out.size() < total)
    {
        return ::modem::common::Status{::modem::common::StatusCode::buffer_too_small, "ale_dbm_emit_block: symbol output too small"};
    }

    // The CMD DBM word's 49 tribits, then the interleaved block's 8*ID tribits.
    const Ale2GEncodedWord encoded = ale_encode_word(cmd_word);

    for (std::size_t index = 0U; index < ale_symbols_per_word; ++index)
    {
        symbols_out[index] = encoded.symbols[index];
    }

    const ::modem::common::Result<std::size_t> block = ale_dbm_interleave(field, depth, symbols_out.subspan(ale_symbols_per_word));

    if (!block.has_value())
    {
        return block.error();
    }

    return total;
}

::modem::common::Result<std::size_t> ale_dbm_emit_basic_binary(std::span<const std::uint8_t> data, std::size_t bit_count, Ale2GDbmControl control, std::span<std::uint8_t> symbols_out) noexcept
{
    const ::modem::common::Result<std::size_t> bc = ale_dbm_basic_bc_for_bits(bit_count);

    if (!bc.has_value())
    {
        return bc.error();
    }

    control.ascii = false;
    const std::uint32_t cmd_word = ale_build_dbm_word(control, bc.value());

    std::array<std::uint8_t, bytes_for_bits(ale_dbm_basic_field_bits)> field{};
    const ::modem::common::Result<std::size_t> built = ale_dbm_build_field(data, bit_count, ale_dbm_basic_depth, field);

    if (!built.has_value())
    {
        return built.error();
    }

    return ale_dbm_emit_block(cmd_word, field, ale_dbm_basic_depth, symbols_out);
}

::modem::common::Result<std::size_t> ale_dbm_capture_block(std::uint32_t cmd_word, std::span<const std::uint8_t> block_symbols, std::span<std::uint8_t> message_out, std::size_t& bit_count_out,
                                                           bool& crc_ok, std::size_t& corrected_errors, std::size_t& uncorrectable_rows) noexcept
{
    bit_count_out = 0U;
    crc_ok = false;
    corrected_errors = 0U;
    uncorrectable_rows = 0U;

    if (!ale_is_dbm_word(cmd_word))
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_dbm_capture_block: not a CMD DBM word"};
    }

    const std::size_t bc = ale_dbm_word_block_code(cmd_word);
    const Ale2GDbmMode mode = ale_dbm_mode_of_bc(bc);

    if ((mode != Ale2GDbmMode::basic) && (mode != Ale2GDbmMode::extended))
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_dbm_capture_block: NULL/ARQ/reserved carry no block"};
    }

    const std::size_t depth = ale_dbm_interleaver_depth(bc);

    // Bounded internal field buffer: BASIC (ID=49) plus small EXTENDED (up to ID=98). Deep EXTENDED
    // capture needs a caller-provided scratch and is a follow-on (its ~32 KB field is not stackable).
    constexpr std::size_t capture_max_depth = 2U * ale_dbm_depth_unit;                             // ID 98
    constexpr std::size_t field_bytes = bytes_for_bits(capture_max_depth * ale_dbm_row_data_bits); // 147

    if (depth > capture_max_depth)
    {
        return ::modem::common::Status{::modem::common::StatusCode::unavailable, "ale_dbm_capture_block: depth beyond the capture buffer (ID<=98)"};
    }

    const std::size_t m = ale_dbm_field_bits(depth);
    const std::size_t n = (mode == Ale2GDbmMode::basic) ? ale_dbm_basic_data_bits(bc) : (m - ale_dbm_crc_bits);

    if (block_symbols.size() < ale_dbm_symbol_count(depth))
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_dbm_capture_block: fewer block tones than announced"};
    }

    if (message_out.size() < bytes_for_bits(n))
    {
        return ::modem::common::Status{::modem::common::StatusCode::buffer_too_small, "ale_dbm_capture_block: message output too small"};
    }

    std::array<std::uint8_t, field_bytes> field{};
    const ::modem::common::Result<std::size_t> deinterleaved = ale_dbm_deinterleave(block_symbols.first(ale_dbm_symbol_count(depth)), depth, field, corrected_errors, uncorrectable_rows);

    if (!deinterleaved.has_value())
    {
        return deinterleaved.error();
    }

    crc_ok = field_crc_ok(field, m);

    for (std::size_t byte = 0U; byte < bytes_for_bits(n); ++byte)
    {
        message_out[byte] = 0U;
    }

    for (std::size_t bit = 0U; bit < n; ++bit)
    {
        set_bit(message_out, bit, get_bit(field, bit));
    }

    bit_count_out = n;
    return n;
}

} // namespace modem::m141
