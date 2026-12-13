// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once
#include "modem/common/status.hpp"
#include "modem/common/types.hpp"

#include "modem/m141/fec/golay.hpp"
#include "modem/m141/profiles/ale_2g_profile.hpp"
#include "modem/m141/words/ale_word.hpp"

#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

// =============================================================================
// ale_dbm.hpp - DBM (Data Block Message) orderwire mode (A.5.7.4, tables A-XXXIV / A-XXXV,
//               figures A-50 / A-51)
// =============================================================================
// DBM is the high-speed 2G ALE orderwire. On the air it is a CMD DBM word (an ordinary 24-bit CMD
// word, first character 'b' = 0x62, four control bits KB4..KB1, a 10-bit block code BC) followed by
// a RAW TRIBIT bit-stream - NOT standard 49-symbol ALE words - carrying a Golay(24,12)-coded,
// deeply-interleaved data block.
//
// GEOMETRY (figures A-50 / A-51, verified from the PDF): the block is an ID x 24 matrix, ID = the
// interleaver depth (always a multiple of 49). Each row is one systematic Golay(24,12) codeword -
// 12 uncoded FIELD bits in the left 12 columns, 12 Golay check bits in the right 12. The uncoded
// field (m = ID*12 bits) is filled left-to-right, row by row (row 0 first), with:
//   [ n message data bits ][ p stuff bits, each '1' ][ 16-bit CRC, X15..X0, ALWAYS last ]
// so n + p + 16 = m. The matrix is transmitted COLUMN BY COLUMN, top to bottom (bit D_x, then
// D_{x+12}, ...), giving 24*ID = 2m coded bits grouped MSB-first into 8*ID tribit tones; the block
// takes ID*64 ms.
//
// SIZES (table A-XXXIV): NULL (BC=0) and ARQ (BC=1021) carry no block and no CRC. EXTENDED
// (BC=1..445) has ID = 49*BC and n = 12*ID - 16 binary bits (the field fills exactly, p=0). BASIC
// (BC=448..1020) has ID fixed at 49 and an EXACT n = BC-448 binary bits (0..572), stuffed to fill.
// Reserved: BC 446, 447, 1022, 1023.
//
// This module implements the pure, testable DBM codec: the BC/mode/ID codec, the CMD DBM word
// build/parse, the uncoded-field build (message + '1' stuff + CRC) and extract, the per-row Golay
// interleave and its exact inverse deinterleave (with per-row corrected-error counts), and BASIC
// encode/decode convenience wrappers. It reuses golay_encode/golay_decode directly - NOT the
// word_coding path, which adds B-half inversion, A1B1 interleave and 3x tripling that DBM does not
// use.
//
// CRC CAVEAT: the standard gives NO numeric DBM CRC or interleaver vector, so the CRC convention is
// UNVERIFIED for interop. This codec uses the A.5.6.1 generator (poly 0x1021, register
// all-ones, MSB-first, one's-complement) over the field's first m-16 bits
// (message + stuff), so encode/deinterleave/decode round-trip and detect corruption, but the value
// is not checked against a standard example and cross-vendor interop is unconfirmed. The DBM ARQ / flow
// state machine, the figure A-48 overlay reconstruction, and the frame/symbol emit plumbing are a
// later slice.
// =============================================================================

namespace modem::m141
{

// CMD DBM first character 'b' (A.5.7.4, table A-XXXV note 1), as the 7-bit code the word carries.
inline constexpr std::uint32_t ale_dbm_identifier = 0x62U;
static_assert(ale_dbm_identifier == 'b', "the DBM identifier is the character 'b'");

// Interleaver / Golay geometry (figure A-50).
inline constexpr std::size_t ale_dbm_depth_unit = 49U;     // ID is always a multiple of 49 (note 3)
inline constexpr std::size_t ale_dbm_row_data_bits = 12U;  // uncoded bits per Golay row
inline constexpr std::size_t ale_dbm_row_coded_bits = 24U; // Golay(24,12) row
inline constexpr std::size_t ale_dbm_crc_bits = 16U;

// BASIC has a fixed depth and an exact message up to 572 bits (table A-XXXIV).
inline constexpr std::size_t ale_dbm_basic_depth = 49U;
inline constexpr std::size_t ale_dbm_basic_field_bits = ale_dbm_basic_depth * ale_dbm_row_data_bits;    // 588
inline constexpr std::size_t ale_dbm_basic_max_data_bits = ale_dbm_basic_field_bits - ale_dbm_crc_bits; // 572

// Block code boundaries (table A-XXXIV). A block code is the 10-bit BC field, carried as a count.
inline constexpr std::size_t ale_dbm_bc_null = 0U;
inline constexpr std::size_t ale_dbm_bc_extended_min = 1U;
inline constexpr std::size_t ale_dbm_bc_extended_max = 445U;
inline constexpr std::size_t ale_dbm_bc_basic_min = 448U;
inline constexpr std::size_t ale_dbm_bc_basic_max = 1020U;
inline constexpr std::size_t ale_dbm_bc_arq = 1021U;

// The mode a block code selects (table A-XXXIV).
enum class Ale2GDbmMode : std::uint8_t
{
    null_word, // BC = 0
    extended,  // BC = 1..445
    basic,     // BC = 448..1020
    arq,       // BC = 1021
    reserved   // BC = 446, 447, 1022, 1023
};

// The four DBM control bits KB4..KB1 (W11-W14). Meaning depends on the mode (table A-XXXV notes);
// for a DBM transmission: `arq` = ACK requested (KB4), `ascii` = 7-bit ASCII vs binary (KB3),
// `message` = reintegrate with the adjacent DBM (KB2), `sequence` = alternating sequence control (KB1).
struct Ale2GDbmControl
{
    bool arq{};      // KB4 (W11)
    bool ascii{};    // KB3 (W12)
    bool message{};  // KB2 (W13)
    bool sequence{}; // KB1 (W14)
};

// Build the CMD DBM word (table A-XXXV): CMD preamble, C1 = 'b', KB4..KB1, then BC10..BC1.
[[nodiscard]] constexpr std::uint32_t ale_build_dbm_word(Ale2GDbmControl control, std::size_t block_code) noexcept
{
    const std::uint32_t kb = (control.arq ? 0x8U : 0U) | (control.ascii ? 0x4U : 0U) | (control.message ? 0x2U : 0U) | (control.sequence ? 0x1U : 0U);
    const std::uint32_t data21 = (ale_dbm_identifier << 14U) | (kb << 10U) | (block_code & 0x3FFU);
    return ale_pack_word_raw(Ale2GWordType::cmd, data21);
}

// True when `word24` is a CMD DBM word: CMD preamble and first character 'b'.
[[nodiscard]] constexpr bool ale_is_dbm_word(std::uint32_t word24) noexcept
{
    return (ale_word_type(word24) == Ale2GWordType::cmd) && (((word24 >> 14U) & ale_character_mask) == ale_dbm_identifier);
}

[[nodiscard]] constexpr Ale2GDbmControl ale_dbm_word_control(std::uint32_t word24) noexcept
{
    const std::uint32_t kb = (word24 >> 10U) & 0x0FU;
    return Ale2GDbmControl{(kb & 0x8U) != 0U, (kb & 0x4U) != 0U, (kb & 0x2U) != 0U, (kb & 0x1U) != 0U};
}

[[nodiscard]] constexpr std::size_t ale_dbm_word_block_code(std::uint32_t word24) noexcept
{
    return word24 & 0x3FFU;
}

// Classify a block code (table A-XXXIV).
[[nodiscard]] constexpr Ale2GDbmMode ale_dbm_mode_of_bc(std::size_t block_code) noexcept
{
    if (block_code == ale_dbm_bc_null)
    {
        return Ale2GDbmMode::null_word;
    }

    if (block_code <= ale_dbm_bc_extended_max)
    {
        return Ale2GDbmMode::extended;
    }

    if (block_code == ale_dbm_bc_arq)
    {
        return Ale2GDbmMode::arq;
    }

    if ((block_code >= ale_dbm_bc_basic_min) && (block_code <= ale_dbm_bc_basic_max))
    {
        return Ale2GDbmMode::basic;
    }

    return Ale2GDbmMode::reserved; // 446, 447, 1022, 1023
}

// Interleaver depth ID for a block code (table A-XXXIV): 0 for NULL/ARQ/reserved, 49*BC for
// EXTENDED, 49 for BASIC.
[[nodiscard]] constexpr std::size_t ale_dbm_interleaver_depth(std::size_t block_code) noexcept
{
    switch (ale_dbm_mode_of_bc(block_code))
    {
    case Ale2GDbmMode::extended:
        return ale_dbm_depth_unit * block_code;

    case Ale2GDbmMode::basic:
        return ale_dbm_basic_depth;

    case Ale2GDbmMode::null_word:
    case Ale2GDbmMode::arq:
    case Ale2GDbmMode::reserved:
        return 0U;
    }

    return 0U;
}

// The uncoded field size m = ID*12 bits, and the transmitted tone count 8*ID (figure A-51).
[[nodiscard]] constexpr std::size_t ale_dbm_field_bits(std::size_t depth) noexcept
{
    return depth * ale_dbm_row_data_bits;
}
[[nodiscard]] constexpr std::size_t ale_dbm_symbol_count(std::size_t depth) noexcept
{
    return depth * 8U; // 2m/3 = 24*ID/3
}

// BASIC block code for an exact message of `data_bits` (0..572): BC = 448 + n.
[[nodiscard]] constexpr ::modem::common::Result<std::size_t> ale_dbm_basic_bc_for_bits(std::size_t data_bits) noexcept
{
    if (data_bits > ale_dbm_basic_max_data_bits)
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_dbm_basic_bc_for_bits: 0..572 bits"};
    }

    return ale_dbm_bc_basic_min + data_bits;
}

// BASIC exact message bit count for a block code: n = BC - 448.
[[nodiscard]] constexpr std::size_t ale_dbm_basic_data_bits(std::size_t block_code) noexcept
{
    return block_code - ale_dbm_bc_basic_min;
}

// EXTENDED binary message bit count for a block code: n = 12*ID - 16 = 588*BC - 16 (table A-XXXIV).
[[nodiscard]] constexpr std::size_t ale_dbm_extended_data_bits(std::size_t block_code) noexcept
{
    return (ale_dbm_field_bits(ale_dbm_interleaver_depth(block_code)))-ale_dbm_crc_bits;
}

// Smallest EXTENDED block code holding `data_bits`: BC = ceil((data_bits + 16) / 588). The 16-bit
// CRC is the LAST 16 bits of the WHOLE field (figure A-50), so it is subtracted once from the total
// (capacity 588*BC - 16, "by 588" per table A-XXXIV), NOT once per 49-word unit. BC in 1..445.
[[nodiscard]] constexpr ::modem::common::Result<std::size_t> ale_dbm_extended_bc_for_bits(std::size_t data_bits) noexcept
{
    const std::size_t field = ale_dbm_field_bits(ale_dbm_depth_unit); // 588, the per-BC field increment
    const std::size_t bc = (data_bits + ale_dbm_crc_bits + field - 1U) / field;

    if ((bc < ale_dbm_bc_extended_min) || (bc > ale_dbm_bc_extended_max))
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_dbm_extended_bc_for_bits: out of EXTENDED range"};
    }

    return bc;
}

// The 16-bit DBM data CRC over the first `bit_count` bits of `bits` (packed MSB-first), by the
// A.5.6.1 algorithm at the bit level: poly 0x1021, register all-ones, MSB-first, FCS = one's
// complement of the final register. See the CRC caveat above.
[[nodiscard]] std::uint32_t ale_dbm_fcs(std::span<const std::uint8_t> bits, std::size_t bit_count) noexcept;

// Build the uncoded field for a `depth`-row block: `message_bits` message bits (from `message`,
// packed MSB-first), then '1' stuff bits, then the 16-bit CRC as the last 16 bits. Writes m = ID*12
// bits into `field_out` (packed MSB-first, ceil(m/8) bytes) and returns m. Rejects a message that
// does not leave room for the CRC or an output too small.
[[nodiscard]] ::modem::common::Result<std::size_t> ale_dbm_build_field(std::span<const std::uint8_t> message, std::size_t message_bits, std::size_t depth, std::span<std::uint8_t> field_out) noexcept;

// Verify the CRC of a `depth`-row field and copy its first `message_bits` message bits (packed
// MSB-first) to `message_out`. Returns the message bit count on a good CRC; fails with io_error on a
// CRC mismatch. `message_bits` is n from the block code (BASIC n=BC-448, EXTENDED n=12*ID-16).
[[nodiscard]] ::modem::common::Result<std::size_t> ale_dbm_extract_field(std::span<const std::uint8_t> field, std::size_t depth, std::size_t message_bits,
                                                                         std::span<std::uint8_t> message_out) noexcept;

// Interleave a `depth`-row field into 8*depth tribit tones (figure A-50/A-51): Golay-encode each
// row, read the ID x 24 matrix column by column, top to bottom, and group the coded bits MSB-first
// into tribits. Writes tone values (0..7) to `symbols_out` and returns 8*depth.
[[nodiscard]] ::modem::common::Result<std::size_t> ale_dbm_interleave(std::span<const std::uint8_t> field, std::size_t depth, std::span<std::uint8_t> symbols_out) noexcept;

// Deinterleave 8*depth tribit tones back into a `depth`-row field: rebuild the matrix column by
// column, Golay-decode each row, and write the uncoded field (packed MSB-first) to `field_out`.
// `corrected_errors` receives the total Golay-corrected bit errors across all rows and
// `uncorrectable_rows` the count of rows that carried more than the code can correct. Returns m.
[[nodiscard]] ::modem::common::Result<std::size_t> ale_dbm_deinterleave(std::span<const std::uint8_t> symbols, std::size_t depth, std::span<std::uint8_t> field_out, std::size_t& corrected_errors,
                                                                        std::size_t& uncorrectable_rows) noexcept;

// BASIC (ID=49) convenience: build the CMD DBM word and the block symbols for a `bit_count`-bit
// binary message (0..572). `cmd_word_out` receives the CMD DBM word; `symbols_out` the 392 block
// tones. Returns the tone count. `control.ascii` is forced false.
[[nodiscard]] ::modem::common::Result<std::size_t> ale_dbm_encode_basic_binary(std::span<const std::uint8_t> data, std::size_t bit_count, Ale2GDbmControl control, std::uint32_t& cmd_word_out,
                                                                               std::span<std::uint8_t> symbols_out) noexcept;

// BASIC (ID=49) convenience: encode ASCII `text` (1..81 characters, 7 bits each). `control.ascii` is
// forced true.
[[nodiscard]] ::modem::common::Result<std::size_t> ale_dbm_encode_basic_ascii(std::string_view text, Ale2GDbmControl control, std::uint32_t& cmd_word_out,
                                                                              std::span<std::uint8_t> symbols_out) noexcept;

// BASIC decode: parse the CMD DBM word, deinterleave the block symbols, verify the CRC, and copy the
// message bits (packed MSB-first) to `message_out`. `bit_count_out` receives n and `crc_ok` whether
// the CRC matched (decode still returns the bits so a caller can inspect a failed block). Fails if
// the word is not a BASIC CMD DBM word or the buffers are too small.
[[nodiscard]] ::modem::common::Result<std::size_t> ale_dbm_decode_basic(std::uint32_t cmd_word, std::span<const std::uint8_t> symbols, std::span<std::uint8_t> message_out, std::size_t& bit_count_out,
                                                                        bool& crc_ok) noexcept;

// Number of ASCII characters carried by a BASIC binary message of n bits (n/7), for decode display.
[[nodiscard]] constexpr std::size_t ale_dbm_ascii_characters(std::size_t message_bits) noexcept
{
    return message_bits / ale_character_bit_count;
}

// -----------------------------------------------------------------------------
// DBM ARQ / NULL control words (A.5.7.4). No data block. KB4 = NAK (0 = ACK; on an interrogation
// reply 0 = decline, 1 = participate), KB3 = pause (0 = continue/resume), KB2/KB1 echo the
// referenced block's message/sequence bits.
// -----------------------------------------------------------------------------
struct Ale2GDbmArq
{
    bool nak{};      // KB4
    bool pause{};    // KB3
    bool message{};  // KB2
    bool sequence{}; // KB1
};

[[nodiscard]] constexpr std::uint32_t ale_build_dbm_arq_word(Ale2GDbmArq arq) noexcept
{
    return ale_build_dbm_word(Ale2GDbmControl{arq.nak, arq.pause, arq.message, arq.sequence}, ale_dbm_bc_arq);
}

[[nodiscard]] constexpr std::uint32_t ale_build_dbm_null_word(Ale2GDbmControl control) noexcept
{
    return ale_build_dbm_word(control, ale_dbm_bc_null);
}

[[nodiscard]] constexpr bool ale_is_dbm_arq_word(std::uint32_t word24) noexcept
{
    return ale_is_dbm_word(word24) && (ale_dbm_word_block_code(word24) == ale_dbm_bc_arq);
}

[[nodiscard]] constexpr bool ale_is_dbm_null_word(std::uint32_t word24) noexcept
{
    return ale_is_dbm_word(word24) && (ale_dbm_word_block_code(word24) == ale_dbm_bc_null);
}

[[nodiscard]] constexpr Ale2GDbmArq ale_dbm_arq_of_word(std::uint32_t word24) noexcept
{
    const Ale2GDbmControl control = ale_dbm_word_control(word24);
    return Ale2GDbmArq{control.arq, control.ascii, control.message, control.sequence};
}

// -----------------------------------------------------------------------------
// On-air block emit / capture (A.5.7.4). A DBM transmission is the CMD DBM word's 49 tribits
// (ale_encode_word) followed by the block's 8*ID interleaved tribits - it is NOT a run of 49-symbol
// words, so it needs its own emit. (DTM needs none: a DTM block is all standard words.)
// -----------------------------------------------------------------------------

// The total on-air tone count of a DBM emission: 49 (CMD DBM word) + 8*ID (block).
[[nodiscard]] constexpr std::size_t ale_dbm_emit_symbol_count(std::size_t block_code) noexcept
{
    return ale_symbols_per_word + ale_dbm_symbol_count(ale_dbm_interleaver_depth(block_code));
}

// The on-air duration of a DBM emission in ms: Trw (CMD word) + ID*64 ms (block, figure A-51).
[[nodiscard]] constexpr std::size_t ale_dbm_emit_duration_ms(std::size_t block_code) noexcept
{
    return ale_redundant_word_ms + (ale_dbm_interleaver_depth(block_code) * 64U);
}

// The block tone count a receiver must capture after a decoded CMD DBM word (8*ID); 0 for NULL/ARQ.
[[nodiscard]] constexpr std::size_t ale_dbm_announced_symbol_count(std::uint32_t cmd_word) noexcept
{
    return ale_dbm_symbol_count(ale_dbm_interleaver_depth(ale_dbm_word_block_code(cmd_word)));
}

// Emit a DBM transmission: the CMD DBM word's 49 tribits then the interleaved block. `field` is the
// depth*12-bit uncoded field (from ale_dbm_build_field); `depth` must match the word's block code.
// Writes ale_dbm_emit_symbol_count tones to `symbols_out` and returns the count.
[[nodiscard]] ::modem::common::Result<std::size_t> ale_dbm_emit_block(std::uint32_t cmd_word, std::span<const std::uint8_t> field, std::size_t depth, std::span<std::uint8_t> symbols_out) noexcept;

// BASIC (ID=49) convenience: build the CMD DBM word + field and emit the whole transmission (49 +
// 392 tones) for a binary message. `control.ascii` is forced false.
[[nodiscard]] ::modem::common::Result<std::size_t> ale_dbm_emit_basic_binary(std::span<const std::uint8_t> data, std::size_t bit_count, Ale2GDbmControl control,
                                                                             std::span<std::uint8_t> symbols_out) noexcept;

// Capture a DBM block: given a decoded CMD DBM word and the 8*ID block tones that followed it,
// deinterleave, verify the CRC, and copy the message bits (MSB-first) to `message_out`. Works for
// BASIC and EXTENDED. `bit_count_out` = n, `crc_ok` whether the CRC matched, and the error counts
// report the Golay correction. Fails for a NULL/ARQ/reserved word or a too-small buffer.
[[nodiscard]] ::modem::common::Result<std::size_t> ale_dbm_capture_block(std::uint32_t cmd_word, std::span<const std::uint8_t> block_symbols, std::span<std::uint8_t> message_out,
                                                                         std::size_t& bit_count_out, bool& crc_ok, std::size_t& corrected_errors, std::size_t& uncorrectable_rows) noexcept;

} // namespace modem::m141
