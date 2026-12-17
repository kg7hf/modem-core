// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once
#include "modem/common/status.hpp"
#include "modem/common/types.hpp"

#include "modem/m141/words/ale_word.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

// =============================================================================
// ale_orderwire.hpp - 2G ALE orderwire encoding: AMD text and the message CRC (A.5.6 / A.5.7)
// =============================================================================
// The link station carries a message section as raw CMD/DATA/REP words; this header adds the
// two orderwire encodings a consumer most needs formalised:
//
//   - AMD (A.5.7.2), the Automatic Message Display free-text message. An AMD word is CMD (then
//     DATA/REP continuations) whose three characters are each in the "expanded ASCII-64"
//     subset - ASCII 0x20..0x5F (space, punctuation, digits, uppercase A-Z), i.e. the top two
//     bits of the 7-bit character are 01 or 10. Lowercase and control characters are NOT AMD
//     characters. `ale_encode_amd` builds the word sequence with that constraint enforced.
//
//   - The message CRC (A.5.6.1), a 16-bit FCS for integrity over a run of 24-bit words. Poly
//     X^16 + X^12 + X^5 + 1 (0x1021), shift register initialised to all ones, each word processed
//     most-significant bit first (W1..W24). The text says the FCS is the "2's complement" of the
//     register, but the standard's own worked example needs the ONE's complement;
//     the example is authoritative. `ale_build_crc_word` packs the FCS into the CMD CRC word.
//
// Both are checked against the standard's worked example (A.5.6.1): the AMD message "THIS IS AMD "
// (with its trailing space) has FCS 0x7D25, and its CMD CRC word is 0xDE7D25.
// =============================================================================

namespace modem::m141
{

// The AMD character subset (A.5.7.2.3): ASCII 0x20..0x5F, the "expanded ASCII-64".
inline constexpr char ale_amd_min_character = 0x20; // space
inline constexpr char ale_amd_max_character = 0x5F; // underscore
// A.5.7.2.3: an AMD message is at most 30 words = 90 characters (excluding extra CMD words).
inline constexpr std::size_t ale_amd_max_characters = 90U;

// The message CRC generator polynomial (A.5.6.1): X^16 + X^12 + X^5 + 1.
inline constexpr std::uint32_t ale_orderwire_crc_polynomial = 0x1021U;

// The 16 bits of the CRC register, held in a std::uint32_t.
inline constexpr std::uint32_t ale_orderwire_crc_register_mask = 0xFFFFU;

// True when `character` is a member of the AMD ASCII-64 subset (A.5.7.2.3).
[[nodiscard]] constexpr bool ale_is_amd_character(char character) noexcept
{
    const std::uint32_t value = ascii_code(character);
    return (value >= ascii_code(ale_amd_min_character)) && (value <= ascii_code(ale_amd_max_character));
}

// True when every character of `text` is an AMD character and it fits the AMD length limit.
[[nodiscard]] constexpr bool ale_amd_text_valid(std::string_view text) noexcept
{
    if (text.size() > ale_amd_max_characters)
    {
        return false;
    }

    for (const char character : text)
    {
        if (!ale_is_amd_character(character))
        {
            return false;
        }
    }

    return true;
}

// Encode an AMD message into 24-bit ALE words (A.5.7.2): a CMD word then DATA/REP continuations,
// three characters per word, the last word padded with spaces. Writes into `out` and returns the
// number of words. Rejects text with a non-AMD character or longer than ale_amd_max_characters,
// or an `out` too small.
[[nodiscard]] ::modem::common::Result<std::size_t> ale_encode_amd(std::string_view text, std::span<std::uint32_t> out) noexcept;

// The 16-bit frame check sequence (A.5.6.1) over `words`, each treated as its 24-bit basic form,
// most-significant bit first. Register initialised to all ones; the FCS is the one's complement of
// the final register, as the standard's worked example requires.
[[nodiscard]] std::uint32_t ale_orderwire_fcs(std::span<const std::uint32_t> words) noexcept;

// The CMD CRC word (table A-XVII) carrying `fcs`: CMD preamble; C1 = 11110 followed by FCS bits
// 15,14 (the 'x'/'y'/'z'/'{' identifier); C2 = FCS bits 13..7; C3 = FCS bits 6..0.
[[nodiscard]] std::uint32_t ale_build_crc_word(std::uint32_t fcs) noexcept;

// =============================================================================
// DTM - Data Text Message orderwire mode (A.5.7.3, tables A-XXXII / A-XXXIII)
// =============================================================================
// DTM carries 7-bit ASCII text or transparent binary bits in a data block placed in the message
// section of a frame: a CMD DTM word, then a run of DATA/REP words (21-bit data field each, three
// ASCII characters or 21 raw bits), then a CMD CRC word. The CMD DTM word is an ordinary CMD word
// whose first character is 'd' (0x64), followed by four control bits KD4..KD1 (W11-W14) and a
// 10-bit data code DC10..DC1 (W15-W24). The data code selects one of four modes and encodes size
// (table A-XXXII):
//
//   NULL      DC = 0            - no data block, no CRC
//   EXTENDED  DC = 1..351       - DC = number of DATA/REP data words (21n bits / 3n ASCII chars)
//   ARQ       DC = 352          - no data block, no CRC
//   BASIC     DC = 353..1023    - DC = 32*m + p, with p = data words (1..31) and m = bits in the
//                                 last word + 10 (11..31); exact message bits = 21*p + m - 31
//   RESERVED  DC = 32*m, 12<=m<=31 (the multiples of 32 in 384..992)
//
// The 16-bit CRC (the A.5.6.1 FCS, ale_orderwire_fcs) is mandatory for BASIC/EXTENDED and absent
// for NULL/ARQ (table note 1). CRC COVERAGE IS AN UNVERIFIED INTERPRETATION: the standard's only
// DTM CRC worked example (figure A-48, FCS 0x2C5B for "THE QUICK BROWN FOX!") could not be
// reproduced from the reconstructed word stream under the A.5.6.1 algorithm (which IS verified, by
// the AMD example). This codec computes the FCS over the DATA/REP data words as 24-bit words - the
// coverage most consistent with the verified AMD CRC - so encode/decode round-trip cleanly, but the
// value does not match 0x2C5B and interoperability remains unconfirmed.
// This module implements DTM BASIC (fixed-size) encode/decode; the
// DTM ARQ / NULL / flow-control state machine and EXTENDED-mode block encoding are a later slice.
// =============================================================================

// The CMD DTM first character 'd' (A.5.7.3, table A-XXXIII note 1).
inline constexpr std::uint32_t ale_dtm_identifier = 0x64U; // the 7-bit code the word carries
static_assert(ale_dtm_identifier == 'd', "the DTM identifier is the character 'd'");

// Data code boundaries (table A-XXXII).
inline constexpr std::size_t ale_dtm_null_dc = 0U;
inline constexpr std::size_t ale_dtm_extended_dc_min = 1U;
inline constexpr std::size_t ale_dtm_extended_dc_max = 351U;
inline constexpr std::size_t ale_dtm_arq_dc = 352U;
inline constexpr std::size_t ale_dtm_basic_dc_min = 353U;
inline constexpr std::size_t ale_dtm_basic_dc_max = 1023U;

// BASIC capacities: p in 1..31 data words, exact message 1..651 bits = up to 93 ASCII characters.
inline constexpr std::size_t ale_dtm_basic_max_data_words = 31U;
inline constexpr std::size_t ale_dtm_basic_max_bits = 651U;
inline constexpr std::size_t ale_dtm_basic_max_ascii = 93U;

// The stuff bit / character for an under-full last word (A.5.7.3): ASCII DEL (0x7F), all-ones.
inline constexpr char ale_dtm_stuff_character = 0x7F;

// The DTM mode a data code selects (table A-XXXII).
enum class Ale2GDtmMode : std::uint8_t
{
    null_word, // DC = 0
    extended,  // DC = 1..351
    arq,       // DC = 352
    basic,     // DC = 353..1023 except the reserved multiples of 32
    reserved   // DC = 32*m, 12<=m<=31
};

// The four DTM control bits KD4..KD1 (W11-W14). Their meaning depends on the mode (table A-XXXIII
// notes); carried here as named bits so a caller sets them per the mode it is building. For a BASIC
// transmission: `arq` = ACK requested (KD4), `ascii` = 7-bit ASCII vs binary (KD3), `message` =
// reintegrate with the adjacent DTM (KD2), `sequence` = the alternating sequence control (KD1).
struct Ale2GDtmControl
{
    bool arq{};      // KD4 (W11)
    bool ascii{};    // KD3 (W12)
    bool message{};  // KD2 (W13)
    bool sequence{}; // KD1 (W14)
};

// Build the CMD DTM word (table A-XXXIII): CMD preamble, C1 = 'd', KD4..KD1, then DC10..DC1.
[[nodiscard]] constexpr std::uint32_t ale_build_dtm_word(Ale2GDtmControl control, std::size_t data_code) noexcept
{
    const std::uint32_t kd = (control.arq ? 0x8U : 0U) | (control.ascii ? 0x4U : 0U) | (control.message ? 0x2U : 0U) | (control.sequence ? 0x1U : 0U);
    const std::uint32_t data21 = (ale_dtm_identifier << 14U) | (kd << 10U) | (data_code & 0x3FFU);
    return ale_pack_word_raw(Ale2GWordType::cmd, data21);
}

// True when `word24` is a CMD DTM word: CMD preamble and first character 'd'.
[[nodiscard]] constexpr bool ale_is_dtm_word(std::uint32_t word24) noexcept
{
    return (ale_word_type(word24) == Ale2GWordType::cmd) && (((word24 >> 14U) & ale_character_mask) == ale_dtm_identifier);
}

// The control bits and data code carried by a CMD DTM word.
[[nodiscard]] constexpr Ale2GDtmControl ale_dtm_word_control(std::uint32_t word24) noexcept
{
    const std::uint32_t kd = (word24 >> 10U) & 0x0FU;
    return Ale2GDtmControl{(kd & 0x8U) != 0U, (kd & 0x4U) != 0U, (kd & 0x2U) != 0U, (kd & 0x1U) != 0U};
}

[[nodiscard]] constexpr std::size_t ale_dtm_word_data_code(std::uint32_t word24) noexcept
{
    return word24 & 0x3FFU;
}

// Classify a data code (table A-XXXII).
[[nodiscard]] constexpr Ale2GDtmMode ale_dtm_mode_of_dc(std::size_t data_code) noexcept
{
    if (data_code == ale_dtm_null_dc)
    {
        return Ale2GDtmMode::null_word;
    }

    if (data_code <= ale_dtm_extended_dc_max)
    {
        return Ale2GDtmMode::extended;
    }

    if (data_code == ale_dtm_arq_dc)
    {
        return Ale2GDtmMode::arq;
    }

    // 353..1023: a multiple of 32 (low five DC bits zero) is reserved; everything else is BASIC.
    if ((data_code & 0x1FU) == 0U)
    {
        return Ale2GDtmMode::reserved;
    }

    return Ale2GDtmMode::basic;
}

// EXTENDED data code for `data_words` whole DATA/REP words (1..351): DC = n.
[[nodiscard]] constexpr ::modem::common::Result<std::size_t> ale_dtm_extended_dc(std::size_t data_words) noexcept
{
    if ((data_words < ale_dtm_extended_dc_min) || (data_words > ale_dtm_extended_dc_max))
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_dtm_extended_dc: 1..351 data words"};
    }

    return data_words;
}

// BASIC data code for an exact message of `total_bits` (1..651): DC = 32*m + p, where p = ceil(bits
// / 21) data words and m = (bits in the last word) + 10.
[[nodiscard]] constexpr ::modem::common::Result<std::size_t> ale_dtm_basic_dc_for_bits(std::size_t total_bits) noexcept
{
    if ((total_bits == 0U) || (total_bits > ale_dtm_basic_max_bits))
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_dtm_basic_dc_for_bits: 1..651 bits"};
    }

    const std::size_t p = (total_bits + ale_data_field_bit_count - 1U) / ale_data_field_bit_count; // ceil, 1..31
    const std::size_t bits_in_last = total_bits - (ale_data_field_bit_count * (p - 1U));           // 1..21
    const std::size_t m = bits_in_last + 10U;                                                      // 11..31
    return (32U * m) + p;
}

// BASIC exact message bit count for a data code: 21*p + m - 31.
[[nodiscard]] constexpr std::size_t ale_dtm_basic_bits(std::size_t data_code) noexcept
{
    const std::size_t p = data_code & 0x1FU;
    const std::size_t m = (data_code >> 5U) & 0x1FU;
    return (ale_data_field_bit_count * p) + m - 31U;
}

// BASIC data-word count p for a data code.
[[nodiscard]] constexpr std::size_t ale_dtm_basic_data_words(std::size_t data_code) noexcept
{
    return data_code & 0x1FU;
}

// Encode a DTM BASIC message of ASCII `text` (1..93 characters) into [CMD DTM][DATA/REP...][CMD CRC]
// words. `control.ascii` is forced true. Writes into `out`, returns the word count (p + 2). The last
// data word is padded with DEL. Rejects empty/over-long text or an `out` too small.
[[nodiscard]] ::modem::common::Result<std::size_t> ale_encode_dtm_basic_ascii(std::string_view text, Ale2GDtmControl control, std::span<std::uint32_t> out) noexcept;

// Encode a DTM BASIC message of `bit_count` binary bits (1..651), taken MSB-first from `data`, into
// [CMD DTM][DATA/REP...][CMD CRC] words. `control.ascii` is forced false. The last word is padded
// with '1' bits. Writes into `out`, returns the word count (p + 2).
[[nodiscard]] ::modem::common::Result<std::size_t> ale_encode_dtm_basic_binary(std::span<const std::uint8_t> data, std::size_t bit_count, Ale2GDtmControl control,
                                                                               std::span<std::uint32_t> out) noexcept;

// Decode a DTM BASIC ASCII block: validate the CMD DTM word and CRC, and write the message
// characters to `out`. Returns the character count. Fails if the words are not a DTM BASIC ASCII
// block, the CRC does not match, or `out` is too small.
[[nodiscard]] ::modem::common::Result<std::size_t> ale_decode_dtm_basic_ascii(std::span<const std::uint32_t> words, std::span<char> out) noexcept;

// Decode a DTM BASIC binary block: validate the CMD DTM word and CRC, and write the message bits
// MSB-first into `out` bytes. Returns the bit count. Fails as above.
[[nodiscard]] ::modem::common::Result<std::size_t> ale_decode_dtm_basic_binary(std::span<const std::uint32_t> words, std::span<std::uint8_t> out) noexcept;

// -----------------------------------------------------------------------------
// DTM ARQ / NULL control words (A.5.7.3). These carry no data block. The four control bits sit in
// the same W11-W14 positions as a data-block word, but mean different things in an ARQ word
// (table A-XXXIII notes): KD4 = NAK (0 = ACK), KD3 = pause (0 = continue/resume), KD2/KD1 echo the
// referenced block's message/sequence bits. When a DTM ARQ replies to a DTM NULL interrogation,
// KD4 inverts (0 = non-participation, 1 = affirmative participation) - a caller sets the bits.
// -----------------------------------------------------------------------------
struct Ale2GDtmArq
{
    bool nak{};      // KD4: 1 = NAK (request repeat), 0 = ACK
    bool pause{};    // KD3: 1 = pause flow, 0 = continue/resume
    bool message{};  // KD2: echo of the referenced block's message bit
    bool sequence{}; // KD1: echo of the referenced block's sequence bit
};

// The DTM ARQ word (DC = 352).
[[nodiscard]] constexpr std::uint32_t ale_build_dtm_arq_word(Ale2GDtmArq arq) noexcept
{
    return ale_build_dtm_word(Ale2GDtmControl{arq.nak, arq.pause, arq.message, arq.sequence}, ale_dtm_arq_dc);
}

// The DTM NULL interrogation word (DC = 0); `control` carries KD4 ARQ-required, KD3 traffic type,
// and KD2/KD1 set opposite the upcoming block (A.5.7.3).
[[nodiscard]] constexpr std::uint32_t ale_build_dtm_null_word(Ale2GDtmControl control) noexcept
{
    return ale_build_dtm_word(control, ale_dtm_null_dc);
}

[[nodiscard]] constexpr bool ale_is_dtm_arq_word(std::uint32_t word24) noexcept
{
    return ale_is_dtm_word(word24) && (ale_dtm_word_data_code(word24) == ale_dtm_arq_dc);
}

[[nodiscard]] constexpr bool ale_is_dtm_null_word(std::uint32_t word24) noexcept
{
    return ale_is_dtm_word(word24) && (ale_dtm_word_data_code(word24) == ale_dtm_null_dc);
}

[[nodiscard]] constexpr Ale2GDtmArq ale_dtm_arq_of_word(std::uint32_t word24) noexcept
{
    const Ale2GDtmControl control = ale_dtm_word_control(word24);
    return Ale2GDtmArq{control.arq, control.ascii, control.message, control.sequence};
}

// -----------------------------------------------------------------------------
// DTM message segmentation (A.5.7.3 p.167/p.173). A message too large for one block is split into
// an ordered sequence of blocks: the KD1 sequence bit ALTERNATES between blocks and the KD2 message
// bit is CONSTANT across every block of one message (opposite for the next message, which is how a
// receiver detects the boundary). This slice covers ASCII BASIC blocks (the text case); an EXTENDED
// bulk + BASIC tail and the DBM mirror are follow-ons with the same mechanism.
// -----------------------------------------------------------------------------
inline constexpr std::size_t ale_dtm_reassembly_capacity = 512U; // characters a reassembled message may hold

struct Ale2GDtmSegment
{
    std::size_t data_code{};       // the BASIC DC for this block
    bool sequence{};               // KD1, alternates 0/1 across the sequence
    bool message{};                // KD2, constant across the message
    std::size_t character_count{}; // ASCII characters in this block (1..93)
};

// Plan the BASIC ASCII segments for a `total_characters`-character message: fill `out` with the
// ordered blocks (each up to 93 characters), returning the block count. `first_message_bit` is the
// KD2 value carried by every block of this message. Rejects an empty message or an `out` too small.
[[nodiscard]] ::modem::common::Result<std::size_t> ale_dtm_plan_ascii_segments(std::size_t total_characters, bool first_message_bit, std::span<Ale2GDtmSegment> out) noexcept;

// Reassembles a segmented DTM ASCII message from its per-block payloads. Feed each decoded block's
// characters with its KD2 message bit; when the message bit FLIPS a new message has started, so the
// accumulated one is finalized and made available (or call flush() at end of stream).
class Ale2GDtmReassembler
{
public:
    // Append one block's decoded characters, carrying its KD2 message bit. Returns whether a
    // completed message became available (the KD2 flip finalized the previous one).
    [[nodiscard]] bool on_block(std::span<const char> characters, bool message_bit) noexcept;

    // Finalize the message in progress (end of stream). Returns true if one was pending.
    [[nodiscard]] bool flush() noexcept;

    [[nodiscard]] bool complete() const noexcept { return mComplete; }
    [[nodiscard]] std::string_view message() const noexcept { return std::string_view{mCompleted.data(), mCompletedLength}; }

    void reset() noexcept;

private:
    void finalize() noexcept;

    std::array<char, ale_dtm_reassembly_capacity> mBuffer{};
    std::size_t mLength{};
    bool mHaveMessageBit{};
    bool mCurrentMessageBit{};

    std::array<char, ale_dtm_reassembly_capacity> mCompleted{};
    std::size_t mCompletedLength{};
    bool mComplete{};
};

} // namespace modem::m141
