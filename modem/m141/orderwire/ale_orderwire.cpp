// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#include "modem/m141/orderwire/ale_orderwire.hpp"

#include "modem/common/bits.hpp"

#include <array>

// =============================================================================
// ale_orderwire.cpp - AMD encoding and the message CRC (A.5.6.1 / A.5.7.2)
// =============================================================================

namespace modem::m141
{

::modem::common::Result<std::size_t> ale_encode_amd(std::string_view text, std::span<std::uint32_t> out) noexcept
{
    if (!ale_amd_text_valid(text))
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_encode_amd: text must be AMD characters, <= 90 of them"};
    }

    if (text.empty())
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_encode_amd: message must not be empty"};
    }

    const std::size_t words_needed = (text.size() + ale_characters_per_word - 1U) / ale_characters_per_word;

    if (out.size() < words_needed)
    {
        return ::modem::common::Status{::modem::common::StatusCode::buffer_too_small, "ale_encode_amd: output span too small"};
    }

    // The first word is CMD; continuations alternate DATA / REP (A.5.2.3.4: DATA
    // cannot follow itself). Characters are packed three per word, the last word padded with spaces
    // (a valid AMD character).
    for (std::size_t word = 0U; word < words_needed; ++word)
    {
        std::array<char, ale_characters_per_word> characters{ale_amd_min_character, ale_amd_min_character, ale_amd_min_character};

        for (std::size_t position = 0U; position < ale_characters_per_word; ++position)
        {
            const std::size_t index = (word * ale_characters_per_word) + position;

            if (index < text.size())
            {
                characters[position] = text[index];
            }
        }

        Ale2GWordType type = Ale2GWordType::cmd;

        if (word != 0U)
        {
            type = ((word % 2U) == 1U) ? Ale2GWordType::data : Ale2GWordType::rep;
        }

        out[word] = ale_pack_word(type, characters[0], characters[1], characters[2]);
    }

    return words_needed;
}

std::uint32_t ale_orderwire_fcs(std::span<const std::uint32_t> words) noexcept
{
    std::uint32_t crc = ale_orderwire_crc_register_mask; // initialised to all ones (A.5.6.1)

    for (const std::uint32_t word : words)
    {
        // Each word is processed most-significant bit (W1) first, over its 24 basic-word bits.
        for (std::uint32_t remaining = ale_word_bit_count; remaining > 0U; --remaining)
        {
            const bool input = ((word >> (remaining - 1U)) & 0x1U) != 0U;
            const bool top = (crc & 0x8000U) != 0U;
            crc = (crc << 1U) & ale_orderwire_crc_register_mask;

            if (input != top)
            {
                crc ^= ale_orderwire_crc_polynomial;
            }
        }
    }

    // A.5.6.1 says the FCS is the "2's complement" of the final register, but the standard's OWN
    // worked example contradicts that wording: the register for "THIS IS AMD " is the CRC-16/CCITT
    // -FALSE value 0x82DA, whose 2's complement is 0x7D26 - yet the example's FCS is 0x7D25, which
    // is the ONE's complement (bitwise NOT). The worked example is authoritative, so the FCS is the
    // one's complement of the register.
    return ~crc & ale_orderwire_crc_register_mask;
}

std::uint32_t ale_build_crc_word(std::uint32_t fcs) noexcept
{
    // C1 = 11110 (the CRC identifier) followed by FCS bits 15,14 -> 'x'/'y'/'z'/'{'.
    const char character1 = ascii_char(0x78U | ((fcs >> 14U) & 0x03U));
    const char character2 = ascii_char(fcs >> 7U);
    const char character3 = ascii_char(fcs);
    return ale_pack_word(Ale2GWordType::cmd, character1, character2, character3);
}

// -----------------------------------------------------------------------------
// DTM (A.5.7.3) - the data-code codec checked against table A-XXXII's worked rows.
// -----------------------------------------------------------------------------
static_assert(ale_dtm_extended_dc(1U).value() == 1U, "table A-XXXII: EXTENDED DC=1 is one data word");
static_assert(ale_dtm_extended_dc(351U).value() == 351U, "table A-XXXII: EXTENDED DC=351 is 351 data words");
static_assert(ale_dtm_basic_dc_for_bits(1U).value() == 353U, "table A-XXXII: BASIC 1 bit -> DC 353 (m=11,p=1)");
static_assert(ale_dtm_basic_dc_for_bits(651U).value() == 1023U, "table A-XXXII: BASIC 651 bits -> DC 1023 (m=31,p=31)");
static_assert(ale_dtm_basic_dc_for_bits(21U).value() == 993U, "table A-XXXII: BASIC 21 bits -> DC 993 (m=31,p=1)");
static_assert(ale_dtm_basic_dc_for_bits(7U).value() == 545U, "table A-XXXII: BASIC 7 bits (1 char) -> DC 545 (m=17,p=1)");
static_assert(ale_dtm_basic_bits(353U) == 1U, "table A-XXXII: DC 353 carries 1 bit");
static_assert(ale_dtm_basic_bits(1023U) == 651U, "table A-XXXII: DC 1023 carries 651 bits");
static_assert(ale_dtm_basic_data_words(1023U) == 31U, "table A-XXXII: DC 1023 is 31 data words");
static_assert(ale_dtm_basic_data_words(353U) == 1U, "table A-XXXII: DC 353 is one data word");
static_assert(ale_dtm_mode_of_dc(0U) == Ale2GDtmMode::null_word, "DC 0 is NULL");
static_assert(ale_dtm_mode_of_dc(1U) == Ale2GDtmMode::extended, "DC 1 is EXTENDED");
static_assert(ale_dtm_mode_of_dc(351U) == Ale2GDtmMode::extended, "DC 351 is EXTENDED");
static_assert(ale_dtm_mode_of_dc(352U) == Ale2GDtmMode::arq, "DC 352 is ARQ");
static_assert(ale_dtm_mode_of_dc(353U) == Ale2GDtmMode::basic, "DC 353 is BASIC");
static_assert(ale_dtm_mode_of_dc(1023U) == Ale2GDtmMode::basic, "DC 1023 is BASIC");
static_assert(ale_dtm_mode_of_dc(384U) == Ale2GDtmMode::reserved, "DC 384 (32*12) is reserved");
static_assert(ale_dtm_mode_of_dc(992U) == Ale2GDtmMode::reserved, "DC 992 (32*31) is reserved");
static_assert(ale_dtm_mode_of_dc(993U) == Ale2GDtmMode::basic, "DC 993 is BASIC (m=31,p=1)");
static_assert(ale_is_dtm_word(ale_build_dtm_word(Ale2GDtmControl{}, 993U)), "a built DTM word is a DTM word");
static_assert(ale_dtm_word_data_code(ale_build_dtm_word(Ale2GDtmControl{}, 993U)) == 993U, "DC survives the round trip");
static_assert(ale_is_dtm_arq_word(ale_build_dtm_arq_word(Ale2GDtmArq{true, false, false, true})), "DTM ARQ (DC=352)");
static_assert(ale_is_dtm_null_word(ale_build_dtm_null_word(Ale2GDtmControl{})), "DTM NULL (DC=0)");

namespace
{

// Recompute the CRC word the encoder would have appended over the p data words, and compare it to
// the trailing CRC word of a block. See the header: coverage is an unverified interpretation.
[[nodiscard]] bool dtm_crc_ok(std::span<const std::uint32_t> words, std::size_t data_words) noexcept
{
    const std::uint32_t fcs = ale_orderwire_fcs(words.subspan(1U, data_words));
    return ale_build_crc_word(fcs) == words[1U + data_words];
}

// The p data words that follow a CMD DTM word alternate DATA then REP (A.5.2.3.4).
[[nodiscard]] constexpr Ale2GWordType dtm_data_word_type(std::size_t data_index) noexcept
{
    return ((data_index % 2U) == 0U) ? Ale2GWordType::data : Ale2GWordType::rep;
}

} // namespace

::modem::common::Result<std::size_t> ale_encode_dtm_basic_ascii(std::string_view text, Ale2GDtmControl control, std::span<std::uint32_t> out) noexcept
{
    if (text.empty() || (text.size() > ale_dtm_basic_max_ascii))
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_encode_dtm_basic_ascii: 1..93 characters"};
    }

    const ::modem::common::Result<std::size_t> dc = ale_dtm_basic_dc_for_bits(ale_character_bit_count * text.size());

    if (!dc.has_value())
    {
        return dc.error();
    }

    const std::size_t data_words = ale_dtm_basic_data_words(dc.value());
    const std::size_t total_words = data_words + 2U; // CMD DTM + data + CMD CRC

    if (out.size() < total_words)
    {
        return ::modem::common::Status{::modem::common::StatusCode::buffer_too_small, "ale_encode_dtm_basic_ascii: output span too small"};
    }

    control.ascii = true;
    out[0] = ale_build_dtm_word(control, dc.value());

    for (std::size_t word = 0U; word < data_words; ++word)
    {
        std::array<char, ale_characters_per_word> characters{ale_dtm_stuff_character, ale_dtm_stuff_character, ale_dtm_stuff_character};

        for (std::size_t position = 0U; position < ale_characters_per_word; ++position)
        {
            const std::size_t index = (word * ale_characters_per_word) + position;

            if (index < text.size())
            {
                characters[position] = text[index];
            }
        }

        out[1U + word] = ale_pack_word(dtm_data_word_type(word), characters[0], characters[1], characters[2]);
    }

    out[1U + data_words] = ale_build_crc_word(ale_orderwire_fcs(out.subspan(1U, data_words)));
    return total_words;
}

::modem::common::Result<std::size_t> ale_encode_dtm_basic_binary(std::span<const std::uint8_t> data, std::size_t bit_count, Ale2GDtmControl control, std::span<std::uint32_t> out) noexcept
{
    if ((bit_count == 0U) || (bit_count > ale_dtm_basic_max_bits))
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_encode_dtm_basic_binary: 1..651 bits"};
    }

    if (data.size() < ((bit_count + 7U) / 8U))
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_encode_dtm_basic_binary: data shorter than bit_count"};
    }

    const ::modem::common::Result<std::size_t> dc = ale_dtm_basic_dc_for_bits(bit_count);

    if (!dc.has_value())
    {
        return dc.error();
    }

    const std::size_t data_words = ale_dtm_basic_data_words(dc.value());
    const std::size_t total_words = data_words + 2U;

    if (out.size() < total_words)
    {
        return ::modem::common::Status{::modem::common::StatusCode::buffer_too_small, "ale_encode_dtm_basic_binary: output span too small"};
    }

    control.ascii = false;
    out[0] = ale_build_dtm_word(control, dc.value());

    for (std::size_t word = 0U; word < data_words; ++word)
    {
        std::uint32_t data21 = 0U;

        for (std::size_t bit = 0U; bit < ale_data_field_bit_count; ++bit)
        {
            const std::size_t global = (word * ale_data_field_bit_count) + bit;
            std::uint32_t value = 1U; // '1' stuff bit past the message end (A.5.7.3)

            if (global < bit_count)
            {
                value = (data[global / 8U] >> (7U - (global % 8U))) & 0x1U;
            }

            data21 = (data21 << 1U) | value;
        }

        out[1U + word] = ale_pack_word_raw(dtm_data_word_type(word), data21);
    }

    out[1U + data_words] = ale_build_crc_word(ale_orderwire_fcs(out.subspan(1U, data_words)));
    return total_words;
}

::modem::common::Result<std::size_t> ale_decode_dtm_basic_ascii(std::span<const std::uint32_t> words, std::span<char> out) noexcept
{
    if (words.empty() || !ale_is_dtm_word(words[0]))
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_decode_dtm_basic_ascii: not a CMD DTM word"};
    }

    const std::size_t dc = ale_dtm_word_data_code(words[0]);
    const Ale2GDtmControl control = ale_dtm_word_control(words[0]);

    if ((ale_dtm_mode_of_dc(dc) != Ale2GDtmMode::basic) || !control.ascii)
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_decode_dtm_basic_ascii: not a BASIC ASCII block"};
    }

    const std::size_t data_words = ale_dtm_basic_data_words(dc);
    const std::size_t bits = ale_dtm_basic_bits(dc);

    if ((bits % ale_character_bit_count) != 0U)
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_decode_dtm_basic_ascii: bit count not a whole number of chars"};
    }

    if (words.size() < (data_words + 2U))
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_decode_dtm_basic_ascii: truncated block"};
    }

    if (!dtm_crc_ok(words, data_words))
    {
        return ::modem::common::Status{::modem::common::StatusCode::io_error, "ale_decode_dtm_basic_ascii: CRC mismatch"};
    }

    const std::size_t characters = bits / ale_character_bit_count;

    if (out.size() < characters)
    {
        return ::modem::common::Status{::modem::common::StatusCode::buffer_too_small, "ale_decode_dtm_basic_ascii: output span too small"};
    }

    for (std::size_t index = 0U; index < characters; ++index)
    {
        const std::size_t word = index / ale_characters_per_word;
        const std::size_t position = index % ale_characters_per_word;
        out[index] = ale_word_character(words[1U + word], position);
    }

    return characters;
}

::modem::common::Result<std::size_t> ale_dtm_plan_ascii_segments(std::size_t total_characters, bool first_message_bit, std::span<Ale2GDtmSegment> out) noexcept
{
    if (total_characters == 0U)
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_dtm_plan_ascii_segments: empty message"};
    }

    const std::size_t blocks = (total_characters + ale_dtm_basic_max_ascii - 1U) / ale_dtm_basic_max_ascii;

    if (out.size() < blocks)
    {
        return ::modem::common::Status{::modem::common::StatusCode::buffer_too_small, "ale_dtm_plan_ascii_segments: output too small"};
    }

    std::size_t remaining = total_characters;

    for (std::size_t index = 0U; index < blocks; ++index)
    {
        const std::size_t chars = (remaining < ale_dtm_basic_max_ascii) ? remaining : ale_dtm_basic_max_ascii;
        const ::modem::common::Result<std::size_t> dc = ale_dtm_basic_dc_for_bits(ale_character_bit_count * chars);

        if (!dc.has_value())
        {
            return dc.error();
        }

        out[index].data_code = dc.value();
        out[index].sequence = ((index % 2U) == 1U); // alternate 0,1,0,1 (A.5.7.3 p.173)
        out[index].message = first_message_bit;     // constant across the message
        out[index].character_count = chars;
        remaining -= chars;
    }

    return blocks;
}

void Ale2GDtmReassembler::reset() noexcept
{
    mLength = 0U;
    mHaveMessageBit = false;
    mCompletedLength = 0U;
    mComplete = false;
}

void Ale2GDtmReassembler::finalize() noexcept
{
    for (std::size_t index = 0U; index < mLength; ++index)
    {
        mCompleted[index] = mBuffer[index];
    }

    mCompletedLength = mLength;
    mComplete = true;
    mLength = 0U;
    mHaveMessageBit = false;
}

bool Ale2GDtmReassembler::on_block(std::span<const char> characters, bool message_bit) noexcept
{
    bool finalized = false;

    // A KD2 flip marks a new message: finalize the one in progress first (A.5.7.3 p.173).
    if (mHaveMessageBit && (message_bit != mCurrentMessageBit))
    {
        finalize();
        finalized = true;
    }

    if (!mHaveMessageBit)
    {
        mCurrentMessageBit = message_bit;
        mHaveMessageBit = true;
        mComplete = false; // a new message supersedes any previously reported one on the next flush
    }

    for (const char character : characters)
    {
        if (mLength >= mBuffer.size())
        {
            break; // bounded; excess is dropped
        }

        mBuffer[mLength] = character;
        ++mLength;
    }

    return finalized;
}

bool Ale2GDtmReassembler::flush() noexcept
{
    if (!mHaveMessageBit || (mLength == 0U))
    {
        return false;
    }

    finalize();
    return true;
}

::modem::common::Result<std::size_t> ale_decode_dtm_basic_binary(std::span<const std::uint32_t> words, std::span<std::uint8_t> out) noexcept
{
    if (words.empty() || !ale_is_dtm_word(words[0]))
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_decode_dtm_basic_binary: not a CMD DTM word"};
    }

    const std::size_t dc = ale_dtm_word_data_code(words[0]);
    const Ale2GDtmControl control = ale_dtm_word_control(words[0]);

    if ((ale_dtm_mode_of_dc(dc) != Ale2GDtmMode::basic) || control.ascii)
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_decode_dtm_basic_binary: not a BASIC binary block"};
    }

    const std::size_t data_words = ale_dtm_basic_data_words(dc);
    const std::size_t bits = ale_dtm_basic_bits(dc);

    if (words.size() < (data_words + 2U))
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_decode_dtm_basic_binary: truncated block"};
    }

    if (!dtm_crc_ok(words, data_words))
    {
        return ::modem::common::Status{::modem::common::StatusCode::io_error, "ale_decode_dtm_basic_binary: CRC mismatch"};
    }

    if (out.size() < ((bits + 7U) / 8U))
    {
        return ::modem::common::Status{::modem::common::StatusCode::buffer_too_small, "ale_decode_dtm_basic_binary: output span too small"};
    }

    for (std::size_t byte = 0U; byte < ((bits + 7U) / 8U); ++byte)
    {
        out[byte] = 0U;
    }

    for (std::size_t bit = 0U; bit < bits; ++bit)
    {
        const std::size_t word = bit / ale_data_field_bit_count;
        const std::size_t within = bit % ale_data_field_bit_count;
        const std::uint32_t data21 = ale_word_data_field(words[1U + word]);
        const std::uint32_t value = (data21 >> (ale_data_field_bit_count - 1U - within)) & 0x1U;
        out[bit / 8U] = ::modem::common::with_bit(out[bit / 8U], 7U - (bit % 8U), value != 0U); // zeroed above: set or no-op
    }

    return bits;
}

} // namespace modem::m141
