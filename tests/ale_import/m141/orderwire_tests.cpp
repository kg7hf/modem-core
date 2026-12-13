// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// Orderwire encoding tests (A.5.6 / A.5.7): AMD message words and the message CRC, pinned to the
// standard's worked example - the AMD message "THIS IS AMD " encodes to the four words the CRC
// example lists, whose FCS is 0x7D25 and whose CMD CRC word is 0xDE7D25.

#include "modem/m141/orderwire/ale_capabilities.hpp"
#include "modem/m141/orderwire/ale_dbm.hpp"
#include "modem/m141/orderwire/ale_lqa.hpp"
#include "modem/m141/orderwire/ale_orderwire.hpp"
#include "modem/m141/words/ale_word.hpp"
#include "tests/ale_import/m141/ale_2g_test_support.hpp"

#include <array>
#include <cstdint>
#include <span>
#include <string_view>

namespace modem_test
{

using ::modem::common::Result;
using ::modem::m141::Ale2GDtmArq;
using ::modem::m141::Ale2GDtmControl;
using ::modem::m141::Ale2GDtmMode;
using ::modem::m141::Ale2GDtmReassembler;
using ::modem::m141::Ale2GDtmSegment;
using ::modem::m141::Ale2GWordType;
using ::modem::m141::ale_amd_text_valid;
using ::modem::m141::ale_build_crc_word;
using ::modem::m141::ale_build_dtm_arq_word;
using ::modem::m141::ale_build_dtm_null_word;
using ::modem::m141::ale_build_dtm_word;
using ::modem::m141::ale_character_bit_count;
using ::modem::m141::ale_decode_dtm_basic_ascii;
using ::modem::m141::ale_decode_dtm_basic_binary;
using ::modem::m141::ale_dtm_arq_dc;
using ::modem::m141::ale_dtm_arq_of_word;
using ::modem::m141::ale_dtm_basic_bits;
using ::modem::m141::ale_dtm_basic_data_words;
using ::modem::m141::ale_dtm_basic_dc_for_bits;
using ::modem::m141::ale_dtm_basic_max_ascii;
using ::modem::m141::ale_dtm_extended_dc;
using ::modem::m141::ale_dtm_mode_of_dc;
using ::modem::m141::ale_dtm_null_dc;
using ::modem::m141::ale_dtm_plan_ascii_segments;
using ::modem::m141::ale_dtm_word_control;
using ::modem::m141::ale_dtm_word_data_code;
using ::modem::m141::ale_encode_amd;
using ::modem::m141::ale_encode_dtm_basic_ascii;
using ::modem::m141::ale_encode_dtm_basic_binary;
using ::modem::m141::ale_is_amd_character;
using ::modem::m141::ale_is_dtm_arq_word;
using ::modem::m141::ale_is_dtm_null_word;
using ::modem::m141::ale_is_dtm_word;
using ::modem::m141::ale_orderwire_fcs;
using ::modem::m141::ale_pack_word;
using ::modem::m141::ale_word_character;
using ::modem::m141::ale_word_type;

namespace
{

using namespace modem::m141;

void test_amd_character_set() noexcept
{
    // ASCII 0x20..0x5F are AMD characters; lowercase, DEL and control are not (A.5.7.2.3).
    CHECK(ale_is_amd_character(' ')); // 0x20
    CHECK(ale_is_amd_character('0'));
    CHECK(ale_is_amd_character('A'));
    CHECK(ale_is_amd_character('_'));  // 0x5F
    CHECK(!ale_is_amd_character('a')); // 0x61
    CHECK(!ale_is_amd_character('`')); // 0x60
    CHECK(!ale_is_amd_character(0x1F));

    CHECK(ale_amd_text_valid("THIS IS AMD "));
    CHECK(!ale_amd_text_valid("lowercase"));
    // 91 characters exceeds the 90-character AMD limit.
    char long_message[91];
    for (char& character : long_message)
    {
        character = 'A';
    }
    CHECK(!ale_amd_text_valid(std::string_view{long_message, sizeof(long_message)}));
}

void test_amd_encode_worked_example() noexcept
{
    // The CRC example message (A.5.6.1), including its trailing space, encodes to four words.
    std::array<std::uint32_t, 8U> words{};
    const Result<std::size_t> encoded = ale_encode_amd("THIS IS AMD ", words);
    CHECK(encoded.has_value());
    CHECK(encoded.value() == 4U);
    CHECK(words[0] == 0xD52449U); // CMD  "THI"
    CHECK(words[1] == 0x14D049U); // DATA "S I"
    CHECK(words[2] == 0xF4D041U); // REP  "S A"
    CHECK(words[3] == 0x136220U); // DATA "MD "

    // Preambles: CMD then alternating DATA / REP (A.5.2.3.4).
    CHECK(ale_word_type(words[0]) == Ale2GWordType::cmd);
    CHECK(ale_word_type(words[1]) == Ale2GWordType::data);
    CHECK(ale_word_type(words[2]) == Ale2GWordType::rep);
    CHECK(ale_word_type(words[3]) == Ale2GWordType::data);
}

void test_amd_encode_guards() noexcept
{
    std::array<std::uint32_t, 8U> words{};
    CHECK(!ale_encode_amd("", words).has_value());      // empty
    CHECK(!ale_encode_amd("hello", words).has_value()); // lowercase is not AMD
    // A one-word output buffer cannot hold a two-word message.
    std::array<std::uint32_t, 1U> tiny{};
    CHECK(!ale_encode_amd("HELLO", tiny).has_value());
    // "HELLO" (5 chars) -> two words, the last space-padded.
    CHECK(ale_encode_amd("HELLO", words).value() == 2U);
}

void test_orderwire_crc_worked_example() noexcept
{
    // The four AMD words -> FCS 0x7D25 -> CMD CRC word 0xDE7D25 (A.5.6.1).
    const std::array<std::uint32_t, 4U> words = {0xD52449U, 0x14D049U, 0xF4D041U, 0x136220U};
    const std::uint32_t fcs = ale_orderwire_fcs(std::span<const std::uint32_t>{words});
    CHECK(fcs == 0x7D25U);
    CHECK(ale_build_crc_word(fcs) == 0xDE7D25U);

    // The CRC word is a CMD word whose first character is the 'x'/'y'/'z'/'{' identifier.
    const std::uint32_t crc_word = ale_build_crc_word(fcs);
    CHECK(ale_word_type(crc_word) == Ale2GWordType::cmd);
    CHECK(ale_word_character(crc_word, 0U) == 'y'); // 11110 + FCS bits 15,14 (=01)

    // Any single-bit change in the checked words changes the FCS.
    std::array<std::uint32_t, 4U> altered = words;
    altered[1] ^= 0x1U;
    CHECK(ale_orderwire_fcs(std::span<const std::uint32_t>{altered}) != fcs);
}

void test_dtm_word_and_data_code() noexcept
{
    // The CMD DTM word: CMD preamble, C1 = 'd', KD4..KD1, DC10..DC1 (table A-XXXIII).
    const Ale2GDtmControl control{true, true, false, true}; // KD4=1, KD3=1, KD2=0, KD1=1
    const std::uint32_t word = ale_build_dtm_word(control, 993U);
    CHECK(ale_word_type(word) == Ale2GWordType::cmd);
    CHECK(ale_word_character(word, 0U) == 'd');
    CHECK(ale_is_dtm_word(word));
    CHECK(ale_dtm_word_data_code(word) == 993U);
    const Ale2GDtmControl decoded = ale_dtm_word_control(word);
    CHECK(decoded.arq && decoded.ascii && !decoded.message && decoded.sequence);

    // A baseline CMD word (first character not 'd') is not a DTM word.
    CHECK(!ale_is_dtm_word(ale_pack_word(Ale2GWordType::cmd, 'x', '0', '0')));

    // Mode classification across the table A-XXXII boundaries.
    CHECK(ale_dtm_mode_of_dc(0U) == Ale2GDtmMode::null_word);
    CHECK(ale_dtm_mode_of_dc(1U) == Ale2GDtmMode::extended);
    CHECK(ale_dtm_mode_of_dc(351U) == Ale2GDtmMode::extended);
    CHECK(ale_dtm_mode_of_dc(352U) == Ale2GDtmMode::arq);
    CHECK(ale_dtm_mode_of_dc(353U) == Ale2GDtmMode::basic);
    CHECK(ale_dtm_mode_of_dc(384U) == Ale2GDtmMode::reserved); // 32*12
    CHECK(ale_dtm_mode_of_dc(992U) == Ale2GDtmMode::reserved); // 32*31
    CHECK(ale_dtm_mode_of_dc(993U) == Ale2GDtmMode::basic);
    CHECK(ale_dtm_mode_of_dc(1023U) == Ale2GDtmMode::basic);

    // The DC codec (table A-XXXII worked rows), at runtime.
    CHECK(ale_dtm_extended_dc(1U).value() == 1U);
    CHECK(ale_dtm_extended_dc(351U).value() == 351U);
    CHECK(!ale_dtm_extended_dc(0U).has_value());
    CHECK(!ale_dtm_extended_dc(352U).has_value());
    CHECK(ale_dtm_basic_dc_for_bits(1U).value() == 353U);
    CHECK(ale_dtm_basic_dc_for_bits(21U).value() == 993U);
    CHECK(ale_dtm_basic_dc_for_bits(651U).value() == 1023U);
    CHECK(!ale_dtm_basic_dc_for_bits(0U).has_value());
    CHECK(!ale_dtm_basic_dc_for_bits(652U).has_value());
    CHECK(ale_dtm_basic_bits(353U) == 1U);
    CHECK(ale_dtm_basic_bits(1023U) == 651U);
    CHECK(ale_dtm_basic_data_words(1023U) == 31U);
}

void test_dtm_basic_ascii_roundtrip() noexcept
{
    // "THE QUICK BROWN FOX!" is 20 characters -> 7 data words (ceil(20/3)), block = 9 words.
    const std::string_view message = "THE QUICK BROWN FOX!";
    std::array<std::uint32_t, 16U> words{};
    const Ale2GDtmControl control{false, true, false, false};
    const Result<std::size_t> encoded = ale_encode_dtm_basic_ascii(message, control, words);
    CHECK(encoded.has_value());
    CHECK(encoded.value() == 9U); // 7 data words + CMD DTM + CMD CRC

    // The CMD DTM word announces a BASIC ASCII block whose exact size is the message.
    CHECK(ale_is_dtm_word(words[0]));
    const std::size_t dc = ale_dtm_word_data_code(words[0]);
    CHECK(ale_dtm_mode_of_dc(dc) == Ale2GDtmMode::basic);
    CHECK(ale_dtm_word_control(words[0]).ascii);
    CHECK(ale_dtm_basic_data_words(dc) == 7U);
    CHECK(ale_dtm_basic_bits(dc) == ale_character_bit_count * message.size());

    // Data words alternate DATA / REP after the CMD DTM word (A.5.2.3.4).
    CHECK(ale_word_type(words[1]) == Ale2GWordType::data);
    CHECK(ale_word_type(words[2]) == Ale2GWordType::rep);
    CHECK(ale_word_type(words[7]) == Ale2GWordType::data); // 7th data word (index 6, even)

    // Decode restores the text and validates the CRC.
    std::array<char, ale_dtm_basic_max_ascii> out{};
    const Result<std::size_t> decoded = ale_decode_dtm_basic_ascii(std::span<const std::uint32_t>{words.data(), encoded.value()}, out);
    CHECK(decoded.has_value());
    CHECK(decoded.value() == message.size());
    CHECK(std::string_view(out.data(), decoded.value()) == message);

    // A corrupted data word fails the CRC.
    std::array<std::uint32_t, 16U> tampered = words;
    tampered[2] ^= 0x1U;
    CHECK(!ale_decode_dtm_basic_ascii(std::span<const std::uint32_t>{tampered.data(), encoded.value()}, out).has_value());

    // Boundary sizes: one character (1 data word) and the 93-character maximum.
    {
        std::array<std::uint32_t, 4U> one{};
        CHECK(ale_encode_dtm_basic_ascii("K", control, one).value() == 3U);
        std::array<char, 4U> one_out{};
        CHECK(ale_decode_dtm_basic_ascii(std::span<const std::uint32_t>{one.data(), 3U}, one_out).value() == 1U);
        CHECK(one_out[0] == 'K');
    }
    {
        char max_text[ale_dtm_basic_max_ascii];
        for (char& character : max_text)
        {
            character = 'A';
        }
        std::array<std::uint32_t, 34U> max_words{};
        const Result<std::size_t> max_encoded = ale_encode_dtm_basic_ascii(std::string_view{max_text, sizeof(max_text)}, control, max_words);
        CHECK(max_encoded.has_value());
        CHECK(max_encoded.value() == 33U); // 31 data words + 2
        CHECK(ale_dtm_word_data_code(max_words[0]) == 1023U);
    }

    // Guards: empty and over-long text, and an output span too small.
    std::array<std::uint32_t, 16U> guard{};
    CHECK(!ale_encode_dtm_basic_ascii("", control, guard).has_value());
    char too_long[ale_dtm_basic_max_ascii + 1U];
    for (char& character : too_long)
    {
        character = 'A';
    }
    CHECK(!ale_encode_dtm_basic_ascii(std::string_view{too_long, sizeof(too_long)}, control, guard).has_value());
    std::array<std::uint32_t, 2U> tiny{};
    CHECK(!ale_encode_dtm_basic_ascii("HELLO", control, tiny).has_value());
}

void test_dtm_basic_binary_roundtrip() noexcept
{
    // 40 binary bits -> ceil(40/21) = 2 data words, last word 40-21 = 19 real bits + 2 stuff.
    const std::array<std::uint8_t, 5U> payload = {0xDE, 0xAD, 0xBE, 0xEF, 0x80};
    const std::size_t bit_count = 40U;
    std::array<std::uint32_t, 8U> words{};
    const Ale2GDtmControl control{false, false, false, true};
    const Result<std::size_t> encoded = ale_encode_dtm_basic_binary(payload, bit_count, control, words);
    CHECK(encoded.has_value());
    CHECK(encoded.value() == 4U); // 2 data words + 2

    const std::size_t dc = ale_dtm_word_data_code(words[0]);
    CHECK(ale_dtm_mode_of_dc(dc) == Ale2GDtmMode::basic);
    CHECK(!ale_dtm_word_control(words[0]).ascii);
    CHECK(ale_dtm_basic_bits(dc) == bit_count);

    std::array<std::uint8_t, 8U> out{};
    const Result<std::size_t> decoded = ale_decode_dtm_basic_binary(std::span<const std::uint32_t>{words.data(), encoded.value()}, out);
    CHECK(decoded.has_value());
    CHECK(decoded.value() == bit_count);
    // Every message bit round-trips (the trailing stuff bits past bit 40 are not compared).
    for (std::size_t bit = 0U; bit < bit_count; ++bit)
    {
        const std::uint32_t in_bit = (payload[bit / 8U] >> (7U - (bit % 8U))) & 0x1U;
        const std::uint32_t out_bit = (out[bit / 8U] >> (7U - (bit % 8U))) & 0x1U;
        CHECK(in_bit == out_bit);
    }

    // An ASCII decoder rejects a binary block and vice versa.
    std::array<char, 8U> ascii_out{};
    CHECK(!ale_decode_dtm_basic_ascii(std::span<const std::uint32_t>{words.data(), encoded.value()}, ascii_out).has_value());
}

void test_dtm_arq_null_words() noexcept
{
    // Every combination of the four ARQ control bits round-trips through build -> parse.
    for (std::uint8_t bits = 0U; bits < 16U; ++bits)
    {
        const Ale2GDtmArq arq{(bits & 0x8U) != 0U, (bits & 0x4U) != 0U, (bits & 0x2U) != 0U, (bits & 0x1U) != 0U};
        const std::uint32_t word = ale_build_dtm_arq_word(arq);
        CHECK(ale_is_dtm_arq_word(word));
        CHECK(!ale_is_dtm_null_word(word));
        CHECK(ale_dtm_word_data_code(word) == ale_dtm_arq_dc); // 352
        const Ale2GDtmArq back = ale_dtm_arq_of_word(word);
        CHECK((back.nak == arq.nak) && (back.pause == arq.pause));
        CHECK((back.message == arq.message) && (back.sequence == arq.sequence));
    }

    // A NULL interrogation word: DC=0, carrying control bits.
    const std::uint32_t null_word = ale_build_dtm_null_word(Ale2GDtmControl{true, false, true, false});
    CHECK(ale_is_dtm_null_word(null_word));
    CHECK(!ale_is_dtm_arq_word(null_word));
    CHECK(ale_dtm_word_data_code(null_word) == ale_dtm_null_dc); // 0
    CHECK(ale_dtm_mode_of_dc(ale_dtm_word_data_code(null_word)) == Ale2GDtmMode::null_word);

    // An ARQ word is not a plain data-block DTM word (its DC classifies as ARQ, not BASIC).
    CHECK(ale_dtm_mode_of_dc(ale_dtm_word_data_code(ale_build_dtm_arq_word(Ale2GDtmArq{}))) == Ale2GDtmMode::arq);
}

void test_dtm_segmentation() noexcept
{
    // A 200-character message spans three BASIC blocks (93 + 93 + 14).
    std::array<char, 200U> text{};
    for (std::size_t index = 0U; index < text.size(); ++index)
    {
        text[index] = "ABCDEFGHIJKLMNOPQRSTUVWXYZ"[index % 26U];
    }
    const std::string_view message{text.data(), text.size()};

    std::array<Ale2GDtmSegment, 8U> plan{};
    const Result<std::size_t> blocks = ale_dtm_plan_ascii_segments(message.size(), true, plan);
    CHECK(blocks.has_value());
    CHECK(blocks.value() == 3U);

    // KD1 alternates, KD2 is constant across the message (A.5.7.3 p.173).
    CHECK((plan[0].sequence == false) && (plan[1].sequence == true) && (plan[2].sequence == false));
    CHECK((plan[0].message == true) && (plan[1].message == true) && (plan[2].message == true));
    CHECK((plan[0].character_count == 93U) && (plan[1].character_count == 93U) && (plan[2].character_count == 14U));

    // Encode each block, decode it, and feed the payload to the reassembler in order.
    Ale2GDtmReassembler reassembler{};
    std::size_t offset = 0U;
    const Ale2GDtmControl control{false, true, true, false};

    for (std::size_t index = 0U; index < blocks.value(); ++index)
    {
        const std::string_view chunk = message.substr(offset, plan[index].character_count);
        offset += plan[index].character_count;

        std::array<std::uint32_t, 34U> words{};
        const Result<std::size_t> encoded = ale_encode_dtm_basic_ascii(chunk, control, words);
        CHECK(encoded.has_value());

        std::array<char, ale_dtm_basic_max_ascii> decoded{};
        const Result<std::size_t> got = ale_decode_dtm_basic_ascii(std::span<const std::uint32_t>{words.data(), encoded.value()}, decoded);
        CHECK(got.has_value());
        CHECK(!reassembler.on_block(std::span<const char>{decoded.data(), got.value()}, plan[index].message));
    }

    CHECK(reassembler.flush());
    CHECK(reassembler.complete());
    CHECK(reassembler.message() == message);

    // A KD2 flip finalizes the first message and starts a second.
    Ale2GDtmReassembler two{};
    CHECK(!two.on_block(std::span<const char>{"HELLO", 5U}, true));
    CHECK(two.on_block(std::span<const char>{"WORLD", 5U}, false)); // flip -> first message finalized
    CHECK(two.message() == "HELLO");
}

} // namespace

void test_version_and_capabilities_words() noexcept
{
    // Figure A-43: CMD, 'v' (1110110), 's' (1110011), KVC (3 bits), KVF (4 bits). Hardware and HNMP
    // (KVC 101) with AMD and DTM accepted (KVF 0011) packs to 110 1110110 1110011 101 0011.
    const std::uint32_t version = ale_build_version_query_word(Ale2GVersionQuery{ale_version_component_hardware | ale_version_component_hnmp, ale_version_format_amd | ale_version_format_dtm});
    CHECK(version == 0xDDB9D3U);
    CHECK(ale_is_version_query_word(version));
    CHECK(ale_version_query_of_word(version).components == 0x5U);
    CHECK(ale_version_query_of_word(version).formats == 0x3U);
    // KVF4 is reserved and always 0, so it is never sent even when asked for.
    CHECK(ale_build_version_query_word(Ale2GVersionQuery{0U, 0xFU}) == ale_build_version_query_word(Ale2GVersionQuery{0U, 0x7U}));

    // Figure A-44: CMD 'v' (1110110) 'c' (1100011) 'q' (1110001).
    CHECK(ale_build_capabilities_query_word() == 0xDDB1F1U);
    CHECK(ale_is_capabilities_query_word(0xDDB1F1U));
    CHECK(!ale_is_capabilities_query_word(version));
    CHECK(!ale_is_version_query_word(0xDDB1F1U));
    // the other 'v' words are not each other, and an AMD word is none of them
    CHECK(!ale_is_version_query_word(ale_pack_word(Ale2GWordType::cmd, 'v', 'c', 'q')));
    CHECK(!ale_is_capabilities_query_word(ale_pack_word(Ale2GWordType::cmd, 'T', 'H', 'I')));
    // a DATA word with the same characters is not a CMD
    CHECK(!ale_is_capabilities_query_word(ale_pack_word(Ale2GWordType::data, 'v', 'c', 'q')));
}

void test_capabilities_report_layout() noexcept
{
    // Figure A-45 with every field set so its position can be read off the word. The expected
    // values are packed by hand from the figure, not from the encoder.
    Ale2GCapabilities capabilities{};
    capabilities.scan_rate = 2U;                                                    // SR 00010
    capabilities.channels_scanned = 10U;                                            // CS 00001010
    capabilities.max_tune_time = 20U;                                               // TT 00010100
    capabilities.turnaround_time = 3U;                                              // TTA 0011
    capabilities.activity_timeout = 5U;                                             // TWA 0101
    capabilities.listen_time = 2U;                                                  // TWT 010
    capabilities.polling = ale_pp_lqa_report;                                       // PP 00010
    capabilities.lp_levels = ale_lpl_al2 | ale_lpl_al1;                             // LPL 00011
    capabilities.time_exchange = ale_lpt_time_server | ale_lpt_passive_acquisition; // LPT 101000
    capabilities.protocols = ale_vap_accepting_amd | ale_vap_accepting_allcalls;    // VAP 1010000
    capabilities.alqa = ale_alqa_sinad;                                             // ALQA 01000000
    capabilities.orderwire = ale_ow_modem_negotiation | ale_ow_power_control;       // OW 00100001
    capabilities.scheduling = ale_sch_do_not_respond;                               // SCH ... 100 00

    const std::array<std::uint32_t, ale_capabilities_report_words> words = ale_encode_capabilities_report(capabilities);
    CHECK(words[0] == 0xDDB1F2U); // CMD 'v' 'c' 'r'
    CHECK(words[1] == 0x020A14U); // DATA  SR | CS | TT
    CHECK(words[2] == 0xE6A843U); // REP   TTA | TWA | TWT | PP | LPL
    CHECK(words[3] == 0x145040U); // DATA  LPT | VAP | ALQA
    CHECK(words[4] == 0xE42000U); // REP   OW | 13 reserved bits
    CHECK(words[5] == 0x000004U); // DATA  SCH

    // the second and fourth DATA words are REP, as A.5.6.6.2.2 says
    CHECK(ale_word_type(words[1]) == Ale2GWordType::data);
    CHECK(ale_word_type(words[2]) == Ale2GWordType::rep);
    CHECK(ale_word_type(words[3]) == Ale2GWordType::data);
    CHECK(ale_word_type(words[4]) == Ale2GWordType::rep);
    CHECK(ale_word_type(words[5]) == Ale2GWordType::data);
    CHECK(ale_is_capabilities_report_word(words[0]));

    const Result<Ale2GCapabilities> back = ale_decode_capabilities_report(words);
    CHECK(back.has_value());
    CHECK(back.value() == capabilities);

    // Reserved bits are sent as zero whatever the caller put there, and a value wider than its field is
    // cut to it: ALQA8, SCH21, SCH2 and SCH1, and the top bits of every other field.
    Ale2GCapabilities wide{};
    wide.alqa = 0xFFU;
    wide.scheduling = 0x1FFFFFU;
    wide.scan_rate = 0xFFU;
    const std::array<std::uint32_t, ale_capabilities_report_words> cut = ale_encode_capabilities_report(wide);
    CHECK((cut[3] & 0xFFU) == 0x7FU);
    CHECK(cut[5] == 0x0FFFFCU);
    CHECK(((cut[1] >> 16U) & 0x1FU) == 0x1FU);
    CHECK((cut[1] >> 21U) == 0U); // a DATA preamble, nothing leaked into it
    CHECK((cut[4] & 0x1FFFU) == 0U);
}

void test_capabilities_report_decode_guards() noexcept
{
    const std::array<std::uint32_t, ale_capabilities_report_words> good = ale_encode_capabilities_report(Ale2GCapabilities{});
    CHECK(ale_decode_capabilities_report(good).has_value());

    // not six words
    CHECK(!ale_decode_capabilities_report(std::span<const std::uint32_t>{good.data(), 5U}).has_value());
    // not the report CMD: the query word opens nothing
    std::array<std::uint32_t, ale_capabilities_report_words> wrong = good;
    wrong[0] = ale_build_capabilities_query_word();
    CHECK(!ale_decode_capabilities_report(wrong).has_value());
    // a continuation that is neither DATA nor REP
    wrong = good;
    wrong[3] = ale_pack_word_raw(Ale2GWordType::cmd, 0U);
    CHECK(!ale_decode_capabilities_report(wrong).has_value());
}

void test_capabilities_twa_code() noexcept
{
    // table A-XXVII: log2 of the seconds, as an integer (STD-AMB-005: the nearest one)
    CHECK(ale_capabilities_twa_code(1U) == 0U);
    CHECK(ale_capabilities_twa_code(2U) == 1U);
    CHECK(ale_capabilities_twa_code(3U) == 2U); // log2 3 = 1.58
    CHECK(ale_capabilities_twa_code(16U) == 4U);
    CHECK(ale_capabilities_twa_code(22U) == 4U); // 4.46
    CHECK(ale_capabilities_twa_code(23U) == 5U); // 4.52
    CHECK(ale_capabilities_twa_code(30U) == 5U); // the standard's typical Twa, 4.91
    CHECK(ale_capabilities_twa_code(32U) == 5U);
    // disabled has no code of its own: the largest one
    CHECK(ale_capabilities_twa_code(0U) == ale_activity_timeout_disabled_code);
    // and the field never overflows
    CHECK(ale_capabilities_twa_code(1000000U) == ale_activity_timeout_disabled_code);
}

void run_ale_2g_orderwire_tests() noexcept
{
    test_amd_character_set();
    test_amd_encode_worked_example();
    test_amd_encode_guards();
    test_orderwire_crc_worked_example();
    test_dtm_word_and_data_code();
    test_dtm_basic_ascii_roundtrip();
    test_dtm_basic_binary_roundtrip();
    test_dtm_arq_null_words();
    test_dtm_segmentation();
    // --- THE CMD LQA WORD (A.5.4.2, table A-XIV) ----------------------------------
    // The over-air vector uses word 0xD87FFF from a 21.096 MHz reception in
    // calls to NI0P and to KM4CZU, decoded twice at golay 0/0 and residual 0/49. It is a
    // request with every measurement field at its no-measurement code.
    {
        constexpr std::uint32_t observed = 0xD87FFFU;
        CHECK(ale_is_lqa_word(observed));
        CHECK(!ale_is_dbm_word(observed));
        CHECK(!ale_is_dtm_word(observed));
        const Ale2GLqaReport report = ale_lqa_word_report(observed);
        CHECK(report.report_requested);
        CHECK(report.ber == ale_lqa_ber_no_measurement);
        CHECK(report.sinad == ale_lqa_sinad_no_measurement);
        CHECK(report.multipath == ale_lqa_mp_not_measured);
        CHECK(!ale_lqa_has_ber(report));
        CHECK(!ale_lqa_has_sinad(report));
        CHECK(!ale_lqa_has_multipath(report));
        // And it rebuilds bit for bit, which is what pins the field layout.
        CHECK(ale_build_lqa_word(report) == observed);
        test_version_and_capabilities_words();
        test_capabilities_report_layout();
        test_capabilities_report_decode_guards();
        test_capabilities_twa_code();
    }
    // --- the fields land where table A-XIV puts them ------------------------------
    {
        // Each field alone, so a layout slip shows as the wrong field rather than as a
        // value that happens to still decode.
        Ale2GLqaReport report{};
        report.report_requested = false;
        report.ber = 0U;
        report.sinad = 0U;
        report.multipath = 0U;
        const std::uint32_t zeroed = ale_build_lqa_word(report);
        CHECK(ale_is_lqa_word(zeroed));
        CHECK(zeroed == ale_pack_word_raw(Ale2GWordType::cmd, ale_lqa_identifier << 14U));

        report.report_requested = true;
        CHECK((ale_build_lqa_word(report) >> 13U & 0x1U) == 1U);
        report.report_requested = false;

        report.ber = 5U; // BE5-BE1 are the five LEAST significant bits, W20-W24
        CHECK((ale_build_lqa_word(report) & 0x1FU) == 5U);
        CHECK(ale_lqa_word_report(ale_build_lqa_word(report)).ber == 5U);
        CHECK(ale_lqa_has_ber(ale_lqa_word_report(ale_build_lqa_word(report))));
        report.ber = 0U;

        report.sinad = ale_lqa_sinad_max_db; // 30 dB, the top real value
        CHECK(((ale_build_lqa_word(report) >> 5U) & 0x1FU) == 30U);
        CHECK(ale_lqa_word_report(ale_build_lqa_word(report)).sinad == 30U);
        report.sinad = 0U;

        report.multipath = ale_lqa_mp_max_ms; // 6 ms, the top real value
        CHECK(((ale_build_lqa_word(report) >> 10U) & 0x7U) == 6U);
        CHECK(ale_lqa_word_report(ale_build_lqa_word(report)).multipath == 6U);
    }
    // --- over-range saturates INTO no-measurement, never into a neighbour ---------
    {
        Ale2GLqaReport report{};
        report.ber = 99U;
        report.sinad = 99U;
        report.multipath = 99U;
        const std::uint32_t word = ale_build_lqa_word(report);
        const Ale2GLqaReport back = ale_lqa_word_report(word);
        CHECK(back.ber == ale_lqa_ber_no_measurement);
        CHECK(back.sinad == ale_lqa_sinad_no_measurement);
        CHECK(back.multipath == ale_lqa_mp_not_measured);
        CHECK(ale_is_lqa_word(word)); // the identifier survived
    }
    // --- table A-XIII, read from the rendered page -------------------------------
    {
        CHECK(ale_lqa_ber_code_for_votes(0U) == 0U);   // 00000, BER 0.0
        CHECK(ale_lqa_ber_code_for_votes(1U) == 1U);   // 00001, 0.006993
        CHECK(ale_lqa_ber_code_for_votes(3U) == 3U);   // 00011, 0.02129
        CHECK(ale_lqa_ber_code_for_votes(29U) == 29U); // 11101, 0.2795
        // "30 (or more)" is one row: every larger average reports the same code, and the
        // vote measure runs to 48 (A.5.4.1.1), so the saturation is reachable in practice.
        CHECK(ale_lqa_ber_code_for_votes(30U) == ale_lqa_ber_saturated);
        CHECK(ale_lqa_ber_code_for_votes(48U) == ale_lqa_ber_saturated);
        CHECK(ale_lqa_ber_code_for_votes(ale_lqa_vote_maximum) == 30U);
        // ... and saturating never collides with "no value available".
        CHECK(ale_lqa_ber_saturated != ale_lqa_ber_no_measurement);
        CHECK(ale_lqa_has_ber(Ale2GLqaReport{false, ale_lqa_ber_code_for_votes(48U), 0U, 0U}));
    }
    // --- 'a', 'b' and 'd' are three different orderwires -------------------------
    {
        const std::uint32_t lqa = ale_build_lqa_word(Ale2GLqaReport{});
        CHECK(ale_is_lqa_word(lqa));
        CHECK(!ale_is_dbm_word(lqa));
        CHECK(!ale_is_dtm_word(lqa));
    }
}

} // namespace modem_test
