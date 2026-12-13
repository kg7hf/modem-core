// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// AQC-ALE tests (A.5.8): the base-40 word codec and the core frame builders.
//
// AQC words are NOT decoded by the baseline Ale2GFrameAssembler (it reads 7-bit ASCII
// triples), so these tests inspect the built words directly through the aqc_word.hpp
// decode helpers, and confirm an AQC frame still encodes through the shared FEC / 8-FSK
// path (ale_encode_frame).

#include "modem/m141/aqc/aqc_de.hpp"
#include "modem/m141/aqc/aqc_frame.hpp"
#include "modem/m141/aqc/aqc_frame_assembler.hpp"
#include "modem/m141/aqc/aqc_word.hpp"
#include "modem/m141/profiles/ale_2g_profile.hpp"
#include "modem/m141/rx/frame_assembler.hpp"
#include "modem/m141/rx/receive_types.hpp"
#include "modem/m141/words/ale_address.hpp"
#include "modem/m141/words/ale_frame.hpp"
#include "modem/m141/words/ale_word.hpp"
#include "tests/ale_import/m141/ale_2g_test_support.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

namespace modem_test
{

using ::modem::m141::Ale2GAddressKind;
using ::modem::m141::Ale2GAqcFrameAssembler;
using ::modem::m141::Ale2GAqcInlinkControl;
using ::modem::m141::Ale2GAqcResource;
using ::modem::m141::Ale2GFrame;
using ::modem::m141::Ale2GReceivedFrame;
using ::modem::m141::Ale2GReceivedWord;
using ::modem::m141::Ale2GWordType;
using ::modem::m141::ale_classify_address;
using ::modem::m141::ale_encode_frame;
using ::modem::m141::ale_max_frame_words;
using ::modem::m141::ale_symbols_per_word;
using ::modem::m141::aqc_add_address;
using ::modem::m141::aqc_build_ack;
using ::modem::m141::aqc_build_allcall_probe;
using ::modem::m141::aqc_build_anycall_probe;
using ::modem::m141::aqc_build_call;
using ::modem::m141::aqc_build_reply;
using ::modem::m141::aqc_build_sounding;
using ::modem::m141::aqc_build_starnet_probe;
using ::modem::m141::aqc_char_ordinal;
using ::modem::m141::aqc_chars_per_word;
using ::modem::m141::aqc_countdown_max;
using ::modem::m141::aqc_de1_no_data;
using ::modem::m141::aqc_de3_resource;
using ::modem::m141::aqc_de3_to_resource;
using ::modem::m141::aqc_de4_local_noise;
using ::modem::m141::aqc_de5;
using ::modem::m141::aqc_de5_range_of;
using ::modem::m141::aqc_de6_lqa_from_snr;
using ::modem::m141::aqc_de8;
using ::modem::m141::aqc_de9;
using ::modem::m141::aqc_de_countdown;
using ::modem::m141::aqc_de_no_data;
using ::modem::m141::aqc_decode_address;
using ::modem::m141::aqc_inlink_control;
using ::modem::m141::aqc_is_address_word;
using ::modem::m141::aqc_max_address_characters;
using ::modem::m141::aqc_no_ordinal;
using ::modem::m141::aqc_pack_chars;
using ::modem::m141::aqc_pack_word;
using ::modem::m141::aqc_part2;
using ::modem::m141::aqc_unpack_chars;
using ::modem::m141::aqc_word_data_exchange;
using ::modem::m141::aqc_word_flag;
using ::modem::m141::aqc_word_is_well_formed;
using ::modem::m141::aqc_word_packed;
using ::modem::m141::aqc_word_preamble;
using ::modem::m141::AqcAddressCharacters;
using ::modem::m141::AqcWordCharacters;

namespace
{

using namespace modem::m141;

// The three address characters a packed field decodes to, as a view into `buffer`.
[[nodiscard]] std::string_view aqc_chars(std::uint32_t word24, std::array<char, aqc_chars_per_word>& buffer) noexcept
{
    AqcWordCharacters decoded{};
    aqc_unpack_chars(aqc_word_packed(word24), decoded);
    buffer = {decoded[0], decoded[1], decoded[2]};
    return std::string_view{buffer.data(), buffer.size()};
}

// True when a word is the AQC word (preamble, address, DE) the caller expects.
[[nodiscard]] bool word_is(std::uint32_t word24, Ale2GWordType preamble, std::string_view chars, std::uint32_t data_exchange) noexcept
{
    std::array<char, aqc_chars_per_word> buffer{};
    return (aqc_word_preamble(word24) == preamble) && (aqc_chars(word24, buffer) == chars) && (aqc_word_data_exchange(word24) == data_exchange) && aqc_word_is_well_formed(word24);
}

void test_aqc_word_codec() noexcept
{
    // Base-40 packing matches the standard's worked values (table A-XXXVI), at runtime too.
    CHECK(aqc_pack_chars('A', 'B', 'C') == 21375U);
    CHECK(aqc_pack_chars('0', '0', '0') == 1641U);
    CHECK(aqc_pack_chars('Z', 'Z', 'Z') == 62358U);

    // Round-trip a range of triples through pack/unpack.
    const std::array<std::string_view, 5U> samples{"ABC", "TGT", "@@@", "Z0A", "999"};

    for (const std::string_view sample : samples)
    {
        const std::uint32_t packed = aqc_pack_chars(sample[0], sample[1], sample[2]);
        AqcWordCharacters decoded{};
        aqc_unpack_chars(packed, decoded);
        CHECK(std::string_view(decoded.data(), aqc_chars_per_word) == sample);
    }

    // The word: preamble, flag = MSB of the packed address, DE nibble; all recoverable.
    {
        const std::uint32_t word = aqc_pack_word(Ale2GWordType::to, aqc_pack_chars('A', 'B', 'C'), 0x5U);
        CHECK(aqc_word_preamble(word) == Ale2GWordType::to);
        CHECK(aqc_word_packed(word) == 21375U);
        CHECK(aqc_word_data_exchange(word) == 0x5U);
        CHECK(aqc_word_flag(word) == 0U); // 21375 < 32768, so MSB is 0
        CHECK(aqc_word_is_well_formed(word));
    }
    {
        // ZZZ (62358) has bit 15 set, so the flag is 1.
        const std::uint32_t word = aqc_pack_word(aqc_part2, aqc_pack_chars('Z', 'Z', 'Z'), 0x0U);
        CHECK(aqc_word_flag(word) == 1U);
        CHECK(aqc_word_is_well_formed(word));
    }

    // The illegal characters are still invertible arithmetically but flagged as non-ordinal.
    CHECK(aqc_char_ordinal('A') == 13);
    CHECK(aqc_char_ordinal('-') == aqc_no_ordinal); // '-' is not in the AQC set
    CHECK(aqc_char_ordinal(' ') == aqc_no_ordinal);
}

void test_aqc_address() noexcept
{
    // A short address stuffs with '@' to six characters: "TGT" -> [TO TGT][PART2 @@@].
    {
        Ale2GFrame frame{};
        CHECK(aqc_add_address(frame, "TGT", Ale2GWordType::to, 0x4U, 0x0U).is_ok());
        const auto words = frame.words();
        CHECK(words.size() == 2U);
        CHECK(word_is(words[0], Ale2GWordType::to, "TGT", 0x4U));
        CHECK(word_is(words[1], aqc_part2, "@@@", 0x0U)); // PART2 == FROM preamble
    }
    // A full six-character address fills both words: "TARGET" -> [TO TAR][PART2 GET].
    {
        Ale2GFrame frame{};
        CHECK(aqc_add_address(frame, "TARGET", Ale2GWordType::tis, 0xFU, 0x0U).is_ok());
        const auto words = frame.words();
        CHECK(word_is(words[0], Ale2GWordType::tis, "TAR", 0xFU));
        CHECK(word_is(words[1], aqc_part2, "GET", 0x0U));
    }
    // Guards: empty, over-long, and an illegal character are rejected.
    {
        Ale2GFrame frame{};
        CHECK(!aqc_add_address(frame, "", Ale2GWordType::to, 0U, 0U).is_ok());
        CHECK(!aqc_add_address(frame, "TOOLONG", Ale2GWordType::to, 0U, 0U).is_ok()); // 7 > 6
        CHECK(!aqc_add_address(frame, "A-B", Ale2GWordType::to, 0U, 0U).is_ok());     // '-' illegal
    }
}

void test_aqc_call() noexcept
{
    // A unit call: four calling-cycle copies of the target with DE(2) counting 4,3,2,1, then the
    // source concluded TIS carrying DE(1) "no data available" (0xF).
    Ale2GFrame frame{};
    CHECK(aqc_build_call(frame, "TGT", "SRC", 4U, Ale2GWordType::tis).is_ok());
    const auto words = frame.words();
    CHECK(words.size() == 10U); // 4 target pairs + 1 conclusion pair, two words each

    for (std::uint32_t pair = 0U; pair < 4U; ++pair)
    {
        const std::uint32_t expected_de = 4U - pair; // 4,3,2,1
        CHECK(word_is(words[pair * 2U], Ale2GWordType::to, "TGT", expected_de));
        CHECK(word_is(words[(pair * 2U) + 1U], aqc_part2, "@@@", 15U)); // undeclared traffic
    }

    CHECK(word_is(words[8], Ale2GWordType::tis, "SRC", aqc_de_no_data));
    CHECK(word_is(words[9], aqc_part2, "@@@", 15U)); // noise not measured

    // The countdown saturates at 15: an 18-word calling cycle holds DE(2) at 15 until it can
    // decrement, ending 3,2,1.
    Ale2GFrame big{};
    CHECK(aqc_build_call(big, "TGT", "SRC", 18U, Ale2GWordType::tis).is_ok());
    CHECK(aqc_word_data_exchange(big.words()[0]) == aqc_countdown_max); // held at 15
    CHECK(aqc_word_data_exchange(big.words()[2]) == aqc_countdown_max); // still 15 (16 left)
    CHECK(aqc_word_data_exchange(big.words()[6]) == aqc_countdown_max); // 15 left -> 15
    CHECK(aqc_word_data_exchange(big.words()[34]) == 1U);               // last target TO

    // A TWAS call (rejects a response) is accepted; a non-conclusion terminator is not.
    Ale2GFrame twas{};
    CHECK(aqc_build_call(twas, "TGT", "SRC", 2U, Ale2GWordType::twas).is_ok());
    CHECK(!aqc_build_call(twas, "TGT", "SRC", 2U, Ale2GWordType::to).is_ok());
    CHECK(!aqc_build_call(twas, "TGT", "SRC", 0U, Ale2GWordType::tis).is_ok());
}

void test_aqc_reply_ack_sounding() noexcept
{
    // Response: TO the caller, concluded TIS as the responder (A.5.8.2.2).
    {
        Ale2GFrame frame{};
        CHECK(aqc_build_reply(frame, "SRC", "TGT", Ale2GWordType::tis).is_ok());
        const auto words = frame.words();
        CHECK(words.size() == 4U);
        CHECK(word_is(words[0], Ale2GWordType::to, "SRC", 0x0U));
        CHECK(word_is(words[1], aqc_part2, "@@@", 15U));
        CHECK(word_is(words[2], Ale2GWordType::tis, "TGT", 0x0U));
        CHECK(word_is(words[3], aqc_part2, "@@@", 15U)); // LQA not measured; DE(5) ignored
    }
    // Acknowledgment: the conclusion section only (A.5.8.2.2).
    {
        Ale2GFrame frame{};
        CHECK(aqc_build_ack(frame, "SRC", Ale2GWordType::twas).is_ok());
        const auto words = frame.words();
        CHECK(words.size() == 2U);
        CHECK(word_is(words[0], Ale2GWordType::twas, "SRC", 0x0U));
        CHECK(word_is(words[1], aqc_part2, "@@@", 15U));
    }
    // Sounding: TWAS/PART2 pairs with DE(7) counting down (A.5.8.2.6).
    {
        Ale2GFrame frame{};
        CHECK(aqc_build_sounding(frame, "SRC", 3U).is_ok());
        const auto words = frame.words();
        CHECK(words.size() == 6U);
        CHECK(word_is(words[0], Ale2GWordType::twas, "SRC", 3U));
        CHECK(word_is(words[2], Ale2GWordType::twas, "SRC", 2U));
        CHECK(word_is(words[4], Ale2GWordType::twas, "SRC", 1U));
        for (std::size_t index = 1U; index < words.size(); index += 2U)
        {
            CHECK(word_is(words[index], aqc_part2, "@@@", 15U)); // no local-noise measurement
        }
        CHECK(!aqc_build_sounding(frame, "SRC", 0U).is_ok());
    }
}

void test_aqc_encodes_on_shared_path() noexcept
{
    // An AQC frame is an Ale2GFrame of AQC words, so it encodes to 8-FSK symbols through the
    // SAME ale_encode_frame path as baseline - the AQC change is only the word's data field.
    Ale2GFrame frame{};
    CHECK(aqc_build_call(frame, "TGT", "SRC", 3U, Ale2GWordType::tis).is_ok());
    std::array<std::uint8_t, ale_max_frame_words * ale_symbols_per_word> symbols{};
    const auto encoded = ale_encode_frame(frame, symbols);
    CHECK(encoded.has_value());
    CHECK(encoded.value() == frame.symbol_count());
    CHECK(encoded.value() == frame.words().size() * ale_symbols_per_word);
}

// Feed a frame's AQC words into the assembler at the real on-air spacing, flush, and return the
// completed frame.
[[nodiscard]] Ale2GReceivedFrame aqc_reassemble(std::span<const std::uint32_t> words) noexcept
{
    Ale2GAqcFrameAssembler assembler{};
    std::size_t symbol = 100U;

    for (const std::uint32_t value : words)
    {
        Ale2GReceivedWord received{};
        received.word = value;
        received.symbol_index = symbol;
        symbol += ale_symbols_per_word;
        (void)assembler.add(received);
    }

    (void)assembler.flush();
    return assembler.completed();
}

void test_aqc_decode_address() noexcept
{
    // Round-trip the two-word address back to a string, fill stripped (A.5.8.1.3.4).
    const std::array<std::string_view, 4U> samples{"TGT", "TARGET", "KG7HF", "ABC"};

    for (const std::string_view sample : samples)
    {
        Ale2GFrame frame{};
        CHECK(aqc_add_address(frame, sample, Ale2GWordType::to, 0U, 0U).is_ok());
        const auto words = frame.words();
        AqcAddressCharacters out{};
        const std::size_t length = aqc_decode_address(words[0], words[1], out);
        CHECK(std::string_view(out.data(), length) == sample);
    }

    // A full six-character address keeps all six characters.
    {
        Ale2GFrame frame{};
        CHECK(aqc_add_address(frame, "ABCDEF", Ale2GWordType::tis, 0U, 0U).is_ok());
        const auto words = frame.words();
        AqcAddressCharacters out{};
        CHECK(aqc_decode_address(words[0], words[1], out) == 6U);
        CHECK(std::string_view(out.data(), 6U) == "ABCDEF");
    }
}

void test_aqc_decode_special_patterns() noexcept
{
    // Table A-XI special patterns are POSITIONAL, not fill: aqc_decode_address must keep them
    // intact (a prior bug stripped trailing '@', turning @?@ into @? and breaking AllCall/AnyCall
    // reception). Test both the encoder's '@'-stuffed form and the standard replicated-in-both-words
    // form (figures A-55/A-56).
    const std::array<std::string_view, 4U> specials{"@?@", "@A@", "@@@", "@@?"};

    for (const std::string_view pattern : specials)
    {
        // Encoder's stuffed form: TO <pattern> / PART2 @@@.
        Ale2GFrame stuffed{};
        CHECK(aqc_add_address(stuffed, pattern, Ale2GWordType::to, 0U, 0U).is_ok());
        AqcAddressCharacters out{};
        std::size_t length = aqc_decode_address(stuffed.words()[0], stuffed.words()[1], out);
        CHECK(std::string_view(out.data(), length) == pattern);
        CHECK(ale_classify_address(std::string_view(out.data(), length)) != Ale2GAddressKind::individual);

        // Standard replicated-in-both-words form: TO <pattern> / PART2 <pattern>.
        const std::uint32_t packed = aqc_pack_chars(pattern[0], pattern[1], pattern[2]);
        const std::uint32_t lead = aqc_pack_word(Ale2GWordType::to, packed, 0U);
        const std::uint32_t part2 = aqc_pack_word(aqc_part2, packed, 0U);
        AqcAddressCharacters out2{};
        length = aqc_decode_address(lead, part2, out2);
        CHECK(std::string_view(out2.data(), length) == pattern);
    }

    // Specific classifications survive the reassembly (so the link layer can route the call).
    {
        Ale2GFrame allcall{};
        CHECK(aqc_add_address(allcall, "@?@", Ale2GWordType::to, 0U, 0U).is_ok());
        AqcAddressCharacters out{};
        const std::size_t length = aqc_decode_address(allcall.words()[0], allcall.words()[1], out);
        CHECK(ale_classify_address(std::string_view(out.data(), length)) == Ale2GAddressKind::global_allcall);
    }

    // An ordinary individual address still round-trips with fill stripped (regression guard).
    {
        Ale2GFrame individual{};
        CHECK(aqc_add_address(individual, "AB", Ale2GWordType::to, 0U, 0U).is_ok());
        AqcAddressCharacters out{};
        const std::size_t length = aqc_decode_address(individual.words()[0], individual.words()[1], out);
        CHECK(std::string_view(out.data(), length) == "AB");
    }
}

void test_aqc_detection() noexcept
{
    // Every AQC address word routes to the AQC path; the disjointness of A.5.8.1.1.2 means a legal
    // baseline address word never does.
    const std::array<std::string_view, 3U> addresses{"TGT", "KG7HF", "ZZZ"};

    for (const std::string_view address : addresses)
    {
        Ale2GFrame aqc{};
        CHECK(aqc_add_address(aqc, address, Ale2GWordType::to, 0U, 0U).is_ok());
        for (const std::uint32_t word : aqc.words())
        {
            CHECK(aqc_is_address_word(word)); // both the lead and PART2 words route AQC
        }

        // The baseline chain form of the same address must NOT be mistaken for AQC.
        Ale2GFrame baseline{};
        CHECK(baseline.add_address(Ale2GWordType::to, address).is_ok());
        for (const std::uint32_t word : baseline.words())
        {
            CHECK(!aqc_is_address_word(word));
        }
    }
}

void test_aqc_receive_call() noexcept
{
    // A unit call reassembles: destination TGT, origin SRC, concluded and inviting a response.
    Ale2GFrame call{};
    CHECK(aqc_build_call(call, "TGT", "SRC", 4U, Ale2GWordType::tis).is_ok());
    const Ale2GReceivedFrame frame = aqc_reassemble(call.words());

    CHECK(frame.aqc);
    CHECK(frame.concluded);
    CHECK(frame.invites_response);
    CHECK((frame.destination() != nullptr) && (frame.destination()->view() == "TGT"));
    CHECK((frame.origin() != nullptr) && (frame.origin()->view() == "SRC"));
    // The four calling-cycle copies collapse to one destination element.
    CHECK(frame.destination()->repeats == 4U);

    // A TWAS call rejects a response.
    Ale2GFrame twas{};
    CHECK(aqc_build_call(twas, "TGT", "SRC", 2U, Ale2GWordType::twas).is_ok());
    const Ale2GReceivedFrame twframe = aqc_reassemble(twas.words());
    CHECK(twframe.concluded);
    CHECK(!twframe.invites_response);
    CHECK((twframe.origin() != nullptr) && (twframe.origin()->view() == "SRC"));
}

void test_aqc_receive_reply_ack_sounding() noexcept
{
    // Response: TO the caller, concluded TIS as the responder (A.5.8.2.2).
    {
        Ale2GFrame reply{};
        CHECK(aqc_build_reply(reply, "SRC", "TGT", Ale2GWordType::tis).is_ok());
        const Ale2GReceivedFrame frame = aqc_reassemble(reply.words());
        CHECK((frame.destination() != nullptr) && (frame.destination()->view() == "SRC"));
        CHECK((frame.origin() != nullptr) && (frame.origin()->view() == "TGT"));
        CHECK(frame.invites_response);
    }
    // Acknowledgment: conclusion only, no destination (A.5.8.2.2).
    {
        Ale2GFrame ack{};
        CHECK(aqc_build_ack(ack, "SRC", Ale2GWordType::twas).is_ok());
        const Ale2GReceivedFrame frame = aqc_reassemble(ack.words());
        CHECK(frame.destination() == nullptr);
        CHECK((frame.origin() != nullptr) && (frame.origin()->view() == "SRC"));
        CHECK(frame.concluded);
        CHECK(!frame.invites_response);
    }
    // Sounding: repeated TWAS conclusion, nothing addressed - a degenerate frame.
    {
        Ale2GFrame sound{};
        CHECK(aqc_build_sounding(sound, "SRC", 3U).is_ok());
        const Ale2GReceivedFrame frame = aqc_reassemble(sound.words());
        CHECK(frame.destination() == nullptr);
        CHECK((frame.origin() != nullptr) && (frame.origin()->view() == "SRC"));
        CHECK(frame.is_sounding());
        CHECK(frame.origin()->repeats == 3U); // three copies collapse
    }
}

void test_aqc_receive_longer_address() noexcept
{
    // A six-character caller survives the two-word reassembly end to end.
    Ale2GFrame call{};
    CHECK(aqc_build_call(call, "TARGET", "KG7HF", 3U, Ale2GWordType::tis).is_ok());
    const Ale2GReceivedFrame frame = aqc_reassemble(call.words());
    CHECK((frame.destination() != nullptr) && (frame.destination()->view() == "TARGET"));
    CHECK((frame.origin() != nullptr) && (frame.origin()->view() == "KG7HF"));
}

void test_aqc_de_codec() noexcept
{
    // DE(1)/DE(2) countdown.
    CHECK(aqc_de1_no_data == 0x0FU);
    CHECK(aqc_de_countdown(4U) == 4U);
    CHECK(aqc_de_countdown(18U) == 15U); // saturates

    // DE(3) resource list (table A-XXXIX), round-trip.
    CHECK(aqc_de3_resource(Ale2GAqcResource::clear_voice) == 0U);
    CHECK(aqc_de3_resource(Ale2GAqcResource::ky100_data_security) == 12U);
    CHECK(aqc_de3_to_resource(12U) == Ale2GAqcResource::ky100_data_security);
    CHECK(aqc_de3_to_resource(3U) == Ale2GAqcResource::undeclared); // reserved -> undeclared

    // DE(4) local noise (table A-XL).
    CHECK(aqc_de4_local_noise(6, 0) == 0U);
    CHECK(aqc_de4_local_noise(10, 7) == 4U);
    CHECK(aqc_de4_local_noise(30, 20) == 8U); // 15-40 mean, delta >=12
    CHECK(aqc_de4_local_noise(70, 0) == 12U);
    CHECK(aqc_de4_local_noise(200, 0) == 14U);

    // DE(5) BER range (table A-XLI).
    CHECK(aqc_de5(0U) == 0U);
    CHECK(aqc_de5(8U) == 3U);
    CHECK(aqc_de5(13U) == 4U);
    CHECK(aqc_de5(26U) == 7U);
    CHECK(aqc_de5_range_of(aqc_de5(19U)) == 5U);

    // DE(6) LQA from SNR (table A-XLII).
    CHECK(aqc_de6_lqa_from_snr(-6) == 0U);
    CHECK(aqc_de6_lqa_from_snr(13) == 7U);
    CHECK(aqc_de6_lqa_from_snr(33) == 13U);
    CHECK(aqc_de6_lqa_from_snr(34) == 14U);

    // DE(8)/DE(9) inlink transaction control round-trip.
    const std::uint32_t de8 = aqc_de8(true, 2U, 13U);
    const std::uint32_t de9 = aqc_de9(true, 13U);
    const Ale2GAqcInlinkControl control = aqc_inlink_control(de8, de9);
    CHECK(control.ack_this && control.im_inlink);
    CHECK(control.command_sections == 2U);
    CHECK(control.transaction_code == 13U);
}

void test_aqc_special_address_both_words() noexcept
{
    // A special/broadcast pattern is replicated into BOTH words (figures A-55/A-56), not '@'-stuffed.
    {
        Ale2GFrame frame{};
        CHECK(aqc_add_address(frame, "@?@", Ale2GWordType::to, 0x4U, 0x0U).is_ok());
        const auto words = frame.words();
        CHECK(word_is(words[0], Ale2GWordType::to, "@?@", 0x4U));
        CHECK(word_is(words[1], aqc_part2, "@?@", 0x0U)); // replicated, not "@@@"
    }
    {
        Ale2GFrame frame{};
        CHECK(aqc_add_address(frame, "@@?", Ale2GWordType::to, 0x0U, 0x0U).is_ok());
        const auto words = frame.words();
        CHECK(word_is(words[0], Ale2GWordType::to, "@@?", 0x0U));
        CHECK(word_is(words[1], aqc_part2, "@@?", 0x0U));
    }
    // An ordinary address still splits/stuffs across the two words (regression).
    {
        Ale2GFrame frame{};
        CHECK(aqc_add_address(frame, "TGT", Ale2GWordType::to, 0x0U, 0x0U).is_ok());
        const auto words = frame.words();
        CHECK(word_is(words[0], Ale2GWordType::to, "TGT", 0x0U));
        CHECK(word_is(words[1], aqc_part2, "@@@", 0x0U)); // '@'-stuffed PART2
    }
}

void test_aqc_probes() noexcept
{
    // AllCall probe: global @?@ in both words, calling cycle + conclusion.
    {
        Ale2GFrame frame{};
        CHECK(aqc_build_allcall_probe(frame, "@?@", "SRC", 3U).is_ok());
        const auto words = frame.words();
        const Ale2GReceivedFrame heard = aqc_reassemble(words);
        CHECK((heard.destination() != nullptr) && (heard.destination()->view() == "@?@"));
        CHECK((heard.origin() != nullptr) && (heard.origin()->view() == "SRC"));
        // The PART2 words carry the replicated pattern.
        CHECK(word_is(words[1], aqc_part2, "@?@", 15U)); // undeclared traffic
        // A non-AllCall address is rejected.
        Ale2GFrame bad{};
        CHECK(!aqc_build_allcall_probe(bad, "TGT", "SRC", 3U).is_ok());
    }
    // AnyCall probe: selective @@A.
    {
        Ale2GFrame frame{};
        CHECK(aqc_build_anycall_probe(frame, "@@A", "SRC", 3U).is_ok());
        const Ale2GReceivedFrame heard = aqc_reassemble(frame.words());
        CHECK((heard.destination() != nullptr) && (heard.destination()->view() == "@@A"));
        CHECK(heard.invites_response);
        Ale2GFrame bad{};
        CHECK(!aqc_build_anycall_probe(bad, "@?@", "SRC", 3U).is_ok()); // AllCall is not AnyCall
    }
    // StarNet probe: an ordinary net address.
    {
        Ale2GFrame frame{};
        CHECK(aqc_build_starnet_probe(frame, "NET", "SRC", 3U).is_ok());
        const Ale2GReceivedFrame heard = aqc_reassemble(frame.words());
        CHECK((heard.destination() != nullptr) && (heard.destination()->view() == "NET"));
        Ale2GFrame bad{};
        CHECK(!aqc_build_starnet_probe(bad, "@@?", "SRC", 3U).is_ok()); // broadcast is not a StarNet address
    }
}

} // namespace

void run_ale_2g_aqc_tests() noexcept
{
    test_aqc_word_codec();
    test_aqc_address();
    test_aqc_call();
    test_aqc_reply_ack_sounding();
    test_aqc_encodes_on_shared_path();
    test_aqc_decode_address();
    test_aqc_decode_special_patterns();
    test_aqc_detection();
    test_aqc_receive_call();
    test_aqc_receive_reply_ack_sounding();
    test_aqc_receive_longer_address();
    test_aqc_de_codec();
    test_aqc_special_address_both_words();
    test_aqc_probes();
}

} // namespace modem_test
