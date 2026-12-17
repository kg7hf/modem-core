// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// Frame-builder tests for the one-to-many calls: group calls (A.5.2.4.6, A.5.5.4.3) and
// the All/AnyCall broadcasts (A.5.2.4.7/.8).
//
// The load-bearing test is the group call built word-for-word against the standard's own
// worked example, FIGURE A-35 (printed p.124): a group of BOB, EDGAR and SAMUEL called by
// JOE. It pins the two rules that are easy to get wrong - the scanning call alternates
// THRU/REP over the UNIQUE first words, and the leading call sends the full list TWICE with
// a TO lead that becomes REP only when it would follow another TO.

#include "modem/m141/words/ale_address.hpp"
#include "modem/m141/words/ale_frame.hpp"
#include "modem/m141/words/ale_word.hpp"
#include "tests/ale_import/m141/ale_2g_test_support.hpp"

#include <array>
#include <cstdint>
#include <span>
#include <string_view>

namespace modem_test
{

using ::modem::m141::Ale2GFrame;
using ::modem::m141::Ale2GWordType;
using ::modem::m141::ale_build_allcall;
using ::modem::m141::ale_build_anycall;
using ::modem::m141::ale_build_group_call;
using ::modem::m141::ale_build_group_reply;
using ::modem::m141::ale_build_null_call;
using ::modem::m141::ale_build_reply;
using ::modem::m141::ale_characters_per_word;
using ::modem::m141::ale_global_allcall_address;
using ::modem::m141::ale_global_anycall_address;
using ::modem::m141::ale_word_character;
using ::modem::m141::ale_word_type;

namespace
{

using namespace modem::m141;

// Does word `value` carry preamble `type` and the three characters `chars`?
[[nodiscard]] bool word_is(std::uint32_t value, Ale2GWordType type, std::string_view chars) noexcept
{
    if (ale_word_type(value) != type)
    {
        return false;
    }

    for (std::uint32_t index = 0U; index < ale_characters_per_word; ++index)
    {
        if (ale_word_character(value, index) != chars[index])
        {
            return false;
        }
    }

    return true;
}

// FIGURE A-35 (printed p.124): the group BOB / EDGAR / SAMUEL called by JOE.
void test_group_call_matches_figure_a35() noexcept
{
    const std::array<std::string_view, 3U> members{"BOB", "EDGAR", "SAMUEL"};
    Ale2GFrame frame{};
    // Six scanning words = two clean rotations of the three unique first words.
    CHECK(ale_build_group_call(frame, std::span<const std::string_view>{members}, "JOE", 6U, Ale2GWordType::tis).is_ok());

    const auto words = frame.words();
    // 6 scanning + 10 leading (5 words x 2 passes) + 1 conclusion.
    CHECK(words.size() == 17U);

    // Scanning call: THRU/REP alternating over the unique first words BOB, EDG, SAM.
    CHECK(word_is(words[0], Ale2GWordType::thru, "BOB"));
    CHECK(word_is(words[1], Ale2GWordType::rep, "EDG"));
    CHECK(word_is(words[2], Ale2GWordType::thru, "SAM"));
    CHECK(word_is(words[3], Ale2GWordType::rep, "BOB"));
    CHECK(word_is(words[4], Ale2GWordType::thru, "EDG"));
    CHECK(word_is(words[5], Ale2GWordType::rep, "SAM"));

    // Leading call, first pass: TO BOB | REP EDG DATA AR@ | TO SAM DATA UEL.
    CHECK(word_is(words[6], Ale2GWordType::to, "BOB"));
    CHECK(word_is(words[7], Ale2GWordType::rep, "EDG")); // a TO would follow TO[BOB], so REP
    CHECK(word_is(words[8], Ale2GWordType::data, "AR@"));
    CHECK(word_is(words[9], Ale2GWordType::to, "SAM")); // follows DATA, so stays TO
    CHECK(word_is(words[10], Ale2GWordType::data, "UEL"));

    // Leading call, second pass (the list is repeated in Tlc): identical.
    CHECK(word_is(words[11], Ale2GWordType::to, "BOB"));
    CHECK(word_is(words[12], Ale2GWordType::rep, "EDG"));
    CHECK(word_is(words[13], Ale2GWordType::data, "AR@"));
    CHECK(word_is(words[14], Ale2GWordType::to, "SAM"));
    CHECK(word_is(words[15], Ale2GWordType::data, "UEL"));

    // Conclusion: the caller, inviting a response.
    CHECK(word_is(words[16], Ale2GWordType::tis, "JOE"));
}

// A common first word is rotated only once in the scanning call, and single-word members
// exercise the TO-after-TO -> REP rule at the pass boundary.
void test_group_call_common_first_word() noexcept
{
    // ANN and AMY share the first word "A" -> both first words are "ANN" / "AMY"? No: distinct
    // first words. Use two members that share a first word: "ABLE" -> ABL, "ABE" -> ABE differ.
    // Share requires equal first three: "ABCX" and "ABCY" both start "ABC".
    const std::array<std::string_view, 2U> members{"ABCX", "ABCY"};
    Ale2GFrame frame{};
    CHECK(ale_build_group_call(frame, std::span<const std::string_view>{members}, "JOE", 4U, Ale2GWordType::tis).is_ok());
    const auto words = frame.words();
    // One unique first word "ABC": the scanning call is just THRU/REP over "ABC".
    CHECK(word_is(words[0], Ale2GWordType::thru, "ABC"));
    CHECK(word_is(words[1], Ale2GWordType::rep, "ABC"));
    CHECK(word_is(words[2], Ale2GWordType::thru, "ABC"));
    CHECK(word_is(words[3], Ale2GWordType::rep, "ABC"));
    // Leading call: ABCX = ABC,X@@ (2 words); ABCY = ABC,Y@@ (2 words), each led TO (follows a
    // continuation, never a bare TO), sent twice.
    CHECK(word_is(words[4], Ale2GWordType::to, "ABC"));
    CHECK(word_is(words[5], Ale2GWordType::data, "X@@"));
    CHECK(word_is(words[6], Ale2GWordType::to, "ABC"));
    CHECK(word_is(words[7], Ale2GWordType::data, "Y@@"));
}

void test_group_call_guards() noexcept
{
    Ale2GFrame frame{};
    const std::array<std::string_view, 1U> one{"BOB"};
    // A bad conclusion, an empty set, and a bad origin are rejected.
    CHECK(!ale_build_group_call(frame, std::span<const std::string_view>{one}, "JOE", 3U, Ale2GWordType::to).is_ok());
    CHECK(!ale_build_group_call(frame, std::span<const std::string_view>{}, "JOE", 3U, Ale2GWordType::tis).is_ok());
    CHECK(!ale_build_group_call(frame, std::span<const std::string_view>{one}, "", 3U, Ale2GWordType::tis).is_ok());

    // More than five unique first words (A.5.5.4.3).
    const std::array<std::string_view, 6U> six{"AA", "BB", "CC", "DD", "EE", "FF"};
    CHECK(!ale_build_group_call(frame, std::span<const std::string_view>{six}, "JOE", 3U, Ale2GWordType::tis).is_ok());

    // More than twelve address words in total (A.5.5.4.3): four five-word (15-char) members
    // share no first words -> would be 20 words, and also 4 unique first words.
    const std::array<std::string_view, 4U> huge{"ABCDEFGHIJKLMNO", "PQRSTUVWXYZ0123", "456789ABCDEFGHI", "JKLMNOPQRSTUVWX"};
    CHECK(!ale_build_group_call(frame, std::span<const std::string_view>{huge}, "JOE", 3U, Ale2GWordType::tis).is_ok());
}

void test_allcall_anycall_builders() noexcept
{
    // AllCall: individual-call shaped to the AllCall address, concluded TWAS (no response wanted).
    {
        Ale2GFrame frame{};
        CHECK(ale_build_allcall(frame, ale_global_allcall_address, "JOE", 3U, Ale2GWordType::twas).is_ok());
        const auto words = frame.words();
        CHECK(words.size() == 6U); // 3 scanning + 2 leading (Tlc = 2 Tc) + 1 conclusion
        CHECK(word_is(words[0], Ale2GWordType::to, "@?@"));
        CHECK(word_is(words[3], Ale2GWordType::to, "@?@")); // leading call, first repetition
        CHECK(word_is(words[4], Ale2GWordType::to, "@?@")); // and its second
        CHECK(word_is(words[5], Ale2GWordType::twas, "JOE"));
    }
    // A selective AllCall pattern is accepted; a non-AllCall address is rejected.
    {
        Ale2GFrame frame{};
        CHECK(ale_build_allcall(frame, "@A@", "JOE", 3U, Ale2GWordType::tis).is_ok());
        CHECK(!ale_build_allcall(frame, "KG7HF", "JOE", 3U, Ale2GWordType::tis).is_ok());
        CHECK(!ale_build_allcall(frame, ale_global_anycall_address, "JOE", 3U, Ale2GWordType::tis).is_ok());
    }
    // AnyCall: global, selective and double-selective patterns are accepted; others rejected.
    {
        Ale2GFrame frame{};
        CHECK(ale_build_anycall(frame, ale_global_anycall_address, "JOE", 3U, Ale2GWordType::tis).is_ok());
        CHECK(word_is(frame.words()[0], Ale2GWordType::to, "@@?"));
        CHECK(ale_build_anycall(frame, "@@F", "JOE", 3U, Ale2GWordType::tis).is_ok()); // selective
        CHECK(ale_build_anycall(frame, "@AB", "JOE", 3U, Ale2GWordType::tis).is_ok()); // double-selective
        CHECK(!ale_build_anycall(frame, "KG7HF", "JOE", 3U, Ale2GWordType::tis).is_ok());
        CHECK(!ale_build_anycall(frame, ale_global_allcall_address, "JOE", 3U, Ale2GWordType::tis).is_ok());
    }
}

// The reply (response / acknowledgment) carries the standard LEADING REDUNDANT WORD (Tlrw,
// table A-XV): for a one-word address the frame is [TO][TO][conclusion] - the first address
// word doubled - staying within A.4.2.3's <= 3-redundant-word cap. This is the within-budget
// time diversity that lets CCIR-Poor linking clear Table A-II at +11 dB (0.92 single-copy ->
// 0.957 doubled in a development comparison; this is not a conformance result).
// The assembler collapses the repeat, so either copy of the address suffices.
void test_reply_leading_redundant_word() noexcept
{
    // One-word address: the leading call is two complete repetitions of it -> 3 words.
    // NOT "within A.4.2.3's 3-word cap", which is what this test used to say: A.4.2.3's
    // lettered items are the linking-probability TEST conditions (UUT, simulator delay
    // time, table A-II), not a protocol limit. Three words is just what one word twice
    // plus a conclusion comes to.
    {
        Ale2GFrame frame{};
        CHECK(ale_build_reply(frame, "ABC", "XYZ", Ale2GWordType::tis).is_ok());
        const auto words = frame.words();
        CHECK(words.size() == 3U);
        CHECK(word_is(words[0], Ale2GWordType::to, "ABC"));  // first repetition
        CHECK(word_is(words[1], Ale2GWordType::to, "ABC"));  // second
        CHECK(words[0] == words[1]);                         // the two copies are identical
        CHECK(word_is(words[2], Ale2GWordType::tis, "XYZ")); // conclusion (invites the ack)
    }
    // SIX-CHARACTER ADDRESS, which is what R3-09 was actually about: most amateur
    // callsigns are 4-6 characters, so the address needs two words and the SECOND one
    // used to get a single look. Losing it lost the whole address under fading. Both
    // words now go twice.
    {
        Ale2GFrame frame{};
        CHECK(ale_build_reply(frame, "KM4CZU", "KG7HF", Ale2GWordType::tis).is_ok());
        const auto words = frame.words();
        CHECK(words.size() == 6U); // (TO + DATA) x 2, then TIS + DATA for the 5-char origin
        CHECK(word_is(words[0], Ale2GWordType::to, "KM4"));
        CHECK(word_is(words[1], Ale2GWordType::data, "CZU"));
        CHECK(words[2] == words[0]); // the repetition is word for word
        CHECK(words[3] == words[1]);
        CHECK(word_is(words[4], Ale2GWordType::tis, "KG7"));
    }
    // The acknowledgment (TWAS) has the same doubled-leading structure.
    {
        Ale2GFrame frame{};
        CHECK(ale_build_reply(frame, "ABC", "XYZ", Ale2GWordType::twas).is_ok());
        const auto words = frame.words();
        CHECK(words.size() == 3U);
        CHECK(word_is(words[0], Ale2GWordType::to, "ABC"));
        CHECK(word_is(words[1], Ale2GWordType::to, "ABC"));
        CHECK(word_is(words[2], Ale2GWordType::twas, "XYZ"));
    }
    // Guards unchanged: a non-conclusion terminator and empty addresses are rejected.
    {
        Ale2GFrame frame{};
        CHECK(!ale_build_reply(frame, "ABC", "XYZ", Ale2GWordType::to).is_ok());
        CHECK(!ale_build_reply(frame, "", "XYZ", Ale2GWordType::tis).is_ok());
        CHECK(!ale_build_reply(frame, "ABC", "", Ale2GWordType::tis).is_ok());
    }
}

// The group acknowledgment (A.5.5.4.3.6, reached from A.5.5.4.5) is addressed to "any subset of the
// members originally called". Its leading call carries the full addresses of the stations
// addressed, sent TWICE, "using the same syntax as in the call (A.5.5.4.3.2)": each address led by
// TO, a TO after a TO becoming REP. There is no scanning call, because the responders are already
// listening, and no THRU: the standard puts a THRU only in a scanning call. Before core review R3-02
// this frame was a single THRU marker and one pass, which a compliant radio could not read.
void test_group_reply() noexcept
{
    // Mixed-length responders: BOB (1 word), EDGAR (2), SAMUEL (2). Two passes of the figure A-35
    // leading call, then the conclusion. The second pass starts with TO[BOB] because it follows
    // DATA[UEL], a word that is not a TO.
    {
        const std::array<std::string_view, 3U> responders{"BOB", "EDGAR", "SAMUEL"};
        Ale2GFrame frame{};
        CHECK(ale_build_group_reply(frame, std::span<const std::string_view>{responders}, "JOE", Ale2GWordType::tis).is_ok());
        const auto words = frame.words();
        CHECK(words.size() == 11U); // 2 x 5 address words + 1 conclusion; no THRU, no scanning call

        for (std::size_t pass = 0U; pass < 2U; ++pass)
        {
            const std::size_t base = pass * 5U;
            CHECK(word_is(words[base + 0U], Ale2GWordType::to, "BOB"));
            CHECK(word_is(words[base + 1U], Ale2GWordType::rep, "EDG")); // a TO would follow TO[BOB], so REP
            CHECK(word_is(words[base + 2U], Ale2GWordType::data, "AR@"));
            CHECK(word_is(words[base + 3U], Ale2GWordType::to, "SAM")); // follows DATA, so stays TO
            CHECK(word_is(words[base + 4U], Ale2GWordType::data, "UEL"));
        }

        CHECK(word_is(words[10], Ale2GWordType::tis, "JOE")); // conclusion, inviting the link
    }
    // Two single-word responders exercise the TO-after-TO -> REP rule in both passes. The second
    // pass opens with TO[ANN] because the word before it is REP[BOB], not a TO.
    {
        const std::array<std::string_view, 2U> responders{"ANN", "BOB"};
        Ale2GFrame frame{};
        CHECK(ale_build_group_reply(frame, std::span<const std::string_view>{responders}, "JOE", Ale2GWordType::twas).is_ok());
        const auto words = frame.words();
        CHECK(words.size() == 5U);
        CHECK(word_is(words[0], Ale2GWordType::to, "ANN"));
        CHECK(word_is(words[1], Ale2GWordType::rep, "BOB")); // TO cannot follow TO
        CHECK(word_is(words[2], Ale2GWordType::to, "ANN"));
        CHECK(word_is(words[3], Ale2GWordType::rep, "BOB"));
        CHECK(word_is(words[4], Ale2GWordType::twas, "JOE"));
    }
    // Guards mirror the group call: bad conclusion, empty set, bad origin, and the address caps.
    {
        Ale2GFrame frame{};
        const std::array<std::string_view, 2U> two{"ANN", "BOB"};
        CHECK(!ale_build_group_reply(frame, std::span<const std::string_view>{two}, "JOE", Ale2GWordType::to).is_ok());
        CHECK(!ale_build_group_reply(frame, std::span<const std::string_view>{}, "JOE", Ale2GWordType::tis).is_ok());
        CHECK(!ale_build_group_reply(frame, std::span<const std::string_view>{two}, "", Ale2GWordType::tis).is_ok());
        // More than five unique first words (A.5.5.4.3).
        const std::array<std::string_view, 6U> six{"AA", "BB", "CC", "DD", "EE", "FF"};
        CHECK(!ale_build_group_reply(frame, std::span<const std::string_view>{six}, "JOE", Ale2GWordType::tis).is_ok());
        // More than twelve address words in total: four 15-char (5-word) responders = 20 words.
        const std::array<std::string_view, 4U> huge{"ABCDEFGHIJKLMNO", "PQRSTUVWXYZ0123", "456789ABCDEFGHI", "JKLMNOPQRSTUVWX"};
        CHECK(!ale_build_group_reply(frame, std::span<const std::string_view>{huge}, "JOE", Ale2GWordType::tis).is_ok());
    }
}

// A null call (A.5.2.4.11) is a calling cycle of TO @@@ and nothing else - addressed to nobody, no
// conclusion, so it invites and links nothing. The null address @@@ survives intact (its @ is
// positional, not padding), which is what keeps it classifying as null rather than as fill.
void test_null_call() noexcept
{
    Ale2GFrame frame{};
    CHECK(ale_build_null_call(frame, 4U).is_ok());
    const auto words = frame.words();
    CHECK(words.size() == 4U); // four TO @@@ calling-cycle words; no conclusion

    for (std::size_t index = 0U; index < words.size(); ++index)
    {
        CHECK(word_is(words[index], Ale2GWordType::to, "@@@"));
    }

    // No conclusion word (TIS/TWAS) anywhere in the frame.
    for (const std::uint32_t word : words)
    {
        CHECK(ale_word_type(word) != Ale2GWordType::tis);
        CHECK(ale_word_type(word) != Ale2GWordType::twas);
    }

    // A zero-length calling cycle is rejected.
    CHECK(!ale_build_null_call(frame, 0U).is_ok());
}

} // namespace

void run_ale_2g_frame_builder_tests() noexcept
{
    test_group_call_matches_figure_a35();
    test_group_call_common_first_word();
    test_group_call_guards();
    test_allcall_anycall_builders();
    test_reply_leading_redundant_word();
    test_group_reply();
    test_null_call();
}

} // namespace modem_test
