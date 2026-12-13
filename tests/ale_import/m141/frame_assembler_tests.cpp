// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// Frame-assembler tests: words back into addresses and call structure.
//
// The layer's entire output is an IDENTITY - who called whom - so the tests weigh
// heavily toward the ways an identity could come out wrong rather than merely absent.
// A short address a caller rejects is recoverable; a plausible but incorrect one is not.

#include "modem/m141/modulation/tone_synth.hpp"
#include "modem/m141/orderwire/ale_orderwire.hpp"
#include "modem/m141/profiles/ale_2g_profile.hpp"
#include "modem/m141/rx/frame_assembler.hpp"
#include "modem/m141/rx/receiver.hpp"
#include "modem/m141/words/ale_address.hpp"
#include "modem/m141/words/ale_frame.hpp"
#include "modem/m141/words/ale_word.hpp"
#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <span>
#include <string_view>
#include <vector>

namespace modem_test
{

using ::modem::m141::Ale2GAddressKind;
using ::modem::m141::Ale2GFrame;
using ::modem::m141::Ale2GFrameAssembler;
using ::modem::m141::Ale2GFrameElement;
using ::modem::m141::Ale2GReceivedFrame;
using ::modem::m141::Ale2GReceivedWord;
using ::modem::m141::Ale2GWordType;
using ::modem::m141::ale_address_fill;
using ::modem::m141::ale_build_group_call;
using ::modem::m141::ale_build_individual_call;
using ::modem::m141::ale_build_message;
using ::modem::m141::ale_build_sounding;
using ::modem::m141::ale_classify_address;
using ::modem::m141::ale_encode_amd;
using ::modem::m141::ale_frame_gap_words;
using ::modem::m141::ale_max_address_characters;
using ::modem::m141::ale_max_element_characters;
using ::modem::m141::ale_max_frame_elements;
using ::modem::m141::ale_pack_word;
using ::modem::m141::ale_symbols_per_word;

namespace
{

using namespace modem::m141;

// Feeds words at the real on-air spacing: one word every ale_symbols_per_word symbols.
class Feeder
{
public:
    explicit Feeder(Ale2GFrameAssembler& assembler) noexcept : mAssembler{&assembler} {}

    // Returns true if this word completed a previous frame.
    [[nodiscard]] bool word(std::uint32_t value) noexcept
    {
        Ale2GReceivedWord received{};
        received.word = value;
        received.symbol_index = mSymbol;
        mSymbol += ale_symbols_per_word;
        return mAssembler->add(received);
    }

    // Skip `words` worth of time without delivering anything - a fade, or the silence
    // between two transmissions.
    void skip(std::size_t words) noexcept { mSymbol += words * ale_symbols_per_word; }

private:
    Ale2GFrameAssembler* mAssembler;
    std::size_t mSymbol{100U};
};

[[nodiscard]] bool text_is(const Ale2GFrameElement* element, std::string_view expected) noexcept
{
    return (element != nullptr) && (element->view() == expected);
}

} // namespace

TEST_CASE("Frame assembly preserves addresses and call structure", "[m141][frame-assembler]")
{
    // --- A sounding: a repeated conclusion, nothing addressed ---------------------
    {
        Ale2GFrameAssembler assembler{};
        Feeder feeder{assembler};
        const std::uint32_t twas = ale_pack_word(Ale2GWordType::twas, 'K', 'G', '7');

        for (std::size_t repeat = 0U; repeat < 8U; ++repeat)
        {
            CHECK(!feeder.word(twas));
        }

        CHECK(assembler.flush());
        const Ale2GReceivedFrame& frame = assembler.completed();
        CHECK(frame.element_count == 1U); // eight words, ONE element
        CHECK(frame.elements[0].repeats == 8U);
        CHECK(frame.words == 8U);
        CHECK(frame.concluded);
        CHECK(!frame.invites_response); // TWAS rejects responses (A.5.2.3.3)
        CHECK(frame.is_sounding());
        CHECK(text_is(frame.origin(), "KG7"));
        CHECK(frame.destination() == nullptr);
    }
    // --- An extended address: lead + DATA + REP, fill stripped --------------------
    // "KG7HF" is five characters, so it is sent as TIS[KG7] DATA[HF@].
    {
        Ale2GFrameAssembler assembler{};
        Feeder feeder{assembler};
        CHECK(!feeder.word(ale_pack_word(Ale2GWordType::tis, 'K', 'G', '7')));
        CHECK(!feeder.word(ale_pack_word(Ale2GWordType::data, 'H', 'F', ale_address_fill)));
        CHECK(assembler.flush());
        const Ale2GReceivedFrame& frame = assembler.completed();
        CHECK(frame.element_count == 1U);
        CHECK(text_is(frame.origin(), "KG7HF"));
        CHECK(frame.elements[0].word_count == 2U);
        CHECK(frame.elements[0].complete());
        CHECK(frame.invites_response); // TIS invites
    }
    // --- Table A-XI special patterns keep their positional '@'; fill is still stripped --
    // '@' is BOTH the stuff/fill that pads a short address AND positional in the special
    // patterns (@?@ AllCall, @A@ selective AllCall, @@@ null). The assembler must strip it as
    // fill from an ordinary address but preserve it in a special pattern, or the link layer
    // cannot classify an AllCall/null (`ale_classify_address`) and never recognises one.
    // Regression: a padded "AB@" is still an individual "AB".
    {
        struct Case
        {
            std::uint32_t word;
            std::string_view expect;
            Ale2GAddressKind kind;
        };
        const std::array<Case, 4U> cases{{
            {ale_pack_word(Ale2GWordType::to, '@', '?', '@'), "@?@", Ale2GAddressKind::global_allcall},
            {ale_pack_word(Ale2GWordType::to, '@', 'A', '@'), "@A@", Ale2GAddressKind::selective_allcall},
            {ale_pack_word(Ale2GWordType::to, '@', '@', '@'), "@@@", Ale2GAddressKind::null},
            {ale_pack_word(Ale2GWordType::to, 'A', 'B', ale_address_fill), "AB", Ale2GAddressKind::individual},
        }};

        for (const Case& item : cases)
        {
            Ale2GFrameAssembler assembler{};
            Feeder feeder{assembler};
            CHECK(!feeder.word(item.word));
            CHECK(!feeder.word(ale_pack_word(Ale2GWordType::twas, 'K', 'G', '7'))); // a conclusion
            CHECK(assembler.flush());
            const Ale2GReceivedFrame& frame = assembler.completed();
            CHECK(text_is(frame.destination(), item.expect));
            CHECK(ale_classify_address(item.expect) == item.kind);
        }
    }
    // --- The full 5-word chain, 15 characters (A.5.2.3.2 maximum) -----------------
    {
        Ale2GFrameAssembler assembler{};
        Feeder feeder{assembler};
        CHECK(!feeder.word(ale_pack_word(Ale2GWordType::to, 'A', 'B', 'C')));
        CHECK(!feeder.word(ale_pack_word(Ale2GWordType::data, 'D', 'E', 'F')));
        CHECK(!feeder.word(ale_pack_word(Ale2GWordType::rep, 'G', 'H', 'I')));
        CHECK(!feeder.word(ale_pack_word(Ale2GWordType::data, 'J', 'K', 'L')));
        CHECK(!feeder.word(ale_pack_word(Ale2GWordType::rep, 'M', 'N', 'O')));
        CHECK(assembler.flush());
        const Ale2GReceivedFrame& frame = assembler.completed();
        CHECK(frame.element_count == 1U);
        CHECK(text_is(frame.destination(), "ABCDEFGHIJKLMNO"));
        CHECK(frame.elements[0].length == ale_max_address_characters);
        CHECK(frame.elements[0].complete());
    }
    // --- A LOST continuation must not produce a plausible wrong address -----------
    // The REP between the two DATA words never arrived. DATA cannot follow itself
    // (Table A-VIII), so the hole is detectable - and every character after it is
    // mispositioned. The element must be marked broken and NOT silently concatenated
    // into "ABCDEFJKL", which is a valid-looking address that was never sent.
    {
        Ale2GFrameAssembler assembler{};
        Feeder feeder{assembler};
        CHECK(!feeder.word(ale_pack_word(Ale2GWordType::to, 'A', 'B', 'C')));
        CHECK(!feeder.word(ale_pack_word(Ale2GWordType::data, 'D', 'E', 'F')));
        CHECK(!feeder.word(ale_pack_word(Ale2GWordType::data, 'J', 'K', 'L'))); // REP was lost
        CHECK(assembler.flush());
        const Ale2GReceivedFrame& frame = assembler.completed();
        CHECK(frame.element_count == 1U);
        CHECK(frame.elements[0].chain_broken);
        CHECK(!frame.elements[0].complete());
        CHECK(text_is(frame.destination(), "ABCDEF")); // truncated at the hole
        CHECK(frame.elements[0].view() != std::string_view{"ABCDEFJKL"});
    }
    // --- A REP where DATA was due is the same defect, the other way round ---------
    // A lost word leaves a word period of silence, which is what separates it from a REP that
    // LEADS the next address of a group (A.5.5.4.3.2). The feeder skips one word period for it.
    {
        Ale2GFrameAssembler assembler{};
        Feeder feeder{assembler};
        CHECK(!feeder.word(ale_pack_word(Ale2GWordType::to, 'A', 'B', 'C')));
        feeder.skip(1U);
        CHECK(!feeder.word(ale_pack_word(Ale2GWordType::rep, 'G', 'H', 'I'))); // DATA was lost
        CHECK(assembler.flush());
        const Ale2GReceivedFrame& frame = assembler.completed();
        CHECK(frame.elements[0].chain_broken);
        CHECK(text_is(frame.destination(), "ABC"));
    }
    // --- Acquiring inside an address chain is reported, not guessed at ------------
    // 2G ALE has no sync word, so the receiver may lock mid-transmission and the
    // leading characters of an address are simply gone.
    {
        Ale2GFrameAssembler assembler{};
        Feeder feeder{assembler};
        CHECK(!feeder.word(ale_pack_word(Ale2GWordType::data, 'H', 'F', ale_address_fill)));
        CHECK(!feeder.word(ale_pack_word(Ale2GWordType::tis, 'K', 'G', '7')));
        CHECK(assembler.flush());
        const Ale2GReceivedFrame& frame = assembler.completed();
        CHECK(frame.acquired_mid_chain);
        CHECK(frame.element_count == 1U); // the orphan DATA started nothing
        CHECK(text_is(frame.origin(), "KG7"));
    }
    // --- A complete call: scanning cycle, leading call, conclusion ----------------
    // The shape of the ION2G interop capture: TO[ABC] repeated, then TIS[KG7]+DATA.
    {
        Ale2GFrameAssembler assembler{};
        Feeder feeder{assembler};
        const std::uint32_t to = ale_pack_word(Ale2GWordType::to, 'A', 'B', 'C');

        for (std::size_t repeat = 0U; repeat < 42U; ++repeat)
        {
            CHECK(!feeder.word(to));
        }

        CHECK(!feeder.word(ale_pack_word(Ale2GWordType::tis, 'K', 'G', '7')));
        CHECK(!feeder.word(ale_pack_word(Ale2GWordType::data, 'H', 'F', ale_address_fill)));
        CHECK(assembler.flush());
        const Ale2GReceivedFrame& frame = assembler.completed();
        CHECK(frame.words == 44U);
        CHECK(frame.element_count == 2U); // 44 words, two elements
        CHECK(text_is(frame.destination(), "ABC"));
        CHECK(text_is(frame.origin(), "KG7HF"));
        CHECK(frame.elements[0].repeats == 42U);
        CHECK(frame.concluded);
        CHECK(frame.invites_response);
        CHECK(!frame.is_sounding());
        CHECK(!frame.has_message);
    }
    // --- The scanning call is a PREFIX of the address, and must not win -----------
    // A.5.2.5 sends the calling cycle as the TO *first word* repeated; only the leading
    // call that follows carries the whole address. A receiver that answers the first TO
    // element it finds would address "BRA" - a valid-looking address belonging to
    // nobody. Among the TO elements of one frame the longest is the real destination.
    {
        Ale2GFrameAssembler assembler{};
        Feeder feeder{assembler};
        const std::uint32_t scanning = ale_pack_word(Ale2GWordType::to, 'B', 'R', 'A');

        for (std::size_t repeat = 0U; repeat < 3U; ++repeat)
        {
            CHECK(!feeder.word(scanning));
        }

        CHECK(!feeder.word(scanning)); // leading call
        CHECK(!feeder.word(ale_pack_word(Ale2GWordType::data, 'V', 'O', ale_address_fill)));
        CHECK(!feeder.word(ale_pack_word(Ale2GWordType::tis, 'K', 'G', '7')));
        CHECK(assembler.flush());
        const Ale2GReceivedFrame& frame = assembler.completed();
        CHECK(text_is(frame.destination(), "BRAVO"));
        CHECK(frame.destination()->view() != std::string_view{"BRA"});
    }
    // --- A broken repetition must not beat a clean one ----------------------------
    // A sounding repeats its whole chain; if one repetition lost a continuation word it
    // will not have coalesced with the clean ones, and the clean one must be chosen
    // even though both are the same length after truncation.
    {
        Ale2GFrameAssembler assembler{};
        Feeder feeder{assembler};
        // First repetition: the DATA continuation is lost, so REP arrives where DATA
        // was due and the element is truncated to "KA1".
        CHECK(!feeder.word(ale_pack_word(Ale2GWordType::twas, 'K', 'A', '1')));
        CHECK(!feeder.word(ale_pack_word(Ale2GWordType::rep, 'T', 'S', 'T')));
        // Second repetition: clean.
        CHECK(!feeder.word(ale_pack_word(Ale2GWordType::twas, 'K', 'A', '1')));
        CHECK(!feeder.word(ale_pack_word(Ale2GWordType::data, 'T', 'S', 'T')));
        CHECK(assembler.flush());
        const Ale2GReceivedFrame& frame = assembler.completed();
        CHECK(frame.element_count == 2U); // a broken element never coalesces with a clean one
        CHECK(text_is(frame.origin(), "KA1TST"));
        CHECK(frame.origin()->complete());
    }
    // --- A CMD opens the message section ------------------------------------------
    {
        Ale2GFrameAssembler assembler{};
        Feeder feeder{assembler};
        CHECK(!feeder.word(ale_pack_word(Ale2GWordType::to, 'A', 'B', 'C')));
        CHECK(!feeder.word(ale_pack_word(Ale2GWordType::cmd, 'H', 'E', 'L')));
        CHECK(!feeder.word(ale_pack_word(Ale2GWordType::data, 'L', 'O', '!')));
        CHECK(!feeder.word(ale_pack_word(Ale2GWordType::tis, 'K', 'G', '7')));
        CHECK(assembler.flush());
        const Ale2GReceivedFrame& frame = assembler.completed();
        CHECK(frame.has_message);
        CHECK(frame.element_count == 3U);
        CHECK(frame.elements[1].type == Ale2GWordType::cmd);
        CHECK(frame.elements[1].view() == std::string_view{"HELLO!"});
        CHECK(text_is(frame.origin(), "KG7"));
    }
    // --- Two transmissions separated by silence are two frames --------------------
    {
        Ale2GFrameAssembler assembler{};
        Feeder feeder{assembler};
        CHECK(!feeder.word(ale_pack_word(Ale2GWordType::twas, 'O', 'N', 'E')));
        feeder.skip(ale_frame_gap_words + 4U);
        // This word belongs to the SECOND transmission, so adding it completes the first.
        CHECK(feeder.word(ale_pack_word(Ale2GWordType::twas, 'T', 'W', 'O')));
        CHECK(text_is(assembler.completed().origin(), "ONE"));
        CHECK(assembler.flush());
        CHECK(text_is(assembler.completed().origin(), "TWO"));
    }
    // --- A short gap is ridden out, not treated as a new transmission -------------
    // A deep fade can swallow a word or two; the frame continues.
    {
        Ale2GFrameAssembler assembler{};
        Feeder feeder{assembler};
        CHECK(!feeder.word(ale_pack_word(Ale2GWordType::to, 'A', 'B', 'C')));
        feeder.skip(ale_frame_gap_words - 1U);
        CHECK(!feeder.word(ale_pack_word(Ale2GWordType::tis, 'K', 'G', '7')));
        CHECK(assembler.flush());
        const Ale2GReceivedFrame& frame = assembler.completed();
        CHECK(frame.element_count == 2U);
        CHECK(text_is(frame.destination(), "ABC"));
        CHECK(text_is(frame.origin(), "KG7"));
    }
    // --- Identical words across a gap are two calls, not one repeated -------------
    // The repeat collapse must not reach across a transmission boundary.
    {
        Ale2GFrameAssembler assembler{};
        Feeder feeder{assembler};
        const std::uint32_t twas = ale_pack_word(Ale2GWordType::twas, 'K', 'G', '7');
        CHECK(!feeder.word(twas));
        feeder.skip(ale_frame_gap_words + 4U);
        CHECK(feeder.word(twas));
        CHECK(assembler.completed().words == 1U);
        CHECK(assembler.completed().elements[0].repeats == 1U);
        CHECK(assembler.flush());
        CHECK(assembler.completed().words == 1U);
    }
    // --- Round trip against the transmitter's own frame builders ------------------
    // The strongest available check short of the on-air vector: whatever
    // ale_build_individual_call puts on the air, the assembler must read back as the
    // addresses that went in. TX and RX share only the standard, not code.
    {
        Ale2GFrame built{};
        CHECK(ale_build_individual_call(built, "BRAVO", "KG7HF", 3U, Ale2GWordType::tis).is_ok());
        Ale2GFrameAssembler assembler{};
        Feeder feeder{assembler};

        for (const std::uint32_t value : built.words())
        {
            CHECK(!feeder.word(value));
        }

        CHECK(assembler.flush());
        const Ale2GReceivedFrame& frame = assembler.completed();
        CHECK(text_is(frame.destination(), "BRAVO"));
        CHECK(text_is(frame.origin(), "KG7HF"));
        CHECK(frame.concluded);
        CHECK(frame.invites_response);
        CHECK(frame.destination()->complete());
        CHECK(frame.origin()->complete());
    }
    // --- Round trip of a sounding and of a message --------------------------------
    {
        Ale2GFrame built{};
        CHECK(ale_build_sounding(built, Ale2GWordType::twas, "KG7HF", 5U).is_ok());
        Ale2GFrameAssembler assembler{};
        Feeder feeder{assembler};

        for (const std::uint32_t value : built.words())
        {
            CHECK(!feeder.word(value));
        }

        CHECK(assembler.flush());
        const Ale2GReceivedFrame& frame = assembler.completed();
        CHECK(text_is(frame.origin(), "KG7HF"));
        CHECK(frame.is_sounding());
        CHECK(!frame.invites_response);
    }
    {
        Ale2GFrame built{};
        CHECK(ale_build_message(built, "BRAVO", "KG7HF", "HELLO", 2U, Ale2GWordType::tis).is_ok());
        Ale2GFrameAssembler assembler{};
        Feeder feeder{assembler};

        for (const std::uint32_t value : built.words())
        {
            CHECK(!feeder.word(value));
        }

        CHECK(assembler.flush());
        const Ale2GReceivedFrame& frame = assembler.completed();
        CHECK(text_is(frame.destination(), "BRAVO"));
        CHECK(text_is(frame.origin(), "KG7HF"));
        CHECK(frame.has_message);
    }
    // --- A LONG orderwire must survive our own round trip -------------------------
    // Table A-VIII says DATA cannot follow itself, and the assembler enforces it. A
    // message whose orderwire needs more than one continuation therefore has to
    // alternate DATA/REP exactly as an address chain does - otherwise our own
    // transmitter emits a frame our own receiver marks chain_broken. The pinned
    // round trip used "HELLO", which needs only ONE continuation and so never
    // reached the second.
    {
        Ale2GFrame built{};
        CHECK(ale_build_message(built, "BRAVO", "KG7HF", "HELLO WORLD", 2U, Ale2GWordType::tis).is_ok());

        Ale2GFrameAssembler assembler{};
        Feeder feeder{assembler};

        for (const std::uint32_t value : built.words())
        {
            CHECK(!feeder.word(value));
        }

        CHECK(assembler.flush());

        const Ale2GReceivedFrame& frame = assembler.completed();
        CHECK(frame.has_message);

        const Ale2GFrameElement* message = nullptr;

        for (const Ale2GFrameElement& element : frame.view())
        {
            if (element.type == Ale2GWordType::cmd)
            {
                message = &element;
                break;
            }
        }

        CHECK(message != nullptr);

        if (message != nullptr)
        {
            CHECK(!message->chain_broken);
            // The message builder pads the final triplet with SPACE, the AMD
            // codec convention, and the assembler preserves the wire bytes:
            // the pad is protocol fill, never confused with a literal '@'.
            CHECK(message->view() == std::string_view{"HELLO WORLD "});
        }
    }

    // --- The message survives the REAL PCM round trip with its space pad ----------
    // Encode -> render -> the actual 48 kHz receiver -> assembler: the exact text
    // plus the protocol pad space is what lands, attributed to the real addresses.
    {
        Ale2GFrame built{};
        CHECK(ale_build_message(built, "BRAVO", "KG7HF", "CQ DX 73", 2U, Ale2GWordType::tis).is_ok());

        std::vector<std::uint8_t> symbols(built.symbol_count(), 0U);
        CHECK(::modem::m141::ale_encode_frame(built, symbols).has_value());
        std::vector<float> audio((symbols.size() + 8U) * ::modem::m141::ale_samples_per_symbol, 0.0F);
        CHECK(::modem::m141::ale_render_symbols(symbols, ::modem::m141::ale_default_amplitude, std::span<float>{audio.data(), symbols.size() * ::modem::m141::ale_samples_per_symbol}).has_value());

        std::array<Ale2GReceivedWord, 64U> received{};
        const auto report = ::modem::m141::ale_receive(audio, received);
        CHECK(report.has_value());

        Ale2GFrameAssembler assembler{};
        for (std::size_t index = 0U; index < report.value().words_written; ++index)
        {
            CHECK(!assembler.add(received.at(index)));
        }
        CHECK(assembler.flush());

        const Ale2GReceivedFrame& frame = assembler.completed();
        CHECK(text_is(frame.destination(), "BRAVO"));
        CHECK(text_is(frame.origin(), "KG7HF"));
        CHECK(frame.has_message);

        const Ale2GFrameElement* message = nullptr;
        for (const Ale2GFrameElement& element : frame.view())
        {
            if (element.type == Ale2GWordType::cmd)
            {
                message = &element;
                break;
            }
        }
        CHECK(message != nullptr);
        if (message != nullptr)
        {
            CHECK(message->view() == std::string_view{"CQ DX 73 "});
        }
    }

    // --- Bounds: more elements than capacity are counted, never written past ------
    {
        Ale2GFrameAssembler assembler{};
        Feeder feeder{assembler};

        for (std::size_t index = 0U; index < (ale_max_frame_elements * 2U); ++index)
        {
            // Distinct words, so none of them collapses as a repeat.
            const char digit = "0123456789"[index % 10U];
            CHECK(!feeder.word(ale_pack_word(Ale2GWordType::to, 'X', 'Y', digit)));
        }

        CHECK(assembler.flush());
        const Ale2GReceivedFrame& frame = assembler.completed();
        CHECK(frame.element_count == ale_max_frame_elements);
        CHECK(frame.overflow_elements > 0U);
        CHECK(frame.words == (ale_max_frame_elements * 2U));
    }
    // --- Bounds: a chain longer than one element can hold is marked truncated -----
    {
        Ale2GFrameAssembler assembler{};
        Feeder feeder{assembler};
        CHECK(!feeder.word(ale_pack_word(Ale2GWordType::cmd, 'A', 'A', 'A')));
        Ale2GWordType next = Ale2GWordType::data;

        // Feed enough continuation words to exceed the element capacity whatever it is set
        // to (each word carries three characters), so this stays a truncation test if the
        // cap changes.
        for (std::size_t index = 0U; index < (ale_max_element_characters / 3U) + 4U; ++index)
        {
            CHECK(!feeder.word(ale_pack_word(next, 'B', 'B', 'B')));
            next = (next == Ale2GWordType::data) ? Ale2GWordType::rep : Ale2GWordType::data;
        }

        CHECK(assembler.flush());
        const Ale2GReceivedFrame& frame = assembler.completed();
        CHECK(frame.elements[0].truncated);
        CHECK(frame.elements[0].length == ale_max_element_characters);
        CHECK(!frame.elements[0].complete());
    }
    // --- reset() really empties it ------------------------------------------------
    {
        Ale2GFrameAssembler assembler{};
        Feeder feeder{assembler};
        CHECK(!feeder.word(ale_pack_word(Ale2GWordType::twas, 'K', 'G', '7')));
        assembler.reset();
        CHECK(!assembler.flush()); // nothing in progress any more
        CHECK(assembler.current().element_count == 0U);
        CHECK(assembler.completed().element_count == 0U);
    }
    // --- The DESTINATION is readable MID-FRAME, before any conclusion ---------------
    // A scanning station depends on this. The link station cannot act on a frame until it is
    // concluded (link_station.cpp, on_frame), but in a scanning call the conclusion is the
    // LAST thing sent - so a scanner that waits for it steps off the channel in the middle of
    // a call addressed to it. What it holds on instead is the destination, which arrives
    // first and repeats for the whole call, read from current() while the frame is still open.
    {
        Ale2GFrameAssembler assembler{};
        Feeder feeder{assembler};
        // One TO word, nothing else. Three characters fit in one word, so the element is
        // whole as soon as it lands.
        CHECK(!feeder.word(ale_pack_word(Ale2GWordType::to, 'A', 'B', 'C')));
        CHECK(!assembler.current().concluded);
        CHECK(text_is(assembler.current().destination(), "ABC"));
        CHECK(assembler.current().destination()->complete());
        // Still open: nothing has been flushed, so completed() holds no frame yet.
        CHECK(assembler.completed().element_count == 0U);
    }
    // --- A LONGER address is not matchable until its continuation arrives -----------
    // Five characters span two words. After the first, the element reads as the first three
    // and would compare unequal to the real address - so a scanner matching here simply does
    // not match, rather than holding on a prefix of somebody else's call. After the DATA
    // continuation it reads whole.
    {
        Ale2GFrameAssembler assembler{};
        Feeder feeder{assembler};
        CHECK(!feeder.word(ale_pack_word(Ale2GWordType::to, 'K', 'G', '7')));
        CHECK(text_is(assembler.current().destination(), "KG7"));
        CHECK(!feeder.word(ale_pack_word(Ale2GWordType::data, 'H', 'F', ale_address_fill)));
        CHECK(text_is(assembler.current().destination(), "KG7HF"));
        CHECK(assembler.current().destination()->complete());
        CHECK(!assembler.current().concluded);
    }
    // --- A group call parses into its ORDERED member list (A.5.5.4.3) --------------
    // The scanning call's THRU marks it a group call; the leading call's members - some led by
    // REP because a TO cannot follow a TO - are recovered IN ORDER, which is what fixes each
    // member's response slot (A.5.5.4.3.4). The (potentially long) scanning call is dropped, not
    // stored, so it cannot flood the element array.
    {
        const std::array<std::string_view, 3U> group{"BOB", "EDGAR", "SAMUEL"};
        Ale2GFrame built{};
        CHECK(ale_build_group_call(built, std::span<const std::string_view>{group}, "JOE", 6U, Ale2GWordType::tis).is_ok());
        Ale2GFrameAssembler assembler{};
        Feeder feeder{assembler};

        for (const std::uint32_t value : built.words())
        {
            CHECK(!feeder.word(value));
        }

        CHECK(assembler.flush());
        const Ale2GReceivedFrame& frame = assembler.completed();
        CHECK(frame.group_call);
        CHECK(frame.concluded);
        CHECK(frame.invites_response);
        CHECK(text_is(frame.origin(), "JOE"));

        std::array<const Ale2GFrameElement*, ale_max_frame_elements> members{};
        const std::size_t count = frame.group_members(std::span<const Ale2GFrameElement*>{members});
        CHECK(count == 3U); // one pass of the twice-sent list
        CHECK(text_is(members[0], "BOB"));
        CHECK(text_is(members[1], "EDGAR")); // REP-led (a TO would follow TO[BOB]), recovered whole
        CHECK(text_is(members[2], "SAMUEL"));
        CHECK(members[0]->word_count == 1U);
        CHECK(members[1]->word_count == 2U);
        CHECK(members[2]->word_count == 2U);
        CHECK(members[0]->complete());
        CHECK(members[1]->complete());
        CHECK(members[2]->complete());
    }
    // --- The star-group order (A.5.5.4.3.7) is preserved: SAMUEL, EDGAR, BOB -------
    // The order is the slot order, so it must come back exactly as sent - here the mixed lengths
    // (2, 2, 1 words) are what the responder's Tswt summation reads.
    {
        const std::array<std::string_view, 3U> group{"SAMUEL", "EDGAR", "BOB"};
        Ale2GFrame built{};
        CHECK(ale_build_group_call(built, std::span<const std::string_view>{group}, "JOE", 6U, Ale2GWordType::tis).is_ok());
        Ale2GFrameAssembler assembler{};
        Feeder feeder{assembler};

        for (const std::uint32_t value : built.words())
        {
            CHECK(!feeder.word(value));
        }

        CHECK(assembler.flush());
        const Ale2GReceivedFrame& frame = assembler.completed();
        std::array<const Ale2GFrameElement*, ale_max_frame_elements> members{};
        const std::size_t count = frame.group_members(std::span<const Ale2GFrameElement*>{members});
        CHECK(count == 3U);
        CHECK(text_is(members[0], "SAMUEL"));
        CHECK(text_is(members[1], "EDGAR"));
        CHECK(text_is(members[2], "BOB"));
    }
    // --- Members sharing a first word are still distinct members ------------------
    // ABCX and ABCY share the first word "ABC" (A.5.5.4.3), yet are two members, each two words.
    {
        const std::array<std::string_view, 2U> group{"ABCX", "ABCY"};
        Ale2GFrame built{};
        CHECK(ale_build_group_call(built, std::span<const std::string_view>{group}, "JOE", 4U, Ale2GWordType::tis).is_ok());
        Ale2GFrameAssembler assembler{};
        Feeder feeder{assembler};

        for (const std::uint32_t value : built.words())
        {
            CHECK(!feeder.word(value));
        }

        CHECK(assembler.flush());
        const Ale2GReceivedFrame& frame = assembler.completed();
        std::array<const Ale2GFrameElement*, ale_max_frame_elements> members{};
        const std::size_t count = frame.group_members(std::span<const Ale2GFrameElement*>{members});
        CHECK(count == 2U);
        CHECK(text_is(members[0], "ABCX"));
        CHECK(text_is(members[1], "ABCY"));
    }
    // --- An individual call is NOT a group call, and exposes no members -----------
    // The THRU-gating guard: without a THRU nothing changes, so the [TO][REP] lost-DATA defect
    // above still marks chain_broken rather than starting a second "member".
    {
        Ale2GFrame built{};
        CHECK(ale_build_individual_call(built, "BRAVO", "KG7HF", 4U, Ale2GWordType::tis).is_ok());
        Ale2GFrameAssembler assembler{};
        Feeder feeder{assembler};

        for (const std::uint32_t value : built.words())
        {
            CHECK(!feeder.word(value));
        }

        CHECK(assembler.flush());
        const Ale2GReceivedFrame& frame = assembler.completed();
        CHECK(!frame.group_call);
        std::array<const Ale2GFrameElement*, ale_max_frame_elements> members{};
        CHECK(frame.group_members(std::span<const Ale2GFrameElement*>{members}) == 0U);
        CHECK(text_is(frame.destination(), "BRAVO"));
        CHECK(!frame.group_scanned);
    }
}

TEST_CASE("A group address is recognised without a THRU (A.5.5.4.3.4, A.5.5.4.3.6)", "[m141][frame-assembler]")
{
    // The standard puts THRU only in a group SCANNING call. A late arrival that missed the scanning
    // call, and the group acknowledgment, which has no scanning call, both reach the assembler as a
    // leading call of TO/REP-led addresses and a conclusion. The assembler must still read the
    // members and report the frame as a group frame.
    const auto feed_words = [](Ale2GFrameAssembler& assembler, std::initializer_list<std::uint32_t> words) noexcept
    {
        Feeder feeder{assembler};

        for (const std::uint32_t value : words)
        {
            CHECK(!feeder.word(value));
        }

        CHECK(assembler.flush());
    };

    // --- Single-word members: a REP arriving where DATA is due, with no word missing, leads a member
    {
        Ale2GFrameAssembler assembler{};
        feed_words(assembler, {ale_pack_word(Ale2GWordType::to, 'B', 'O', 'B'), ale_pack_word(Ale2GWordType::rep, 'E', 'D', 'G'), ale_pack_word(Ale2GWordType::data, 'A', 'R', '@'),
                               ale_pack_word(Ale2GWordType::to, 'B', 'O', 'B'), ale_pack_word(Ale2GWordType::rep, 'E', 'D', 'G'), ale_pack_word(Ale2GWordType::data, 'A', 'R', '@'),
                               ale_pack_word(Ale2GWordType::tis, 'J', 'O', 'E')});
        const Ale2GReceivedFrame& frame = assembler.completed();
        CHECK(frame.group_call);
        CHECK(!frame.group_scanned); // no THRU was heard
        std::array<const Ale2GFrameElement*, ale_max_frame_elements> members{};
        const std::size_t count = frame.group_members(std::span<const Ale2GFrameElement*>{members});
        CHECK(count == 2U);
        CHECK(text_is(members[0], "BOB"));
        CHECK(text_is(members[1], "EDGAR"));
        CHECK(members[1]->complete());
        CHECK(text_is(frame.origin(), "JOE"));
    }
    // --- Members of two words each: two different whole addresses are a group, whatever their leads
    {
        Ale2GFrameAssembler assembler{};
        feed_words(assembler, {ale_pack_word(Ale2GWordType::to, 'S', 'A', 'M'), ale_pack_word(Ale2GWordType::data, 'U', 'E', 'L'), ale_pack_word(Ale2GWordType::to, 'E', 'D', 'G'),
                               ale_pack_word(Ale2GWordType::data, 'A', 'R', '@'), ale_pack_word(Ale2GWordType::to, 'S', 'A', 'M'), ale_pack_word(Ale2GWordType::data, 'U', 'E', 'L'),
                               ale_pack_word(Ale2GWordType::to, 'E', 'D', 'G'), ale_pack_word(Ale2GWordType::data, 'A', 'R', '@'), ale_pack_word(Ale2GWordType::tis, 'J', 'O', 'E')});
        const Ale2GReceivedFrame& frame = assembler.completed();
        CHECK(frame.group_call);
        std::array<const Ale2GFrameElement*, ale_max_frame_elements> members{};
        const std::size_t count = frame.group_members(std::span<const Ale2GFrameElement*>{members});
        CHECK(count == 2U);
        CHECK(text_is(members[0], "SAMUEL"));
        CHECK(text_is(members[1], "EDGAR"));
    }
    // --- A lost DATA word is still a lost word, not a second member ---------------------------
    // TO[BOB] REP[...] with one word of silence between them: the REP is the continuation of an
    // address whose DATA was swallowed by a fade, so the address is marked broken as before.
    {
        Ale2GFrameAssembler assembler{};
        Feeder feeder{assembler};
        CHECK(!feeder.word(ale_pack_word(Ale2GWordType::to, 'B', 'O', 'B')));
        feeder.skip(1U); // the DATA word that never arrived
        CHECK(!feeder.word(ale_pack_word(Ale2GWordType::rep, 'E', 'D', 'G')));
        CHECK(!feeder.word(ale_pack_word(Ale2GWordType::tis, 'J', 'O', 'E')));
        CHECK(assembler.flush());
        const Ale2GReceivedFrame& frame = assembler.completed();
        CHECK(!frame.group_call);
        CHECK(frame.elements[0].chain_broken);
    }
    // --- An individual call that lost a word of its second pass is not a group ---------------
    // The first pass is whole, so the broken second copy only repeats BRAVO; it must not read as
    // a second address.
    {
        Ale2GFrameAssembler assembler{};
        Feeder feeder{assembler};
        CHECK(!feeder.word(ale_pack_word(Ale2GWordType::to, 'B', 'R', 'A')));
        CHECK(!feeder.word(ale_pack_word(Ale2GWordType::to, 'B', 'R', 'A')));
        CHECK(!feeder.word(ale_pack_word(Ale2GWordType::to, 'B', 'R', 'A')));
        CHECK(!feeder.word(ale_pack_word(Ale2GWordType::data, 'V', 'O', '@')));
        CHECK(!feeder.word(ale_pack_word(Ale2GWordType::to, 'B', 'R', 'A')));
        feeder.skip(1U); // DATA[VO@] lost
        CHECK(!feeder.word(ale_pack_word(Ale2GWordType::tis, 'K', 'G', '7')));
        CHECK(assembler.flush());
        const Ale2GReceivedFrame& frame = assembler.completed();
        CHECK(!frame.group_call);
        CHECK(text_is(frame.destination(), "BRAVO"));
    }
    // --- A whole individual call and its repeated sounding stay what they were -----------------
    {
        Ale2GFrame built{};
        CHECK(ale_build_individual_call(built, "KG7HF", "BRAVO", 3U, Ale2GWordType::tis).is_ok());
        Ale2GFrameAssembler assembler{};
        Feeder feeder{assembler};

        for (const std::uint32_t value : built.words())
        {
            CHECK(!feeder.word(value));
        }

        CHECK(assembler.flush());
        CHECK(!assembler.completed().group_call);
    }
    // --- A group call heard from its scanning call reports it ---------------------------------
    {
        const std::array<std::string_view, 3U> group{"BOB", "EDGAR", "SAMUEL"};
        Ale2GFrame built{};
        CHECK(ale_build_group_call(built, std::span<const std::string_view>{group}, "JOE", 6U, Ale2GWordType::tis).is_ok());
        Ale2GFrameAssembler assembler{};
        Feeder feeder{assembler};

        for (const std::uint32_t value : built.words())
        {
            CHECK(!feeder.word(value));
        }

        CHECK(assembler.flush());
        CHECK(assembler.completed().group_call);
        CHECK(assembler.completed().group_scanned);
    }
}

TEST_CASE("CMD text preserves at signs across lead and continuation words", "[m141][frame-assembler]")
{
    // These are received words, independent of the local encoder. Either first
    // continuation phase is accepted, as on the existing receive seam.
    for (const Ale2GWordType first : {Ale2GWordType::data, Ale2GWordType::rep})
    {
        CAPTURE(first);
        const Ale2GWordType second = (first == Ale2GWordType::data) ? Ale2GWordType::rep : Ale2GWordType::data;
        Ale2GFrameAssembler assembler{};
        Feeder feeder{assembler};
        CHECK(!feeder.word(ale_pack_word(Ale2GWordType::to, 'A', 'B', '@')));
        CHECK(!feeder.word(ale_pack_word(Ale2GWordType::cmd, 'A', 'B', '@')));
        CHECK(!feeder.word(ale_pack_word(first, 'X', 'Y', '@')));
        CHECK(!feeder.word(ale_pack_word(second, 'Z', '@', '@')));
        CHECK(!feeder.word(ale_pack_word(Ale2GWordType::tis, 'K', 'G', '7')));
        CHECK(!feeder.word(ale_pack_word(Ale2GWordType::data, 'H', 'F', '@')));
        REQUIRE(assembler.flush());
        const Ale2GReceivedFrame& frame = assembler.completed();
        REQUIRE(frame.element_count == 3U);
        const Ale2GFrameElement& message = frame.elements[1];
        CHECK(message.type == Ale2GWordType::cmd);
        CHECK(message.view() == "AB@XY@Z@@");
        CHECK(message.word_count == 3U);
        CHECK(message.complete());
        CHECK(text_is(frame.destination(), "AB"));
        CHECK(text_is(frame.origin(), "KG7HF"));
    }
}

TEST_CASE("AMD encoder text retains at signs and space padding on receive", "[m141][frame-assembler]")
{
    struct Message
    {
        std::string_view input;
        std::string_view wire_text;
    };
    const std::array messages{
        Message{"@", "@  "}, Message{"AB@", "AB@"}, Message{"AB@XY@", "AB@XY@"}, Message{"AB@XY", "AB@XY "}, Message{"AB@CD@EF@", "AB@CD@EF@"},
    };
    for (const Message& message : messages)
    {
        CAPTURE(message.input, message.wire_text);
        std::array<std::uint32_t, 3U> words{};
        const auto encoded = ale_encode_amd(message.input, words);
        REQUIRE(encoded.has_value());
        Ale2GFrameAssembler assembler{};
        Feeder feeder{assembler};
        for (const std::uint32_t word : std::span<const std::uint32_t>{words}.first(encoded.value()))
        {
            CHECK(!feeder.word(word));
        }
        REQUIRE(assembler.flush());
        const Ale2GReceivedFrame& frame = assembler.completed();
        REQUIRE(frame.element_count == 1U);
        CHECK(frame.elements[0].view() == message.wire_text);
        CHECK(frame.elements[0].complete());
        CHECK(frame.has_message);
    }
}

} // namespace modem_test
