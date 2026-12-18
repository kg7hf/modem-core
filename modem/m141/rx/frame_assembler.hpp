// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

/*
================================================================================
Waveform Mage / MIL-STD-188-141D 2G ALE Framing Teaching Notes
File: frame_assembler.hpp
================================================================================

50,000 foot view
----------------
The receiver produces 24-bit WORDS.  A station does not act on words; it acts on
"who is calling whom, and does the frame invite a response".  This file is that layer.

    0x506143 x42, 0xB2E3B7, 0x122340     ->     TO [ABC] x42
                                                TIS [KG7HF]
                                                invites a response

Three things have to be rebuilt to get there.  An address longer than three
characters arrives as a CHAIN of words and has to be stitched back together.  A
call arrives dozens of times over, because the caller has to keep talking long
enough for a scanning receiver to land on the channel, so the repeats have to be
collapsed.  And transmissions have to be told apart from each other, with no
marker in the signal that says one ended.

Every one of those three is a place where a plausible wrong answer is available,
and this layer's entire output is an IDENTITY - a callsign somebody will act on.
A short address that a caller can reject is recoverable.  A complete-looking
address that was never sent is not.

5th-grade view
--------------
Join the received address pieces only when the continuation sequence is valid.
A missing piece must leave the address incomplete; it must not turn the surviving
pieces into a different callsign. Collapse repeated whole addresses so a scanning
call produces one destination with a repetition count, not many destinations.

Why this file exists
--------------------
It is deliberately separate from the receiver rather than folded into it.

The receiver is a PHY function - audio in, words out - and it stays testable as
one.  This is a protocol object: it can equally be fed from stored words, from a
log file, or from somebody else's receiver, and it has no idea that audio
exists.  Keeping the seam there is what allows the link layer above it to be
tested without a modem at all.

Important design choices
------------------------
1. The DATA/REP alternation is an INTEGRITY CHECK, not just sequencing.
   Table A-VIII says DATA "cannot follow itself"; alternating with REP is what
   makes each continuation distinguishable from a repeat of the one before.  So
   DATA arriving where REP was due means a word was LOST, and every character
   after the hole is mispositioned.  Appending anyway would produce a plausible
   but incorrect address.  The element is marked chain_broken and truncated at
   the hole instead.

2. Repeats collapse at ELEMENT level, never at word level.
   A sounding sends a multi-word chain over and over - TWAS[KA1] DATA[TST] five
   times in a synthetic repeated-chain example - so its lead words are never
   adjacent.  A word-level rule reported five separate calls where there had
   been one transmission.  Comparing whole closed elements handles a repeated
   chain of any length with one mechanism.

3. The longest COMPLETE routing element wins, not the first.
   A.5.2.5's scanning call carries only the TO first word, which is a
   three-character PREFIX of the real address.  Taking the first TO element read
   a call to BRAVO as a call to BRA - a real-looking callsign belonging to
   nobody.  Completeness outranks length, because a chain with a hole in it is
   not an identity at all.

4. Transmission boundaries come from the symbol-index gap.
   Words of one transmission are exactly ale_symbols_per_word apart; a larger
   gap ends the frame.  A few missing words are tolerated first, because a deep
   fade can swallow a word without the transmission having ended - and a hole
   inside an address chain is caught by the alternation check regardless, so the
   two mechanisms are independent.

5. A gap needs a NEXT word to be observed, which on the air may never come.
   This is the one thing a caller must handle rather than this file: a peer that
   calls and then waits for an answer produces no further words, so no gap is
   ever seen and the frame never completes.  A live driver has to let elapsed
   time stand in for the next word and call flush() - see
   tools/ale/ale_2g_station.cpp, where omitting it meant the station could
   never answer anybody.

6. Bounded and allocation-free.
   Fixed-capacity arrays, caller owns the assembler, overflow is counted rather
   than written past.
================================================================================
*/

#include "modem/m141/profiles/ale_2g_profile.hpp"
#include "modem/m141/rx/receive_types.hpp"
#include "modem/m141/words/ale_frame.hpp"
#include "modem/m141/words/ale_word.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

namespace modem::m141
{

// Characters one element may accumulate. Addresses are capped at 15 by A.5.2.3.2
// (five words); CMD orderwire has no such limit, so the capacity is larger and
// `truncated` reports when even that was exceeded. Raised from 45 to 128 after a real
// ION2G text message ("THIS IS A TEST MESSAGE FROM KG7HF, ...") arrived longer than 45
// and was clipped; 128 covers a typical ALE text message with margin. This sizes the
// fixed text array in EVERY Ale2GFrameElement, so raising it costs ale_max_frame_elements
// x this many bytes per frame (and the assembler holds two frames) - the reason it is a
// bounded number rather than "no limit".
inline constexpr std::size_t ale_max_element_characters = 128U;

// Elements one frame may hold. An individual/net/sounding frame is a handful - TO, a CMD
// message, and the conclusion - because repeats collapse rather than accumulate. A GROUP call
// (A.5.5.4.3) is the sizing case: its leading call sends the member list TWICE, and the two
// passes do not coalesce (the list rotates, so identical members are never adjacent), so a
// full-sized group (up to eight members inside the 12-address-word cap) needs 2 x 8 + 1
// conclusion = 17 slots. Twenty leaves margin. The long group SCANNING call does not count -
// the assembler drops those words rather than storing them (see `group_call` handling in add()).
inline constexpr std::size_t ale_max_frame_elements = 20U;

// Missing words tolerated inside one transmission before it is declared over.
inline constexpr std::size_t ale_frame_gap_words = 4U;

// Allow up to half a word of timing error around the next slot. The
// assembler uses the tracker index. The live framer also checks the
// input clock because that index restarts on a fresh acquisition.
// In a group call, spacing distinguishes a REP leading a new member
// from the identical REP continuing an address after a lost DATA.
inline constexpr std::size_t ale_adjacent_word_limit_symbols = ale_symbols_per_word + (ale_symbols_per_word / 2U);

// What a word the receiver could not decode adds to a frame's coarse BER (A.5.4.1.1): the maximum
// of the 0..48 scale, because a word with an uncorrectable half has its non-unanimous votes
// discarded and 48 added in their place.
inline constexpr std::uint32_t ale_uncorrectable_word_votes = 48U;

// How many words of one transmission went missing between two accepted words. Words of one
// transmission are exactly ale_symbols_per_word apart, so N lost words show as a spacing of (N + 1)
// word periods; the spacing is read to the nearest period because the receiver places words to
// within a symbol or two. A spacing wider than the frame gap ends the transmission, so it counts
// nothing: what came after belongs to another frame. Words lost before the first accepted word or
// after the last one leave no spacing to read, so they are not counted.
[[nodiscard]] constexpr std::size_t ale_missing_words_between(std::size_t previous_symbol, std::size_t symbol) noexcept
{
    if (symbol <= previous_symbol)
    {
        return 0U;
    }

    const std::size_t spacing = symbol - previous_symbol;

    if (spacing > ((ale_frame_gap_words + 1U) * ale_symbols_per_word))
    {
        return 0U;
    }

    const std::size_t periods = (spacing + (ale_symbols_per_word / 2U)) / ale_symbols_per_word;
    return (periods > 1U) ? (periods - 1U) : 0U;
}

// True for the word types that BEGIN an element. DATA and REP continue one.
[[nodiscard]] constexpr bool ale_is_lead_word(Ale2GWordType type) noexcept
{
    return (type != Ale2GWordType::data) && (type != Ale2GWordType::rep);
}

// One reassembled element: a lead word and everything that continued it.
struct Ale2GFrameElement
{
    Ale2GWordType type{}; // the lead word's type
    // THE LEAD WORD ITSELF, kept because an element's characters are not always what the
    // word means. A CMD element's data field is an orderwire - LQA, DBM, DTM, mode control
    // - whose fields straddle the 7-bit character boundaries, so a caller that must read
    // KA1 or a block code cannot get at them through `text`. Zero when nothing opened the
    // element (acquisition landed mid-chain).
    std::uint32_t lead_word{};
    std::array<char, ale_max_element_characters> text{}; // address fill stripped; CMD text unchanged
    std::uint8_t length{};                               // characters in `text`
    std::uint8_t word_count{};                           // words that formed it
    std::uint16_t repeats{};                             // identical lead words seen (1 = sent once)
    bool chain_broken{};                                 // a continuation word was lost
    bool truncated{};                                    // ran past ale_max_element_characters
    bool end_unconfirmed{};                              // baseline address may have lost its final continuation

    // The characters as a view. Valid for the lifetime of THIS object - it points into
    // the array above, so do not keep it past a reset() or a copy going out of scope.
    [[nodiscard]] std::string_view view() const noexcept { return std::string_view{text.data(), length}; }

    // Chain integrity, also used by addressed-call handling. A lone unpadded
    // conclusion can be a legitimate short reply, so this does not require an
    // observed end. The reception framer additionally checks end_unconfirmed
    // for the destination of a call and the origin of a sounding.
    [[nodiscard]] bool complete() const noexcept { return !chain_broken && !truncated && (length > 0U); }
};

// One reassembled transmission.
struct Ale2GReceivedFrame
{
    std::array<Ale2GFrameElement, ale_max_frame_elements> elements{};
    std::uint8_t element_count{};
    std::uint8_t overflow_elements{}; // elements beyond capacity, counted not stored

    std::size_t words{};        // accepted words that went into this frame
    std::size_t first_symbol{}; // symbol index of the first word
    std::size_t last_symbol{};  // symbol index of the last word

    bool concluded{};          // a TIS or TWAS element was seen
    bool invites_response{};   // ... and it was TIS (A.5.2.3.3)
    bool has_message{};        // a CMD element was seen (opens the message section)
    bool acquired_mid_chain{}; // began on a DATA/REP with no lead - acquisition landed inside an address
    bool group_call{};         // this frame addresses a group (A.5.5.4.3): a THRU was seen, or a REP led a
                               // member with no word missing before it, or two different whole addresses
                               // were heard. Its TO/REP-led elements are then the members.
    bool group_scanned{};      // a THRU scanning-call word was heard, so the leading call was heard from its
                               // start. A group frame without it was joined late, or is an acknowledgment,
                               // which has no scanning call
    bool aqc{};                // this frame was reassembled from AQC-ALE words (A.5.8), not baseline
                               // ones - set by Ale2GAqcFrameAssembler, always false on the baseline path

    [[nodiscard]] std::span<const Ale2GFrameElement> view() const noexcept { return std::span<const Ale2GFrameElement>{elements.data(), element_count}; }

    // The first routing element - who the transmission is addressed TO (or THRU).
    // Null when the frame carried none, which is what a sounding looks like.
    [[nodiscard]] const Ale2GFrameElement* destination() const noexcept;

    // The identifying element - TIS, TWAS or FROM. Who sent it.
    [[nodiscard]] const Ale2GFrameElement* origin() const noexcept;

    // For a group call (A.5.5.4.3), the member addresses of the leading call - one pass, in the
    // order they went on the air. Fills `out` with pointers to the member elements (TO- or REP-led;
    // DATA continuations already folded in, so `->view()` is the whole address and `->word_count`
    // its length in words). The order is the calling order. It is NOT the slot order: a member's slot
    // is 1 plus the number of addresses AFTER its own (A.5.5.4.3.4b), so the last address answers
    // first. The leading call sends the list twice; this stops at the second pass (the first member
    // reappearing). Returns the number written (0 for a non-group frame). Pointers are valid for
    // the lifetime of this frame object.
    [[nodiscard]] std::size_t group_members(std::span<const Ale2GFrameElement*> out) const noexcept;

    // For a group call, EVERY TO- or REP-led address element of the leading call as it was heard, in
    // order: both passes, or whatever part of them a late arrival caught. A station derives its slot
    // from this (A.5.5.4.3.4b): find its own address, count the addresses that follow it, and start
    // again if the address comes round a second time. Returns the number written (0 for a
    // non-group frame).
    [[nodiscard]] std::size_t group_addresses(std::span<const Ale2GFrameElement*> out) const noexcept;

    // A sounding (A.5.3) is the degenerate frame: a conclusion and nothing addressed.
    [[nodiscard]] bool is_sounding() const noexcept { return concluded && (destination() == nullptr) && !has_message; }

    [[nodiscard]] std::size_t duration_ms() const noexcept { return words * ale_redundant_word_ms; }
};

// Consumes accepted words and emits reassembled frames.
//
// Usage: feed every word in receive order; when `add` returns true a transmission just
// ended and `completed()` holds it. Call `flush()` once at end of stream to finish the
// last one - nothing else can tell the assembler that no more words are coming.
class Ale2GFrameAssembler
{
public:
    // Feed one accepted word. Returns true when this word ENDED the previous
    // transmission: `completed()` then holds that finished frame, and the word has
    // already been placed into the new one.
    [[nodiscard]] bool add(const Ale2GReceivedWord& word) noexcept;

    // End the current transmission explicitly. Returns true if one was in progress, in
    // which case `completed()` holds it.
    [[nodiscard]] bool flush() noexcept;

    [[nodiscard]] const Ale2GReceivedFrame& completed() const noexcept { return mCompleted; }
    [[nodiscard]] const Ale2GReceivedFrame& current() const noexcept { return mCurrent; }

    void reset() noexcept;

private:
    void begin(const Ale2GReceivedWord& word) noexcept;
    void coalesce_last() noexcept;
    [[nodiscard]] bool leads_unmarked_member(Ale2GWordType type, const Ale2GReceivedWord& word) const noexcept;
    void finish_current() noexcept;
    // Close/coalesce the preceding element, then admit the next lead within capacity.
    void append_lead(const Ale2GReceivedWord& word, Ale2GWordType type) noexcept;
    void append_continuation(std::uint32_t word24, Ale2GWordType type) noexcept;
    void check_word_spacing(const Ale2GReceivedWord& word, bool starts_element) noexcept;
    void observe_element_boundary(const Ale2GReceivedWord& word, Ale2GWordType type) noexcept;

    Ale2GReceivedFrame mCurrent{};
    Ale2GReceivedFrame mCompleted{};

    std::size_t mPreviousSymbol{};
    bool mHavePrevious{};
    bool mInProgress{};

    // The continuation type due next in the current element's chain: DATA after a lead
    // word, then alternating. Only meaningful while an element is open.
    Ale2GWordType mExpectedContinuation{Ale2GWordType::data};
    // True while the element in progress is a MESSAGE section whose first continuation has
    // not arrived, so its alternation phase is still unknown. See append_continuation.
    bool mMessagePhaseUnknown{};

    // In the current frame, the group-call leading call has begun (the first TO after a THRU has
    // been seen, or a REP led a member). Until then the THRU/REP scanning-call words are dropped, not
    // stored; from then a REP that arrives where a DATA continuation is due LEADS a new member
    // (A.5.5.4.3). Reset per frame. Only ever set true when `mCurrent.group_call` is true. A frame
    // becomes a group frame without a THRU only when a REP follows its neighbour with no word
    // missing, so an individual, net or sounding frame keeps its parse.
    bool mGroupLeading{};
};

} // namespace modem::m141
