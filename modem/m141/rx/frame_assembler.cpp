// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#include "modem/m141/rx/frame_assembler.hpp"

#include "modem/common/convert.hpp"
#include "modem/m141/words/ale_address.hpp"

// =============================================================================
// frame_assembler.cpp
// =============================================================================
// A small state machine over three questions, asked of every accepted word:
//
//   1. Did the transmission end before this word?   (symbol-index gap)
//   2. Does this word start an element, repeat one, or continue one?
//   3. If it continues one, is it the continuation that was actually DUE?
//
// Checking the expected continuation detects a missing address segment instead of
// joining the surviving characters into a different, apparently valid address.
// =============================================================================

namespace modem::m141
{
namespace
{

// Longest silence, in symbols, that can still be inside one transmission. Words of a
// frame are exactly ale_symbols_per_word apart, so N lost words show as a gap of
// (N+1) word periods.
[[nodiscard]] constexpr std::size_t frame_gap_limit_symbols() noexcept
{
    return (ale_frame_gap_words + 1U) * ale_symbols_per_word;
}

// The continuation type due after `current` in an address chain: DATA and REP
// alternate (A.5.2.3.2), which is what makes a lost continuation detectable.
[[nodiscard]] constexpr Ale2GWordType other_continuation(Ale2GWordType current) noexcept
{
    return (current == Ale2GWordType::data) ? Ale2GWordType::rep : Ale2GWordType::data;
}

} // namespace

namespace
{

// Whether `candidate` is a better statement of an identity than `incumbent`.
//
// THE SCANNING CALL IS A PREFIX OF THE REAL ADDRESS, and that is why this is not just
// "take the first match". A.5.2.5 sends the calling cycle as the TO *first word*
// repeated - only the leading call that follows carries the whole address. So a call to
// BRAVO arrives as `TO[BRA] TO[BRA] TO[BRA]  TO[BRA] DATA[VO@]`, and a receiver that
// answers the first TO element it finds addresses "BRA": a real address, belonging to
// nobody, that looks perfectly valid. Among the TO elements of one frame the longest is
// the destination and the rest are its prefixes by construction.
//
// Completeness outranks length, because a chain with a hole in it is not an identity at
// all - a broken six-character element must not beat a clean three-character one.
[[nodiscard]] bool is_better_identity(const Ale2GFrameElement& candidate, const Ale2GFrameElement& incumbent, bool require_end = false) noexcept
{
    const bool candidate_complete = candidate.complete() && (!require_end || !candidate.end_unconfirmed);
    const bool incumbent_complete = incumbent.complete() && (!require_end || !incumbent.end_unconfirmed);
    if (candidate_complete != incumbent_complete)
    {
        return candidate_complete;
    }

    return candidate.length > incumbent.length;
}

} // namespace

const Ale2GFrameElement* Ale2GReceivedFrame::destination() const noexcept
{
    const Ale2GFrameElement* best = nullptr;

    for (std::size_t index = 0U; index < element_count; ++index)
    {
        const Ale2GFrameElement& element = elements[index];

        if ((element.type != Ale2GWordType::to) && (element.type != Ale2GWordType::thru))
        {
            continue;
        }

        if ((best == nullptr) || is_better_identity(element, *best))
        {
            best = &element;
        }
    }

    return best;
}

const Ale2GFrameElement* Ale2GReceivedFrame::origin() const noexcept
{
    // Same rule. A sounding repeats its whole conclusion chain, and if one repetition
    // lost a continuation word it will not have coalesced with the clean ones - so the
    // choice between them matters here too.
    const Ale2GFrameElement* best = nullptr;
    const bool require_end = is_sounding();

    for (std::size_t index = 0U; index < element_count; ++index)
    {
        const Ale2GFrameElement& element = elements[index];

        if (!ale_is_conclusion(element.type) && (element.type != Ale2GWordType::from))
        {
            continue;
        }

        if ((best == nullptr) || is_better_identity(element, *best, require_end))
        {
            best = &element;
        }
    }

    return best;
}

std::size_t Ale2GReceivedFrame::group_addresses(std::span<const Ale2GFrameElement*> out) const noexcept
{
    if (!group_call)
    {
        return 0U;
    }

    std::size_t count = 0U;

    for (std::size_t index = 0U; (index < element_count) && (count < out.size()); ++index)
    {
        const Ale2GFrameElement& element = elements[index];

        if ((element.type == Ale2GWordType::to) || (element.type == Ale2GWordType::rep))
        {
            out[count] = &element;
            ++count;
        }
    }

    return count;
}

std::size_t Ale2GReceivedFrame::group_members(std::span<const Ale2GFrameElement*> out) const noexcept
{
    if (!group_call)
    {
        return 0U;
    }

    std::size_t count = 0U;

    for (std::size_t index = 0U; index < element_count; ++index)
    {
        const Ale2GFrameElement& element = elements[index];

        // The members are the TO- and REP-led addresses of the leading call. The scanning call was
        // dropped during assembly; the conclusion (TIS/TWAS) and any FROM/CMD are not members. A
        // member is returned in call order whether or not it reassembled cleanly, because its
        // POSITION fixes the response slot even when the receiver cannot read the address (a broken member is
        // simply one this station can never match itself to).
        if ((element.type != Ale2GWordType::to) && (element.type != Ale2GWordType::rep))
        {
            continue;
        }

        // The leading call sends the list twice; stop when the first member reappears (pass two).
        // Compare the ADDRESS only, not the preamble: whether a member leads with TO or REP is a
        // positional artifact (a TO that would follow another TO is sent as REP, A.5.5.4.3), so the
        // same member can lead with TO in the first pass and REP in the second.
        if ((count > 0U) && element.complete() && out[0]->complete() && (element.view() == out[0]->view()))
        {
            break;
        }

        if (count >= out.size())
        {
            break;
        }

        out[count] = &element;
        ++count;
    }

    return count;
}

namespace
{

// Two words that arrive with no word missing between them are one word period apart, and the
// receiver places words to within a symbol or two. Anything under one and a half periods is a
// neighbour; a swallowed word makes it two. Used to tell a REP that LEADS a group member from a REP
// that continues an address whose DATA word was lost: the two are bit-identical, and the silence
// where the lost word should have been is the only thing that separates them.
[[nodiscard]] constexpr std::size_t adjacent_word_limit_symbols() noexcept
{
    return ale_symbols_per_word + (ale_symbols_per_word / 2U);
}

// Whether `shorter` is the front of `longer`. An address heard as its first word only (a scanning
// call word) or with a lost tail is a PREFIX of the whole address, and is not a second address.
[[nodiscard]] bool is_prefix_of(std::string_view shorter, std::string_view longer) noexcept
{
    return (shorter.size() <= longer.size()) && (longer.substr(0U, shorter.size()) == shorter);
}

// A.5.5.4.3.2: a group's leading call lists several DIFFERENT whole addresses. Two complete
// TO- or REP-led addresses, neither the front of the other, can only be a group. This is how a group
// is recognised when no REP led a member - every address two words or longer - and no THRU was heard.
[[nodiscard]] bool names_two_addresses(const Ale2GReceivedFrame& frame) noexcept
{
    for (std::size_t first = 0U; first < frame.element_count; ++first)
    {
        const Ale2GFrameElement& a = frame.elements[first];

        if (((a.type != Ale2GWordType::to) && (a.type != Ale2GWordType::rep)) || !a.complete())
        {
            continue;
        }

        for (std::size_t second = first + 1U; second < frame.element_count; ++second)
        {
            const Ale2GFrameElement& b = frame.elements[second];

            if (((b.type == Ale2GWordType::to) || (b.type == Ale2GWordType::rep)) && b.complete() && !is_prefix_of(a.view(), b.view()) && !is_prefix_of(b.view(), a.view()))
            {
                return true;
            }
        }
    }

    return false;
}

} // namespace

bool Ale2GFrameAssembler::leads_unmarked_member(Ale2GWordType type, const Ale2GReceivedWord& word) const noexcept
{
    // Only a REP that arrives where a DATA continuation is due can be a member lead (a TO that
    // would follow a TO is sent as REP, A.5.5.4.3.2); and only inside the leading call, which ends
    // where the message section or the conclusion begins.
    if ((type != Ale2GWordType::rep) || (mExpectedContinuation != Ale2GWordType::data) || mMessagePhaseUnknown || (mCurrent.element_count == 0U) || mCurrent.has_message || mCurrent.concluded)
    {
        return false;
    }

    const Ale2GFrameElement& open = mCurrent.elements[mCurrent.element_count - 1U];

    if (((open.type != Ale2GWordType::to) && (open.type != Ale2GWordType::rep)) || open.chain_broken)
    {
        return false;
    }

    // No word missing before this one: a lost DATA word would leave a word period of silence.
    return mHavePrevious && (word.symbol_index > mPreviousSymbol) && ((word.symbol_index - mPreviousSymbol) <= adjacent_word_limit_symbols());
}

void Ale2GFrameAssembler::finish_current() noexcept
{
    coalesce_last();

    if (!mCurrent.group_call && names_two_addresses(mCurrent))
    {
        mCurrent.group_call = true;
    }

    mCompleted = mCurrent;
}

void Ale2GFrameAssembler::reset() noexcept
{
    mCurrent = Ale2GReceivedFrame{};
    mCompleted = Ale2GReceivedFrame{};
    mPreviousSymbol = 0U;
    mHavePrevious = false;
    mInProgress = false;
    mExpectedContinuation = Ale2GWordType::data;
    mMessagePhaseUnknown = false;
    mGroupLeading = false;
}

void Ale2GFrameAssembler::coalesce_last() noexcept
{
    if (mCurrent.element_count < 2U)
    {
        return;
    }

    Ale2GFrameElement& last = mCurrent.elements[mCurrent.element_count - 1U];
    Ale2GFrameElement& previous = mCurrent.elements[mCurrent.element_count - 2U];

    // Collapse identical text without manufacturing address-end confirmation.
    // Never fold a chain with a known loss or overflow into a clean identity.
    if (last.chain_broken || previous.chain_broken || last.truncated || previous.truncated || (last.type != previous.type) || (last.view() != previous.view()))
    {
        return;
    }

    // Matching unresolved prefixes may collapse for bounded storage, but do not
    // become complete by repetition alone. Retain a boundary already observed
    // on an identical whole address, including a final unresolved repeat.
    previous.end_unconfirmed = previous.end_unconfirmed && last.end_unconfirmed;
    previous.repeats = ::modem::common::add_sat(previous.repeats, last.repeats);
    previous.word_count = ::modem::common::add_sat(previous.word_count, last.word_count);
    --mCurrent.element_count;
}

void Ale2GFrameAssembler::begin(const Ale2GReceivedWord& word) noexcept
{
    mCurrent = Ale2GReceivedFrame{};
    mCurrent.first_symbol = word.symbol_index;
    mInProgress = true;
    mExpectedContinuation = Ale2GWordType::data;
    mMessagePhaseUnknown = false;
    mGroupLeading = false;
}

void Ale2GFrameAssembler::append_continuation(std::uint32_t word24, Ale2GWordType type) noexcept
{
    if (mCurrent.element_count == 0U)
    {
        // A continuation with nothing to continue: acquisition landed inside an
        // address chain, so the leading characters were never heard. Recorded rather
        // than guessed at - a partial address must not masquerade as a whole one.
        mCurrent.acquired_mid_chain = true;
        return;
    }

    Ale2GFrameElement& element = mCurrent.elements[mCurrent.element_count - 1U];

    if (element.chain_broken)
    {
        return; // everything after the hole is mispositioned; see the header
    }

    if (mMessagePhaseUnknown)
    {
        // The first continuation of a message section TELLS this station the phase instead of being
        // judged against a guess. Alternation is enforced from the next word on, so a word
        // lost later in the message is still detected.
        if ((type != Ale2GWordType::data) && (type != Ale2GWordType::rep))
        {
            element.chain_broken = true;
            return;
        }

        mExpectedContinuation = type;
        mMessagePhaseUnknown = false;
    }

    if (type != mExpectedContinuation)
    {
        element.chain_broken = true;
        return;
    }

    for (std::uint32_t index = 0U; index < ale_characters_per_word; ++index)
    {
        if (element.length >= ale_max_element_characters)
        {
            element.truncated = true;
            break;
        }

        element.text[element.length] = ale_word_character(word24, index);
        ++element.length;
    }

    // Address fill pads only the LAST word of a chain. CMD text keeps every
    // character: '@' is legal AMD text, whose encoder pads with spaces instead.
    while ((element.type != Ale2GWordType::cmd) && (element.length > 0U) && (element.text[element.length - 1U] == ale_address_fill))
    {
        --element.length;
    }

    if (element.type != Ale2GWordType::cmd)
    {
        element.end_unconfirmed = (ale_word_character(word24, ale_characters_per_word - 1U) != ale_address_fill) && (element.length < ale_max_address_characters);
    }

    ++element.word_count;
    mExpectedContinuation = other_continuation(type);
}

// 50K view: begin one bounded frame element when a lead word is admitted.
// Detailed view: coalesce the preceding closed element before checking capacity.
// Preserve special-address fill and initialize continuation/conclusion state here;
// add() still classifies group-call roles and records the word's sample position.
// 5th-grade view: finish the previous address before starting the next one, and
// count an overflow instead of writing beyond the frame's fixed storage.
void Ale2GFrameAssembler::append_lead(const Ale2GReceivedWord& word, Ale2GWordType type) noexcept
{
    // A lead word closes whatever element was open, so this is the moment to fold
    // a repetition into the one before it. Doing it HERE, on closed elements,
    // rather than on adjacent identical words, is what makes a repeated multi-word
    // address collapse too: a sounding sends TWAS[KA1] DATA[TST] over and over, so
    // its lead words are never adjacent and a word-level rule sees five separate
    // calls where there was one. Repeats of any chain length collapse this way, and
    // it costs at most one extra element slot at a time.
    coalesce_last();

    if (mCurrent.element_count < ale_max_frame_elements)
    {
        Ale2GFrameElement& element = mCurrent.elements[mCurrent.element_count];
        element = Ale2GFrameElement{};
        element.type = type;
        element.lead_word = word.word;
        element.repeats = 1U;
        element.word_count = 1U;

        for (std::uint32_t index = 0U; index < ale_characters_per_word; ++index)
        {
            element.text[element.length] = ale_word_character(word.word, index);
            ++element.length;
        }

        // Trailing '@' is the stuff/fill that pads a short ORDINARY address to a whole word
        // and is stripped. But '@' is also POSITIONAL in the Table A-XI special patterns
        // (@?@ AllCall, @A@ selective AllCall, @@@ null): there it is part of the address,
        // not fill, and must survive so the link layer can classify the call
        // (`ale_classify_address`, A.5.2.4). Stripping it turned "@?@" into "@?", which no
        // longer classifies as an AllCall - so a station never recognised one. Strip only for
        // an individual or wildcard address (where '@' is genuine fill); a padded "AB@" still
        // becomes "AB", while "@?@" / "@A@" / "@@@" stay intact. CMD text is not an
        // address and must retain a literal '@' in every character position.
        const Ale2GAddressKind lead_kind = ale_classify_address(std::string_view{element.text.data(), element.length});

        if ((type != Ale2GWordType::cmd) && ((lead_kind == Ale2GAddressKind::individual) || (lead_kind == Ale2GAddressKind::wildcard)))
        {
            while ((element.length > 0U) && (element.text[element.length - 1U] == ale_address_fill))
            {
                --element.length;
            }
        }

        element.end_unconfirmed = (type != Ale2GWordType::cmd) &&
                                  ((lead_kind == Ale2GAddressKind::individual) || (lead_kind == Ale2GAddressKind::wildcard) || (lead_kind == Ale2GAddressKind::invalid)) &&
                                  (element.length == ale_characters_per_word);

        ++mCurrent.element_count;
        mExpectedContinuation = Ale2GWordType::data;
        mMessagePhaseUnknown = false;
        // Accept either opening continuation phase for a CMD message, then enforce
        // alternation. A peer may send CMD -> REP -> DATA; assuming DATA first
        // would discard the entire message despite correctly decoded words.
        //
        // Only for CMD. An ADDRESS element keeps the strict DATA-first rule, because
        // that is where the lost-continuation detection was tested and because
        // accepting either phase there would hide a dropped first continuation.
        mMessagePhaseUnknown = (type == Ale2GWordType::cmd);

        if (ale_is_conclusion(type))
        {
            mCurrent.concluded = true;
            mCurrent.invites_response = (type == Ale2GWordType::tis);
        }

        if (type == Ale2GWordType::cmd)
        {
            mCurrent.has_message = true; // the first CMD opens the message section
        }
    }
    else
    {
        ++mCurrent.overflow_elements;
    }
}

bool Ale2GFrameAssembler::has_word_gap(const Ale2GReceivedWord& word) const noexcept
{
    return mHavePrevious && word.symbol_index > mPreviousSymbol && word.symbol_index - mPreviousSymbol > adjacent_word_limit_symbols();
}

// A decoded adjacent element lead proves where the preceding address ended.
// A lead after a missing word cannot: the missing word may have been its tail.
// Identical three-character TO words are scanning prefixes, not whole-address
// repeats. Their final leading-call copy is confirmed by the next different
// element; keep coalescing their counts without certifying them prematurely.
void Ale2GFrameAssembler::observe_element_boundary(const Ale2GReceivedWord& word, Ale2GWordType type) noexcept
{
    if (mCurrent.element_count == 0U || !mHavePrevious || word.symbol_index <= mPreviousSymbol || word.symbol_index - mPreviousSymbol > adjacent_word_limit_symbols())
    {
        return;
    }

    auto& previous = mCurrent.elements[mCurrent.element_count - 1U];
    const bool scanning_prefix = previous.type == Ale2GWordType::to && type == Ale2GWordType::to && previous.length == ale_characters_per_word && previous.lead_word == word.word;
    if (!scanning_prefix)
    {
        previous.end_unconfirmed = false;
    }
}

bool Ale2GFrameAssembler::add(const Ale2GReceivedWord& word) noexcept
{
    // ---- 1. did the previous transmission end? ----------------------------------
    const bool gapped = mHavePrevious && ((word.symbol_index <= mPreviousSymbol) || ((word.symbol_index - mPreviousSymbol) > frame_gap_limit_symbols()));
    bool completed_a_frame = false;

    if (mInProgress && gapped)
    {
        finish_current();
        completed_a_frame = true;
        mInProgress = false;
    }

    if (!mInProgress)
    {
        begin(word);
    }

    // ---- 2. start or continue? ---------------------------------------------------
    const Ale2GWordType type = ale_word_type(word.word);

    // ---- 2a. group call: drop the scanning call, let REP lead a member ------------
    // THRU appears ONLY in a group call (A.5.2.5, Table A-VIII: multiple/indirect routing), so it
    // is the unambiguous marker. Its scanning call - the unique first words rotated as THRU/REP -
    // only wakes a scanning receiver; those words are not members, and a scanning call long enough
    // to outlast the scan period would flood the element array, so they are DROPPED (counted for
    // timing, never stored). The leading call begins at the first TO. From there a REP that arrives
    // where a DATA continuation is due cannot be a continuation (the first continuation is always
    // DATA), so it LEADS the next member (a TO that would follow another TO is sent as REP,
    // A.5.5.4.3); a REP where a REP is due is an ordinary continuation. None of this can fire for a
    // frame without a THRU - an individual, net or sounding frame - so their parse is untouched.
    bool drop_scanning = false;

    if (type == Ale2GWordType::thru)
    {
        mCurrent.group_call = true;
        mCurrent.group_scanned = true; // the leading call that follows is heard from its start
        drop_scanning = true;          // a group scanning-call word: mark the call, do not store it
    }
    else if (mCurrent.group_call && !mGroupLeading && (type == Ale2GWordType::rep))
    {
        drop_scanning = true; // a scanning-call REP, still before the leading call
    }
    else if (mCurrent.group_call && !mGroupLeading && (type == Ale2GWordType::to))
    {
        mGroupLeading = true; // the first TO: the leading call (the member list) starts here
    }
    else if (!mCurrent.group_call && leads_unmarked_member(type, word))
    {
        // No THRU was heard: a station that joined after the scanning call (A.5.5.4.3.4), or a group
        // acknowledgment, which has no scanning call (A.5.5.4.3.6). The REP follows its neighbour
        // with no word missing, so it leads a new member; the frame is a group frame from here on.
        mCurrent.group_call = true;
        mGroupLeading = true;
    }

    // Once the message section has begun the leading call is over: a REP after a CMD is the message's
    // own continuation (a real station opens its message with REP), never a new member.
    const bool group_member_lead = mCurrent.group_call && mGroupLeading && !mCurrent.has_message && (type == Ale2GWordType::rep) && (mExpectedContinuation == Ale2GWordType::data);

    if (drop_scanning)
    {
        // Counted below for duration and gap tracking, but contributes no element.
    }
    else if (ale_is_lead_word(type) || group_member_lead)
    {
        observe_element_boundary(word, type);
        append_lead(word, type);
    }
    else
    {
        // Losing an even number of address continuations preserves DATA/REP phase.
        // The sample spacing still exposes the hole; later fill cannot repair it.
        if (mCurrent.element_count != 0U && mCurrent.elements[mCurrent.element_count - 1U].type != Ale2GWordType::cmd && has_word_gap(word))
        {
            mCurrent.elements[mCurrent.element_count - 1U].chain_broken = true;
        }
        append_continuation(word.word, type);
    }

    ++mCurrent.words;
    mCurrent.last_symbol = word.symbol_index;
    mPreviousSymbol = word.symbol_index;
    mHavePrevious = true;
    return completed_a_frame;
}

bool Ale2GFrameAssembler::flush() noexcept
{
    if (!mInProgress)
    {
        return false;
    }

    finish_current();
    mCurrent = Ale2GReceivedFrame{};
    mInProgress = false;
    mHavePrevious = false;
    return true;
}

} // namespace modem::m141
