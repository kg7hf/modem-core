// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#include "modem/m141/aqc/aqc_frame_assembler.hpp"

#include "modem/common/convert.hpp"
#include "modem/m141/aqc/aqc_word.hpp"

// =============================================================================
// aqc_frame_assembler.cpp
// =============================================================================
// The AQC grammar is rigid - address words come in lead/PART2 pairs (A.5.8.1.3.4) - so the
// state machine is smaller than the baseline chain parser: hold a lead word until its PART2
// arrives, then emit one element carrying the full 1..6 character address. The boundary, repeat
// collapse and flush behaviour mirror the baseline assembler exactly, so the link layer sees an
// identical Ale2GReceivedFrame.
// =============================================================================

namespace modem::m141
{
namespace
{

// Longest silence, in symbols, still inside one transmission - identical to the baseline rule.
[[nodiscard]] constexpr std::size_t frame_gap_limit_symbols() noexcept
{
    return (ale_frame_gap_words + 1U) * ale_symbols_per_word;
}

} // namespace

void Ale2GAqcFrameAssembler::reset() noexcept
{
    mCurrent = Ale2GReceivedFrame{};
    mCompleted = Ale2GReceivedFrame{};
    mPreviousSymbol = 0U;
    mHavePrevious = false;
    mInProgress = false;
    mHavePendingLead = false;
    mPendingLeadWord = 0U;
    mPendingLeadType = Ale2GWordType::to;
}

void Ale2GAqcFrameAssembler::coalesce_last() noexcept
{
    if (mCurrent.element_count < 2U)
    {
        return;
    }

    Ale2GFrameElement& last = mCurrent.elements[mCurrent.element_count - 1U];
    Ale2GFrameElement& previous = mCurrent.elements[mCurrent.element_count - 2U];

    if (!last.complete() || !previous.complete() || (last.type != previous.type) || (last.view() != previous.view()))
    {
        return;
    }

    previous.repeats = ::modem::common::add_sat(previous.repeats, last.repeats);
    previous.word_count = ::modem::common::add_sat(previous.word_count, last.word_count);
    --mCurrent.element_count;
}

void Ale2GAqcFrameAssembler::add_element(Ale2GWordType type, std::string_view text, std::uint8_t word_count) noexcept
{
    // A new lead closes whatever element was open, so fold a calling-cycle repeat into the one
    // before it now (on closed elements, exactly as the baseline assembler does).
    coalesce_last();

    if (mCurrent.element_count >= ale_max_frame_elements)
    {
        ++mCurrent.overflow_elements;
        return;
    }

    Ale2GFrameElement& element = mCurrent.elements[mCurrent.element_count];
    element = Ale2GFrameElement{};
    element.type = type;
    element.repeats = 1U;
    element.word_count = word_count;

    for (const char character : text)
    {
        if (element.length >= ale_max_element_characters)
        {
            element.truncated = true;
            break;
        }

        element.text[element.length] = character;
        ++element.length;
    }

    ++mCurrent.element_count;

    if (ale_is_conclusion(type))
    {
        mCurrent.concluded = true;
        mCurrent.invites_response = (type == Ale2GWordType::tis);
    }
}

void Ale2GAqcFrameAssembler::emit_lead_only() noexcept
{
    // The pending lead's PART2 never arrived (a fade). Emit its three characters as the element - a
    // partial address marked incomplete - rather than guessing the missing half. Strip trailing '@' fill
    // only for an ordinary individual/wildcard lead; a Table A-XI special pattern keeps its '@'
    // (same rule as aqc_decode_address / the baseline lead-word path).
    AqcWordCharacters chars{};
    aqc_unpack_chars(aqc_word_packed(mPendingLeadWord), chars);

    std::size_t length = aqc_chars_per_word;
    const Ale2GAddressKind kind = ale_classify_address(std::string_view{chars.data(), chars.size()});

    if ((kind == Ale2GAddressKind::individual) || (kind == Ale2GAddressKind::wildcard))
    {
        while ((length > 1U) && (chars[length - 1U] == aqc_stuff_character))
        {
            --length;
        }
    }

    add_element(mPendingLeadType, std::string_view{chars.data(), length}, 1U);
    mHavePendingLead = false;
}

void Ale2GAqcFrameAssembler::emit_pair(std::uint32_t part2_word) noexcept
{
    AqcAddressCharacters address{};
    const std::size_t length = aqc_decode_address(mPendingLeadWord, part2_word, address);
    add_element(mPendingLeadType, std::string_view{address.data(), length}, 2U);
    mHavePendingLead = false;
}

void Ale2GAqcFrameAssembler::begin(const Ale2GReceivedWord& word) noexcept
{
    mCurrent = Ale2GReceivedFrame{};
    mCurrent.aqc = true;
    mCurrent.first_symbol = word.symbol_index;
    mInProgress = true;
    mHavePendingLead = false;
}

void Ale2GAqcFrameAssembler::finalize_current() noexcept
{
    if (mHavePendingLead)
    {
        emit_lead_only();
    }

    coalesce_last();
    mCompleted = mCurrent;
}

bool Ale2GAqcFrameAssembler::add(const Ale2GReceivedWord& word) noexcept
{
    // ---- 1. did the previous transmission end? (symbol-index gap) ----------------
    const bool gapped = mHavePrevious && ((word.symbol_index <= mPreviousSymbol) || ((word.symbol_index - mPreviousSymbol) > frame_gap_limit_symbols()));
    bool completed_a_frame = false;

    if (mInProgress && gapped)
    {
        finalize_current();
        completed_a_frame = true;
        mInProgress = false;
    }

    if (!mInProgress)
    {
        begin(word);
    }

    // ---- 2. lead, PART2, or noise? -----------------------------------------------
    const Ale2GWordType type = ale_word_type(word.word);

    if (type == aqc_part2)
    {
        if (mHavePendingLead)
        {
            emit_pair(word.word);
        }
        else
        {
            // A PART2 with no preceding lead: acquisition landed on the second half of an address.
            mCurrent.acquired_mid_chain = true;
        }
    }
    else if ((type == Ale2GWordType::to) || (type == Ale2GWordType::tis) || (type == Ale2GWordType::twas) || (type == aqc_inlink))
    {
        if (mHavePendingLead)
        {
            emit_lead_only(); // the previous lead's PART2 was lost; close it before opening this one
        }

        mHavePendingLead = true;
        mPendingLeadWord = word.word;
        mPendingLeadType = type;
    }
    // Any other preamble is not an AQC address word and is ignored (routing should not deliver one).

    ++mCurrent.words;
    mCurrent.last_symbol = word.symbol_index;
    mPreviousSymbol = word.symbol_index;
    mHavePrevious = true;
    return completed_a_frame;
}

bool Ale2GAqcFrameAssembler::flush() noexcept
{
    if (!mInProgress)
    {
        return false;
    }

    finalize_current();
    mCurrent = Ale2GReceivedFrame{};
    mInProgress = false;
    mHavePrevious = false;
    mHavePendingLead = false;
    return true;
}

} // namespace modem::m141
