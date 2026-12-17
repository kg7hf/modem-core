// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

#include "modem/m141/rx/frame_assembler.hpp"
#include "modem/m141/rx/receive_types.hpp"
#include "modem/m141/words/ale_word.hpp"

#include <cstddef>
#include <cstdint>
#include <string_view>

// =============================================================================
// aqc_frame_assembler.hpp - reassemble AQC-ALE (A.5.8) transmissions into frames
// =============================================================================
// The counterpart to the baseline Ale2GFrameAssembler, for AQC words. It is a SEPARATE
// assembler, not a mode of the baseline one, because the two grammars differ: a baseline
// address is a 1..5 word DATA/REP-alternating chain, while an AQC address is a FIXED two-word
// pair - a lead word (TO / TIS / TWAS / INLINK) carrying characters 1-3, then a PART2 word
// carrying characters 4-6 (A.5.8.1.3.4). Folding AQC into the heavily-tuned baseline chain
// parser would risk regressing it for no gain.
//
// The output is the SAME Ale2GReceivedFrame the baseline path emits (with `aqc` set true), so
// the link layer above treats an AQC call, response or acknowledgment exactly as it treats a
// baseline one - only the builders it answers with differ. Each AQC address pair becomes one
// Ale2GFrameElement whose `type` is the lead preamble and whose `view()` is the reassembled
// 1..6 character address; the calling-cycle repeats collapse the same way the baseline repeats
// do (identical consecutive elements fold, incrementing `repeats`).
//
// Transmission boundaries use the same symbol-index gap rule as the baseline assembler, and a
// flush() finishes the last transmission when no further words arrive (the same "a peer that
// calls and waits produces no gap" case the baseline path documents).
//
// Bounded and allocation-free: it reuses Ale2GReceivedFrame's fixed element array and owns only
// a couple of words of pending state.
// =============================================================================

namespace modem::m141
{

// Consumes accepted AQC words in receive order and emits reassembled AQC frames. Mirrors the
// Ale2GFrameAssembler interface so a station can drive the two in parallel and route each word to
// whichever assembler its variant belongs to (aqc_is_address_word identifies it).
class Ale2GAqcFrameAssembler
{
public:
    // Feed one accepted AQC word. Returns true when this word ENDED the previous transmission:
    // completed() then holds that finished frame, and the word has begun the new one.
    [[nodiscard]] bool add(const Ale2GReceivedWord& word) noexcept;

    // End the current transmission explicitly. Returns true if one was in progress, in which case
    // completed() holds it.
    [[nodiscard]] bool flush() noexcept;

    [[nodiscard]] const Ale2GReceivedFrame& completed() const noexcept { return mCompleted; }
    [[nodiscard]] const Ale2GReceivedFrame& current() const noexcept { return mCurrent; }

    void reset() noexcept;

private:
    void begin(const Ale2GReceivedWord& word) noexcept;
    void coalesce_last() noexcept;
    void add_element(Ale2GWordType type, std::string_view text, std::uint8_t word_count) noexcept;
    void emit_lead_only() noexcept;                    // a lead word whose PART2 was lost to a fade
    void emit_pair(std::uint32_t part2_word) noexcept; // a complete lead + PART2 address
    void finalize_current() noexcept;

    Ale2GReceivedFrame mCurrent{};
    Ale2GReceivedFrame mCompleted{};

    std::size_t mPreviousSymbol{};
    bool mHavePrevious{};
    bool mInProgress{};

    // A lead word (TO / TIS / TWAS / INLINK) awaiting its PART2. Held raw so the full address can
    // be reassembled from both words at once (aqc_decode_address).
    bool mHavePendingLead{};
    std::uint32_t mPendingLeadWord{};
    Ale2GWordType mPendingLeadType{};
};

} // namespace modem::m141
