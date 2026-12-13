// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once
#include "modem/common/status.hpp"
#include "modem/common/types.hpp"

#include "modem/m141/orderwire/ale_dbm.hpp"
#include "modem/m141/orderwire/ale_orderwire.hpp"

#include <cstdint>

// =============================================================================
// ale_arq.hpp - the DTM/DBM ARQ + flow-control transaction (A.5.7.3 / A.5.7.4)
// =============================================================================
// A pure, allocation-free state object for the orderwire ARQ handshake: with ARQ, exactly ONE data
// block per frame is sent, then the sender waits for a DTM/DBM ARQ word. On ACK it advances to the
// next block; on NAK (or no response) it resends an EXACT duplicate - same size AND same sequence
// bit KD1/KB1 - up to `max_tries`; a NULL word can interrogate a peer's capability first; and flow
// control pauses/resumes on the ARQ's KD3/KB3 bit. The KD1/KB1 sequence bit ALTERNATES between
// distinct blocks (a duplicate keeps it), and the KD2/KB2 message bit is constant across the blocks
// of one message (A.5.7.3 p.173 / A.5.7.4 p.185).
//
// Like Ale2GLinkStation this is a PURE event/action machine: it is fed events (a received ARQ word,
// a no-response timeout, an incoming block) and returns an action plus, where relevant, the control
// word to transmit; the caller owns the radio, builds the data block (using sequence()/message()),
// and times the response window. The figure A-48 overlay 'improved block' reconstruction and the
// live-audio wiring are deliberately out of scope.
// =============================================================================

namespace modem::m141
{

// Which orderwire mode the transaction runs (its ARQ/NULL words differ only in the identifier).
enum class Ale2GArqProtocol : std::uint8_t
{
    dtm,
    dbm
};

enum class Ale2GArqState : std::uint8_t
{
    idle,          // nothing in progress
    interrogating, // a NULL interrogation is out; awaiting the capability reply
    awaiting_ack,  // a data block is out; awaiting the ARQ ACK/NAK
    paused,        // the peer asked this station to pause (flow control)
    complete,      // every block acknowledged
    aborted        // gave up after max_tries (or the peer declined)
};

enum class Ale2GArqAction : std::uint8_t
{
    none,
    transmit_null,  // send `control_word` (a NULL interrogation), then await the reply
    transmit_block, // send the next/duplicate data block (built by the caller with sequence()/message())
    transmit_arq,   // send `control_word` (an ARQ ACK/NAK/pause), the receiver's answer to a block
    wait,           // hold (paused); nothing to send yet
    done,           // the message is fully acknowledged
    abort           // the transaction failed
};

struct Ale2GArqEvent
{
    Ale2GArqAction action{Ale2GArqAction::none};
    std::uint32_t control_word{}; // valid for transmit_null / transmit_arq
    std::uint8_t tries{};         // duplicate attempts made on the current block
};

class Ale2GArqTransaction
{
public:
    [[nodiscard]] ::modem::common::Status configure(Ale2GArqProtocol protocol, std::uint8_t max_tries = 7U) noexcept;

    // SENDER: begin transmitting `block_count` data blocks (one message). `interrogate` first sends
    // a NULL capability interrogation (A.5.7.3/.4). Returns the first action.
    [[nodiscard]] Ale2GArqEvent begin_send(std::size_t block_count, bool interrogate) noexcept;

    // SENDER: a DTM/DBM ARQ word arrived (ACK / NAK / pause, or the interrogation reply).
    [[nodiscard]] Ale2GArqEvent on_arq_word(std::uint32_t arq_word) noexcept;

    // SENDER: the ARQ response window expired with nothing heard - resend the duplicate, or abort.
    [[nodiscard]] Ale2GArqEvent on_no_response() noexcept;

    // RECEIVER: a data block arrived with the given CRC result - answer with an ARQ ACK or NAK that
    // echoes the block's message/sequence bits (A.5.7.3 p.165 / A.5.7.4 p.178).
    [[nodiscard]] Ale2GArqEvent on_incoming_block(std::uint32_t cmd_word, bool crc_ok) noexcept;

    // Either side: emit an ARQ flow-control word (pause = true to throttle, false to resume).
    [[nodiscard]] Ale2GArqEvent on_flow(bool pause) noexcept;

    [[nodiscard]] Ale2GArqState state() const noexcept { return mState; }
    [[nodiscard]] std::uint8_t tries() const noexcept { return mTries; }
    // The sequence (KD1/KB1) and message (KD2/KB2) bits the caller stamps on the current block.
    [[nodiscard]] bool sequence() const noexcept { return mSequenceBit; }
    [[nodiscard]] bool message() const noexcept { return mMessageBit; }

    void reset() noexcept;

private:
    [[nodiscard]] std::uint32_t build_arq(bool nak, bool pause, bool message, bool sequence) const noexcept;
    [[nodiscard]] std::uint32_t build_null(bool message, bool sequence) const noexcept;
    struct ArqBits
    {
        bool nak{};
        bool pause{};
        bool message{};
        bool sequence{};
    };
    [[nodiscard]] ArqBits parse_arq(std::uint32_t arq_word) const noexcept;
    [[nodiscard]] ArqBits block_bits(std::uint32_t cmd_word) const noexcept;
    [[nodiscard]] Ale2GArqEvent resend_or_abort() noexcept;

    Ale2GArqProtocol mProtocol{Ale2GArqProtocol::dtm};
    std::uint8_t mMaxTries{7U};
    bool mConfigured{};

    Ale2GArqState mState{Ale2GArqState::idle};
    std::size_t mBlockCount{};
    std::size_t mBlocksAcked{};
    std::uint8_t mTries{};
    bool mSequenceBit{}; // KD1/KB1, alternates between distinct blocks
    bool mMessageBit{};  // KD2/KB2, constant across one message
};

} // namespace modem::m141
