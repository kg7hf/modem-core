// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#include "modem/m141/orderwire/ale_arq.hpp"

// =============================================================================
// ale_arq.cpp - the DTM/DBM ARQ transaction state machine.
// =============================================================================

namespace modem::m141
{

::modem::common::Status Ale2GArqTransaction::configure(Ale2GArqProtocol protocol, std::uint8_t max_tries) noexcept
{
    if (max_tries == 0U)
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "Ale2GArqTransaction: max_tries must be >= 1"};
    }

    mProtocol = protocol;
    mMaxTries = max_tries;
    mConfigured = true;
    reset();
    return ::modem::common::Status::success();
}

void Ale2GArqTransaction::reset() noexcept
{
    mState = Ale2GArqState::idle;
    mBlockCount = 0U;
    mBlocksAcked = 0U;
    mTries = 0U;
    mSequenceBit = false;
    mMessageBit = false;
}

std::uint32_t Ale2GArqTransaction::build_arq(bool nak, bool pause, bool message, bool sequence) const noexcept
{
    if (mProtocol == Ale2GArqProtocol::dtm)
    {
        return ale_build_dtm_arq_word(Ale2GDtmArq{nak, pause, message, sequence});
    }

    return ale_build_dbm_arq_word(Ale2GDbmArq{nak, pause, message, sequence});
}

std::uint32_t Ale2GArqTransaction::build_null(bool message, bool sequence) const noexcept
{
    // A NULL interrogation: ARQ-required (KD4/KB4 = 1), traffic-type binary (KD3/KB3 = 0), and
    // KD2/KD1 (KB2/KB1) set OPPOSITE the first upcoming block (A.5.7.3 p.164 / A.5.7.4 p.177).
    if (mProtocol == Ale2GArqProtocol::dtm)
    {
        return ale_build_dtm_null_word(Ale2GDtmControl{true, false, message, sequence});
    }

    return ale_build_dbm_null_word(Ale2GDbmControl{true, false, message, sequence});
}

Ale2GArqTransaction::ArqBits Ale2GArqTransaction::parse_arq(std::uint32_t arq_word) const noexcept
{
    if (mProtocol == Ale2GArqProtocol::dtm)
    {
        const Ale2GDtmArq arq = ale_dtm_arq_of_word(arq_word);
        return ArqBits{arq.nak, arq.pause, arq.message, arq.sequence};
    }

    const Ale2GDbmArq arq = ale_dbm_arq_of_word(arq_word);
    return ArqBits{arq.nak, arq.pause, arq.message, arq.sequence};
}

Ale2GArqTransaction::ArqBits Ale2GArqTransaction::block_bits(std::uint32_t cmd_word) const noexcept
{
    // A data-block word's KD2/KD1 (KB2/KB1) are its message/sequence bits.
    if (mProtocol == Ale2GArqProtocol::dtm)
    {
        const Ale2GDtmControl control = ale_dtm_word_control(cmd_word);
        return ArqBits{false, false, control.message, control.sequence};
    }

    const Ale2GDbmControl control = ale_dbm_word_control(cmd_word);
    return ArqBits{false, false, control.message, control.sequence};
}

Ale2GArqEvent Ale2GArqTransaction::begin_send(std::size_t block_count, bool interrogate) noexcept
{
    if (!mConfigured || (block_count == 0U) || (mState != Ale2GArqState::idle))
    {
        return Ale2GArqEvent{Ale2GArqAction::abort, 0U, 0U};
    }

    mBlockCount = block_count;
    mBlocksAcked = 0U;
    mTries = 0U;
    mSequenceBit = false;
    mMessageBit = false;

    if (interrogate)
    {
        mState = Ale2GArqState::interrogating;
        // KD2/KD1 opposite the first block (which is message=false, sequence=false).
        return Ale2GArqEvent{Ale2GArqAction::transmit_null, build_null(true, true), 0U};
    }

    mState = Ale2GArqState::awaiting_ack;
    return Ale2GArqEvent{Ale2GArqAction::transmit_block, 0U, 0U};
}

Ale2GArqEvent Ale2GArqTransaction::resend_or_abort() noexcept
{
    ++mTries;

    if (mTries >= mMaxTries)
    {
        mState = Ale2GArqState::aborted;
        return Ale2GArqEvent{Ale2GArqAction::abort, 0U, mTries};
    }

    // An EXACT duplicate: same block, same sequence bit (A.5.7.3 p.164 / A.5.7.4 p.177).
    return Ale2GArqEvent{Ale2GArqAction::transmit_block, 0U, mTries};
}

Ale2GArqEvent Ale2GArqTransaction::on_arq_word(std::uint32_t arq_word) noexcept
{
    const ArqBits arq = parse_arq(arq_word);

    switch (mState)
    {
    case Ale2GArqState::interrogating:
        // Interrogation reply: KD4/KB4 = 1 (arq.nak bit) means affirmative participation.
        if (arq.nak)
        {
            mState = Ale2GArqState::awaiting_ack;
            return Ale2GArqEvent{Ale2GArqAction::transmit_block, 0U, 0U};
        }

        mState = Ale2GArqState::aborted; // the peer declined / is not capable
        return Ale2GArqEvent{Ale2GArqAction::abort, 0U, 0U};

    case Ale2GArqState::awaiting_ack:
        // The ARQ must echo the OUTSTANDING block's message/sequence bits (KD2/KD1, KB2/KB1) to
        // apply to it (A.5.7.3 p.173 / A.5.7.4 p.185). A word that echoes different bits is a
        // stale or foreign ARQ - ignore it (no state change), do not mistake it for this block's
        // ACK/NAK.
        if ((arq.sequence != mSequenceBit) || (arq.message != mMessageBit))
        {
            return Ale2GArqEvent{Ale2GArqAction::none, 0U, mTries};
        }

        if (arq.pause)
        {
            mState = Ale2GArqState::paused;
            return Ale2GArqEvent{Ale2GArqAction::wait, 0U, mTries};
        }

        if (arq.nak)
        {
            return resend_or_abort();
        }

        // ACK: this block is done.
        ++mBlocksAcked;
        mTries = 0U;

        if (mBlocksAcked >= mBlockCount)
        {
            mState = Ale2GArqState::complete;
            return Ale2GArqEvent{Ale2GArqAction::done, 0U, 0U};
        }

        mSequenceBit = !mSequenceBit; // alternate for the next distinct block
        return Ale2GArqEvent{Ale2GArqAction::transmit_block, 0U, 0U};

    case Ale2GArqState::paused:
        if (!arq.pause)
        {
            mState = Ale2GArqState::awaiting_ack; // resume: re-send the current block
            return Ale2GArqEvent{Ale2GArqAction::transmit_block, 0U, mTries};
        }

        return Ale2GArqEvent{Ale2GArqAction::wait, 0U, mTries};

    case Ale2GArqState::idle:
    case Ale2GArqState::complete:
    case Ale2GArqState::aborted:
        return Ale2GArqEvent{Ale2GArqAction::none, 0U, mTries};
    }

    return Ale2GArqEvent{Ale2GArqAction::none, 0U, mTries};
}

Ale2GArqEvent Ale2GArqTransaction::on_no_response() noexcept
{
    switch (mState)
    {
    case Ale2GArqState::awaiting_ack:
        return resend_or_abort();

    case Ale2GArqState::interrogating:
        // No reply to a capability interrogation: the peer is not DTM/DBM-capable.
        mState = Ale2GArqState::aborted;
        return Ale2GArqEvent{Ale2GArqAction::abort, 0U, mTries};

    case Ale2GArqState::paused:
    case Ale2GArqState::idle:
    case Ale2GArqState::complete:
    case Ale2GArqState::aborted:
        return Ale2GArqEvent{Ale2GArqAction::none, 0U, mTries};
    }

    return Ale2GArqEvent{Ale2GArqAction::none, 0U, mTries};
}

Ale2GArqEvent Ale2GArqTransaction::on_incoming_block(std::uint32_t cmd_word, bool crc_ok) noexcept
{
    // Receiver: ACK a good block, NAK a bad one, echoing the block's message/sequence bits.
    const ArqBits bits = block_bits(cmd_word);
    const std::uint32_t arq = build_arq(!crc_ok, false, bits.message, bits.sequence);
    return Ale2GArqEvent{Ale2GArqAction::transmit_arq, arq, 0U};
}

Ale2GArqEvent Ale2GArqTransaction::on_flow(bool pause) noexcept
{
    // Emit an ARQ flow-control word (pause to throttle a sender, resume to release it).
    return Ale2GArqEvent{Ale2GArqAction::transmit_arq, build_arq(false, pause, mMessageBit, mSequenceBit), 0U};
}

} // namespace modem::m141
