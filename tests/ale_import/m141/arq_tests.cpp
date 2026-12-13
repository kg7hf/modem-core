// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// DTM/DBM ARQ transaction tests (A.5.7.3/.4): state-transition transcripts for the pure ARQ state
// object - the sender's block/ACK/NAK/duplicate/interrogation/flow flow and the receiver's
// ACK/NAK answer. No peer, no audio; each event's (state, action, control-word bits, tries) is
// asserted deterministically.

#include "modem/m141/orderwire/ale_arq.hpp"
#include "modem/m141/orderwire/ale_dbm.hpp"
#include "modem/m141/orderwire/ale_orderwire.hpp"
#include "tests/ale_import/m141/ale_2g_test_support.hpp"

#include <cstdint>

namespace modem_test
{

using ::modem::m141::Ale2GArqAction;
using ::modem::m141::Ale2GArqEvent;
using ::modem::m141::Ale2GArqProtocol;
using ::modem::m141::Ale2GArqState;
using ::modem::m141::Ale2GArqTransaction;
using ::modem::m141::Ale2GDbmArq;
using ::modem::m141::Ale2GDbmControl;
using ::modem::m141::Ale2GDtmArq;
using ::modem::m141::Ale2GDtmControl;
using ::modem::m141::ale_build_dbm_arq_word;
using ::modem::m141::ale_build_dbm_word;
using ::modem::m141::ale_build_dtm_arq_word;
using ::modem::m141::ale_build_dtm_word;
using ::modem::m141::ale_dbm_arq_of_word;
using ::modem::m141::ale_dtm_arq_of_word;
using ::modem::m141::ale_is_dbm_arq_word;
using ::modem::m141::ale_is_dtm_null_word;

namespace
{

using namespace modem::m141;

// A DTM ARQ word with the given ACK/NAK, pause, and echoed message/sequence bits.
[[nodiscard]] std::uint32_t dtm_arq(bool nak, bool pause = false, bool message = false, bool sequence = false) noexcept
{
    return ale_build_dtm_arq_word(Ale2GDtmArq{nak, pause, message, sequence});
}

void test_arq_sender_happy_path() noexcept
{
    Ale2GArqTransaction arq{};
    CHECK(arq.configure(Ale2GArqProtocol::dtm).is_ok());

    // Two blocks, no interrogation: send block 1 (sequence 0).
    Ale2GArqEvent event = arq.begin_send(2U, false);
    CHECK(event.action == Ale2GArqAction::transmit_block);
    CHECK(arq.state() == Ale2GArqState::awaiting_ack);
    CHECK(arq.sequence() == false);

    // ACK (echoing block 1's bits) -> send block 2 with the sequence bit flipped (A.5.7.3 p.173).
    event = arq.on_arq_word(dtm_arq(false, false, arq.message(), arq.sequence()));
    CHECK(event.action == Ale2GArqAction::transmit_block);
    CHECK(arq.sequence() == true);
    CHECK(arq.tries() == 0U);

    // ACK the last block (now echoing sequence 1) -> done.
    event = arq.on_arq_word(dtm_arq(false, false, arq.message(), arq.sequence()));
    CHECK(event.action == Ale2GArqAction::done);
    CHECK(arq.state() == Ale2GArqState::complete);
}

void test_arq_sender_nak_duplicate() noexcept
{
    Ale2GArqTransaction arq{};
    CHECK(arq.configure(Ale2GArqProtocol::dtm).is_ok());

    Ale2GArqEvent event = arq.begin_send(1U, false);
    CHECK(event.action == Ale2GArqAction::transmit_block);
    const bool seq_before = arq.sequence();

    // NAK -> resend an EXACT duplicate: same block, SAME sequence bit, tries incremented.
    event = arq.on_arq_word(dtm_arq(true));
    CHECK(event.action == Ale2GArqAction::transmit_block);
    CHECK(event.tries == 1U);
    CHECK(arq.sequence() == seq_before); // a duplicate does not alternate

    // A no-response timeout is treated the same way.
    event = arq.on_no_response();
    CHECK(event.action == Ale2GArqAction::transmit_block);
    CHECK(event.tries == 2U);

    // Finally ACK -> done.
    event = arq.on_arq_word(dtm_arq(false));
    CHECK(event.action == Ale2GArqAction::done);
}

void test_arq_sender_max_tries_abort() noexcept
{
    Ale2GArqTransaction arq{};
    CHECK(arq.configure(Ale2GArqProtocol::dtm, 3U).is_ok()); // abort on the 3rd try

    Ale2GArqEvent event = arq.begin_send(1U, false);
    CHECK(event.action == Ale2GArqAction::transmit_block);

    event = arq.on_arq_word(dtm_arq(true)); // try 1
    CHECK(event.action == Ale2GArqAction::transmit_block);
    event = arq.on_arq_word(dtm_arq(true)); // try 2
    CHECK(event.action == Ale2GArqAction::transmit_block);
    event = arq.on_arq_word(dtm_arq(true)); // try 3 -> exhausted
    CHECK(event.action == Ale2GArqAction::abort);
    CHECK(arq.state() == Ale2GArqState::aborted);
}

void test_arq_interrogation() noexcept
{
    Ale2GArqTransaction arq{};
    CHECK(arq.configure(Ale2GArqProtocol::dtm).is_ok());

    // Interrogate first: a NULL word (DC=0).
    Ale2GArqEvent event = arq.begin_send(1U, true);
    CHECK(event.action == Ale2GArqAction::transmit_null);
    CHECK(ale_is_dtm_null_word(event.control_word));
    CHECK(arq.state() == Ale2GArqState::interrogating);

    // Affirmative participation (KD4 = 1, carried in the nak field) -> send the first block.
    event = arq.on_arq_word(dtm_arq(true));
    CHECK(event.action == Ale2GArqAction::transmit_block);
    CHECK(arq.state() == Ale2GArqState::awaiting_ack);

    // A declining peer aborts.
    Ale2GArqTransaction declined{};
    CHECK(declined.configure(Ale2GArqProtocol::dtm).is_ok());
    CHECK(declined.begin_send(1U, true).action == Ale2GArqAction::transmit_null);
    CHECK(declined.on_arq_word(dtm_arq(false)).action == Ale2GArqAction::abort);

    // No reply to the interrogation also aborts (peer not DTM-capable).
    Ale2GArqTransaction silent{};
    CHECK(silent.configure(Ale2GArqProtocol::dtm).is_ok());
    CHECK(silent.begin_send(1U, true).action == Ale2GArqAction::transmit_null);
    CHECK(silent.on_no_response().action == Ale2GArqAction::abort);
}

void test_arq_flow_control() noexcept
{
    Ale2GArqTransaction arq{};
    CHECK(arq.configure(Ale2GArqProtocol::dtm).is_ok());
    CHECK(arq.begin_send(2U, false).action == Ale2GArqAction::transmit_block);

    // A pause ARQ -> wait (paused); a resume ARQ -> re-send the current block.
    Ale2GArqEvent event = arq.on_arq_word(dtm_arq(false, true));
    CHECK(event.action == Ale2GArqAction::wait);
    CHECK(arq.state() == Ale2GArqState::paused);

    event = arq.on_arq_word(dtm_arq(false, false));
    CHECK(event.action == Ale2GArqAction::transmit_block);
    CHECK(arq.state() == Ale2GArqState::awaiting_ack);

    // on_flow emits an ARQ word carrying the pause bit.
    const Ale2GArqEvent flow = arq.on_flow(true);
    CHECK(flow.action == Ale2GArqAction::transmit_arq);
    CHECK(ale_dtm_arq_of_word(flow.control_word).pause);
}

void test_arq_receiver_ack_nak() noexcept
{
    Ale2GArqTransaction arq{};
    CHECK(arq.configure(Ale2GArqProtocol::dtm).is_ok());

    // A data-block word carrying message=1, sequence=1.
    const std::uint32_t block = ale_build_dtm_word(Ale2GDtmControl{false, true, true, true}, 993U);

    // Good CRC -> ACK echoing the block's message/sequence bits.
    Ale2GArqEvent event = arq.on_incoming_block(block, true);
    CHECK(event.action == Ale2GArqAction::transmit_arq);
    Ale2GDtmArq ack = ale_dtm_arq_of_word(event.control_word);
    CHECK(!ack.nak);
    CHECK(ack.message && ack.sequence);

    // Bad CRC -> NAK, still echoing the bits.
    event = arq.on_incoming_block(block, false);
    Ale2GDtmArq nak = ale_dtm_arq_of_word(event.control_word);
    CHECK(nak.nak);
    CHECK(nak.message && nak.sequence);
}

void test_arq_stale_echo_ignored() noexcept
{
    // An ARQ that does not echo the OUTSTANDING block's message/sequence bits is stale/foreign and
    // must be ignored, not mistaken for this block's ACK (A.5.7.3 p.173).
    Ale2GArqTransaction arq{};
    CHECK(arq.configure(Ale2GArqProtocol::dtm).is_ok());
    CHECK(arq.begin_send(2U, false).action == Ale2GArqAction::transmit_block);
    CHECK(arq.sequence() == false); // block 1 is sequence 0, message 0

    // A foreign ARQ echoing sequence=1 (wrong) is ignored: still awaiting this block's ACK.
    Ale2GArqEvent event = arq.on_arq_word(dtm_arq(false, false, false, true));
    CHECK(event.action == Ale2GArqAction::none);
    CHECK(arq.state() == Ale2GArqState::awaiting_ack);

    // A wrong message bit is likewise ignored.
    event = arq.on_arq_word(dtm_arq(false, false, true, false));
    CHECK(event.action == Ale2GArqAction::none);
    CHECK(arq.state() == Ale2GArqState::awaiting_ack);

    // The correct echo (sequence=0, message=0) ACKs and advances to block 2.
    event = arq.on_arq_word(dtm_arq(false, false, false, false));
    CHECK(event.action == Ale2GArqAction::transmit_block);
    CHECK(arq.sequence() == true);
}

void test_arq_dbm_protocol() noexcept
{
    // The same flow works for DBM (its ARQ word is BC=1021 with 'b').
    Ale2GArqTransaction arq{};
    CHECK(arq.configure(Ale2GArqProtocol::dbm).is_ok());
    CHECK(arq.begin_send(1U, false).action == Ale2GArqAction::transmit_block);

    const std::uint32_t dbm_ack = ale_build_dbm_arq_word(Ale2GDbmArq{false, false, false, false});
    CHECK(ale_is_dbm_arq_word(dbm_ack));
    CHECK(arq.on_arq_word(dbm_ack).action == Ale2GArqAction::done);

    // Receiver side builds a DBM ARQ word.
    Ale2GArqTransaction rx{};
    CHECK(rx.configure(Ale2GArqProtocol::dbm).is_ok());
    const std::uint32_t block = ale_build_dbm_word(Ale2GDbmControl{false, false, true, false}, 700U);
    const Ale2GArqEvent event = rx.on_incoming_block(block, true);
    CHECK(event.action == Ale2GArqAction::transmit_arq);
    CHECK(ale_is_dbm_arq_word(event.control_word));
    CHECK(ale_dbm_arq_of_word(event.control_word).message); // echoed
}

} // namespace

void run_ale_2g_arq_tests() noexcept
{
    test_arq_sender_happy_path();
    test_arq_sender_nak_duplicate();
    test_arq_sender_max_tries_abort();
    test_arq_interrogation();
    test_arq_flow_control();
    test_arq_receiver_ack_nak();
    test_arq_stale_echo_ignored();
    test_arq_dbm_protocol();
}

} // namespace modem_test
