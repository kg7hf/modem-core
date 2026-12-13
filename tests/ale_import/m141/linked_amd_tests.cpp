// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// Linked-AMD tests (V1-05): sending a message on an ESTABLISHED individual 2G
// link, without a second handshake and without inventing a delivery receipt.
//
// The two-peer workflow runs each leg through the real transmitter, receiver
// and frame assembler (encode -> render -> ale_receive -> reassemble), and -
// deliberately, because the facade's own PCM fixture stops short of it - BOTH
// stations are proven linked before any message moves. The policy cases (the
// single slot, cancellation, refusals, the alias identity) run at the real
// on-air word spacing through the assembler, which is the same reassembly the
// audio path feeds.

#include "modem/m141/link/link_station.hpp"
#include "modem/m141/modulation/tone_synth.hpp"
#include "modem/m141/orderwire/ale_orderwire.hpp"
#include "modem/m141/profiles/ale_2g_profile.hpp"
#include "modem/m141/rx/frame_assembler.hpp"
#include "modem/m141/rx/receiver.hpp"
#include "modem/m141/words/ale_frame.hpp"
#include <catch2/catch_test_macros.hpp>

#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <tuple>
#include <vector>

namespace modem_test
{

using ::modem::common::Result;
using ::modem::common::StatusCode;
using ::modem::m141::Ale2GFrame;
using ::modem::m141::Ale2GFrameAssembler;
using ::modem::m141::Ale2GFrameElement;
using ::modem::m141::Ale2GLinkAction;
using ::modem::m141::Ale2GLinkEvent;
using ::modem::m141::Ale2GLinkState;
using ::modem::m141::Ale2GLinkStation;
using ::modem::m141::Ale2GReceivedFrame;
using ::modem::m141::Ale2GReceivedWord;
using ::modem::m141::Ale2GReceiveReport;
using ::modem::m141::Ale2GWordType;
using ::modem::m141::ale_default_amplitude;
using ::modem::m141::ale_encode_frame;
using ::modem::m141::ale_receive;
using ::modem::m141::ale_render_symbols;
using ::modem::m141::ale_samples_per_symbol;
using ::modem::m141::ale_symbols_per_word;

namespace
{

// Run a built frame through the assembler at the real on-air word spacing.
[[nodiscard]] Ale2GReceivedFrame assemble(const Ale2GFrame& built) noexcept
{
    Ale2GFrameAssembler assembler{};
    std::size_t symbol = 100U;

    for (const std::uint32_t value : built.words())
    {
        Ale2GReceivedWord received{};
        received.word = value;
        received.symbol_index = symbol;
        symbol += ale_symbols_per_word;
        std::ignore = assembler.add(received);
    }

    std::ignore = assembler.flush();
    return assembler.completed();
}

// The long way round: render to 48 kHz audio, demodulate, reassemble.
[[nodiscard]] Ale2GReceivedFrame transmit_and_receive(const Ale2GFrame& built) noexcept
{
    std::vector<std::uint8_t> symbols(built.symbol_count(), 0U);

    if (!ale_encode_frame(built, symbols).has_value())
    {
        return Ale2GReceivedFrame{};
    }

    constexpr std::size_t lead = 4U * ale_samples_per_symbol;
    std::vector<float> audio(lead + (symbols.size() * ale_samples_per_symbol) + lead, 0.0F);
    const std::span<float> body{audio.data() + lead, symbols.size() * ale_samples_per_symbol};

    if (!ale_render_symbols(symbols, ale_default_amplitude, body).has_value())
    {
        return Ale2GReceivedFrame{};
    }

    std::vector<Ale2GReceivedWord> words(256U);
    const Result<Ale2GReceiveReport> report = ale_receive(audio, words);

    if (!report.has_value())
    {
        return Ale2GReceivedFrame{};
    }

    Ale2GFrameAssembler assembler{};

    for (std::size_t index = 0U; index < report.value().words_written; ++index)
    {
        std::ignore = assembler.add(words[index]);
    }

    std::ignore = assembler.flush();
    return assembler.completed();
}

// The message text a received frame carries: its CMD element, continuations
// already folded in, characters UNCHANGED (padding included).
[[nodiscard]] std::string received_message(const Ale2GReceivedFrame& frame)
{
    for (const Ale2GFrameElement& element : frame.view())
    {
        if (element.type == Ale2GWordType::cmd)
        {
            return std::string{element.view()};
        }
    }

    return {};
}

// Link alpha to bravo with the three-leg handshake, every leg through
// `carry` (word-level assemble or the full audio path). Returns true only
// when BOTH stations report linked - the boundary the facade fixture skips.
template <typename Carry> [[nodiscard]] bool link_pair(Ale2GLinkStation& alpha, Ale2GLinkStation& bravo, std::string_view bravo_address, Carry&& carry)
{
    const Result<Ale2GLinkEvent> call = alpha.begin_call(bravo_address, 0U);

    if (!call.has_value() || (call.value().action != Ale2GLinkAction::transmit))
    {
        return false;
    }

    const Ale2GReceivedFrame call_frame = carry(alpha.outgoing());

    if (alpha.on_transmit_complete(2000U).action != Ale2GLinkAction::none)
    {
        return false;
    }

    if (bravo.on_frame(call_frame, 2000U).action != Ale2GLinkAction::transmit)
    {
        return false;
    }

    const Ale2GReceivedFrame response_frame = carry(bravo.outgoing());

    if (bravo.on_transmit_complete(3000U).action != Ale2GLinkAction::none)
    {
        return false;
    }

    if (alpha.on_frame(response_frame, 3000U).action != Ale2GLinkAction::transmit)
    {
        return false;
    }

    const Ale2GReceivedFrame ack_frame = carry(alpha.outgoing());

    if (alpha.on_transmit_complete(4000U).action != Ale2GLinkAction::linked)
    {
        return false;
    }

    if (bravo.on_frame(ack_frame, 4000U).action != Ale2GLinkAction::linked)
    {
        return false;
    }

    return alpha.is_linked() && bravo.is_linked();
}

} // namespace

TEST_CASE("two stations link once over the real codec and exchange messages both directions")
{
    Ale2GLinkStation alpha{};
    Ale2GLinkStation bravo{};
    REQUIRE(alpha.configure("KG7HF").is_ok());
    REQUIRE(bravo.configure("BRAVO").is_ok());
    // EVERY leg through the real transmitter and receiver, and BOTH peers
    // proven linked before any message moves.
    REQUIRE(link_pair(alpha, bravo, "BRAVO", [](const Ale2GFrame& frame) { return transmit_and_receive(frame); }));

    // Alpha -> bravo: "HELLO PAUL" is 10 characters, so the message section
    // pads to twelve with TWO AMD SPACES - and the receiver must hand over
    // exactly that, the padding preserved, nothing repaired.
    const Result<Ale2GLinkEvent> first = alpha.send_linked_message("HELLO PAUL");
    REQUIRE(first.has_value());
    CHECK(first.value().action == Ale2GLinkAction::transmit);
    CHECK(alpha.linked_message_pending());
    CHECK(alpha.is_linked());
    const Ale2GReceivedFrame first_frame = transmit_and_receive(alpha.outgoing());
    CHECK(alpha.on_transmit_complete(5000U).action == Ale2GLinkAction::message_sent);
    CHECK_FALSE(alpha.linked_message_pending());
    CHECK(alpha.is_linked()); // transmitted, still linked, no new handshake

    CHECK(bravo.on_frame(first_frame, 5000U).action == Ale2GLinkAction::none);
    CHECK(bravo.is_linked()); // an incoming message never disturbs the link
    CHECK(first_frame.has_message);
    CHECK(received_message(first_frame) == "HELLO PAUL  ");

    // Bravo -> alpha, then a SECOND message the same way: successive
    // messages, one handshake total.
    const Result<Ale2GLinkEvent> back = bravo.send_linked_message("QSL 59");
    REQUIRE(back.has_value());
    const Ale2GReceivedFrame back_frame = transmit_and_receive(bravo.outgoing());
    CHECK(bravo.on_transmit_complete(6000U).action == Ale2GLinkAction::message_sent);
    CHECK(alpha.on_frame(back_frame, 6000U).action == Ale2GLinkAction::none);
    CHECK(alpha.is_linked());
    CHECK(received_message(back_frame) == "QSL 59");

    const Result<Ale2GLinkEvent> second = alpha.send_linked_message("73");
    REQUIRE(second.has_value());
    const Ale2GReceivedFrame second_frame = transmit_and_receive(alpha.outgoing());
    CHECK(alpha.on_transmit_complete(7000U).action == Ale2GLinkAction::message_sent);
    CHECK(bravo.on_frame(second_frame, 7000U).action == Ale2GLinkAction::none);
    CHECK(received_message(second_frame) == "73 ");
    CHECK(alpha.is_linked());
    CHECK(bravo.is_linked());

    // And the link still terminates correctly afterwards (A.5.5.3.5).
    const Result<Ale2GLinkEvent> term = alpha.terminate_link();
    REQUIRE(term.has_value());
    CHECK(term.value().action == Ale2GLinkAction::transmit);
    const Ale2GReceivedFrame term_frame = transmit_and_receive(alpha.outgoing());
    std::ignore = alpha.on_transmit_complete(8000U);
    CHECK(alpha.state() == Ale2GLinkState::idle);
    std::ignore = bravo.on_frame(term_frame, 8000U);
    CHECK(bravo.state() == Ale2GLinkState::idle);
}

TEST_CASE("the single slot refuses a second submission and changes nothing")
{
    Ale2GLinkStation alpha{};
    Ale2GLinkStation bravo{};
    REQUIRE(alpha.configure("KG7HF").is_ok());
    REQUIRE(bravo.configure("BRAVO").is_ok());
    REQUIRE(link_pair(alpha, bravo, "BRAVO", [](const Ale2GFrame& frame) { return assemble(frame); }));

    REQUIRE(alpha.send_linked_message("FIRST").has_value());
    const std::vector<std::uint32_t> pending{alpha.outgoing().words().begin(), alpha.outgoing().words().end()};

    // Depth one: the second submission is refused as busy and outgoing() is
    // untouched - the pending frame is bit-identical afterwards.
    const Result<Ale2GLinkEvent> refused = alpha.send_linked_message("SECOND");
    REQUIRE_FALSE(refused.has_value());
    CHECK(refused.error().code == StatusCode::busy);
    const std::vector<std::uint32_t> still{alpha.outgoing().words().begin(), alpha.outgoing().words().end()};
    CHECK(still == pending);
    CHECK(alpha.linked_message_pending());

    // Terminating with a message pending is refused too - cancel first.
    const Result<Ale2GLinkEvent> early_term = alpha.terminate_link();
    REQUIRE_FALSE(early_term.has_value());
    CHECK(early_term.error().code == StatusCode::busy);

    // Cancellation withdraws the pending message cleanly: still linked, and a
    // LATE completion cannot report cancelled work as sent.
    REQUIRE(alpha.cancel_linked_message().is_ok());
    CHECK_FALSE(alpha.linked_message_pending());
    CHECK(alpha.is_linked());
    CHECK(alpha.on_transmit_complete(9000U).action == Ale2GLinkAction::none);
    CHECK_FALSE(alpha.cancel_linked_message().is_ok()); // nothing pending any more

    // And the slot is free again for a real message.
    REQUIRE(alpha.send_linked_message("AGAIN").has_value());
    CHECK(alpha.on_transmit_complete(9500U).action == Ale2GLinkAction::message_sent);
}

TEST_CASE("invalid AMD text is refused before anything is touched")
{
    Ale2GLinkStation alpha{};
    Ale2GLinkStation bravo{};
    REQUIRE(alpha.configure("KG7HF").is_ok());
    REQUIRE(bravo.configure("BRAVO").is_ok());
    REQUIRE(link_pair(alpha, bravo, "BRAVO", [](const Ale2GFrame& frame) { return assemble(frame); }));
    const std::vector<std::uint32_t> before{alpha.outgoing().words().begin(), alpha.outgoing().words().end()};

    // Lowercase is not in the A.5.7.2.3 ASCII-64 subset; 91 characters is
    // past the AMD length limit. Both are refused with nothing pending and
    // outgoing() untouched.
    for (const std::string& text : {std::string{"hello"}, std::string(91U, 'A')})
    {
        const Result<Ale2GLinkEvent> refused = alpha.send_linked_message(text);
        REQUIRE_FALSE(refused.has_value());
        CHECK(refused.error().code == StatusCode::invalid_argument);
        CHECK_FALSE(alpha.linked_message_pending());
    }

    const std::vector<std::uint32_t> after{alpha.outgoing().words().begin(), alpha.outgoing().words().end()};
    CHECK(after == before);

    // And without a link there is nothing to send on.
    Ale2GLinkStation idle{};
    REQUIRE(idle.configure("NOBODY").is_ok());
    CHECK_FALSE(idle.send_linked_message("HELLO").has_value());
}

TEST_CASE("the peer terminating the link kills a pending message")
{
    Ale2GLinkStation alpha{};
    Ale2GLinkStation bravo{};
    REQUIRE(alpha.configure("KG7HF").is_ok());
    REQUIRE(bravo.configure("BRAVO").is_ok());
    REQUIRE(link_pair(alpha, bravo, "BRAVO", [](const Ale2GFrame& frame) { return assemble(frame); }));

    REQUIRE(alpha.send_linked_message("PENDING").has_value());
    REQUIRE(bravo.terminate_link().has_value());
    const Ale2GReceivedFrame termination = assemble(bravo.outgoing());
    std::ignore = bravo.on_transmit_complete(5000U);

    // The peer's TWAS ends the link; the pending message dies with it and a
    // late completion reports nothing - never message_sent for dead work.
    std::ignore = alpha.on_frame(termination, 5000U);
    CHECK(alpha.state() == Ale2GLinkState::idle);
    CHECK_FALSE(alpha.linked_message_pending());
    CHECK(alpha.on_transmit_complete(5100U).action == Ale2GLinkAction::none);
}

TEST_CASE("an abandoned one-to-many call cannot block a later individual linked message")
{
    // Review P2: begin a net call, abandon it, then accept an ordinary inbound
    // individual handshake - the stale one-to-many exchange kind must retire
    // with the exchange it belonged to, or the linked message is wrongly
    // refused as an unsupported variant.
    Ale2GLinkStation alpha{};
    Ale2GLinkStation charlie{};
    REQUIRE(alpha.configure("KG7HF").is_ok());
    REQUIRE(charlie.configure("CHARL").is_ok());
    REQUIRE(alpha.begin_net_call("NET1", 3U, 0U).has_value());
    alpha.release(); // the abandoned caller returns to idle

    // Charlie now calls ALPHA; alpha completes the handshake as the RESPONDER.
    REQUIRE(charlie.begin_call("KG7HF", 0U).has_value());
    const Ale2GReceivedFrame call_frame = assemble(charlie.outgoing());
    std::ignore = charlie.on_transmit_complete(2000U);
    REQUIRE(alpha.on_frame(call_frame, 2000U).action == Ale2GLinkAction::transmit);
    const Ale2GReceivedFrame response_frame = assemble(alpha.outgoing());
    std::ignore = alpha.on_transmit_complete(3000U);
    REQUIRE(charlie.on_frame(response_frame, 3000U).action == Ale2GLinkAction::transmit);
    const Ale2GReceivedFrame ack_frame = assemble(charlie.outgoing());
    REQUIRE(charlie.on_transmit_complete(4000U).action == Ale2GLinkAction::linked);
    REQUIRE(alpha.on_frame(ack_frame, 4000U).action == Ale2GLinkAction::linked);
    REQUIRE(alpha.is_linked());
    REQUIRE(charlie.is_linked());

    // The ordinary individual link supports the linked message in BOTH roles.
    REQUIRE(alpha.send_linked_message("CLEAR").has_value());
    CHECK(alpha.on_transmit_complete(5000U).action == Ale2GLinkAction::message_sent);
    REQUIRE(charlie.send_linked_message("ALSO").has_value());
    CHECK(charlie.on_transmit_complete(5100U).action == Ale2GLinkAction::message_sent);
}

TEST_CASE("a responder linked on an alias signs its messages as that identity")
{
    Ale2GLinkStation alpha{};
    Ale2GLinkStation bravo{};
    REQUIRE(alpha.configure("KG7HF").is_ok());
    REQUIRE(bravo.configure("BRAVO").is_ok());
    REQUIRE(bravo.add_self_address("AL2").is_ok());
    // Alpha dials the ALIAS; bravo answers as the address that was called.
    REQUIRE(link_pair(alpha, bravo, "AL2", [](const Ale2GFrame& frame) { return assemble(frame); }));
    CHECK(alpha.peer() == std::string_view{"AL2"});

    // Bravo's linked message must identify as the NEGOTIATED identity - the
    // alias the peer linked to - or alpha's strict peer match would drop it.
    REQUIRE(bravo.send_linked_message("VIA ALIAS").has_value());
    const Ale2GReceivedFrame frame = assemble(bravo.outgoing());
    CHECK(bravo.on_transmit_complete(5000U).action == Ale2GLinkAction::message_sent);
    REQUIRE(frame.origin() != nullptr);
    CHECK(frame.origin()->view() == "AL2");
    CHECK(alpha.on_frame(frame, 5000U).action == Ale2GLinkAction::none);
    CHECK(alpha.is_linked()); // accepted from the peer it actually linked to
    CHECK(received_message(frame) == "VIA ALIAS");
}

} // namespace modem_test
