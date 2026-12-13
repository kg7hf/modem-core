// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#include "modem/m141/link/link_station.hpp"
#include "modem/m141/orderwire/ale_lqa.hpp"
#include "modem/m141/rx/frame_assembler.hpp"

#include <catch2/catch_test_macros.hpp>

#include <cstddef>
#include <cstdint>
#include <string_view>

namespace
{
using namespace modem::m141;

[[nodiscard]] Ale2GReceivedFrame assemble(const Ale2GFrame& frame, bool lose_destination_tail = false)
{
    Ale2GFrameAssembler assembler{};
    std::size_t symbol = 0U;
    bool message_section = false;
    for (const auto word : frame.words())
    {
        Ale2GReceivedWord received{};
        received.word = word;
        received.symbol_index = symbol;
        symbol += ale_symbols_per_word;
        const auto type = ale_word_type(word);
        message_section = message_section || type == Ale2GWordType::cmd;
        // Drop the last word of both repeated five-character destinations,
        // retaining the actual symbol positions and the peer's message section.
        if (!lose_destination_tail || message_section || type != Ale2GWordType::data)
        {
            REQUIRE_FALSE(assembler.add(received));
        }
    }
    REQUIRE(assembler.flush());
    return assembler.completed();
}

// Drive all three real word frames, recording completion separately from receipt.
void link_pair(Ale2GLinkStation& caller, Ale2GLinkStation& responder, std::uint32_t now_ms)
{
    const auto call = caller.begin_call(responder.own_address(), now_ms);
    REQUIRE(call.has_value());
    REQUIRE(call.value().action == Ale2GLinkAction::transmit);
    const auto received_call = assemble(caller.outgoing());
    CHECK(caller.on_transmit_complete(++now_ms).action == Ale2GLinkAction::none);
    REQUIRE(caller.state() == Ale2GLinkState::awaiting_response);

    REQUIRE(responder.on_frame(received_call, ++now_ms).action == Ale2GLinkAction::transmit);
    const auto received_response = assemble(responder.outgoing());
    CHECK(responder.on_transmit_complete(++now_ms).action == Ale2GLinkAction::none);
    REQUIRE(responder.state() == Ale2GLinkState::awaiting_ack);

    REQUIRE(caller.on_frame(received_response, ++now_ms).action == Ale2GLinkAction::transmit);
    const auto received_ack = assemble(caller.outgoing());
    CHECK(caller.on_transmit_complete(++now_ms).action == Ale2GLinkAction::linked);
    CHECK(responder.on_frame(received_ack, ++now_ms).action == Ale2GLinkAction::linked);
    REQUIRE(caller.is_linked());
    REQUIRE(responder.is_linked());
}
} // namespace

TEST_CASE("Cancelled ALE termination cannot retire the next call", "[m141][link-lifecycle]")
{
    Ale2GLinkStation caller{};
    Ale2GLinkStation peer{};
    REQUIRE(caller.configure("ALPHA").is_ok());
    REQUIRE(peer.configure("BRAVO").is_ok());
    link_pair(caller, peer, 0U);
    REQUIRE(caller.terminate_link().has_value());
    REQUIRE(caller.is_linked());

    SECTION("Local release after output cancellation")
    {
        // The adapter has drained or failed to start the termination; there is
        // no completion to consume. Local release must retire its pending intent.
        caller.release();
    }
    SECTION("Reconfiguration clears all exchange state")
    {
        REQUIRE(caller.configure("ALPHA").is_ok());
    }
    REQUIRE(caller.state() == Ale2GLinkState::idle);
    CHECK(caller.peer().empty());
    CHECK(caller.outgoing().words().empty());

    Ale2GLinkStation next_peer{};
    REQUIRE(next_peer.configure("CHARLIE").is_ok());
    // Before the fix this call's completion incorrectly consumed the cancelled
    // termination and returned to idle instead of awaiting the new response.
    link_pair(caller, next_peer, 1'000U);
}

TEST_CASE("Completed ALE termination releases only its own exchange", "[m141][link-lifecycle]")
{
    Ale2GLinkStation caller{};
    Ale2GLinkStation peer{};
    REQUIRE(caller.configure("ALPHA").is_ok());
    REQUIRE(peer.configure("BRAVO").is_ok());
    link_pair(caller, peer, 0U);
    const auto termination = caller.terminate_link();
    REQUIRE(termination.has_value());
    REQUIRE(termination.value().action == Ale2GLinkAction::transmit);
    REQUIRE(caller.is_linked());
    const auto received = assemble(caller.outgoing());
    CHECK_FALSE(received.invites_response);
    CHECK(peer.on_frame(received, 100U).action == Ale2GLinkAction::none);
    CHECK(peer.state() == Ale2GLinkState::idle);
    CHECK(caller.on_transmit_complete(100U).action == Ale2GLinkAction::none);
    REQUIRE(caller.state() == Ale2GLinkState::idle);
    link_pair(caller, peer, 1'000U);
}

TEST_CASE("Accepted ALE responses answer bilateral LQA after destination word loss", "[m141][link-lifecycle]")
{
    bool lose_destination_tail = false;
    SECTION("The full destination is received") {}
    SECTION("The final destination word is lost from both leading copies")
    {
        lose_destination_tail = true;
    }
    CAPTURE(lose_destination_tail);

    Ale2GLinkStation caller{};
    Ale2GLinkStation peer{};
    REQUIRE(caller.configure("KG7HF").is_ok());
    REQUIRE(peer.configure("BRAVO").is_ok());
    Ale2GLqaReport caller_report{.report_requested = true, .ber = 3U, .sinad = 12U, .multipath = 1U};
    const Ale2GLqaReport peer_report{.report_requested = true, .ber = 7U, .sinad = 19U, .multipath = 2U};
    caller.set_lqa_report(caller_report);
    peer.set_lqa_report(peer_report);
    REQUIRE(caller.begin_call("BRAVO", 0U).has_value());
    const auto call = assemble(caller.outgoing());
    REQUIRE(caller.on_transmit_complete(100U).action == Ale2GLinkAction::none);
    REQUIRE(peer.on_frame(call, 200U).action == Ale2GLinkAction::transmit);
    const auto response = assemble(peer.outgoing(), lose_destination_tail);
    REQUIRE(response.destination() != nullptr);
    CHECK(response.destination()->view() == (lose_destination_tail ? "KG7" : "KG7HF"));
    REQUIRE(peer.on_transmit_complete(300U).action == Ale2GLinkAction::none);

    // The caller answers the peer's independent request without asking again.
    caller_report.report_requested = false;
    caller.set_lqa_report(caller_report);
    REQUIRE(caller.on_frame(response, 400U).action == Ale2GLinkAction::transmit);
    REQUIRE(caller.has_peer_lqa_report());
    CHECK(caller.peer_lqa_report().ber == peer_report.ber);
    CHECK(caller.peer_lqa_report().sinad == peer_report.sinad);
    CHECK(caller.peer_lqa_report().multipath == peer_report.multipath);
    const auto acknowledgment = assemble(caller.outgoing());
    REQUIRE(acknowledgment.has_message);
    CHECK_FALSE(caller.lqa_report_owed());
    REQUIRE(peer.on_frame(acknowledgment, 500U).action == Ale2GLinkAction::linked);
    REQUIRE(peer.has_peer_lqa_report());
    CHECK(peer.peer_lqa_report().ber == caller_report.ber);
    CHECK(peer.peer_lqa_report().sinad == caller_report.sinad);
    CHECK(peer.peer_lqa_report().multipath == caller_report.multipath);
    CHECK_FALSE(peer.peer_lqa_report().report_requested);
    CHECK(caller.on_transmit_complete(600U).action == Ale2GLinkAction::linked);
}

TEST_CASE("Shortened ALE LQA addresses do not bypass handshake admission", "[m141][link-lifecycle]")
{
    Ale2GLinkStation caller{};
    REQUIRE(caller.configure("KG7HF").is_ok());
    REQUIRE(caller.begin_call("BRAVO", 0U).has_value());
    REQUIRE(caller.on_transmit_complete(100U).action == Ale2GLinkAction::none);
    std::string_view destination = "KG7";
    std::string_view origin = "BRAVO";
    auto conclusion = Ale2GWordType::tis;
    auto expected_action = Ale2GLinkAction::none;
    auto expected_state = Ale2GLinkState::awaiting_response;
    SECTION("An initial call needs the full destination")
    {
        caller.release();
        expected_state = Ale2GLinkState::idle;
    }
    SECTION("A different station is not the current peer")
    {
        origin = "OTHER";
    }
    SECTION("An unrelated address prefix is not ours")
    {
        destination = "KG8";
    }
    SECTION("A partial word is not recovered as a lost final word")
    {
        destination = "KG7H";
    }
    SECTION("The peer must invite the acknowledgment")
    {
        conclusion = Ale2GWordType::twas;
        expected_action = Ale2GLinkAction::aborted;
        expected_state = Ale2GLinkState::idle;
    }
    const Ale2GLqaReport report{.report_requested = true};
    CAPTURE(destination, origin, conclusion);
    Ale2GFrame response{};
    REQUIRE(ale_build_reply(response, destination, origin, conclusion, ale_build_lqa_word(report)).is_ok());
    const auto event = caller.on_frame(assemble(response), 200U);
    CHECK(event.action == expected_action);
    CHECK(caller.state() == expected_state);
}
