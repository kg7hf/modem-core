// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// Listen before transmit (A.5.4.7): the gate that says whether a call or a sound may go out.
#include "modem/m141/link/listen_gate.hpp"

#include <catch2/catch_test_macros.hpp>

#include <cstdint>

namespace
{

using ::modem::m141::Ale2GListenGate;
using ::modem::m141::Ale2GListenVerdict;
using ::modem::m141::ale_listen_ale_only_ms;
using ::modem::m141::ale_listen_general_ms;

// Feeds a quiet (or busy) channel one observation every 200 ms, the way a presence detector does.
void feed(Ale2GListenGate& gate, std::uint32_t from_ms, std::uint32_t to_ms, bool traffic) noexcept
{
    for (std::uint32_t now = from_ms; now <= to_ms; now += 200U)
    {
        gate.observe(now, traffic);
    }
}

} // namespace

TEST_CASE("The pause is 2 Trw on an ALE-only channel and at least 2 s elsewhere (A.5.4.7.1)", "[m141][listen]")
{
    CHECK(ale_listen_ale_only_ms == 784U); // Tdrw = 2 Trw, Table A-XV
    CHECK(ale_listen_general_ms == 2000U);

    Ale2GListenGate gate;
    gate.configure(100U);
    CHECK(gate.listen_ms() == ale_listen_ale_only_ms); // below 2 Trw is raised to it
    gate.configure(5000U);
    CHECK(gate.listen_ms() == 5000U);
}

TEST_CASE("A channel is clear only after it has been quiet for the whole pause", "[m141][listen]")
{
    Ale2GListenGate gate;
    gate.configure(ale_listen_general_ms);
    gate.channel_changed(10000U);

    // Nothing heard yet, but not for 2 s: keep listening.
    feed(gate, 10000U, 11800U, false);
    CHECK(gate.verdict(11800U) == Ale2GListenVerdict::listening);
    CHECK(gate.verdict(11999U) == Ale2GListenVerdict::listening);
    feed(gate, 12000U, 12000U, false);
    CHECK(gate.verdict(12000U) == Ale2GListenVerdict::clear);

    // An ALE-only channel needs only 784 ms.
    Ale2GListenGate ale_only;
    ale_only.configure(ale_listen_ale_only_ms);
    ale_only.channel_changed(10000U);
    feed(ale_only, 10000U, 10600U, false);
    CHECK(ale_only.verdict(10600U) == Ale2GListenVerdict::listening);
    feed(ale_only, 10800U, 10800U, false);
    CHECK(ale_only.verdict(10800U) == Ale2GListenVerdict::clear);
}

TEST_CASE("Traffic inside the pause means do not transmit, and the channel clears after a quiet pause", "[m141][listen]")
{
    Ale2GListenGate gate;
    gate.configure(ale_listen_general_ms);
    gate.channel_changed(0U);
    feed(gate, 0U, 1000U, false);
    gate.observe(1200U, true); // someone is on the channel
    CHECK(gate.verdict(1200U) == Ale2GListenVerdict::busy);
    feed(gate, 1400U, 3000U, false);
    CHECK(gate.verdict(3000U) == Ale2GListenVerdict::busy); // heard 1.8 s ago, inside the 2 s pause
    feed(gate, 3200U, 3200U, false);
    CHECK(gate.verdict(3200U) == Ale2GListenVerdict::clear); // 2 s since the last traffic
}

TEST_CASE("Time already spent listening on the channel counts (A.5.4.7.1)", "[m141][listen]")
{
    // A station parked on a quiet channel is clear the moment a transmission is wanted: no new wait.
    Ale2GListenGate gate;
    gate.configure(ale_listen_general_ms);
    gate.channel_changed(0U);
    feed(gate, 0U, 60000U, false);
    CHECK(gate.verdict(60000U) == Ale2GListenVerdict::clear);
}

TEST_CASE("A gap in the evidence is not a quiet channel", "[m141][listen]")
{
    Ale2GListenGate gate;
    gate.configure(ale_listen_general_ms);
    gate.channel_changed(0U);
    feed(gate, 0U, 1000U, false);
    // The detector goes quiet for 20 s (stalled, or the station was transmitting): nothing was heard
    // because nothing was listening.
    CHECK(gate.verdict(21000U) == Ale2GListenVerdict::listening);
    gate.observe(21000U, false);
    CHECK(gate.verdict(21000U) == Ale2GListenVerdict::listening); // the quiet period starts again here
    feed(gate, 21200U, 23000U, false);
    CHECK(gate.verdict(23000U) == Ale2GListenVerdict::clear);
}

TEST_CASE("A gate that has seen nothing never clears", "[m141][listen]")
{
    Ale2GListenGate gate;
    gate.configure(ale_listen_general_ms);
    CHECK(gate.verdict(0U) == Ale2GListenVerdict::listening);
    CHECK(gate.verdict(1000000U) == Ale2GListenVerdict::listening);
    // The first observation starts the quiet period; it does not backdate it.
    gate.observe(500U, false);
    CHECK(gate.verdict(2000U) == Ale2GListenVerdict::listening);
    gate.observe(2400U, false);
    CHECK(gate.verdict(2400U) == Ale2GListenVerdict::listening);
}

TEST_CASE("A new channel starts the listening over", "[m141][listen]")
{
    Ale2GListenGate gate;
    gate.configure(ale_listen_general_ms);
    gate.channel_changed(0U);
    feed(gate, 0U, 5000U, false);
    CHECK(gate.verdict(5000U) == Ale2GListenVerdict::clear);
    gate.channel_changed(5200U); // retuned: what was heard before says nothing about this channel
    gate.observe(5200U, false);
    CHECK(gate.verdict(5200U) == Ale2GListenVerdict::listening);
    // And traffic heard on the old channel does not follow it.
    Ale2GListenGate busy_before;
    busy_before.configure(ale_listen_general_ms);
    busy_before.channel_changed(0U);
    busy_before.observe(100U, true);
    CHECK(busy_before.verdict(100U) == Ale2GListenVerdict::busy);
    busy_before.channel_changed(300U);
    busy_before.observe(300U, false);
    CHECK(busy_before.verdict(300U) == Ale2GListenVerdict::listening);
}

TEST_CASE("The operator can override the pause and the lockout (A.5.4.7.3)", "[m141][listen]")
{
    Ale2GListenGate gate;
    gate.configure(ale_listen_general_ms);
    gate.channel_changed(0U);
    gate.observe(0U, true);
    CHECK(gate.verdict(0U) == Ale2GListenVerdict::busy);
    gate.set_override(true);
    CHECK(gate.override_active());
    CHECK(gate.verdict(0U) == Ale2GListenVerdict::clear);
    gate.set_override(false);
    CHECK(gate.verdict(0U) == Ale2GListenVerdict::busy);
}

TEST_CASE("The decision follows the 32-bit millisecond clock across its wrap", "[m141][listen]")
{
    Ale2GListenGate gate;
    gate.configure(ale_listen_general_ms);
    const std::uint32_t start = 0xFFFFFF00U; // 256 ms before the counter wraps
    gate.channel_changed(start);
    std::uint32_t now = start;

    for (int step = 0; step < 12; ++step)
    {
        gate.observe(now, false);
        now += 200U;
    }

    // 2.2 s have passed, across the wrap.
    CHECK(gate.verdict(now - 200U) == Ale2GListenVerdict::clear);
}
