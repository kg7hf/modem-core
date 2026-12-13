// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// probe_health_window_tests - the four-second bad-probe window that releases a burst
// the receiver has lost (modem/m110a/probe_health_window.hpp). Ported to Catch2 from
// the streaming suite's probe-health group (the one-suite
// port that change carries); the group keeps its whole-receiver case.
// =============================================================================

#include "modem/m110a/probe_health_window.hpp"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cstddef>

TEST_CASE("a four-second window releases the fault the old reset-on-good counter missed")
{
    modem::m110a::ProbeHealthWindow health{};
    health.reset(48U); // 2400L: 200 frames in four seconds
    CHECK(health.window_frames() == 200U);

    // The counter can run to 49, then reset on one spurious good
    // probe, forever. A consecutive threshold of 250 never sees this fault.
    bool released = false;
    std::size_t longest_bad_run = 0U;
    std::size_t bad_run = 0U;

    for (std::size_t frame = 0U; frame < health.window_frames(); ++frame)
    {
        const bool bad = frame % 50U != 49U;
        bad_run = bad ? bad_run + 1U : 0U;
        longest_bad_run = std::max(longest_bad_run, bad_run);
        const bool fired = health.observe(bad);
        CHECK((!fired || frame + 1U == health.window_frames()));
        released = released || fired;
    }

    CHECK(longest_bad_run == 49U);
    CHECK(health.bad_frames() == 196U);
    CHECK(released);
    for (std::size_t frame = 0U; frame < 20U; ++frame)
    {
        released = health.observe(false);
    }
    CHECK(!released);
}

TEST_CASE("a recovery after the deepest decodable fade never fills the window")
{
    modem::m110a::ProbeHealthWindow health{};
    // The measured decodable deep-fade ceiling is about 95 bad frames. A
    // healthy recovery after that fade cannot fill a four-second bad window.
    health.reset(48U);

    for (std::size_t frame = 0U; frame < 600U; ++frame)
    {
        CHECK(!health.observe(frame % 200U < 95U));
    }
}

TEST_CASE("the window scales with the frame rate and stays silent without probes")
{
    modem::m110a::ProbeHealthWindow health{};
    bool released = false;
    health.reset(40U); // 150-1200 bps: 240 frames in four seconds
    CHECK(health.window_frames() == 240U);

    for (std::size_t frame = 0U; frame < health.window_frames(); ++frame)
    {
        released = health.observe(frame % 50U != 49U) || released;
    }

    CHECK(released);
    health.reset(0U); // no known probes, as in the 75-bps spread mode
    CHECK(!health.observe(true));
}

TEST_CASE("the 75 bps groups get a span of two interleaver blocks when that is longer than four seconds (#114)")
{
    modem::m110a::ProbeHealthWindow health{};
    // 75S: 1440 symbols a block, two blocks are 2880 symbols, under four seconds: 9600 / 32 = 300 groups.
    health.reset(32U, std::max<std::size_t>(modem::m110a::ProbeHealthWindow::symbol_span, 2U * 1440U));
    CHECK(health.window_frames() == 300U);
    // 75L: 11520 symbols a block, two blocks are 23040 symbols: 720 groups, the array's whole length.
    health.reset(32U, 2U * 11520U);
    CHECK(health.window_frames() == modem::m110a::ProbeHealthWindow::maximum_frames);
    CHECK(health.window_frames() == 720U);
    // The window fires only once 90 % of a full span is bad: 72 good groups then 647 bad do
    // not, the 648th bad does.
    for (std::size_t group = 0U; group < 720U; ++group)
    {
        CHECK(health.observe(group >= 72U) == (group == 719U));
    }
    // The probed modes' spans are untouched: 2400L stays at 200 frames of four seconds.
    health.reset(48U);
    CHECK(health.window_frames() == 200U);
}
