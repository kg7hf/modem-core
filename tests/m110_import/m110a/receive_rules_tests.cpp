// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// receive_rules_tests - the receive decisions a host makes on its audio thread
// (modem/m110a/receive_rules.hpp) and the 75 bps prefix fingerprint
// (modem/m110a/receive_prefix_fingerprint.hpp) step 2c.
// =============================================================================

#include "modem/m110a/receive_prefix_fingerprint.hpp"
#include "modem/m110a/receive_rules.hpp"

#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cstdint>
#include <span>

using ::modem::common::DataRate;
using ::modem::m110a::burst_end_holds_release;
using ::modem::m110a::extend_receive_prefix_fingerprint;
using ::modem::m110a::gap_validation_margin_frames;
using ::modem::m110a::gap_validation_wanted;
using ::modem::m110a::probe_step_exceeds_report;
using ::modem::m110a::receive_prefix_fingerprint;
using ::modem::m110a::receive_prefix_fingerprint_seed;
using ::modem::m110a::whole_block_route;

TEST_CASE("The probe-inferred step is validated only past the margin over the capture's report", "[receive_rules]")
{
    // 60 half symbols are 600 frames: past a report of 100 by 500, under one of 200 by 400.
    static_assert(probe_step_exceeds_report(100U, 60));
    static_assert(!probe_step_exceeds_report(200U, 60));
    static_assert(!probe_step_exceeds_report(0U, 48)); // exactly the margin is not past it
    static_assert(probe_step_exceeds_report(0U, 49));
    static_assert(!probe_step_exceeds_report(0U, 0));
    static_assert(!probe_step_exceeds_report(0U, -500)); // a negative step never validates
    static_assert(gap_validation_margin_frames == 480U);
    CHECK(probe_step_exceeds_report(100U, 60));
}

TEST_CASE("A relock wants the validation on every mode but 4800 bps, with the capture on", "[receive_rules]")
{
    static_assert(gap_validation_wanted(DataRate::bps600, 100U, 60, true));
    static_assert(gap_validation_wanted(DataRate::bps75, 100U, 60, true)); // the 75 bps route is armed by this rule
    static_assert(gap_validation_wanted(DataRate::bps2400, 100U, 60, true));
    static_assert(!gap_validation_wanted(DataRate::bps4800, 100U, 60, true));
    static_assert(!gap_validation_wanted(DataRate::bps600, 100U, 60, false));
    static_assert(!gap_validation_wanted(DataRate::bps600, 200U, 60, true));
    CHECK(gap_validation_wanted(DataRate::bps75, 100U, 60, true));
}

TEST_CASE("Every burst but 75 bps holds its NO DCD at the end", "[receive_rules]")
{
    static_assert(!burst_end_holds_release(DataRate::bps75));
    static_assert(burst_end_holds_release(DataRate::bps150));
    static_assert(burst_end_holds_release(DataRate::bps300));
    static_assert(burst_end_holds_release(DataRate::bps600));
    static_assert(burst_end_holds_release(DataRate::bps1200));
    static_assert(burst_end_holds_release(DataRate::bps2400));
    static_assert(burst_end_holds_release(DataRate::bps4800)); // on top of the hold its begin set
    CHECK(burst_end_holds_release(DataRate::bps600));
}

// a 75 bps burst the host decoder holds for its second pass owes the DTE
// its octets after the release, so it holds its NO DCD as every other burst does.
TEST_CASE("A 75 bps burst held for the second pass holds its NO DCD at the end", "[receive_rules]")
{
    static_assert(burst_end_holds_release(DataRate::bps75, true));
    static_assert(!burst_end_holds_release(DataRate::bps75, false));
    static_assert(burst_end_holds_release(DataRate::bps600, false));
    static_assert(burst_end_holds_release(DataRate::bps600, true));
    CHECK(burst_end_holds_release(DataRate::bps75, true));
}

TEST_CASE("Only the uncoded 4800 bps mode takes the whole-block route, and only with the capture", "[receive_rules]")
{
    static_assert(whole_block_route(DataRate::bps4800, true));
    static_assert(!whole_block_route(DataRate::bps4800, false));
    static_assert(!whole_block_route(DataRate::bps2400, true));
    static_assert(!whole_block_route(DataRate::bps75, true));
    CHECK(whole_block_route(DataRate::bps4800, true));
}

TEST_CASE("The prefix fingerprint is FNV-1a over the delivered octets, from the seed", "[receive_rules]")
{
    static_assert(receive_prefix_fingerprint_seed == 14695981039346656037ULL);
    static_assert(extend_receive_prefix_fingerprint(receive_prefix_fingerprint_seed, 0U) == receive_prefix_fingerprint_seed * 1099511628211ULL);
    constexpr std::array<std::uint8_t, 3U> prefix{1U, 2U, 3U};
    constexpr auto whole = receive_prefix_fingerprint(prefix);
    constexpr auto stepped = extend_receive_prefix_fingerprint(extend_receive_prefix_fingerprint(extend_receive_prefix_fingerprint(receive_prefix_fingerprint_seed, 1U), 2U), 3U);
    static_assert(whole == stepped);
    static_assert(receive_prefix_fingerprint(std::span<const std::uint8_t>{}) == receive_prefix_fingerprint_seed);
    constexpr std::array<std::uint8_t, 3U> other{1U, 2U, 4U};
    static_assert(receive_prefix_fingerprint(other) != whole);
    CHECK(whole == stepped);
}
