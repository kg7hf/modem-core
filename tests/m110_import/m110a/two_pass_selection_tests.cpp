// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// two_pass_selection_tests - rule C (modem/m110a/two_pass_selection.hpp): every ordering
// of the two candidates' checks, including the 75 bps tie where neither has an agreement.
// =============================================================================

#include "modem/m110a/two_pass_selection.hpp"

#include <catch2/catch_test_macros.hpp>

#include <cstdint>
#include <vector>

using ::modem::m110a::choose_two_pass;
using ::modem::m110a::choose_two_pass_without_agreement;
using ::modem::m110a::clock_moved_bound_ppm;
using ::modem::m110a::PassFigure;
using ::modem::m110a::reported_thousandths;
using ::modem::m110a::second_pass_agreement_threshold_thousandths;
using ::modem::m110a::second_pass_moved_clock;
using ::modem::m110a::second_pass_wanted;
using ::modem::m110a::two_pass_tie;
using ::modem::m110a::two_pass_tie_alternate;
using ::modem::m110a::TwoPassChoice;

TEST_CASE("An exact EOM beats none, whichever pass has it and whatever the agreements", "[two_pass][rule_c]")
{
    CHECK(choose_two_pass(PassFigure{true, 0.5F}, PassFigure{false, 0.99F}) == TwoPassChoice::product);
    CHECK(choose_two_pass(PassFigure{false, 0.99F}, PassFigure{true, 0.5F}) == TwoPassChoice::second_pass);
    CHECK(choose_two_pass(PassFigure{true, 0.0F}, PassFigure{false, 0.0F}) == TwoPassChoice::product);
    CHECK(choose_two_pass(PassFigure{false, 0.0F}, PassFigure{true, 0.0F}) == TwoPassChoice::second_pass);
}

TEST_CASE("With the EOM checks equal, the higher agreement wins", "[two_pass][rule_c]")
{
    CHECK(choose_two_pass(PassFigure{true, 0.993F}, PassFigure{true, 0.991F}) == TwoPassChoice::product);
    CHECK(choose_two_pass(PassFigure{true, 0.985F}, PassFigure{true, 0.991F}) == TwoPassChoice::second_pass);
    CHECK(choose_two_pass(PassFigure{false, 0.7F}, PassFigure{false, 0.6F}) == TwoPassChoice::product);
    CHECK(choose_two_pass(PassFigure{false, 0.6F}, PassFigure{false, 0.7F}) == TwoPassChoice::second_pass);
}

TEST_CASE("The product wins only on a strictly higher agreement: every tie goes to pass 2", "[two_pass][rule_c]")
{
    CHECK(choose_two_pass(PassFigure{true, 1.0F}, PassFigure{true, 1.0F}) == TwoPassChoice::second_pass);
    CHECK(choose_two_pass(PassFigure{false, 0.5F}, PassFigure{false, 0.5F}) == TwoPassChoice::second_pass);
    // 75 bps: the decoder reports no agreement for either pass.
    CHECK(choose_two_pass(PassFigure{true, 0.0F}, PassFigure{true, 0.0F}) == TwoPassChoice::second_pass);
    CHECK(choose_two_pass(PassFigure{false, 0.0F}, PassFigure{false, 0.0F}) == TwoPassChoice::second_pass);
}

TEST_CASE("Agreements are compared at their reported resolution: below a thousandth is a tie", "[two_pass][rule_c]")
{
    // The P31 render c+500:600S/70000: 0.9924 against 0.9921, both printed as 0.992, a tie
    // the harness gave to pass 2.
    CHECK(choose_two_pass(PassFigure{true, 0.9924F}, PassFigure{true, 0.9921F}) == TwoPassChoice::second_pass);
    CHECK(choose_two_pass(PassFigure{true, 0.9926F}, PassFigure{true, 0.9914F}) == TwoPassChoice::product);
    CHECK(choose_two_pass(PassFigure{false, 0.5004F}, PassFigure{false, 0.4996F}) == TwoPassChoice::second_pass);
}

namespace
{
// The agreements the gate's tests use. The threshold is 0.995; 0.9944 and 0.9946 sit a
// little either side of 0.9945, the half thousandth below it, and 0.996 is a strong product.
constexpr float agreement_none = 0.0F;
constexpr float agreement_full = 1.0F;
constexpr float agreement_strong = 0.996F;
constexpr float agreement_at_threshold = 0.995F;
constexpr float agreement_rounds_up_to_threshold = 0.9946F;
constexpr float agreement_rounds_down_below_threshold = 0.9944F;
constexpr float agreement_below_threshold = 0.994F;

// The same agreements in thousandths.
constexpr long thousandths_none = 0L;
constexpr long thousandths_full = 1000L;
constexpr long thousandths_at_threshold = 995L;
constexpr long thousandths_below_threshold = 994L;
} // namespace

TEST_CASE("The agreement in thousandths is rounded to the nearest thousandth", "[two_pass][gate]")
{
    // No case sits on an exact half thousandth: whether a float there rounds up or down
    // depends on the platform's float arithmetic, so 0.9944 and 0.9946 stand clear of it.
    CHECK(reported_thousandths(agreement_none) == thousandths_none);
    CHECK(reported_thousandths(agreement_full) == thousandths_full);
    CHECK(reported_thousandths(agreement_rounds_down_below_threshold) == thousandths_below_threshold);
    CHECK(reported_thousandths(agreement_rounds_up_to_threshold) == thousandths_at_threshold);
    CHECK(reported_thousandths(agreement_at_threshold) == thousandths_at_threshold);
}

TEST_CASE("The gate's agreement threshold is 995 thousandths", "[two_pass][gate]")
{
    CHECK(second_pass_agreement_threshold_thousandths == thousandths_at_threshold);
}

TEST_CASE("A product with an exact EOM and an agreement of 0.995 at the reported resolution is not given a second pass", "[two_pass][gate]")
{
    CHECK_FALSE(second_pass_wanted(PassFigure{true, agreement_at_threshold}));
    CHECK_FALSE(second_pass_wanted(PassFigure{true, agreement_rounds_up_to_threshold}));
    CHECK_FALSE(second_pass_wanted(PassFigure{true, agreement_full}));
}

TEST_CASE("A product with an exact EOM and an agreement under 0.995 at the reported resolution is given a second pass", "[two_pass][gate]")
{
    CHECK(second_pass_wanted(PassFigure{true, agreement_below_threshold}));
    CHECK(second_pass_wanted(PassFigure{true, agreement_rounds_down_below_threshold}));
}

TEST_CASE("A product without an exact EOM is given a second pass at any agreement", "[two_pass][gate]")
{
    CHECK(second_pass_wanted(PassFigure{false, agreement_none}));
    CHECK(second_pass_wanted(PassFigure{false, agreement_below_threshold}));
    CHECK(second_pass_wanted(PassFigure{false, agreement_at_threshold}));
    CHECK(second_pass_wanted(PassFigure{false, agreement_full}));
}

TEST_CASE("A decoder that reports no agreement is given a second pass even with an exact EOM", "[two_pass][gate]")
{
    // 75 bps: the agreement is 0, which is below the threshold.
    CHECK(second_pass_wanted(PassFigure{true, agreement_none}));
}

TEST_CASE("A tie goes to pass 2 in rule C, and a strong product never runs pass 2 to have that tie", "[two_pass][rule_c][gate]")
{
    const PassFigure product{true, agreement_strong};
    const PassFigure second{true, agreement_strong};
    // Rule C ranks two figures that exist; the gate decides whether the second figure is ever made.
    CHECK(choose_two_pass(product, second) == TwoPassChoice::second_pass);
    CHECK_FALSE(second_pass_wanted(product));
}

// a rule C tie is an unresolved choice, so the product goes out after
// pass 2's copy when the two differ; equal copies are one message, and a real preference sends one.
TEST_CASE("A tie with different octets delivers both copies, pass 2's first; equal octets or a preference deliver one", "[two_pass][rule_c][tie]")
{
    const std::vector<std::uint8_t> product{0x10U, 0x20U, 0x30U};
    const std::vector<std::uint8_t> other{0x10U, 0x21U, 0x30U};
    const std::vector<std::uint8_t> longer{0x10U, 0x20U, 0x30U, 0x40U};
    constexpr float rounds_up = 0.9924F;   // 0.992 at the thousandth
    constexpr float rounds_down = 0.9921F; // 0.992 too: a tie
    constexpr float middling = 0.5F;
    constexpr float strong = 0.99F;
    constexpr float higher = 0.993F;
    constexpr float lower = 0.991F;
    constexpr float lowest = 0.985F;

    SECTION("a tie with different octets: pass 2 is chosen and the product follows as an alternate")
    {
        // 75 bps, the P30 case: both exact, neither with an agreement.
        CHECK(two_pass_tie(PassFigure{true, 0.0F}, PassFigure{true, 0.0F}));
        CHECK(choose_two_pass(PassFigure{true, 0.0F}, PassFigure{true, 0.0F}) == TwoPassChoice::second_pass);
        CHECK(two_pass_tie_alternate(PassFigure{true, 0.0F}, product, PassFigure{true, 0.0F}, other));
        // Agreements that round to the same thousandth, with no exact EOM on either.
        CHECK(two_pass_tie_alternate(PassFigure{false, rounds_up}, product, PassFigure{false, rounds_down}, other));
        // A copy that differs only in length is another message.
        CHECK(two_pass_tie_alternate(PassFigure{true, 1.0F}, product, PassFigure{true, 1.0F}, longer));
    }

    SECTION("a tie with the same octets: one copy")
    {
        CHECK(two_pass_tie(PassFigure{true, 0.0F}, PassFigure{true, 0.0F}));
        CHECK_FALSE(two_pass_tie_alternate(PassFigure{true, 0.0F}, product, PassFigure{true, 0.0F}, product));
        CHECK_FALSE(two_pass_tie_alternate(PassFigure{false, middling}, product, PassFigure{false, middling}, product));
    }

    SECTION("a real preference is not a tie: one copy, whatever the octets")
    {
        CHECK_FALSE(two_pass_tie(PassFigure{true, middling}, PassFigure{false, strong}));                       // the EOM tiers differ
        CHECK_FALSE(two_pass_tie(PassFigure{true, higher}, PassFigure{true, lower}));                           // the product higher
        CHECK_FALSE(two_pass_tie(PassFigure{true, lowest}, PassFigure{true, lower}));                           // pass 2 higher
        CHECK_FALSE(two_pass_tie_alternate(PassFigure{true, lowest}, product, PassFigure{true, lower}, other)); // pass 2 preferred
        CHECK_FALSE(two_pass_tie_alternate(PassFigure{false, 0.0F}, product, PassFigure{true, 0.0F}, other));   // pass 2's EOM
    }
}

// at 75 bps a tie carries no evidence, so pass 2 goes first only when
// it read the burst on a clock it measured off nominal; otherwise the product goes first.
TEST_CASE("At 75 bps a tie goes to pass 2 only when its clock is off nominal", "[two_pass][rule_c][seventy_five]")
{
    constexpr double nominal_ppm = 0.0;
    constexpr double one_step_ppm = 0.1;    // the clock search's finest step
    constexpr double under_half_ppm = 0.04; // under half a step: still the nominal clock
    constexpr double drifting_ppm = 350.06; // a P29b mod75 clock
    const PassFigure exact{true, 0.0F};
    const PassFigure no_eom{false, 0.0F};

    SECTION("the clock: half a step from nominal, either way, is off it")
    {
        CHECK_FALSE(second_pass_moved_clock(nominal_ppm));
        CHECK_FALSE(second_pass_moved_clock(under_half_ppm));
        CHECK_FALSE(second_pass_moved_clock(-under_half_ppm));
        CHECK(second_pass_moved_clock(clock_moved_bound_ppm));
        CHECK(second_pass_moved_clock(one_step_ppm));
        CHECK(second_pass_moved_clock(-drifting_ppm));
    }

    SECTION("a tie on the nominal clock: the product")
    {
        CHECK(choose_two_pass_without_agreement(exact, exact, false) == TwoPassChoice::product);
        CHECK(choose_two_pass_without_agreement(no_eom, no_eom, false) == TwoPassChoice::product);
    }

    SECTION("a tie on a clock pass 2 measured off nominal: pass 2")
    {
        CHECK(choose_two_pass_without_agreement(exact, exact, true) == TwoPassChoice::second_pass);
        CHECK(choose_two_pass_without_agreement(no_eom, no_eom, true) == TwoPassChoice::second_pass);
    }

    SECTION("an exact EOM against none is no tie: the clock does not enter")
    {
        CHECK(choose_two_pass_without_agreement(no_eom, exact, false) == TwoPassChoice::second_pass);
        CHECK(choose_two_pass_without_agreement(exact, no_eom, true) == TwoPassChoice::product);
    }
}
