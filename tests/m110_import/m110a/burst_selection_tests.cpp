// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// burst_selection_tests - which decode of a short-interleave burst reaches the DTE
// (modem/m110a/burst_selection.hpp), on figures taken from the 600S
// cards the rule was measured on.
// =============================================================================

#include "modem/m110a/burst_selection.hpp"

#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cstddef>

using modem::m110a::BurstChoice;
using modem::m110a::choose_burst_decode;
using modem::m110a::DecodeFigure;
using modem::m110a::whole_burst_figure;
using modem::m110a::WindowedFigure;

TEST_CASE("The whole-burst decode is preferred unless the windowed one is clearly better", "[burst_selection]")
{
    SECTION("a windowed misread with a high figure (S60011: 0.125 against 0.010)")
    {
        CHECK(choose_burst_decode({true, 0.125}, {true, 0.010}) == BurstChoice::whole_burst);
    }
    SECTION("a whole-burst misread the windowed decode reads (S60037: 0.0045 against 0.067)")
    {
        CHECK(choose_burst_decode({true, 0.0045}, {true, 0.067}) == BurstChoice::windowed);
    }
    SECTION("a tie goes to the whole burst (S60082: 0.0223 both)")
    {
        CHECK(choose_burst_decode({true, 0.0223}, {true, 0.0223}) == BurstChoice::whole_burst);
    }
    SECTION("a windowed figure just under the whole burst's is not enough")
    {
        CHECK(choose_burst_decode({true, 0.0181}, {true, 0.0195}) == BurstChoice::whole_burst);
        CHECK(choose_burst_decode({true, 0.0098}, {true, 0.0110}) == BurstChoice::windowed);
    }
}

TEST_CASE("A decode without a figure is not chosen", "[burst_selection]")
{
    CHECK(choose_burst_decode({true, 0.3}, {}) == BurstChoice::windowed);
    CHECK(choose_burst_decode({}, {true, 0.3}) == BurstChoice::whole_burst);
    CHECK(choose_burst_decode({}, {}) == BurstChoice::windowed);
}

TEST_CASE("The windowed figure weights each window by the blocks it emitted", "[burst_selection]")
{
    WindowedFigure figure;
    CHECK(!figure.figure().valid);
    figure.add(0.0170, 8U);
    figure.add(0.0330, 4U);
    const auto mean = figure.figure();
    REQUIRE(mean.valid);
    CHECK(mean.mean_mismatch > 0.02233);
    CHECK(mean.mean_mismatch < 0.02234);
}

TEST_CASE("The whole-burst figure is the mean of its blocks", "[burst_selection]")
{
    CHECK(!whole_burst_figure({}).valid);
    constexpr std::array<float, 4> blocks{0.0F, 0.02F, 0.04F, 0.02F};
    const auto mean = whole_burst_figure(blocks);
    REQUIRE(mean.valid);
    CHECK(mean.mean_mismatch > 0.0199);
    CHECK(mean.mean_mismatch < 0.0201);
}

TEST_CASE("A new windowed figure has no agreement counts and no exact EOM", "[burst_selection]")
{
    const WindowedFigure figure;
    CHECK(figure.agreeing() == 0U);
    CHECK(figure.counted() == 0U);
    CHECK_FALSE(figure.exact_eom());
}

TEST_CASE("The windowed figure sums the agreeing and the counted bits over the windows", "[burst_selection]")
{
    constexpr std::size_t first_agreeing = 23040U;
    constexpr std::size_t first_counted = 25920U;
    constexpr std::size_t second_agreeing = 17280U;
    constexpr std::size_t second_counted = 20160U;
    constexpr std::size_t third_agreeing = 11520U;
    constexpr std::size_t third_counted = 12960U;
    WindowedFigure figure;
    SECTION("over two windows")
    {
        constexpr std::size_t two_agreeing = 40320U;
        constexpr std::size_t two_counted = 46080U;
        figure.add_agreement(first_agreeing, first_counted);
        CHECK(figure.agreeing() == first_agreeing);
        CHECK(figure.counted() == first_counted);
        figure.add_agreement(second_agreeing, second_counted);
        CHECK(figure.agreeing() == two_agreeing);
        CHECK(figure.counted() == two_counted);
    }
    SECTION("over three windows")
    {
        constexpr std::size_t three_agreeing = 51840U;
        constexpr std::size_t three_counted = 59040U;
        figure.add_agreement(first_agreeing, first_counted);
        figure.add_agreement(second_agreeing, second_counted);
        figure.add_agreement(third_agreeing, third_counted);
        CHECK(figure.agreeing() == three_agreeing);
        CHECK(figure.counted() == three_counted);
    }
}

TEST_CASE("The last window that read the EOM decides whether it was exact", "[burst_selection]")
{
    WindowedFigure figure;
    figure.set_exact_eom(true);
    CHECK(figure.exact_eom());
    figure.set_exact_eom(false);
    CHECK_FALSE(figure.exact_eom());
    figure.set_exact_eom(true);
    CHECK(figure.exact_eom());
    figure.set_exact_eom(false);
    CHECK_FALSE(figure.exact_eom());
}

TEST_CASE("The agreement counts and the mismatch figure do not touch each other", "[burst_selection]")
{
    constexpr double first_mismatch = 0.0170;
    constexpr double second_mismatch = 0.0330;
    constexpr std::size_t first_blocks = 8U;
    constexpr std::size_t second_blocks = 4U;
    constexpr std::size_t agreeing = 23040U;
    constexpr std::size_t counted = 25920U;
    SECTION("add_agreement leaves the mismatch figure as it was")
    {
        WindowedFigure figure;
        CHECK_FALSE(figure.figure().valid);
        figure.add_agreement(agreeing, counted);
        CHECK_FALSE(figure.figure().valid);
        figure.add(first_mismatch, first_blocks);
        figure.add(second_mismatch, second_blocks);
        const auto before = figure.figure();
        figure.add_agreement(agreeing, counted);
        const auto after = figure.figure();
        REQUIRE(after.valid);
        CHECK(after.mean_mismatch == before.mean_mismatch);
    }
    SECTION("add leaves the agreement counts as they were")
    {
        WindowedFigure figure;
        figure.add(first_mismatch, first_blocks);
        CHECK(figure.agreeing() == 0U);
        CHECK(figure.counted() == 0U);
        figure.add_agreement(agreeing, counted);
        figure.add(second_mismatch, second_blocks);
        CHECK(figure.agreeing() == agreeing);
        CHECK(figure.counted() == counted);
    }
}
