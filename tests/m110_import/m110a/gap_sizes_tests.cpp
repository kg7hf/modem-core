// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// gap_sizes_tests - the fill sizes the worker's capture-gap repair hands the core's
// gap search (modem/m110a/gap_sizes.hpp).
// =============================================================================

#include "modem/m110a/gap_sizes.hpp"

#include <catch2/catch_test_macros.hpp>

#include <cstddef>
#include <vector>

using modem::m110a::gap_sizes_among_several;
using modem::m110a::GapEvidence;
using modem::m110a::GapSizes;
using modem::m110a::single_gap_sizes;

namespace
{

template <std::size_t Capacity> std::vector<std::size_t> listed(const GapSizes<Capacity>& sizes)
{
    return {sizes.sizes().begin(), sizes.sizes().end()};
}

} // namespace

TEST_CASE("A size is kept once, in order, only when it is a fill the search can take", "[gap_sizes]")
{
    GapSizes<4U> sizes;
    CHECK(sizes.empty());
    sizes.add(0);
    sizes.add(-3200);
    sizes.add(4801); // longer than any fill
    CHECK(sizes.empty());

    sizes.add(4800);
    sizes.add(600);
    sizes.add(4800);
    sizes.add(1);
    sizes.add(2);
    sizes.add(3); // past capacity
    CHECK(listed(sizes) == std::vector<std::size_t>{4800U, 600U, 1U, 2U});
}

TEST_CASE("A burst's only gap: the estimate, then the probe's size and its aliases after a relock", "[gap_sizes]")
{
    // A 120 half-symbol step at the relock: 1200 frames, aliases at -2000 (dropped) and 4400.
    CHECK(listed(single_gap_sizes(GapEvidence{120, 1180U, true})) == std::vector<std::size_t>{1180U, 1200U, 4400U});
    // The estimate and the probe agree: kept once.
    CHECK(listed(single_gap_sizes(GapEvidence{120, 1200U, true})) == std::vector<std::size_t>{1200U, 4400U});
}

TEST_CASE("A burst's only gap without a relock (#42): the estimate and a spread over the range", "[gap_sizes]")
{
    CHECK(listed(single_gap_sizes(GapEvidence{0, 900U, false})) == std::vector<std::size_t>{900U, 600U, 1800U, 3000U, 4200U});
    // No estimate either: the spread alone, never empty.
    CHECK(listed(single_gap_sizes(GapEvidence{0, 0U, false})) == std::vector<std::size_t>{600U, 1800U, 3000U, 4200U});
}

TEST_CASE("One gap of several: one size when estimate and probe agree, a bounded set when they do not", "[gap_sizes]")
{
    SECTION("within a symbol: the estimate alone")
    {
        CHECK(listed(gap_sizes_among_several(GapEvidence{50, 515U, true}, false)) == std::vector<std::size_t>{515U});
        CHECK(listed(gap_sizes_among_several(GapEvidence{50, 480U, true}, true)) == std::vector<std::size_t>{480U});
    }
    SECTION("apart, few gaps: the estimate, the probe's size and its aliases within the limit")
    {
        CHECK(listed(gap_sizes_among_several(GapEvidence{400, 600U, true}, false)) == std::vector<std::size_t>{600U, 4000U, 800U});
    }
    SECTION("apart, many gaps: the probe's size and its later alias only")
    {
        CHECK(listed(gap_sizes_among_several(GapEvidence{40, 600U, true}, true)) == std::vector<std::size_t>{400U, 3600U});
    }
    SECTION("no estimate: the probe's sizes within the limit, and none at all past it, so the caller gives up")
    {
        CHECK(listed(gap_sizes_among_several(GapEvidence{200, 0U, true}, true)) == std::vector<std::size_t>{2000U});
        CHECK(gap_sizes_among_several(GapEvidence{500, 0U, true}, true).empty());
    }
}
