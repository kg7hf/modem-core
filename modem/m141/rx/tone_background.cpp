// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#include "modem/m141/rx/tone_background.hpp"

#include "modem/common/convert.hpp"

#include <algorithm>
#include <iterator>

// =============================================================================
// tone_background.cpp - the per-tone median, and its subtraction
// =============================================================================
// Selection, not sorting. Only the middle element is wanted, so `std::nth_element`
// partitions around it in linear time on average and leaves the rest unordered. It
// works in place on a caller-owned stack array, allocates nothing, and cannot throw
// for floats - the properties this codebase requires of anything on the flight path.
//
// Cost is bounded and small: eight tones x O(49) per estimate. The receiver forms one
// estimate every `ale_background_update_symbols` symbols rather than every symbol,
// which is what keeps it negligible against the Goertzel bank itself.
// =============================================================================

namespace modem::m141
{

void Ale2GToneBackground::remove(Ale2GToneEnergies& energies) const noexcept
{
    for (std::size_t tone = 0U; tone < ale_tone_count; ++tone)
    {
        const float excess = energies.energy[tone] - level[tone];
        energies.energy[tone] = (excess > 0.0F) ? excess : 0.0F;
    }
}

Ale2GToneBackground ale_estimate_tone_background(std::span<const Ale2GToneEnergies> history) noexcept
{
    Ale2GToneBackground background{};

    if (history.size() < ale_background_minimum_symbols)
    {
        // Too little evidence to tell an interferer from an unlucky run of symbols.
        // An all-zero background subtracts nothing, so the caller simply proceeds on
        // the raw energies - which is the right behaviour for the first fraction of a
        // second of a transmission.
        return background;
    }

    const std::size_t count = std::min(history.size(), ale_background_maximum_symbols);
    const std::span<const Ale2GToneEnergies> recent = history.last(count);
    const std::size_t middle = count / 2U;
    // ---- 1. each tone's own floor ------------------------------------------------
    std::array<float, ale_tone_count> floors{};
    std::array<float, ale_background_maximum_symbols> scratch{};

    for (std::size_t tone = 0U; tone < ale_tone_count; ++tone)
    {
        for (std::size_t index = 0U; index < count; ++index)
        {
            scratch[index] = recent[index].energy[tone];
        }

        const auto first = scratch.begin();
        const auto nth = ::modem::common::advance_by(first, middle);
        const auto last = ::modem::common::advance_by(first, count);
        std::nth_element(first, nth, last);
        floors[tone] = *nth;
    }

    // ---- 2. the floor common to all eight ----------------------------------------
    std::array<float, ale_tone_count> ranked = floors;
    const auto first_floor = ranked.begin();
    constexpr std::ptrdiff_t middle_tone{ale_tone_count / 2U};
    const auto middle_floor = std::next(first_floor, middle_tone);
    std::nth_element(first_floor, middle_floor, ranked.end());
    const float common = *middle_floor;

    // ---- 3. the bin-specific excess, if it clears the guard -----------------------
    for (std::size_t tone = 0U; tone < ale_tone_count; ++tone)
    {
        background.level[tone] = (floors[tone] > (common * ale_background_excess_ratio)) ? (floors[tone] - common) : 0.0F;
    }

    return background;
}

} // namespace modem::m141
