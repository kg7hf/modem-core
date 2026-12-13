// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#include "modem/m110a/window_arbiter.hpp"

namespace modem::m110a
{

ReceiveLane choose_window_lane(ReceiveLane incumbent, const LaneWindow& primary, const LaneWindow& shadow) noexcept
{
    if (primary.available != shadow.available)
    {
        return primary.available ? ReceiveLane::primary : ReceiveLane::shadow;
    }

    if (!primary.available)
    {
        return incumbent;
    }

    if (primary.exact_eom != shadow.exact_eom)
    {
        return primary.exact_eom ? ReceiveLane::primary : ReceiveLane::shadow;
    }

    const auto& held = incumbent == ReceiveLane::primary ? primary : shadow;
    const auto& challenger = incumbent == ReceiveLane::primary ? shadow : primary;
    const auto other = incumbent == ReceiveLane::primary ? ReceiveLane::shadow : ReceiveLane::primary;

    if (!challenger.quality.valid())
    {
        return incumbent;
    }

    if (!held.quality.valid())
    {
        return other;
    }

    return challenger.quality.fraction() < lane_switch_ratio * held.quality.fraction() ? other : incumbent;
}

} // namespace modem::m110a
