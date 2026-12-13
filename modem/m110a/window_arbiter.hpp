// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// window_arbiter - which of two receivers' decodes of a window is delivered.
// Moved from the terminal into the core: the core runs the
// receiver paths and makes every receive decision; the host delivers what it chooses.
// =============================================================================
// The PC path runs two receive streams on the same audio: the primary with the
// type-2 timing tracker and its judgement ramp (the only decoder of a transmit
// clock offset at the Table 10.1 SNR), and a shadow with the tracker off (the
// type-1 loop, the better decoder of every zero-clock burst, increasingly so as
// the signal weakens over a fade). No single loop can tell the two cases apart
// inside a short burst, so both decode every window and the better decode of
// each window is emitted. The arbiter compares both paths.
// This unit is the judgement, kept free of threads and buffers so the
// tests can pin it: the quality figure of one decoded window, and the choice
// between the two lanes' decodes of the same window.
// =============================================================================
#pragma once

#include "modem/m110a/coded_mismatch.hpp"

#include <cstdint>

namespace modem::m110a
{

enum class ReceiveLane : std::uint8_t
{
    primary,
    shadow,
};

// One lane's decode of a window, as the arbiter sees it.
struct LaneWindow
{
    bool available{}; // the lane decoded this window
    WindowQuality quality{};
    bool exact_eom{}; // the window holds the exact EOM word followed by the flush
};

// The fraction of the incumbent's mismatch the other lane must beat to take a
// window from it: two lanes of near-equal quality do not alternate.
inline constexpr float lane_switch_ratio = 0.8F;

// Which lane's decode of a window is emitted. A lane that has no decode loses; a
// window only one lane read as the end of the message (exact EOM and flush) goes
// to that lane, since the EOM settles where the message ends; otherwise the
// incumbent keeps the window unless the other lane's mismatch is below
// lane_switch_ratio of the incumbent's. With neither available the incumbent is
// returned and the caller emits nothing.
[[nodiscard]] ReceiveLane choose_window_lane(ReceiveLane incumbent, const LaneWindow& primary, const LaneWindow& shadow) noexcept;

} // namespace modem::m110a
