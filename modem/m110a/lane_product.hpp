// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// lane_product - a lane's own windowed product while a burst is held (two-lane D3): its
// windows' bits packed as the mixed output is, its figure, and whether every emitted
// window had this lane's decode (an incomplete product is no candidate). Shared by the
// live decoder (streaming_burst_decoder.hpp) and the completion job (burst_completion.hpp).
// =============================================================================
#pragma once

#if M110_BODY_RECEIVER_CIR_ENGINE

#include "modem/m110a/burst_selection.hpp"
#include "modem/m110a/turbo_window_decoder.hpp"

#include <cstddef>
#include <cstdint>
#include <vector>

namespace modem::m110a
{

struct LaneProduct
{
    std::vector<std::uint8_t> octets;
    WindowedFigure figure{};
    LsbOctetPacker packer{};
    bool message_ended{};
    bool complete{true};
    std::size_t windows{};

    void reset() noexcept
    {
        octets.clear();
        figure = WindowedFigure{};
        packer.reset();
        message_ended = false;
        complete = true;
        windows = 0U;
    }
};

} // namespace modem::m110a

#endif // M110_BODY_RECEIVER_CIR_ENGINE
