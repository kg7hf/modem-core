// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

#include "modem/common/status.hpp"

#include "modem/api/module_api.h"

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <span>

namespace modem_app
{

enum class ModuleEventDisposition : std::uint8_t
{
    known,
    ignore_advisory,
    malformed,
    stale,
    unsupported_required
};

struct ModuleEventInspection
{
    ModuleEventDisposition disposition{ModuleEventDisposition::malformed};
    m110_module_event event{};
};

// This checks whether a copied envelope can be dispatched. It never retires
// host ownership. Unsupported required events retain the instance at the caller.
[[nodiscard]] inline ModuleEventInspection inspect_module_event(std::span<const std::byte> bytes, std::uint64_t expected_session, std::uint64_t after_sequence) noexcept
{
    ModuleEventInspection result{};
    constexpr auto prefix_bytes = offsetof(m110_module_event, stream_epoch);

    if (bytes.size() < prefix_bytes)
    {
        return result;
    }

    std::memcpy(&result.event, bytes.data(), prefix_bytes);
    const auto& event = result.event;

    if (event.struct_size < prefix_bytes || event.struct_size > bytes.size() || event.version != 1U || (event.flags & ~M110_MODULE_EVENT_REQUIRED) != 0U || event.reserved != 0U ||
        event.sequence == 0U || event.token.session == 0U)
    {
        return result;
    }

    if (event.token.session != expected_session || event.sequence <= after_sequence)
    {
        result.disposition = ModuleEventDisposition::stale;
        return result;
    }

    if (event.type < M110_MODULE_EVENT_COMMITTED || event.type > M110_MODULE_EVENT_TX_GENERATED)
    {
        result.disposition = event.flags == M110_MODULE_EVENT_REQUIRED ? ModuleEventDisposition::unsupported_required : ModuleEventDisposition::ignore_advisory;
        return result;
    }

    if (event.struct_size < sizeof(event) || event.flags != M110_MODULE_EVENT_REQUIRED)
    {
        return result;
    }

    const bool correlated = event.type != M110_MODULE_EVENT_GAP && event.type != M110_MODULE_EVENT_CLOCK_FAULT;

    if (correlated != (event.token.request != 0U))
    {
        return result;
    }

    std::memcpy(&result.event, bytes.data(), sizeof(result.event));

    if (event.type == M110_MODULE_EVENT_TX_GENERATED && (result.event.stream_epoch == 0U || result.event.frames == 0U || result.event.status != M110_MODULE_OK))
    {
        return result;
    }

    result.disposition = ModuleEventDisposition::known;
    return result;
}

} // namespace modem_app
