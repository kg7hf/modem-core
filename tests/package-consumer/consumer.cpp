// Copyright (C) 2026 Paul R. Decker (KG7HF)

// SPDX-License-Identifier: GPL-3.0-or-later
#include <array>
#include <modem/api/module_api.h>
#include <modem/api/module_event_view.hpp>
#include <modem/common/convert.hpp>
#include <modem/common/diagnostics.hpp>
#include <modem/m110a/transmitter.hpp>
#include <modem/m141/modulation/ale_tx_render.hpp>
#include <modem/m141/rx/receive_stream.hpp>

extern "C" int public_abi_version(void);

// Static storage avoids placing the streaming decoder on a small task stack.
static modem::m141::Ale2GReceiveStream receiver;
static modem::common::DiagnosticQueue diagnostics;
int main()
{
    using namespace modem::m141;
    if (public_abi_version() != M110_MODULE_ABI_MINOR)
        return 4;
    Ale2GFrame frame;
    if (!ale_build_sounding(frame, Ale2GWordType::twas, "TEST", 1U).is_ok())
        return 1;
    auto count = ale_playback_sample_count(frame);
    if (!count || count.value() == 0U)
        return 2;
    if (!receiver.open({}, nullptr).is_ok())
        return 3;
    const std::array<float, 48> quiet{};
    receiver.process_audio(quiet);
    receiver.reset();
    // Link a public 110 symbol in the same process as M141 and Common.
    const auto plan = modem::m110a::body_transmission_plan({}, 2U);
    (void)plan;
    static_assert(modem::common::as_double(42U) == 42.0);
    static_assert(modem::common::to_real(0.5) == 0.5F);
    modem::common::DiagnosticRecord diagnostic;
    diagnostic.message_id = 42U;
    if (diagnostics.push(diagnostic) != modem::common::DiagnosticDelivery::accepted)
        return 5;
    const auto received = diagnostics.pop();
    if (!received || received.value().message_id != diagnostic.message_id)
        return 6;
    m110_module_event event{};
    event.struct_size = sizeof(event);
    event.version = 1U;
    event.flags = M110_MODULE_EVENT_REQUIRED;
    event.type = M110_MODULE_EVENT_COMMITTED;
    event.sequence = 1U;
    event.token.session = 7U;
    event.token.request = 2U;
    const auto inspected = modem_app::inspect_module_event(std::as_bytes(std::span{&event, 1U}), 7U, 0U);
    if (inspected.disposition != modem_app::ModuleEventDisposition::known)
        return 7;
    return 0;
}
