// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// capture_decode_options - the whole-burst decode options the selection and the
// capture routes build from the host's whole-block options.
// =============================================================================
#pragma once

#include "modem/m110a/serial_burst_capture.hpp"
#include "modem/m110a/serial_burst_decode.hpp"
#include "modem/m110a/turbo_window_decoder.hpp"

namespace modem::m110a
{

#if M110_BODY_RECEIVER_CIR_ENGINE

// The acquisition scans the capture's lead for the preamble. With turbo_payload the
// decode judges each hypothesis, and delivers, with the turbo decoder on the product's
// engine settings: the whole-burst walk misread a faded 600S burst whatever the
// fill, so every hypothesis looked alike and the repair was withheld. The selection and
// the coded gap repair ask for it; the uncoded 4800 bps decodes and the 75 bps phase
// search do not, and must not, for the decodes to stay what the card sets recorded.
[[nodiscard]] inline SerialBurstDecodeOptions capture_decode_options(const SerialBurstDecodeOptions& whole_burst, bool turbo_payload) noexcept
{
    auto options = whole_burst;
    options.acquisition_start_symbols = SerialBurstAudioCapture::acquisition_scan_symbols();
    if (turbo_payload)
    {
        options.turbo_payload = true;
        set_product_engine_options(options.turbo.engine);
    }
    return options;
}

#endif // M110_BODY_RECEIVER_CIR_ENGINE

} // namespace modem::m110a
