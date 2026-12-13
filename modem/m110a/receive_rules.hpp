// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// receive_rules - the receive decisions a host makes on its audio thread, before its
// decode thread catches up: whether a relock requires
// its timing validated, whether a burst's end holds the receiver's NO DCD, and
// whether a burst takes the whole-block route. One definition each, here; the host
// calls them where the timing needs them, the core's tests pin them.
// =============================================================================
// Not under the engine guard: the terminal's receiver wrapper is compiled without the
// engine and applies the same step rule to its adaptive 75 bps stream, as
// gap_sizes.hpp and transmission_end.hpp are unguarded for the same reason.
// =============================================================================
#pragma once

#include "modem/common/convert.hpp"
#include "modem/common/waveform/waveform.hpp"
#include "modem/m110a/gap_sizes.hpp"

#include <cstdint>

namespace modem::m110a
{

// A relock's probe-inferred step counts as a material timing error only when it exceeds
// the capture's own report of the gap by more than this many frames (10 ms at 48 kHz):
// the streamed turbo path is already corrected for the step, so a host spends decode
// time on a validation only past it.
inline constexpr std::uint64_t gap_validation_margin_frames = 480U;

// The step rule alone: the probe-inferred step, in frames, exceeds the capture's report
// by more than the margin. A zero or negative step never does.
[[nodiscard]] constexpr bool probe_step_exceeds_report(std::uint32_t report_frames, int missing_half_symbols) noexcept
{
    return missing_half_symbols > 0 && ::modem::common::widen<std::uint64_t>(::modem::common::to_unsigned(missing_half_symbols)) * ::modem::common::to_unsigned(frames_per_half_symbol) >
                                           ::modem::common::widen<std::uint64_t>(report_frames) + gap_validation_margin_frames;
}

// Whether a relock requires the capture-gap validation: a step past the margin, on a burst
// the capture ring holds, in every mode but the uncoded 4800 bps (its whole-block decode
// applies the relocked corrections to the copy instead). The 75 bps route is armed by
// this very rule. report_frames is the capture's estimate for the latest gap.
[[nodiscard]] constexpr bool gap_validation_wanted(::modem::common::DataRate data_rate, std::uint32_t report_frames, int missing_half_symbols, bool capture_enabled) noexcept
{
    return data_rate != ::modem::common::DataRate::bps4800 && capture_enabled && probe_step_exceeds_report(report_frames, missing_half_symbols);
}

// Whether a burst's end holds the receiver's NO DCD until the host has drained the rest
// of its payload: every mode but 75 bps, whose adaptive stream delivers its payload
// before the release. The 4800 bps burst holds too, on top of the hold its begin set.
[[nodiscard]] constexpr bool burst_end_holds_release(::modem::common::DataRate data_rate) noexcept
{
    return data_rate != ::modem::common::DataRate::bps75;
}

// The same for a host whose decoder holds a 75 bps burst's own octets to the burst's end for
// its second pass (adaptive_held: the begin's hold_adaptive_payload):
// that burst owes the DTE its payload after the release as well, so its NO DCD is held too.
[[nodiscard]] constexpr bool burst_end_holds_release(::modem::common::DataRate data_rate, bool adaptive_held) noexcept
{
    return adaptive_held || burst_end_holds_release(data_rate);
}

// Whether a burst takes the whole-block route: the uncoded 4800 bps mode, which the
// turbo engine does not carry, decoded whole from the captured audio at its end.
[[nodiscard]] constexpr bool whole_block_route(::modem::common::DataRate data_rate, bool capture_enabled) noexcept
{
    return capture_enabled && data_rate == ::modem::common::DataRate::bps4800;
}

} // namespace modem::m110a
