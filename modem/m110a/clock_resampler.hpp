// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// clock_resampler - a capture re-sampled onto a measured transmit clock.
// =============================================================================
// Resample the capture onto the measured transmit clock:
// output sample m reads the input at ratio * m, so a burst that
// arrived in ratio received samples per transmitted one leaves at the nominal rate, and
// the type-1 receiver, which lags any drift, receives a clock-free burst. The capture's first
// sample is the pivot. Each output sample is a 64-tap Blackman-windowed sinc over the
// input (the harness's half of 32); input the window reaches past either end is zero.
// Positions are double: at a million samples a float resolves only to a sixteenth.
// Explainer: modem/m110a/two-pass-receiver-explainer.md.
// Host-only, like the turbo engine: the unit compiles to nothing unless
// M110_BODY_RECEIVER_CIR_ENGINE is set, and the embedded build leaves it off.
// =============================================================================
#pragma once

#include "modem/m110a/transmit_clock.hpp"

#include <cstddef>
#include <span>

namespace modem::m110a
{

#if M110_BODY_RECEIVER_CIR_ENGINE

// Taps either side of the output's position in the input: 32 behind and 32 ahead.
inline constexpr std::size_t clock_resampler_half_taps = 32U;

// output[m] = sum over the taps of input[floor(ratio m) + i] times the windowed sinc at
// ratio m - (floor(ratio m) + i). Any output length; the input the capture, the output
// its own buffer (never the same storage).
void resample_on_clock(std::span<const float> input, ClockRatio ratio, std::span<float> output) noexcept;

#endif // M110_BODY_RECEIVER_CIR_ENGINE

} // namespace modem::m110a
