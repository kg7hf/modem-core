// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once
#include "modem/common/status.hpp"
#include "modem/common/types.hpp"

#include "modem/m141/profiles/ale_2g_profile.hpp"

#include <cstddef>
#include <cstdint>
#include <span>

// =============================================================================
// tone_synth.hpp - 2G ALE 8-ary FSK tone synthesis (MIL-STD-188-141D A.5.1.2)
// =============================================================================
// The last transmit stage: tribit symbols -> 48 kHz float audio. One tone on the
// air at a time, 8 ms each, phase continuous, with the tone-to-tone transitions
// falling on waveform maxima (zero slope) as A.5.1.2 requires.
//
// Why this is exact rather than approximate. At 48 kHz a symbol is exactly 384
// samples, and every ALE tone closes a whole number of cycles in that time
// (750 Hz -> 6 cycles, 1000 -> 8, 1250 -> 10, 1500 -> 12, 1750 -> 14, 2000 -> 16,
// 2250 -> 18, 2500 -> 20). Both facts are static_asserts in the profile header. So
// each symbol may be generated from phase 0 of a COSINE:
//   - phase 0 of a cosine is a maximum with zero slope - the transition point the
//     standard names;
//   - and because the tone closes whole cycles, the waveform arrives back at that
//     same maximum at the end of the symbol, so the next symbol continues it
//     without a phase step, whatever tone follows.
// That means no phase accumulator, no drift over a long transmission, and a symbol
// whose samples depend only on its tribit - which also makes the renderer trivially
// table-driven later if a target needs lower synthesis cost.
//
// Caller-owned buffers throughout (std::span): no allocation, no internal state,
// re-entrant - safe on the embedded targets.
// =============================================================================

namespace modem::m141
{

// Default peak amplitude. Well below full scale so a transmit chain can add gain
// without clipping; the standard constrains relative tone amplitude (2.0 dB range),
// not an absolute level.
inline constexpr float ale_default_amplitude = 0.5F;

// Render one tribit symbol. `audio` must be exactly ale_samples_per_symbol long.
[[nodiscard]] ::modem::common::Status ale_render_symbol(std::uint8_t symbol, float amplitude, std::span<float> audio) noexcept;

// Render a symbol sequence back to back. `audio` must hold at least
// symbols.size() * ale_samples_per_symbol samples; returns how many were written.
[[nodiscard]] ::modem::common::Result<std::size_t> ale_render_symbols(std::span<const std::uint8_t> symbols, float amplitude, std::span<float> audio) noexcept;

} // namespace modem::m141
