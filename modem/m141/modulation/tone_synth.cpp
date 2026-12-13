// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#include "modem/m141/modulation/tone_synth.hpp"

#include "modem/common/constants.hpp"
#include "modem/common/convert.hpp"
#include "modem/common/types.hpp"

#include <cmath>

// =============================================================================
// tone_synth.cpp - 8-ary FSK tone generation
// =============================================================================
// The angle is formed as 2*pi * cycles * n / samples_per_symbol rather than
// 2*pi * f * n / fs. The two are equal for these tones, but the first keeps the
// argument bounded to one symbol (n < 384) and its phase exact at the symbol
// boundary, so no rounding accumulates across a transmission.
//
// SINGLE PRECISION THROUGHOUT, and deliberately so. An earlier version formed the
// angle in `double` and called `std::cos(double)` once per sample. That is 384
// double-precision transcendentals per 8 ms symbol, and the Cortex-M33 targets
// (STM32L552/U545) have no double-precision FPU - every one of them would be a
// software-emulated call on the transmit path. `common/real.hpp` exists precisely to
// stop this: `real_ops<float>::cos` binds explicitly to `cosf`, so no promotion happens.
//
// `real_ops<float>` and not `rmath`: `rmath` is `real_ops<Real>`, the modem-wide
// scalar seam that a future fixed-point Real (Q15/Q31 on the M33 CORDIC) would
// re-point. This path cannot follow it - the platform audio seam is
// `std::span<const float>` by definition (platform/audio.hpp), so ALE is single
// precision by construction rather than by configuration. Naming `real_ops<float>`
// directly states that this is a float-locked boundary, not a knob to be re-pointed.
//
// Precision is not at risk here. The argument never exceeds 2*pi*20 ~ 126 radians
// (2500 Hz is 20 cycles per symbol), where a float ulp is ~1e-5 radians - four orders
// below the +/-1 Hz tone accuracy A.5.1.2 asks for, and the angle is rebuilt from zero
// every symbol rather than accumulated, so nothing drifts across a transmission.
// =============================================================================

namespace modem::m141
{

::modem::common::Status ale_render_symbol(std::uint8_t symbol, float amplitude, std::span<float> audio) noexcept
{
    if (audio.size() < ale_samples_per_symbol)
    {
        return ::modem::common::Status{::modem::common::StatusCode::buffer_too_small, "ale_render_symbol: audio must be exactly one symbol long"};
    }

    // An over-sized buffer is a different mistake from an under-sized one, and saying
    // `buffer_too_small` about a buffer that is too LARGE sends a caller looking in the
    // wrong place. The `!=` test is right; collapsing both to one code was not.
    if (audio.size() > ale_samples_per_symbol)
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_render_symbol: audio must be exactly one symbol long"};
    }

    if (symbol >= ale_tone_count)
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_render_symbol: tribit out of range"};
    }

    // A non-finite amplitude would be written straight into the caller's buffer and
    // then into a transmitter. Rejected here rather than discovered on the air.
    if (!std::isfinite(amplitude))
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_render_symbol: amplitude must be finite"};
    }

    constexpr float samples_per_symbol{ale_samples_per_symbol}; // 384, exact in float
    const std::uint32_t cycles = ale_cycles_per_symbol(ale_tone_for_symbol(symbol));
    const float radians_per_sample = (::modem::common::two_pi * ::modem::common::as_real(cycles)) / samples_per_symbol; // (2 pi c) / 384, as shipped

    for (std::size_t sample = 0U; sample < ale_samples_per_symbol; ++sample)
    {
        // Cosine: sample 0 is a maximum with zero slope (A.5.1.2's transition point),
        // and whole cycles per symbol return it there at the boundary.
        audio[sample] = amplitude * ::modem::common::real_ops<float>::cos(radians_per_sample * ::modem::common::as_real(sample));
    }

    return ::modem::common::Status::success();
}

::modem::common::Result<std::size_t> ale_render_symbols(std::span<const std::uint8_t> symbols, float amplitude, std::span<float> audio) noexcept
{
    const std::size_t required = symbols.size() * ale_samples_per_symbol;

    if (audio.size() < required)
    {
        return ::modem::common::Status{::modem::common::StatusCode::buffer_too_small, "ale_render_symbols: audio too small for the symbol sequence"};
    }

    // Each symbol fills the next symbol-length slice of what remains.
    std::span<float> remaining = audio.first(required);

    for (const std::uint8_t symbol : symbols)
    {
        const ::modem::common::Status status = ale_render_symbol(symbol, amplitude, remaining.first(ale_samples_per_symbol));

        if (!status.is_ok())
        {
            return status;
        }

        remaining = remaining.subspan(ale_samples_per_symbol);
    }

    return required;
}

} // namespace modem::m141
