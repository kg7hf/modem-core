// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

// -----------------------------------------------------------------------------
// input_normalization.hpp - per-burst input level normalisation for the M110A
// receive chain.
// -----------------------------------------------------------------------------
// 50K view: The receiver's level-dependent constants live in the symbol domain and
//   were sized for a trained channel power near 1.0 (the pathsim pin, -18.3 dBFS):
//   the CIR noise-variance floor (1e-3), the anchor channel-power guard (0.05), the
//   probe noise floor (0.01), the turbo row-weight floor. The chain had no input
//   normalisation, so a 5-6 dB quieter input on a fading channel pinned the noise
//   estimate to its floor and froze CIR anchors in every fade: hardware captures and
//   development PathSim captures that decode exactly at -22 dBFS collapse near -26 dBFS.
//   Scaling every constant by 0.1 moved the cliff by
//   11 dB, so the dependence is entirely those constants.
// Detailed view: Each burst is scaled once so that the mean power of the preamble
//   training span equals input_reference_power. The gain is fixed for the burst,
//   applied to the retained training span, to the samples already in the ring from
//   the training start on, and to every later sample, and it is bounded so silence or
//   a false acquisition cannot blow the stream up. Downstream, every constant keeps
//   its designed meaning at any input level; the tracking loops (timing, carrier,
//   preamble correlation) are scale-invariant and unaffected.
// 5th-grade view: Turn the volume knob once at the start of each message so the
//   decoder always hears it at the loudness it was built for.
// -----------------------------------------------------------------------------

#include "modem/common/convert.hpp"
#include "modem/common/types.hpp"

#include <cmath>
#include <cstddef>

namespace modem::m110a
{

// Mean |x|^2 over the training span after normalisation. 1.0 is the operating point the
// constants were tuned at (trained channel power 1.1 at the pathsim pin; 0.48 at the
// lane's -22 dBFS captures, which sit 3 dB inside the cliff without normalisation).
inline constexpr float input_reference_power = 1.0F;

// Gain bounds, +/-36 dB: a bounded correction, never an amplifier for silence.
inline constexpr float input_gain_minimum = 1.0F / 64.0F;
inline constexpr float input_gain_maximum = 64.0F;

// The TOTAL gain, from raw samples, that brings the span's mean power to
// input_reference_power, within the bounds. applied_gain is the gain the span's
// samples already carry (the retained ring may still hold the previous burst's gain
// when a new preamble is found inside it); the raw power is recovered through it, so
// the bounds always apply to the total and never compound across bursts. 1.0 when the
// span is empty or carries no power.
[[nodiscard]] inline float input_normalization_gain(::modem::common::IQSampleSpan samples, float applied_gain = 1.0F) noexcept
{
    if (samples.empty() || !(applied_gain > 0.0F) || !std::isfinite(applied_gain))
    {
        return 1.0F;
    }

    float power = 0.0F;

    for (const auto& sample : samples)
    {
        power += std::norm(sample);
    }

    power /= ::modem::common::as_real(samples.size()) * applied_gain * applied_gain;

    if (!(power > 0.0F) || !std::isfinite(power))
    {
        return 1.0F;
    }

    const auto gain = std::sqrt(input_reference_power / power);
    return gain < input_gain_minimum ? input_gain_minimum : gain > input_gain_maximum ? input_gain_maximum : gain;
}

} // namespace modem::m110a
