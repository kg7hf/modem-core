// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

#include "modem/common/status.hpp"
#include "modem/common/types.hpp"

#include <cstddef>
#include <cstdint>

// =============================================================================
// dsp.hpp - generic DSP primitives (FIR, correlate, NCO, mix, resample, decimate)
// =============================================================================
// The dependency-free arithmetic toolbox the front ends, synchronization, and the
// transmitter are built from. Single-shot functions assume zero history; complex_mac
// conjugates the right operand (correlation). Teaching walkthrough:
//   modem/m110a/transmitter-and-dsp-explainer.md
// =============================================================================

namespace modem::common
{

// Single-shot convolution with zero-valued history before input[0]. Streaming callers own overlap-save/history.
[[nodiscard]] Status fir(SampleSpan input, SampleSpan taps, MutableSampleSpan output) noexcept;
[[nodiscard]] Status fir_complex(IQSampleSpan input, SampleSpan taps, MutableIQSampleSpan output) noexcept;
[[nodiscard]] IQSample complex_mac(IQSampleSpan lhs, IQSampleSpan rhs) noexcept;
[[nodiscard]] Status correlate(IQSampleSpan input, IQSampleSpan reference, MutableIQSampleSpan output) noexcept;

class Nco
{
public:
    Nco(float frequency_hz, float sample_rate_hz, float initial_phase_radians = 0.0F) noexcept;
    [[nodiscard]] IQSample next() noexcept;
    void set_frequency(float frequency_hz) noexcept;

    [[nodiscard]] float phase() const noexcept { return mPhase; }

private:
    float mSampleRateHz{};
    float mPhase{};
    float mPhaseIncrement{};
    IQSample mCarrier{1.0F, 0.0F};
    IQSample mPhaseStep{1.0F, 0.0F};
    std::uint16_t mSamplesSinceNormalization{};
};

[[nodiscard]] Status mix(IQSampleSpan input, Nco& oscillator, MutableIQSampleSpan output, bool conjugate_oscillator = false) noexcept;

struct ResampleProgress
{
    std::size_t input_samples_consumed{};
    std::size_t output_samples_written{};
};

// input_phase is relative to input[0]. After the call, discard
// input_samples_consumed samples, retain that sample as the first sample of
// the next input span, and pass the updated fractional phase back unchanged.
[[nodiscard]] Result<ResampleProgress> linear_resample(IQSampleSpan input, float input_per_output, MutableIQSampleSpan output, float& input_phase) noexcept;

// Single-shot convolution with zero-valued history before input[0]. Streaming
// callers own overlap-save/history. A full output span is a normal partial
// stop, consistent with linear_resample.
[[nodiscard]] Result<std::size_t> fir_decimate(IQSampleSpan input, SampleSpan taps, std::uint32_t factor, MutableIQSampleSpan output) noexcept;

} // namespace modem::common
