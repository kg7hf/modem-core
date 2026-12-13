// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

/*
================================================================================
dsp.cpp - generic signal-processing toolbox (no waveform knowledge)
================================================================================
The low-level kernels the waveform-aware code is assembled from: fir/fir_complex
(convolution), complex_mac/correlate (the correlation kernel + sliding correlator),
Nco/mix (complex carrier + frequency shift), linear_resample/fir_decimate (rate
change). All allocation-free and dependency-free (only types/status). Two conventions:
complex_mac conjugates the right operand (correlation, not convolution), and every
single-shot function assumes zero history before input[0] - streaming callers own
overlap-save. Used by the front ends, synchronization, and any host resampler.
Teaching walkthrough: modem/m110a/transmitter-and-dsp-explainer.md
================================================================================
*/

#include "modem/common/dsp/dsp.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <numeric>

namespace modem::common
{
constexpr float two_pi = 6.2831853071795864769F;

static float wrap_phase(float phase) noexcept
{
    if (phase >= two_pi || phase < 0.0F)
    {
        phase = std::fmod(phase, two_pi);

        if (phase < 0.0F)
        {
            phase += two_pi;
        }
    }

    return phase;
}

Status fir(SampleSpan input, SampleSpan taps, MutableSampleSpan output) noexcept
{
    if (taps.empty())
    {
        return {StatusCode::invalid_argument, "FIR taps are empty"};
    }

    if (output.size() < input.size())
    {
        return {StatusCode::buffer_too_small, "FIR output too small"};
    }

    for (std::size_t index = 0U; index < input.size(); ++index)
    {
        float accumulator = 0.0F;
        const auto count = std::min(index + 1U, taps.size());

        for (std::size_t tap = 0U; tap < count; ++tap)
        {
            accumulator += input[index - tap] * taps[tap];
        }

        output[index] = accumulator;
    }

    return Status::success();
}

Status fir_complex(IQSampleSpan input, SampleSpan taps, MutableIQSampleSpan output) noexcept
{
    if (taps.empty())
    {
        return {StatusCode::invalid_argument, "complex FIR taps are empty"};
    }

    if (output.size() < input.size())
    {
        return {StatusCode::buffer_too_small, "complex FIR output too small"};
    }

    for (std::size_t index = 0U; index < input.size(); ++index)
    {
        IQSample accumulator{};
        const auto count = std::min(index + 1U, taps.size());

        for (std::size_t tap = 0U; tap < count; ++tap)
        {
            accumulator += input[index - tap] * taps[tap];
        }

        output[index] = accumulator;
    }

    return Status::success();
}

IQSample complex_mac(IQSampleSpan lhs, IQSampleSpan rhs) noexcept
{
    // Conjugated correlation as a strict left-to-right fold. inner_product (never
    // std::reduce / transform_reduce, whose unspecified order would make the float
    // sum non-deterministic); byte-identical to the accumulate loop it replaces.
    const auto count = std::min(lhs.size(), rhs.size());
    return std::inner_product(lhs.begin(), lhs.begin() + static_cast<std::ptrdiff_t>(count), rhs.begin(), IQSample{}, std::plus<>{},
                              [](IQSample left, IQSample right) noexcept { return left * std::conj(right); });
}

// -----------------------------------------------------------------------------
// complex_mac / correlate  (the correlation kernel + sliding correlator)
// -----------------------------------------------------------------------------
// 50K view: Measure how strongly two complex signals line up, at one shift and at
//   every shift.
// Detailed view: complex_mac = sum lhs*conj(rhs) (the conjugate is what makes it a
//   correlation, not a convolution). correlate slides the reference across the input
//   and writes one complex_mac per offset - the kernel acquisition uses to find the
//   preamble peak.
// 5th-grade view: A tape-measure that compares two signals, run at every position.
// -----------------------------------------------------------------------------
Status correlate(IQSampleSpan input, IQSampleSpan reference, MutableIQSampleSpan output) noexcept
{
    if (reference.empty() || input.size() < reference.size() || output.size() < input.size() - reference.size() + 1U)
    {
        return {StatusCode::invalid_argument, "invalid correlation buffers"};
    }

    const auto count = input.size() - reference.size() + 1U;

    for (std::size_t index = 0U; index < count; ++index)
    {
        output[index] = complex_mac(input.subspan(index, reference.size()), reference);
    }

    return Status::success();
}

Nco::Nco(float frequency_hz, float sample_rate_hz, float initial_phase_radians) noexcept
    : mSampleRateHz{sample_rate_hz}, mPhase{wrap_phase(initial_phase_radians)}, mCarrier{rmath::cos(mPhase), rmath::sin(mPhase)}
{
    set_frequency(frequency_hz);
}

// -----------------------------------------------------------------------------
// Nco::next  (numerically-controlled oscillator, one sample)
// -----------------------------------------------------------------------------
// 50K view: Produce the next unit complex carrier sample e^{j*omega*n}.
// Detailed view: Advance a unit phasor by a fixed per-sample increment, renormalizing
//   every 256 samples so float rounding cannot shrink it. Renormalizing on a fixed
//   SAMPLE COUNT (not time) keeps the output independent of stream chunking. mix()
//   multiplies a signal by this (or its conjugate) to shift frequency.
// 5th-grade view: A steady tuning-fork tone the mixer uses to shift a signal's pitch.
// -----------------------------------------------------------------------------
IQSample Nco::next() noexcept
{
    const auto sample = mCarrier;
    mPhase = wrap_phase(mPhase + mPhaseIncrement);
    mCarrier *= mPhaseStep;
    ++mSamplesSinceNormalization;

    if (mSamplesSinceNormalization == 256U)
    {
        const auto magnitude = std::abs(mCarrier);

        if (magnitude > 0.0F)
        {
            mCarrier /= magnitude;
        }

        mSamplesSinceNormalization = 0U;
    }

    return sample;
}

void Nco::set_frequency(float frequency_hz) noexcept
{
    mPhaseIncrement = mSampleRateHz > 0.0F ? two_pi * frequency_hz / mSampleRateHz : 0.0F;
    mPhaseStep = {rmath::cos(mPhaseIncrement), rmath::sin(mPhaseIncrement)};
}

Status mix(IQSampleSpan input, Nco& oscillator, MutableIQSampleSpan output, bool conjugate_oscillator) noexcept
{
    if (output.size() < input.size())
    {
        return {StatusCode::buffer_too_small, "mixer output too small"};
    }

    for (std::size_t index = 0U; index < input.size(); ++index)
    {
        const auto carrier = oscillator.next();
        output[index] = input[index] * (conjugate_oscillator ? std::conj(carrier) : carrier);
    }

    return Status::success();
}

// -----------------------------------------------------------------------------
// linear_resample  (fractional sample-rate change, streaming)
// -----------------------------------------------------------------------------
// 50K view: Change the sample rate by linear interpolation, carrying the fractional
//   phase across calls.
// Detailed view: Walk an interpolation position by input_per_output, blending adjacent
//   samples; return how many inputs were consumed and update input_phase so a streaming
//   caller continues seamlessly (discard consumed samples, keep the last, pass phase back).
// 5th-grade view: Replay a little faster/slower, smoothing between samples so it isn't choppy.
// -----------------------------------------------------------------------------
Result<ResampleProgress> linear_resample(IQSampleSpan input, float input_per_output, MutableIQSampleSpan output, float& input_phase) noexcept
{
    if (input.size() < 2U || input_per_output <= 0.0F || input_phase < 0.0F)
    {
        return Status{StatusCode::invalid_argument, "invalid resampler input or ratio"};
    }

    std::size_t written = 0U;
    auto position = input_phase;

    while (written < output.size() && position < static_cast<float>(input.size() - 1U))
    {
        const auto whole = static_cast<std::size_t>(position);
        const auto fraction = position - static_cast<float>(whole);
        output[written++] = input[whole] * (1.0F - fraction) + input[whole + 1U] * fraction;
        position += input_per_output;
    }

    const auto consumed = std::min(static_cast<std::size_t>(position), input.size() - 1U);
    input_phase = position - static_cast<float>(consumed);
    return ResampleProgress{consumed, written};
}

Result<std::size_t> fir_decimate(IQSampleSpan input, SampleSpan taps, std::uint32_t factor, MutableIQSampleSpan output) noexcept
{
    if (factor == 0U || taps.empty())
    {
        return Status{StatusCode::invalid_argument, "invalid decimator factor or taps"};
    }

    std::size_t written = 0U;

    for (std::size_t index = factor - 1U; index < input.size(); index += factor)
    {
        if (written >= output.size())
        {
            return written;
        }

        IQSample accumulator{};
        const auto count = std::min(index + 1U, taps.size());

        for (std::size_t tap = 0U; tap < count; ++tap)
        {
            accumulator += input[index - tap] * taps[tap];
        }

        output[written++] = accumulator;
    }

    return written;
}

} // namespace modem::common
