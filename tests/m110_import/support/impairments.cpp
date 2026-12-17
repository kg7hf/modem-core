// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#include "tests/m110_import/support/impairments.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>

namespace modem_test
{

using ::modem::common::IQSample;
using ::modem::common::IQSampleSpan;
using ::modem::common::linear_resample;
using ::modem::common::MutableIQSampleSpan;
using ::modem::common::Nco;
using ::modem::common::ResampleProgress;
using ::modem::common::Result;
using ::modem::common::Status;
using ::modem::common::StatusCode;

constexpr float two_pi = 6.2831853071795864769F;

DeterministicRng::DeterministicRng(std::uint64_t seed) noexcept : mState{seed == 0U ? 0x9E3779B97F4A7C15ULL : seed} {}

std::uint64_t DeterministicRng::next_u64() noexcept
{
    auto value = mState;
    value ^= value >> 12U;
    value ^= value << 25U;
    value ^= value >> 27U;
    mState = value;
    return value * 0x2545F4914F6CDD1DULL;
}

float DeterministicRng::uniform() noexcept
{
    constexpr double scale = 1.0 / static_cast<double>(1ULL << 53U);
    return static_cast<float>(static_cast<double>(next_u64() >> 11U) * scale);
}

float DeterministicRng::gaussian() noexcept
{
    if (mHasSpare)
    {
        mHasSpare = false;
        return mSpare;
    }

    const auto u1 = std::max(uniform(), 1.0e-12F);
    const auto u2 = uniform();
    const auto magnitude = std::sqrt(-2.0F * std::log(u1));
    const auto angle = two_pi * u2;
    mSpare = magnitude * std::sin(angle);
    mHasSpare = true;
    return magnitude * std::cos(angle);
}

void add_awgn(MutableIQSampleSpan samples, float sigma, DeterministicRng& rng) noexcept
{
    for (auto& sample : samples)
    {
        sample += IQSample{sigma * rng.gaussian(), sigma * rng.gaussian()};
    }
}

void add_cw(MutableIQSampleSpan samples, float amplitude, Nco& oscillator) noexcept
{
    for (auto& sample : samples)
    {
        sample += amplitude * oscillator.next();
    }
}

Status add_adjacent_channel(MutableIQSampleSpan samples, IQSampleSpan interferer, float amplitude, Nco& frequency_offset) noexcept
{
    if (samples.size() != interferer.size())
    {
        return {StatusCode::invalid_argument, "adjacent-channel buffers must have equal length"};
    }

    for (std::size_t index = 0U; index < samples.size(); ++index)
    {
        samples[index] += amplitude * interferer[index] * frequency_offset.next();
    }

    return Status::success();
}

void add_impulses(MutableIQSampleSpan samples, float probability, float amplitude, DeterministicRng& rng) noexcept
{
    const auto clamped = std::clamp(probability, 0.0F, 1.0F);

    for (auto& sample : samples)
    {
        if (rng.uniform() < clamped)
        {
            sample += amplitude * IQSample{rng.gaussian(), rng.gaussian()};
        }
    }
}

void apply_frequency_offset(MutableIQSampleSpan samples, Nco& oscillator) noexcept
{
    for (auto& sample : samples)
    {
        sample *= oscillator.next();
    }
}

Status apply_static_multipath(IQSampleSpan input, MutableIQSampleSpan output, std::span<const std::size_t> delays, std::span<const IQSample> gains) noexcept
{
    if (delays.empty() || delays.size() != gains.size() || output.size() < input.size())
    {
        return {StatusCode::invalid_argument, "multipath taps or output are invalid"};
    }

    for (std::size_t index = 0U; index < input.size(); ++index)
    {
        IQSample result{};

        for (std::size_t path = 0U; path < delays.size(); ++path)
        {
            if (index >= delays[path])
            {
                result += input[index - delays[path]] * gains[path];
            }
        }

        output[index] = result;
    }

    return Status::success();
}

Status apply_deterministic_fading(IQSampleSpan input, MutableIQSampleSpan output, float doppler_hz, float sample_rate_hz, float& phase, DeterministicRng& rng) noexcept
{
    if (sample_rate_hz <= 0.0F || output.size() < input.size())
    {
        return {StatusCode::invalid_argument, "invalid fading buffers/rate"};
    }

    const auto phase_step = two_pi * doppler_hz / sample_rate_hz;
    const auto scatter_phase = two_pi * rng.uniform();

    for (std::size_t index = 0U; index < input.size(); ++index)
    {
        const IQSample fading{0.70710678F * std::cos(phase) + 0.70710678F * std::cos(phase * 0.73F + scatter_phase),
                              0.70710678F * std::sin(phase) + 0.70710678F * std::sin(phase * 1.19F + scatter_phase)};
        output[index] = input[index] * fading;
        phase += phase_step;

        if (phase >= two_pi)
        {
            phase -= two_pi;
        }
    }

    return Status::success();
}

Status WattersonChannel::configure(const WattersonConfig& config) noexcept
{
    if (config.sample_rate_hz <= 0.0F || config.doppler_spread_hz <= 0.0F || config.path_delay_samples >= maximum_delay_samples || config.direct_path_gain < 0.0F || config.delayed_path_gain < 0.0F)
    {
        return {StatusCode::invalid_argument, "invalid Watterson channel configuration"};
    }

    mConfig = config;
    DeterministicRng rng{config.seed};

    for (std::size_t index = 0U; index < oscillator_count; ++index)
    {
        mDirectPhases[index] = two_pi * rng.uniform();
        mDelayedPhases[index] = two_pi * rng.uniform();
        constexpr auto branch_oscillators = oscillator_count / 2U;
        const auto branch_index = index % branch_oscillators;
        const auto direct_angle = 0.5F * 3.14159265358979323846F * (static_cast<float>(branch_index) + 0.5F) / static_cast<float>(branch_oscillators);
        const auto delayed_angle = 0.5F * 3.14159265358979323846F * (static_cast<float>(branch_index) + 0.25F) / static_cast<float>(branch_oscillators);
        mDirectSteps[index] = two_pi * config.doppler_spread_hz * std::cos(direct_angle) / config.sample_rate_hz;
        mDelayedSteps[index] = two_pi * config.doppler_spread_hz * std::cos(delayed_angle) / config.sample_rate_hz;
    }

    mConfigured = true;
    mDelayLine.fill(IQSample{});
    mDelayCursor = 0U;
    return Status::success();
}

void WattersonChannel::skip(std::size_t samples) noexcept
{
    if (!mConfigured)
    {
        return;
    }

    const auto advance = [samples](std::array<float, oscillator_count>& phases, const std::array<float, oscillator_count>& steps)
    {
        for (std::size_t index = 0U; index < oscillator_count; ++index)
        {
            // The phase is a float in [0, 2 pi); the move is made in double so that a long skip does not lose the fraction of a cycle.
            double phase = static_cast<double>(phases[index]) + static_cast<double>(steps[index]) * static_cast<double>(samples);
            phase = std::fmod(phase, static_cast<double>(two_pi));
            phase += phase < 0.0 ? static_cast<double>(two_pi) : 0.0;
            phases[index] = static_cast<float>(phase);
        }
    };

    advance(mDirectPhases, mDirectSteps);
    advance(mDelayedPhases, mDelayedSteps);
    mDelayCursor = (mDelayCursor + samples) % maximum_delay_samples;
}

void WattersonChannel::reset() noexcept
{
    mConfigured = false;
    mDelayLine.fill(IQSample{});
    mDelayCursor = 0U;
}

IQSample WattersonChannel::fading_sample(std::array<float, oscillator_count>& phases, const std::array<float, oscillator_count>& steps) noexcept
{
    constexpr auto branch_oscillators = oscillator_count / 2U;
    float in_phase{};
    float quadrature{};

    for (std::size_t index = 0U; index < oscillator_count; ++index)
    {
        auto& branch = index < branch_oscillators ? in_phase : quadrature;
        branch += std::cos(phases[index]);
        phases[index] += steps[index];

        if (phases[index] >= two_pi)
        {
            phases[index] -= two_pi;
        }
        else if (phases[index] < 0.0F)
        {
            phases[index] += two_pi;
        }
    }

    return IQSample{in_phase, quadrature} / std::sqrt(static_cast<float>(branch_oscillators));
}

Status WattersonChannel::process(IQSampleSpan input, MutableIQSampleSpan output, std::span<float> path_power) noexcept
{
    if (!mConfigured || output.size() < input.size())
    {
        return {StatusCode::invalid_argument, "Watterson channel is not configured or output is too small"};
    }

    for (std::size_t index = 0U; index < input.size(); ++index)
    {
        mDelayLine[mDelayCursor] = input[index];
        const auto delayed_index = (mDelayCursor + maximum_delay_samples - mConfig.path_delay_samples) % maximum_delay_samples;
        const auto direct_fading = fading_sample(mDirectPhases, mDirectSteps);
        const auto delayed_fading = fading_sample(mDelayedPhases, mDelayedSteps);
        const auto direct_gain = mConfig.direct_path_gain * direct_fading;
        const auto delayed_gain = mConfig.delayed_path_gain * delayed_fading;
        output[index] = direct_gain * input[index] + delayed_gain * mDelayLine[delayed_index];

        if (index < path_power.size())
        {
            // Perfect-CSI MRC sufficient statistic: the total instantaneous path power, independent
            // of the transmitted symbol (a genie combiner aligns both path phases coherently).
            path_power[index] = std::norm(direct_gain) + std::norm(delayed_gain);
        }

        mDelayCursor = (mDelayCursor + 1U) % maximum_delay_samples;
    }

    return Status::success();
}

Result<ResampleProgress> apply_clock_error(IQSampleSpan input, float error_ppm, MutableIQSampleSpan output, float& input_phase) noexcept
{
    const auto ratio = 1.0F + error_ppm * 1.0e-6F;
    return linear_resample(input, ratio, output, input_phase);
}

} // namespace modem_test
