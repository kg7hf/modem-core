// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

#include "modem/common/dsp/dsp.hpp"
#include "modem/common/status.hpp"
#include "modem/common/types.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace modem_test
{

using ::modem::common::IQSample;
using ::modem::common::IQSampleSpan;
using ::modem::common::MutableIQSampleSpan;
using ::modem::common::Nco;
using ::modem::common::ResampleProgress;
using ::modem::common::Result;
using ::modem::common::Status;

class DeterministicRng
{
public:
    explicit DeterministicRng(std::uint64_t seed = 1U) noexcept;
    [[nodiscard]] std::uint64_t next_u64() noexcept;
    [[nodiscard]] float uniform() noexcept;
    [[nodiscard]] float gaussian() noexcept;

private:
    std::uint64_t mState{};
    bool mHasSpare{};
    float mSpare{};
};

void add_awgn(MutableIQSampleSpan samples, float sigma, DeterministicRng& rng) noexcept;
void add_cw(MutableIQSampleSpan samples, float amplitude, Nco& oscillator) noexcept;
[[nodiscard]] Status add_adjacent_channel(MutableIQSampleSpan samples, IQSampleSpan interferer, float amplitude, Nco& frequency_offset) noexcept;
void add_impulses(MutableIQSampleSpan samples, float probability, float amplitude, DeterministicRng& rng) noexcept;
void apply_frequency_offset(MutableIQSampleSpan samples, Nco& oscillator) noexcept;

[[nodiscard]] Status apply_static_multipath(IQSampleSpan input, MutableIQSampleSpan output, std::span<const std::size_t> delays, std::span<const IQSample> gains) noexcept;

// Deterministic two-tone fading approximation for repeatable robustness tests.
// It is not a Watterson/Rayleigh conformance model and must not be used as one.
[[nodiscard]] Status apply_deterministic_fading(IQSampleSpan input, MutableIQSampleSpan output, float doppler_hz, float sample_rate_hz, float& phase, DeterministicRng& rng) noexcept;

struct WattersonConfig
{
    float sample_rate_hz{48000.0F};
    float doppler_spread_hz{1.0F};
    std::size_t path_delay_samples{96U};
    float direct_path_gain{0.70710678F};
    float delayed_path_gain{0.70710678F};
    std::uint64_t seed{1U};
};

// Deterministic sum-of-sinusoids engineering model with two independent,
// equal-average-power Rayleigh paths. Portable tests qualify circularity,
// power, fourth moment, path independence, and one Doppler autocorrelation
// point. This is not a complete ITU-R F.520-2 mask qualification and must not
// be represented as conformance evidence.
class WattersonChannel
{
public:
    static constexpr std::size_t oscillator_count = 16U;
    static constexpr std::size_t maximum_delay_samples = 512U;

    [[nodiscard]] Status configure(const WattersonConfig& config) noexcept;
    // path_power (optional; empty = not recorded, byte-identical): per input sample, the
    // instantaneous total path power |direct_gain*direct_fade|^2 + |delayed_gain*delayed_fade|^2 -
    // the perfect-CSI maximal-ratio-combining sufficient statistic for a genie acquisition bound.
    [[nodiscard]] Status process(IQSampleSpan input, MutableIQSampleSpan output, std::span<float> path_power = {}) noexcept;
    // A stretch of `samples` input samples that are all zero, with the delay line already quiet (every sample in it zero): the fading phases move on as process() would move them over that
    // many samples (to float rounding) and the delay cursor with them, without computing the fading of each sample. For a streaming caller whose signal is silent for most of its time.
    void skip(std::size_t samples) noexcept;
    void reset() noexcept;

private:
    [[nodiscard]] IQSample fading_sample(std::array<float, oscillator_count>& phases, const std::array<float, oscillator_count>& steps) noexcept;

    WattersonConfig mConfig{};
    std::array<float, oscillator_count> mDirectPhases{};
    std::array<float, oscillator_count> mDelayedPhases{};
    std::array<float, oscillator_count> mDirectSteps{};
    std::array<float, oscillator_count> mDelayedSteps{};
    std::array<IQSample, maximum_delay_samples> mDelayLine{};
    std::size_t mDelayCursor{};
    bool mConfigured{};
};

[[nodiscard]] Result<ResampleProgress> apply_clock_error(IQSampleSpan input, float error_ppm, MutableIQSampleSpan output, float& input_phase) noexcept;

} // namespace modem_test
