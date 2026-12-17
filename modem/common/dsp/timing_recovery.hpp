// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

#include "modem/common/status.hpp"
#include "modem/common/types.hpp"

#include <cstddef>
#include <span>

// =============================================================================
// timing_recovery.hpp - RRC taps, matched filter + symbol timing, carrier loop
// =============================================================================
// The waveform-neutral demodulation front end: design the root-raised-cosine
// taps, run the matched filter and recover symbol timing from the sample stream,
// and track residual carrier phase/frequency with a second-order loop.
//
// These functions are waveform-independent. It is shared by the MIL-STD-188-110A serial
// tone, the 110B Appendix C/F high rate, and MIL-STD-188-110D Appendix D, which
// all sit on the same 1800 Hz / 2400 Bd carrier. The 110A body's PREAMBLE
// ACQUISITION - every body_* symbol - is waveform-specific and stays in
// core/synchronization.hpp.
//
// Teaching walkthrough: modem/m110a/synchronization-and-acquisition-explainer.md
// =============================================================================

namespace modem::common
{

// The early-late timing error is divided by the three points' energy, so the loop's gain does
// not depend on the input level. The floor on that energy, which holds the loop still in a fade
// null or in silence, is a fixed fraction of the running mean of the same energy, so it sits at
// the same depth below the signal at every input level. The former
// absolute floor (1e-6) was never reached at the nominal level but bound in fade nulls of a
// signal 30 dB quieter, and moved the loop there, so a quieter radio decoded differently.
//
// timing_energy_floor_ratio  the former floor over the mean three-point energy at the nominal
//                            level (2.3 at -18.3 dBFS, the pathsim level), so the floor sits
//                            where the old one sat at that level;
// timing_energy_mean_gain    the running mean's step: a 4096-symbol time constant, long against
//                            a fade null, so a null does not drag its own floor down;
// timing_energy_guard        keeps exact silence (zero energy, zero error) from dividing by zero.
//
// Used by matched_filter_and_recover_timing and by the streaming twin, BodyAudioStreamFrontend.
inline constexpr float timing_energy_floor_ratio = 1.0e-6F / 2.3F;
inline constexpr float timing_energy_mean_gain = 1.0F / 4096.0F;
inline constexpr float timing_energy_guard = 1.0e-30F;

// One step of the energy floor: updates the running mean with this symbol's three-point energy
// and returns the divisor for its timing error.
[[nodiscard]] inline float timing_error_normalization(float energy, float& running_mean) noexcept
{
    running_mean += timing_energy_mean_gain * (energy - running_mean);
    const auto floor = timing_energy_floor_ratio * running_mean;
    const auto bounded = energy > floor ? energy : floor;
    return bounded > timing_energy_guard ? bounded : timing_energy_guard;
}

struct TimingRecoveryConfig
{
    // The defaults: a 64-symbol search for the sampling phase, a loop gain of 0.02 per symbol
    // and a step correction clamped to a quarter of a sample.
    static constexpr std::size_t default_phase_search_symbols = 64U;
    static constexpr float default_loop_gain = 0.02F;
    static constexpr float default_maximum_step_correction = 0.25F;

    std::size_t samples_per_symbol{2U};
    std::size_t first_symbol_sample{};
    std::size_t phase_search_symbols{default_phase_search_symbols};
    float loop_gain{default_loop_gain};
    float maximum_step_correction{default_maximum_step_correction};
};

struct TimingRecoveryProgress
{
    std::size_t symbols_written{};
    float final_sample_position{};
    float final_step_correction{};
    std::size_t selected_integer_phase{};
};

[[nodiscard]] Status make_root_raised_cosine_taps(std::size_t samples_per_symbol, float rolloff, std::span<float> taps) noexcept;
[[nodiscard]] Result<TimingRecoveryProgress> matched_filter_and_recover_timing(IQSampleSpan input, std::span<const float> matched_filter_taps, const TimingRecoveryConfig& config,
                                                                               MutableIQSampleSpan filtered_scratch, MutableIQSampleSpan recovered_symbols,
                                                                               MutableIQSampleSpan recovered_half_symbols = {}) noexcept;

class CarrierTracker
{
public:
    static constexpr float default_maximum_frequency_radians_per_symbol = 0.31415926535897932385F;

    [[nodiscard]] Status configure(float proportional_gain, float integral_gain, float maximum_frequency_radians_per_symbol = default_maximum_frequency_radians_per_symbol) noexcept;
    void reset(float phase_radians = 0.0F, float frequency_radians_per_symbol = 0.0F) noexcept;
    // Restore a previously observed (phase, frequency) verbatim, without the
    // wrap/clamp that reset() applies. The caller supplies values that are
    // already the tracker's own post-update output, so re-wrapping is skipped to
    // keep a restored state bit-identical to the state it was captured from.
    void restore(float phase_radians, float frequency_radians_per_symbol) noexcept;
    [[nodiscard]] IQSample update(IQSample input, IQSample decision) noexcept;
    void advance() noexcept;

    [[nodiscard]] float phase_radians() const noexcept { return mPhaseRadians; }

    [[nodiscard]] float frequency_radians_per_symbol() const noexcept { return mFrequencyRadiansPerSymbol; }

    [[nodiscard]] float maximum_frequency_radians_per_symbol() const noexcept { return mMaximumFrequencyRadiansPerSymbol; }

private:
    float mProportionalGain{};
    float mIntegralGain{};
    float mPhaseRadians{};
    float mFrequencyRadiansPerSymbol{};
    float mMaximumFrequencyRadiansPerSymbol{default_maximum_frequency_radians_per_symbol};
};

} // namespace modem::common
