// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

/*
================================================================================
timing_recovery.cpp - the waveform-neutral demodulation front end
================================================================================
WHAT THIS IS
------------
make_root_raised_cosine_taps  - the energy-normalized RRC pulse the receivers match
                                against and the Appendix D transmitter shapes with
                                (the 110A transmitter's 0.25 pulse is a table of exact
                                values, m110a/body_shaping_pulse.hpp).
matched_filter_and_recover_timing - matched filter plus symbol-timing recovery
                                over a sample stream; returns the symbol decisions
                                and where the loop left the timing phase.
CarrierTracker                - second-order phase/frequency loop closing on the
                                residual carrier after timing is locked.

It moved here from core/synchronization.cpp, which keeps the 110A body preamble
acquisition (every body_* symbol). The two halves shared no types: this one
mentions no Body* type at all, which is what made the split clean.

ON THE TWO LOCAL HELPERS
------------------------
wrap_phase and interpolate are file-local by deliberate choice, not oversight.
This repository carries THREE different functions named wrap_phase, and they are
not interchangeable:
  core/synchronization.cpp  wraps to (-pi, pi] with a while loop - any input
  core/shared/dsp/dsp.cpp   wraps to [0, 2*pi) with fmod - NCO phase
  appendix-d/rx/receiver.cpp wraps to (-pi, pi] with ONE conditional - assumes
                            the input is already within +-2*pi
Hoisting "the" wrap_phase into a shared header would silently change behaviour at
whichever call sites did not get the variant they were written against, one of
them on the Rev D conformance path. The copy below is the exact while-loop
variant this code has always used, character for character.

WORKED EXAMPLE / DEEP DIVE
--------------------------
    modem/m110a/synchronization-and-acquisition-explainer.md
================================================================================
*/

#include "modem/common/dsp/timing_recovery.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <numbers>
#include <span>

namespace modem::common
{

constexpr float pi = std::numbers::pi_v<float>;
constexpr float two_pi = 2.0F * pi;

static float wrap_phase(float phase) noexcept
{
    while (phase > pi)
    {
        phase -= two_pi;
    }

    while (phase < -pi)
    {
        phase += two_pi;
    }

    return phase;
}

// `position` is DOUBLE, not float: it is the ABSOLUTE sample position, which grows
// unbounded across a long capture (samples_per_symbol per symbol). A float32 loses
// integer precision past 2^24 samples and, past 2^26, cannot even represent the
// samples_per_symbol advance exactly (20 is not a multiple of the ULP 8 there), so the
// float accumulator walked the sampling instant off the symbol grid and a >~23-minute
// capture decoded at chance (the timing cliff at 2^26 samples). double is exact to 2^52
// (millennia of 48 kHz audio); the fraction handed to the linear interpolator is float.
static IQSample interpolate(IQSampleSpan samples, double position) noexcept
{
    const auto lower = static_cast<std::size_t>(position);
    const auto fraction = static_cast<float>(position - static_cast<double>(lower));
    return samples[lower] + fraction * (samples[lower + 1U] - samples[lower]);
}

Status make_root_raised_cosine_taps(std::size_t samples_per_symbol, float rolloff, std::span<float> taps) noexcept
{
    if (samples_per_symbol < 2U || rolloff <= 0.0F || rolloff > 1.0F || taps.size() < 3U || (taps.size() & 1U) == 0U)
    {
        return {StatusCode::invalid_argument, "invalid root-raised-cosine filter request"};
    }

    const auto center = static_cast<float>(taps.size() - 1U) * 0.5F;
    float energy{};

    for (std::size_t index = 0U; index < taps.size(); ++index)
    {
        const auto time = (static_cast<float>(index) - center) / static_cast<float>(samples_per_symbol);
        float value{};

        if (std::fabs(time) < 1.0e-6F)
        {
            value = 1.0F + rolloff * (4.0F / pi - 1.0F);
        }
        else if (std::fabs(std::fabs(4.0F * rolloff * time) - 1.0F) < 1.0e-5F)
        {
            const auto angle = pi / (4.0F * rolloff);
            const float scale = rolloff / std::numbers::sqrt2_v<float>;
            value = scale * ((1.0F + 2.0F / pi) * rmath::sin(angle) + (1.0F - 2.0F / pi) * rmath::cos(angle));
        }
        else
        {
            const auto numerator = rmath::sin(pi * time * (1.0F - rolloff)) + 4.0F * rolloff * time * rmath::cos(pi * time * (1.0F + rolloff));
            const auto denominator = pi * time * (1.0F - 16.0F * rolloff * rolloff * time * time);
            value = numerator / denominator;
        }

        taps[index] = value;
        energy += value * value;
    }

    if (energy <= 0.0F)
    {
        return {StatusCode::internal_error, "root-raised-cosine filter has no energy"};
    }

    const auto normalization = 1.0F / rmath::sqrt(energy);

    for (auto& tap : taps)
    {
        tap *= normalization;
    }

    return Status::success();
}

// -----------------------------------------------------------------------------
// matched_filter_and_recover_timing
// -----------------------------------------------------------------------------
// 50K view: Run the matched filter, find the best sampling phase, then track
//   symbol timing with an early/late loop and emit recovered symbols (+ optional
//   T/2 half-symbols).
// Detailed view: (1) FIR-filter the input with the RRC taps. (2) Coarse timing:
//   try each integer sub-sample phase over phase_search_symbols and keep the one
//   with the most energy. (3) Fine timing: at each symbol interpolate early,
//   on_time, late; the Gardner-style error Re{(late-early)*conj(on_time)} nudges
//   the sampling position (clamped) on top of the ~2 samples/symbol advance. The
//   on_time value is the recovered symbol; (early,on_time) is the T/2 pair.
// 5th-grade view: Slide your finger along the wave to land on each peak; if you
//   drift early or late, nudge back on beat.
// -----------------------------------------------------------------------------
Result<TimingRecoveryProgress> matched_filter_and_recover_timing(IQSampleSpan input, std::span<const float> matched_filter_taps, const TimingRecoveryConfig& config,
                                                                 MutableIQSampleSpan filtered_scratch, MutableIQSampleSpan recovered_symbols, MutableIQSampleSpan recovered_half_symbols) noexcept
{
    if (config.samples_per_symbol < 2U || config.phase_search_symbols == 0U || config.loop_gain < 0.0F || config.maximum_step_correction <= 0.0F || matched_filter_taps.empty() ||
        filtered_scratch.size() < input.size() || recovered_symbols.empty() || (!recovered_half_symbols.empty() && recovered_half_symbols.size() < recovered_symbols.size() * 2U) ||
        input.size() < matched_filter_taps.size() + config.samples_per_symbol)
    {
        return Status{StatusCode::invalid_argument, "invalid matched-filter timing-recovery request"};
    }

    for (std::size_t output_index = 0U; output_index < input.size(); ++output_index)
    {
        IQSample sum{};
        const auto available_taps = std::min(output_index + 1U, matched_filter_taps.size());

        for (std::size_t tap = 0U; tap < available_taps; ++tap)
        {
            sum += matched_filter_taps[tap] * input[output_index - tap];
        }

        filtered_scratch[output_index] = sum;
    }

    const auto half_symbol = static_cast<float>(config.samples_per_symbol) * 0.5F;

    if (config.first_symbol_sample < static_cast<std::size_t>(std::ceil(half_symbol)) || config.first_symbol_sample + config.samples_per_symbol >= input.size())
    {
        return Status{StatusCode::invalid_argument, "timing-recovery first-symbol sample is out of range"};
    }

    std::size_t selected_phase{};
    float best_energy = -1.0F;

    for (std::size_t phase = 0U; phase < config.samples_per_symbol; ++phase)
    {
        float energy{};
        std::size_t samples{};

        for (std::size_t symbol = 0U; symbol < config.phase_search_symbols; ++symbol)
        {
            const auto index = config.first_symbol_sample + phase + symbol * config.samples_per_symbol;

            if (index >= input.size())
            {
                break;
            }

            energy += std::norm(filtered_scratch[index]);
            ++samples;
        }

        if (samples != 0U)
        {
            energy /= static_cast<float>(samples);
        }

        if (energy > best_energy)
        {
            best_energy = energy;
            selected_phase = phase;
        }
    }

    auto position = static_cast<double>(config.first_symbol_sample + selected_phase); // absolute sample position (double: exact over a long capture, see interpolate)
    float final_correction{};
    float energy_mean{}; // the running mean behind the timing error's energy floor (timing_error_normalization)
    std::size_t written{};

    while (written < recovered_symbols.size() && position >= static_cast<double>(half_symbol) && position + static_cast<double>(half_symbol) + 1.0 < static_cast<double>(input.size()))
    {
        const auto early = interpolate(filtered_scratch.first(input.size()), position - static_cast<double>(half_symbol));
        const auto on_time = interpolate(filtered_scratch.first(input.size()), position);
        const auto late = interpolate(filtered_scratch.first(input.size()), position + static_cast<double>(half_symbol));
        recovered_symbols[written] = on_time;

        if (!recovered_half_symbols.empty())
        {
            recovered_half_symbols[written * 2U] = early;
            recovered_half_symbols[written * 2U + 1U] = on_time;
        }

        ++written;
        const auto timing_error = std::real((late - early) * std::conj(on_time));
        const auto normalization = timing_error_normalization(std::norm(early) + std::norm(on_time) + std::norm(late), energy_mean);
        final_correction = std::clamp(config.loop_gain * timing_error / normalization, -config.maximum_step_correction, config.maximum_step_correction);
        position += static_cast<double>(config.samples_per_symbol) + static_cast<double>(final_correction);
    }

    if (written == 0U)
    {
        return Status{StatusCode::unavailable, "timing recovery produced no symbols"};
    }

    return TimingRecoveryProgress{written, static_cast<float>(position), final_correction, selected_phase}; // final_sample_position is diagnostic (no caller reads it)
}

Status CarrierTracker::configure(float proportional_gain, float integral_gain, float maximum_frequency_radians_per_symbol) noexcept
{
    if (!std::isfinite(proportional_gain) || !std::isfinite(integral_gain) || !std::isfinite(maximum_frequency_radians_per_symbol) || proportional_gain < 0.0F || integral_gain < 0.0F ||
        maximum_frequency_radians_per_symbol <= 0.0F || maximum_frequency_radians_per_symbol > pi)
    {
        return {StatusCode::invalid_argument, "carrier tracker configuration is invalid"};
    }

    mProportionalGain = proportional_gain;
    mIntegralGain = integral_gain;
    mMaximumFrequencyRadiansPerSymbol = maximum_frequency_radians_per_symbol;
    mFrequencyRadiansPerSymbol = std::clamp(mFrequencyRadiansPerSymbol, -mMaximumFrequencyRadiansPerSymbol, mMaximumFrequencyRadiansPerSymbol);
    return Status::success();
}

void CarrierTracker::reset(float phase_radians, float frequency_radians_per_symbol) noexcept
{
    mPhaseRadians = std::isfinite(phase_radians) ? wrap_phase(phase_radians) : 0.0F;
    mFrequencyRadiansPerSymbol = std::isfinite(frequency_radians_per_symbol) ? std::clamp(frequency_radians_per_symbol, -mMaximumFrequencyRadiansPerSymbol, mMaximumFrequencyRadiansPerSymbol) : 0.0F;
}

void CarrierTracker::restore(float phase_radians, float frequency_radians_per_symbol) noexcept
{
    mPhaseRadians = phase_radians;
    mFrequencyRadiansPerSymbol = frequency_radians_per_symbol;
}

// -----------------------------------------------------------------------------
// CarrierTracker::update  (decision-directed 2nd-order carrier PLL)
// -----------------------------------------------------------------------------
// 50K view: Remove residual carrier phase/frequency during demodulation, learning
//   from each symbol decision.
// Detailed view: Derotate the input by the current phase; form the phase error
//   arg(corrected*conj(decision)); integrate it into the frequency estimate
//   (clamped to +/- max rad/symbol); advance the phase by frequency +
//   proportional*error. advance() free-wheels the phase for known/skipped
//   symbols; reset() wraps/clamps a fresh state; restore() re-installs a captured
//   state bit-for-bit (no re-wrap) for exact streaming replay.
// 5th-grade view: Keep gently turning a dial so each symbol lands upright; if the
//   dial keeps needing the same turn, learn that drift and turn ahead of it.
// -----------------------------------------------------------------------------
IQSample CarrierTracker::update(IQSample input, IQSample decision) noexcept
{
    const auto corrected = input * std::polar(1.0F, -mPhaseRadians);
    const auto error = std::arg(corrected * std::conj(decision));
    mFrequencyRadiansPerSymbol = std::clamp(mFrequencyRadiansPerSymbol + mIntegralGain * error, -mMaximumFrequencyRadiansPerSymbol, mMaximumFrequencyRadiansPerSymbol);
    mPhaseRadians = wrap_phase(mPhaseRadians + mFrequencyRadiansPerSymbol + mProportionalGain * error);
    return corrected;
}

void CarrierTracker::advance() noexcept
{
    mPhaseRadians = wrap_phase(mPhaseRadians + mFrequencyRadiansPerSymbol);
}

} // namespace modem::common
