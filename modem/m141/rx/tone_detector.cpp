// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#include "modem/m141/rx/tone_detector.hpp"

#include <cmath>
#include <limits>
#include <numbers>

// =============================================================================
// tone_detector.cpp - the eight-resonator Goertzel bank
// =============================================================================
// One Goertzel per tone over the symbol's 384 samples:
//
//   w      = 2*pi*cycles/N          (cycles is an INTEGER for every ALE tone)
//   coeff  = 2*cos(w)
//   s[n]   = x[n] + coeff*s[n-1] - s[n-2]
//   power  = s[N-1]^2 + s[N-2]^2 - coeff*s[N-1]*s[N-2]
//
// Because `cycles` is exact, each resonator sits on a true DFT bin and the bank is
// an exact 8-point orthogonal projection of the symbol - no leakage between tones.
// The coefficients depend only on the tone, so they are computed once into a static
// constant table rather than per call.
// =============================================================================

namespace modem::m141
{
namespace
{

// (the coefficient table lives in the header so the unit tests can re-derive it)

} // namespace

std::uint8_t Ale2GToneEnergies::hard_symbol() const noexcept
{
    std::uint8_t best = 0U;

    for (std::uint8_t symbol = 1U; symbol < ale_tone_count; ++symbol)
    {
        if (energy[symbol] > energy[best])
        {
            best = symbol;
        }
    }

    return best;
}

float Ale2GToneEnergies::dominance() const noexcept
{
    float total = 0.0F;
    float peak = 0.0F;

    for (const float value : energy)
    {
        total += value;

        if (value > peak)
        {
            peak = value;
        }
    }

    return (total > 0.0F) ? (peak / total) : 0.0F;
}

float Ale2GToneEnergies::margin() const noexcept
{
    float peak = 0.0F;
    float runner_up = 0.0F;

    for (const float value : energy)
    {
        if (value > peak)
        {
            runner_up = peak;
            peak = value;
        }
        else if (value > runner_up)
        {
            runner_up = value;
        }
    }

    return (runner_up > 0.0F) ? (peak / runner_up) : ((peak > 0.0F) ? std::numeric_limits<float>::infinity() : 0.0F);
}

float ale_symbol_noise_estimate(const Ale2GToneEnergies& energies) noexcept
{
    float total = 0.0F;
    float peak = 0.0F;

    for (const float value : energies.energy)
    {
        total += value;

        if (value > peak)
        {
            peak = value;
        }
    }

    constexpr float other_tones{ale_tone_count - 1U}; // the seven tones that are not the peak
    return (total - peak) / other_tones;
}

void ale_symbol_llrs(const Ale2GToneEnergies& energies, float noise_scale, std::span<float, ale_llr_per_symbol> llr) noexcept
{
    constexpr float noise_floor = 1.0e-20F;
    const float noise = (noise_scale > noise_floor) ? noise_scale : noise_floor;

    for (std::size_t bit = 0U; bit < ale_llr_per_symbol; ++bit)
    {
        // bit 0 is the tribit MSB.
        const std::uint32_t mask = 1U << (ale_llr_per_symbol - 1U - bit);
        float best_zero = -std::numeric_limits<float>::infinity();
        float best_one = -std::numeric_limits<float>::infinity();

        for (std::uint32_t symbol = 0U; symbol < ale_tone_count; ++symbol)
        {
            const float lambda = energies.energy[symbol] / noise;

            if ((symbol & mask) == 0U)
            {
                best_zero = (lambda > best_zero) ? lambda : best_zero;
            }
            else
            {
                best_one = (lambda > best_one) ? lambda : best_one;
            }
        }

        float value = best_zero - best_one;
        value = (value > ale_llr_limit) ? ale_llr_limit : value;
        value = (value < -ale_llr_limit) ? -ale_llr_limit : value;
        llr[bit] = value;
    }
}

::modem::common::Status ale_detect_tones(std::span<const float> symbol_audio, Ale2GToneEnergies& energies) noexcept
{
    if (symbol_audio.size() < ale_samples_per_symbol)
    {
        return ::modem::common::Status{::modem::common::StatusCode::buffer_too_small, "ale_detect_tones: audio must be exactly one symbol long"};
    }

    // Too LARGE is a different mistake from too small, and deserves its own code: the
    // bank is only orthogonal over exactly one symbol, so a longer window is a caller
    // error rather than a shortfall.
    if (symbol_audio.size() > ale_samples_per_symbol)
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_detect_tones: audio must be exactly one symbol long"};
    }

    for (std::size_t symbol = 0U; symbol < ale_tone_count; ++symbol)
    {
        const float coefficient = ale_goertzel_coefficients[symbol];
        float previous = 0.0F;
        float previous2 = 0.0F;

        for (const float sample : symbol_audio)
        {
            const float current = sample + (coefficient * previous) - previous2;
            previous2 = previous;
            previous = current;
        }

        const float power = (previous * previous) + (previous2 * previous2) - (coefficient * previous * previous2);
        energies.energy[symbol] = (power > 0.0F) ? power : 0.0F;
    }

    return ::modem::common::Status::success();
}

} // namespace modem::m141
