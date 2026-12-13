// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#include "modem/m110a/transmission_end.hpp"

#include "modem/m110a/body_waveform.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <numbers>

namespace modem::m110a
{
namespace
{

constexpr std::size_t samples_per_symbol = ::modem::m110a::body_audio_samples_per_symbol;
// 1800 Hz at 48 kHz: the carrier turns 3/80 of a circle a sample.
constexpr float carrier_radians_per_sample = 2.0F * std::numbers::pi_v<float> * 1800.0F / 48000.0F;
// The burst must stand at least this far above the line (2 dB) for an end to be told.
constexpr float minimum_burst_to_line = 1.585F;
// The threshold never sits below this share of the burst's energy (13 dB under it).
constexpr float smallest_threshold_share = 0.05F;
// Without the line, the threshold is this share of the burst's energy (3 dB under it).
constexpr float unknown_line_threshold_share = 0.5F;

} // namespace

float band_energy(std::span<const float> samples) noexcept
{
    const auto symbols = samples.size() / samples_per_symbol;
    if (symbols == 0U)
    {
        return 0.0F;
    }

    float energy{};
    for (std::size_t symbol = 0U; symbol < symbols; ++symbol)
    {
        std::complex<float> sum{};
        const auto first = symbol * samples_per_symbol;
        for (std::size_t index = 0U; index < samples_per_symbol; ++index)
        {
            sum += samples[first + index] * std::polar(1.0F, -carrier_radians_per_sample * static_cast<float>(first + index));
        }
        energy += std::norm(sum / static_cast<float>(samples_per_symbol));
    }
    return energy / static_cast<float>(symbols);
}

TransmissionEnd::TransmissionEnd(std::optional<float> line_energy, float burst_energy, std::size_t quiet_windows) noexcept
    : mBurstEnergy{std::max(burst_energy, 0.0F)}, mQuietWindows{std::max<std::size_t>(quiet_windows, 1U)}
{
    if (line_energy)
    {
        mLineEnergy = std::max(*line_energy, 0.0F);
        mThreshold = std::max(std::sqrt(*mLineEnergy * mBurstEnergy), mBurstEnergy * smallest_threshold_share);
    }
    else
    {
        mThreshold = mBurstEnergy * unknown_line_threshold_share;
    }
}

bool TransmissionEnd::usable() const noexcept
{
    return mBurstEnergy > 0.0F && (!mLineEnergy || mBurstEnergy >= *mLineEnergy * minimum_burst_to_line);
}

bool TransmissionEnd::observe(float window_energy) noexcept
{
    mQuietRun = window_energy < mThreshold ? mQuietRun + 1U : 0U;
    return mQuietRun >= mQuietWindows;
}

} // namespace modem::m110a
