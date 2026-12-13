// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

// =============================================================================
// two_pass_test_signals - a burst from the real transmitter, its clock warped in double
// precision, on a line and through the bench's channel: the input of the two-pass
// receiver's tests (transmit_clock_tests, two_pass_receiver_tests).
// =============================================================================

#include "modem/m110a/body_waveform.hpp"
#include "modem/m110a/transmitter.hpp"
#include "tests/m110_import/support/impairments.hpp"
#include "tests/m110_import/support/test_channel.hpp"
#include "tests/m110_import/support/test_waveform.hpp"

#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <utility>
#include <vector>

namespace modem_test
{

// The audio as a transmitter whose sample clock runs `ppm` fast would send it: output
// sample m is the input at m (1 + ppm 1e-6), linearly interpolated in double, so the
// clock is exactly the line the measurement looks for (the batteries' convention:
// positive shortens the burst).
inline std::vector<float> warp_clock(std::span<const float> audio, double ppm)
{
    const double rate = 1.0 + ppm * 1.0e-6;
    const auto count = static_cast<std::size_t>(std::floor(static_cast<double>(audio.size() - 1U) / rate));
    std::vector<float> out(count);
    for (std::size_t m = 0U; m < count; ++m)
    {
        const double position = rate * static_cast<double>(m);
        const auto whole = static_cast<std::size_t>(std::floor(position));
        const double fraction = position - static_cast<double>(whole);
        out[m] = static_cast<float>((1.0 - fraction) * static_cast<double>(audio[whole]) + fraction * static_cast<double>(audio[whole + 1U]));
    }
    return out;
}

struct TwoPassSignal
{
    modem::m110a::BodyMode mode{};
    std::vector<std::uint8_t> payload{};
    std::vector<float> clean_burst{}; // the transmitter's audio, no lead: what pass 2 rebuilds
    std::vector<float> capture{};     // the warped burst on a line, through the channel
    std::size_t lead{};               // the capture index of the burst's first sample
    std::size_t body_blocks{};
};

// A burst of `octets` random bytes at `mode`, warped by `ppm`, between `lead` and `tail`
// samples of line, through `channel` when given.
inline TwoPassSignal make_clocked_capture(modem::m110a::BodyMode mode, std::size_t octets, std::uint64_t seed, double ppm, std::size_t lead, std::size_t tail,
                                          const std::optional<ChannelSpec>& channel = std::nullopt)
{
    WaveformSpec spec;
    spec.mode = mode;
    spec.random_payload_bytes = octets;
    spec.seed = seed;
    const auto made = make_test_waveform(spec);
    REQUIRE(made.error().is_ok());
    const auto plan = modem::m110a::body_transmission_plan(mode, octets);
    REQUIRE(plan.has_value());

    TwoPassSignal signal;
    signal.mode = mode;
    signal.payload = made.value().bursts.front().payload;
    signal.clean_burst = made.value().audio;
    signal.lead = lead;
    signal.body_blocks = plan.value().body_blocks;
    const auto warped = warp_clock(signal.clean_burst, ppm);
    signal.capture.assign(lead, 0.0F);
    signal.capture.insert(signal.capture.end(), warped.begin(), warped.end());
    signal.capture.insert(signal.capture.end(), tail, 0.0F);
    if (channel)
    {
        REQUIRE(apply_channel(signal.capture, *channel).is_ok());
    }
    return signal;
}

// The level of the line noise a pre-roll carries, against the burst's RMS: a few percent.
inline constexpr float pre_roll_noise_ratio = 0.05F;

// The capture with `samples` of low-level line noise in front of it, as a receiver that
// has listened for seconds before the burst would have it. The noise is Gaussian at
// pre_roll_noise_ratio of the burst's RMS, from `seed`, so every run repeats. The burst's
// own samples are untouched, so a measurement of it differs from the original capture's
// only by where it starts: `lead` moves out by the pre-roll.
inline TwoPassSignal with_pre_roll(const TwoPassSignal& signal, std::size_t samples, std::uint64_t seed)
{
    DeterministicRng rng{seed};
    const float sigma = pre_roll_noise_ratio * signal_rms(signal.clean_burst);
    std::vector<float> capture(samples);
    for (auto& sample : capture)
    {
        sample = sigma * rng.gaussian();
    }
    capture.insert(capture.end(), signal.capture.begin(), signal.capture.end());

    TwoPassSignal rolled = signal;
    rolled.capture = std::move(capture);
    rolled.lead += samples;
    return rolled;
}

} // namespace modem_test
