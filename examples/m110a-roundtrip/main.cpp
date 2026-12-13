// Copyright (C) 2026 Paul R. Decker (KG7HF)

// SPDX-License-Identifier: GPL-3.0-or-later
#include "modem/m110a/serial_burst_decode.hpp"
#include "modem/m110a/transmitter.hpp"

#include <algorithm>
#include <array>
#include <cstdio>
#include <vector>

// A hosted example: all buffers are caller-owned, and allocations happen outside
// an audio callback. No device is opened and no RF transmission is requested.
int main()
{
    using namespace modem::m110a;
    using modem::common::BodyInterleave;
    using modem::common::DataRate;
    constexpr std::array<std::uint8_t, 8> payload{'M', '1', '1', '0', 'A', ' ', 'O', 'K'};
    constexpr std::array modes{BodyMode{DataRate::bps600, BodyInterleave::short_block}, BodyMode{DataRate::bps2400, BodyInterleave::short_block}, BodyMode{DataRate::bps4800, BodyInterleave::zero}};
    for (const auto mode : modes)
    {
        const auto planned = body_transmission_plan(mode, payload.size());
        if (!planned)
        {
            std::fprintf(stderr, "Plan: %s\n", planned.error().message);
            return 1;
        }
        const auto& plan = planned.value();
        std::vector<std::uint8_t> framed(plan.framed_bits);
        std::vector<std::uint8_t> tribits(plan.transmitted_symbols);
        std::vector<std::uint8_t> coded(plan.block.coded_bits);
        std::vector<std::uint8_t> matrix(plan.block.coded_bits);
        std::vector<std::uint8_t> interleaved(plan.block.coded_bits);
        std::vector<float> audio(plan.audio_samples);
        const auto status = generate_body_transmission_audio(plan, payload, {framed, tribits, coded, matrix, interleaved}, audio);
        if (!status.is_ok())
        {
            std::fprintf(stderr, "Render: %s\n", status.message);
            return 2;
        }
        // The receive capture has 250 ms of line before and after the burst.
        constexpr std::size_t margin = body_audio_sample_rate_hz / 4U;
        std::vector<float> capture(margin, 0.0F);
        capture.insert(capture.end(), audio.begin(), audio.end());
        capture.resize(capture.size() + margin, 0.0F);
        const auto decoded = decode_serial_burst(capture);
        if (!decoded)
        {
            std::fprintf(stderr, "Decode: %s\n", decoded.error().message);
            return 3;
        }
        const auto& result = decoded.value();
        if (!result.acquired || !result.eom_found || !std::ranges::equal(result.payload, payload))
        {
            std::fprintf(stderr, "Payload or end-of-message mismatch\n");
            return 4;
        }
        std::printf("Recovered %zu bytes, %zu blocks, EOM errors %zu\n", result.payload.size(), result.blocks, result.eom_bit_errors);
    }
    return 0;
}
