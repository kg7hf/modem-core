// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

// =============================================================================
// receive_stream_storage - what a BodyReceiveStream test hands the receiver: its
// caller-owned storage at the reference sizes documented on BodyReceiveWorkspace, a
// sink that keeps nothing, and the deterministic line noise the stream tests play a
// burst on.
// =============================================================================

#include "modem/m110a/body_receive_stream.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <span>
#include <vector>

namespace modem_test
{

inline constexpr std::size_t half_symbol_ring_capacity = 8192U; // 4096 symbols, ~1.7 s; a power of two
inline constexpr std::size_t symbol_scratch_margin = 16U;
inline constexpr std::size_t frame_window_capacity = 160U;
inline constexpr std::size_t equalized_scratch_capacity = 64U;
inline constexpr std::size_t metric_bank_capacity = 2UZ * 23040UZ; // two 2400L rate-1/2 banks

// The receiver's ring and symbol scratch: the embedded reference sizes, or the PC hosts'
// (the terminal's ModemReceiveStream since aded561: a ring of 32768 half-symbols and a
// scratch of 16384 symbols, so the delay-spread estimate spans a whole long preamble).
struct ReceiveGeometry
{
    std::size_t half_symbol_ring{};
    std::size_t symbol_scratch{};
};
inline constexpr ReceiveGeometry embedded_geometry{half_symbol_ring_capacity, ::modem::m110a::BodyReceiveStream::maximum_training_symbols + symbol_scratch_margin};
inline constexpr ReceiveGeometry host_geometry{32768U, 16384U};

struct ReceiveStreamStorage
{
    using IQSample = ::modem::common::IQSample;
    using BodyReceiveStream = ::modem::m110a::BodyReceiveStream;

    explicit ReceiveStreamStorage(const ReceiveGeometry& geometry = embedded_geometry) : half_symbol_ring(geometry.half_symbol_ring), symbol_scratch(geometry.symbol_scratch) {}

    std::vector<IQSample> half_symbol_ring;
    std::vector<IQSample> training_half_symbols = std::vector<IQSample>(2U * BodyReceiveStream::maximum_training_symbols);
    std::vector<IQSample> symbol_scratch;
    std::vector<std::uint8_t> expected_tribits = std::vector<std::uint8_t>(BodyReceiveStream::maximum_training_symbols);
    std::vector<IQSample> frame_window = std::vector<IQSample>(frame_window_capacity);
    std::vector<IQSample> equalized_scratch = std::vector<IQSample>(equalized_scratch_capacity);
    std::vector<std::int8_t> metric_bank = std::vector<std::int8_t>(metric_bank_capacity);
    std::vector<std::uint64_t> viterbi_window = std::vector<std::uint64_t>(::modem::common::StreamingViterbiK7::default_traceback_depth);

    [[nodiscard]] ::modem::m110a::BodyReceiveWorkspace workspace() noexcept
    {
        return {half_symbol_ring, training_half_symbols, symbol_scratch, expected_tribits, frame_window, equalized_scratch, metric_bank, viterbi_window};
    }
};

struct DiscardingSink final : ::modem::m110a::BodyReceiveEventSink
{
    [[nodiscard]] ::modem::common::Status on_event(const ::modem::m110a::BodyReceiveEvent& /*event*/) noexcept override { return ::modem::common::Status::success(); }
};

// Deterministic Gaussian line noise: xorshift32 uniforms through Box-Muller.
[[nodiscard]] inline std::vector<float> line_noise(std::size_t samples, float sigma, std::uint32_t seed)
{
    constexpr unsigned shift_a = 13U;
    constexpr unsigned shift_b = 17U;
    constexpr unsigned shift_c = 5U;
    constexpr float states = 4294967296.0F; // 2^32: the uniform lies in (0, 1]
    constexpr float minus_two = -2.0F;
    constexpr float two_pi = 2.0F * std::numbers::pi_v<float>;
    std::vector<float> out(samples);
    auto state = seed;
    const auto uniform = [&state]() noexcept
    {
        state ^= state << shift_a;
        state ^= state >> shift_b;
        state ^= state << shift_c;
        return (static_cast<float>(state) + 1.0F) / states;
    };
    for (auto& value : out)
    {
        value = sigma * std::sqrt(minus_two * std::log(uniform())) * std::cos(two_pi * uniform());
    }
    return out;
}

[[nodiscard]] inline float root_mean_square(std::span<const float> samples)
{
    double sum = 0.0;
    for (const auto value : samples)
    {
        sum += static_cast<double>(value) * static_cast<double>(value);
    }
    return samples.empty() ? 0.0F : static_cast<float>(std::sqrt(sum / static_cast<double>(samples.size())));
}

} // namespace modem_test
