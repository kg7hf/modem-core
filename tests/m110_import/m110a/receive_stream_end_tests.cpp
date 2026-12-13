// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// receive_stream_end_tests.cpp - what the streaming receiver tells a host engine when
// a burst ends (BodyReceiveBurstEnd).
// -----------------------------------------------------------------------------
// A host engine that decodes the burst's blocks itself (the terminal's turbo worker)
// must not deliver the line as message. With the EOM found the receiver reports how
// many payload bits came before it; on a loss of lock without it, the blocks before
// the one in which the run of bad frames that lost the lock began. A host that
// overrides only the older on_burst_end still hears every end.
// =============================================================================

#include "modem/m110a/body_receive_stream.hpp"
#include "modem/m110a/body_waveform.hpp"
#include "tests/m110_import/support/receive_stream_storage.hpp"
#include "tests/m110_import/support/test_waveform.hpp"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <numbers>
#include <span>
#include <vector>

using ::modem::common::BodyInterleave;
using ::modem::common::DataRate;
using ::modem::common::IQSample;
using ::modem::common::SampleSpan;
using ::modem::common::Status;
using ::modem::common::StreamingViterbiK7;
using ::modem::m110a::body_block_plan;
using ::modem::m110a::BodyMode;
using ::modem::m110a::BodyReceiveBurstEnd;
using ::modem::m110a::BodyReceiveBurstTap;
using ::modem::m110a::BodyReceiveEvent;
using ::modem::m110a::BodyReceiveEventSink;
using ::modem::m110a::BodyReceiveFault;
using ::modem::m110a::BodyReceiveStream;
using ::modem::m110a::BodyReceiveStreamConfig;
using ::modem::m110a::BodyReceiveWorkspace;
using ::modem_test::DiscardingSink;
using ::modem_test::line_noise;
using ::modem_test::make_test_waveform;
using ::modem_test::ReceiveStreamStorage;
using ::modem_test::root_mean_square;
using ::modem_test::TestWaveform;
using ::modem_test::WaveformSpec;

namespace
{

constexpr std::size_t audio_block_samples = 240U; // 5 ms at 48 kHz, the terminal's block
constexpr std::size_t samples_per_symbol = 20U;
constexpr std::size_t lead_samples = 24000U; // half a second of line before the burst
constexpr std::size_t tail_samples = 96000U; // two seconds of line after it
constexpr float snr_db = 20.0F;
constexpr std::uint64_t waveform_seed = 28U;
constexpr std::uint32_t noise_seed = 0x2828U;
const BodyMode mode{DataRate::bps600, BodyInterleave::short_block};

// Every end the receiver reports, in full.
struct EndTap final : BodyReceiveBurstTap
{
    std::vector<BodyReceiveBurstEnd> ends{};

    void on_burst_ended(const BodyReceiveBurstEnd& end) noexcept override { ends.push_back(end); }
};

// A host written against the older hook only.
struct OlderTap final : BodyReceiveBurstTap
{
    std::size_t ends{};
    bool eom_found{};

    void on_burst_end(BodyReceiveFault /*reason*/, bool found, std::size_t /*blocks_completed*/) noexcept override
    {
        ++ends;
        eom_found = found;
    }
};

TestWaveform burst_of(std::size_t payload_bytes)
{
    WaveformSpec spec;
    spec.mode = mode;
    spec.random_payload_bytes = payload_bytes;
    spec.seed = waveform_seed;
    auto made = make_test_waveform(spec);
    REQUIRE(made.error().is_ok());
    return std::move(made.value());
}

// The first `keep` samples of the burst on a line of noise, with the line running on after.
std::vector<float> on_the_line(std::span<const float> burst, std::size_t keep)
{
    const auto sigma = root_mean_square(burst) * std::pow(10.0F, -snr_db / 20.0F);
    auto audio = line_noise(lead_samples + keep + tail_samples, sigma, noise_seed);
    for (std::size_t index = 0U; index < keep; ++index)
    {
        audio[lead_samples + index] += burst[index];
    }
    return audio;
}

template <typename Tap> void play(std::span<const float> audio, Tap& tap, std::size_t traceback_entries = 96U)
{
    ReceiveStreamStorage storage{};
    storage.viterbi_window.resize(traceback_entries);
    auto stream = std::make_unique<BodyReceiveStream>();
    REQUIRE(stream->initialize(BodyReceiveStreamConfig{}, storage.workspace()).is_ok());
    stream->set_burst_tap(&tap);
    DiscardingSink sink{};
    for (std::size_t offset = 0U; offset < audio.size(); offset += audio_block_samples)
    {
        const SampleSpan block = audio.subspan(offset, std::min(audio_block_samples, audio.size() - offset));
        REQUIRE(stream->process_audio_block(block, sink).is_ok());
    }
}

} // namespace

TEST_CASE("The streaming traceback fits within the transmitted flush", "[receive_stream][configuration]")
{
    ReceiveStreamStorage storage{};
    auto stream = std::make_unique<BodyReceiveStream>();
    storage.viterbi_window.resize(::modem::m110a::body_flush_bits + 1U);
    REQUIRE(stream->initialize(BodyReceiveStreamConfig{}, storage.workspace()).is_ok());

    storage.viterbi_window.resize(::modem::m110a::body_flush_bits + 2U);
    const auto status = stream->initialize(BodyReceiveStreamConfig{}, storage.workspace());
    CHECK(status.code == ::modem::common::StatusCode::invalid_argument);
}

TEST_CASE("The longest streaming traceback still reaches EOM", "[receive_stream][configuration]")
{
    constexpr std::size_t payload_bytes = 23U;
    const auto burst = burst_of(payload_bytes);
    EndTap tap{};
    play(on_the_line(burst.audio, burst.audio.size()), tap, ::modem::m110a::body_flush_bits + 1U);
    REQUIRE(tap.ends.size() == 1U);
    CHECK(tap.ends.front().eom_found);
    CHECK(tap.ends.front().reason == BodyReceiveFault::none);
    CHECK(tap.ends.front().message_bits == 8U * payload_bytes);
}

TEST_CASE("A burst that ends at its EOM reports how many payload bits came before it", "[receive_stream][burst_end]")
{
    constexpr std::size_t payload_bytes = 32U;
    const auto burst = burst_of(payload_bytes);
    const auto audio = on_the_line(burst.audio, burst.audio.size());
    EndTap tap{};
    play(audio, tap);

    REQUIRE(tap.ends.size() == 1U);
    const auto& end = tap.ends.front();
    CHECK(end.reason == BodyReceiveFault::none);
    CHECK(end.eom_found);
    CHECK(end.message_bits == 8U * payload_bytes);
    CHECK(end.locked_blocks == end.blocks_completed);
}

TEST_CASE("A burst cut off before its EOM reports the blocks it held lock through", "[receive_stream][burst_end]")
{
    // Seven blocks of message; the line takes over halfway through the fifth.
    const auto burst = burst_of(300U);
    const auto plan = body_block_plan(mode);
    REQUIRE(plan);
    const auto block_samples = plan.value().transmitted_symbols * samples_per_symbol;
    const auto body_first = burst.bursts.front().first_sample + burst.bursts.front().preamble_symbols * samples_per_symbol;
    const auto cut = body_first + 4U * block_samples + block_samples / 2U;
    REQUIRE(cut < burst.audio.size());
    EndTap tap{};
    play(on_the_line(burst.audio, cut), tap);

    REQUIRE(tap.ends.size() == 1U);
    const auto& end = tap.ends.front();
    CHECK(end.reason == BodyReceiveFault::loss_of_lock);
    CHECK(!end.eom_found);
    CHECK(end.message_bits == 0U);
    // Blocks 0 to 3 decoded from the burst; the lock was lost in block 4.
    CHECK(end.locked_blocks == 4U);
    CHECK(end.blocks_completed >= end.locked_blocks);
}

TEST_CASE("A host that overrides only on_burst_end still hears every end", "[receive_stream][burst_end]")
{
    const auto burst = burst_of(32U);
    OlderTap tap{};
    play(on_the_line(burst.audio, burst.audio.size()), tap);
    CHECK(tap.ends == 1U);
    CHECK(tap.eom_found);
}
