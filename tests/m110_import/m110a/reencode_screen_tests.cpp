// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// reencode_screen_tests.cpp - the re-encode screen on bursts from the real
// transmitter, demodulated by the streaming receiver.
// -----------------------------------------------------------------------------
// A 600S burst rendered with the bench's waveform kit is fed through BodyReceiveStream
// and its on-time body symbols taken from the burst tap, as a decode lane holds them.
// Screened with its own octets the burst is consistent and the data symbols agree
// frame by frame above 0.9; with another message the data agreement collapses while
// the probes still agree above 0.9 (the probes do not depend on the data); with every
// octet bit flipped, a 180-degree turn of every data symbol at 600 bps, the probe-fitted
// channel catches what the phase-free figure cannot. A 75S burst (Walsh, no probes)
// screens on its own octets above 0.9 and reports the wrong octets below the right ones.
// An octet count whose reference needs more blocks than the symbols hold is an error, as
// are too few symbols for one block; symbols that stop short inside the last block are
// measured over the whole blocks.
// =============================================================================

#include "modem/m110a/body_receive_stream.hpp"
#include "modem/m110a/reencode_screen.hpp"
#include "tests/m110_import/support/receive_stream_storage.hpp"
#include "tests/m110_import/support/test_waveform.hpp"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <random>
#include <span>
#include <vector>

using ::modem::common::BodyInterleave;
using ::modem::common::DataRate;
using ::modem::common::IQSample;
using ::modem::common::SampleSpan;
using ::modem::common::Status;
using ::modem::m110a::BodyMode;
using ::modem::m110a::BodyReceiveBurstContext;
using ::modem::m110a::BodyReceiveBurstTap;
using ::modem::m110a::BodyReceiveEvent;
using ::modem::m110a::BodyReceiveEventSink;
using ::modem::m110a::BodyReceiveEventType;
using ::modem::m110a::BodyReceiveFault;
using ::modem::m110a::BodyReceiveStream;
using ::modem::m110a::BodyReceiveStreamConfig;
using ::modem::m110a::ReencodeScreenOptions;
using ::modem::m110a::ReencodeScreenResult;
using ::modem::m110a::ReencodeScreenWorkspace;
using ::modem::m110a::screen_reencoded;
using ::modem_test::make_test_waveform;
using ::modem_test::ReceiveStreamStorage;
using ::modem_test::WaveformSpec;

namespace
{

constexpr std::size_t audio_block_samples = 240U; // 5 ms at 48 kHz, the terminal's block
constexpr std::size_t lead_samples = 24000U;      // half a second of line before the burst
constexpr std::size_t tail_samples = 96000U;      // two seconds after it
constexpr std::size_t block_symbols = 1440U;      // a short-interleave block at 600 and 75 bps

// The burst tap as a decode lane keeps it: every on-time symbol by its index, the gain
// steps applied to the symbols already held, and the first burst's context.
struct LaneTap final : BodyReceiveBurstTap
{
    struct Entry
    {
        std::uint64_t index{};
        IQSample on_time{};
    };

    std::vector<Entry> symbols{};
    bool begun{};
    std::uint64_t first_body_symbol{};
    float training_frequency_hz{};
    std::size_t delay_spread_symbols{};
    std::size_t ends{};

    void on_symbol(std::uint64_t symbol_index, IQSample /*early*/, IQSample on_time) noexcept override { symbols.push_back(Entry{symbol_index, on_time}); }

    void on_input_gain(std::uint64_t first_symbol_index, float factor) noexcept override
    {
        for (auto& entry : symbols)
        {
            if (entry.index >= first_symbol_index)
            {
                entry.on_time *= factor;
            }
        }
    }

    void on_burst_begin(const BodyReceiveBurstContext& burst) noexcept override
    {
        if (begun)
        {
            return;
        }

        begun = true;
        first_body_symbol = burst.first_body_symbol;
        training_frequency_hz = burst.training_frequency_hz;
        delay_spread_symbols = burst.delay_spread_symbols;
    }

    void on_burst_end(BodyReceiveFault /*reason*/, bool /*eom_found*/, std::size_t /*blocks_completed*/) noexcept override { ++ends; }

    // The on-time symbols from the first body symbol on, in order.
    [[nodiscard]] std::vector<IQSample> body() const
    {
        std::vector<IQSample> on_time;

        for (const auto& entry : symbols)
        {
            if (entry.index >= first_body_symbol)
            {
                on_time.push_back(entry.on_time);
            }
        }

        return on_time;
    }
};

// The payload the stream decoded, in event order.
struct RecordingSink final : BodyReceiveEventSink
{
    std::vector<std::uint8_t> payload{};

    [[nodiscard]] Status on_event(const BodyReceiveEvent& event) noexcept override
    {
        if (event.type == BodyReceiveEventType::decoded_data)
        {
            payload.insert(payload.end(), event.payload.begin(), event.payload.begin() + static_cast<std::ptrdiff_t>(event.size));
        }

        return Status::success();
    }
};

// One burst of the mode from the real transmitter on a clean line, through the streaming
// receiver: what the lane holds of it.
struct DemodulatedBurst
{
    BodyMode mode{};
    std::vector<std::uint8_t> payload{};
    std::vector<IQSample> body{};
    float training_frequency_hz{};
    std::size_t delay_spread_symbols{};
};

DemodulatedBurst demodulate(BodyMode mode, std::size_t payload_bytes, std::uint64_t seed)
{
    WaveformSpec spec;
    spec.mode = mode;
    spec.random_payload_bytes = payload_bytes;
    spec.seed = seed;
    const auto made = make_test_waveform(spec);
    REQUIRE(made.has_value());
    const auto& waveform = made.value();

    std::vector<float> audio(lead_samples, 0.0F);
    audio.insert(audio.end(), waveform.audio.begin(), waveform.audio.end());
    audio.insert(audio.end(), tail_samples, 0.0F);

    ReceiveStreamStorage storage{};
    auto stream = std::make_unique<BodyReceiveStream>();
    const BodyReceiveStreamConfig config{};
    REQUIRE(stream->initialize(config, storage.workspace()).is_ok());
    LaneTap tap;
    RecordingSink sink;
    stream->set_burst_tap(&tap);

    for (std::size_t offset = 0U; offset < audio.size(); offset += audio_block_samples)
    {
        const SampleSpan block = std::span<const float>{audio}.subspan(offset, std::min(audio_block_samples, audio.size() - offset));
        REQUIRE(stream->process_audio_block(block, sink).is_ok());
    }

    // The receiver read the burst exactly: the symbols are the right burst's.
    REQUIRE(tap.begun);
    REQUIRE(sink.payload == waveform.bursts.front().payload);
    DemodulatedBurst burst;
    burst.mode = mode;
    burst.payload = waveform.bursts.front().payload;
    burst.body = tap.body();
    burst.training_frequency_hz = tap.training_frequency_hz;
    burst.delay_spread_symbols = tap.delay_spread_symbols;
    return burst;
}

std::vector<std::uint8_t> flipped(std::vector<std::uint8_t> octets)
{
    for (auto& octet : octets)
    {
        octet = static_cast<std::uint8_t>(~octet);
    }

    return octets;
}

// Another message of the same length: what a wrong decode looks like.
std::vector<std::uint8_t> other_message(std::size_t octets)
{
    std::mt19937 generator{3U};
    std::vector<std::uint8_t> message(octets);

    for (auto& octet : message)
    {
        octet = static_cast<std::uint8_t>(generator() & 0xFFU);
    }

    return message;
}

ReencodeScreenResult screen(const DemodulatedBurst& burst, std::span<const std::uint8_t> octets, ReencodeScreenWorkspace& workspace)
{
    return screen_reencoded(burst.body, burst.mode, octets, burst.training_frequency_hz, burst.delay_spread_symbols, ReencodeScreenOptions{}, workspace);
}

} // namespace

TEST_CASE("A 600S burst screened with its own octets is consistent, with another message it is not", "[reencode_screen]")
{
    const auto burst = demodulate(BodyMode{DataRate::bps600, BodyInterleave::short_block}, 128U, 7U);
    // 128 octets: 1024 + 176 framed bits over 360-bit blocks, four blocks; the lane holds them all.
    REQUIRE(burst.body.size() >= 4U * block_symbols);
    ReencodeScreenWorkspace workspace;

    const auto right = screen(burst, burst.payload, workspace);
    REQUIRE(right.measured);
    CHECK(right.error == nullptr);
    CHECK(right.blocks == 4U);
    CHECK(right.consistent);
    CHECK(right.c_frames_min > 0.9);
    CHECK(right.c_frames_median >= right.c_frames_min);
    CHECK(right.c_probe_frames_min > 0.9);
    CHECK(right.c_data_min > 0.8);
    CHECK(right.fit_data_min > 0.8);
    CHECK(std::abs(right.clock_walk_symbols) <= 1);

    // Another message: the probes still agree (they do not depend on the data), the data
    // symbols do not, and the probe-fitted channel explains none of their power.
    const auto wrong = screen(burst, other_message(burst.payload.size()), workspace);
    REQUIRE(wrong.measured);
    CHECK(wrong.blocks == 4U);
    CHECK(!wrong.consistent);
    CHECK(wrong.c_frames_min < 0.3);
    CHECK(wrong.c_probe_frames_min > 0.9);
    CHECK(wrong.fit_data_min < 0.3);

    // Every octet bit flipped is a special wrong decode: the K=7 code's generators have odd
    // weight, so the complement of every information bit is the complement of every coded bit
    // of the payload, which at 600 bps (one coded bit per data symbol) turns every data symbol
    // by 180 degrees. The frame-coherent data agreement is phase-free within a frame and reads
    // a block of pure payload as a copy; only the block that mixes the payload with the
    // unflipped EOM and flush drops. The probe-fitted channel, anchored to the probes' phase,
    // sees the inversion in every block: fit_data says what the screen's own figure cannot.
    const auto inverted = screen(burst, flipped(burst.payload), workspace);
    REQUIRE(inverted.measured);
    CHECK(inverted.c_probe_frames_min > 0.9);
    CHECK(inverted.c_frames_min < right.c_frames_min);
    CHECK(inverted.fit_data_min < 0.3);

    // The workspace carries nothing over: the same screen again reads the same figures.
    const auto again = screen(burst, burst.payload, workspace);
    CHECK(again.c_frames_min == right.c_frames_min);
    CHECK(again.c_probe_frames_min == right.c_probe_frames_min);
    CHECK(again.fit_data_min == right.fit_data_min);
}

TEST_CASE("A 75S burst screens on its own octets and ranks the wrong octets below them", "[reencode_screen]")
{
    const auto burst = demodulate(BodyMode{DataRate::bps75, BodyInterleave::short_block}, 16U, 11U);
    // 16 octets: 128 + 176 framed bits over 45-bit blocks, seven blocks.
    REQUIRE(burst.body.size() >= 7U * block_symbols);
    ReencodeScreenWorkspace workspace;

    const auto right = screen(burst, burst.payload, workspace);
    REQUIRE(right.measured);
    CHECK(right.blocks == 7U);
    CHECK(right.c_frames_min > 0.9);
    CHECK(right.consistent);
    // No probes at 75 bps: the track is guided by the data symbols and the probe figure is 0.
    CHECK(right.c_probe_frames_min == 0.0);

    const auto wrong = screen(burst, other_message(burst.payload.size()), workspace);
    REQUIRE(wrong.measured);
    CHECK(wrong.blocks == 7U);
    CHECK(wrong.c_frames_min < right.c_frames_min);
    CHECK(wrong.c_frames_median < right.c_frames_median);
    const auto inverted = screen(burst, flipped(burst.payload), workspace);
    REQUIRE(inverted.measured);
    CHECK(inverted.c_frames_min < right.c_frames_min);
}

TEST_CASE("Octets that need more blocks than the symbols hold, and too few symbols, are errors", "[reencode_screen]")
{
    const auto burst = demodulate(BodyMode{DataRate::bps600, BodyInterleave::short_block}, 128U, 7U);
    ReencodeScreenWorkspace workspace;

    // One block of symbols against 200 octets, which frame into five blocks.
    const std::vector<std::uint8_t> too_many(200U, 0x5AU);
    const auto one_block = std::span<const IQSample>{burst.body}.first(block_symbols);
    const auto mismatch = screen_reencoded(one_block, burst.mode, too_many, burst.training_frequency_hz, burst.delay_spread_symbols, ReencodeScreenOptions{}, workspace);
    CHECK(!mismatch.measured);
    CHECK(mismatch.error != nullptr);
    CHECK(!mismatch.consistent);
    CHECK(mismatch.blocks == 0U);

    // Fewer symbols than one block.
    const auto short_span = std::span<const IQSample>{burst.body}.first(block_symbols - 1U);
    const auto too_short = screen_reencoded(short_span, burst.mode, burst.payload, burst.training_frequency_hz, burst.delay_spread_symbols, ReencodeScreenOptions{}, workspace);
    CHECK(!too_short.measured);
    CHECK(too_short.error != nullptr);

    // No octets at all.
    const auto none = screen_reencoded(burst.body, burst.mode, {}, burst.training_frequency_hz, burst.delay_spread_symbols, ReencodeScreenOptions{}, workspace);
    CHECK(!none.measured);
    CHECK(none.error != nullptr);

    // The symbols may stop short inside the octets' last block: the whole blocks are measured.
    const auto all_but_a_frame = std::span<const IQSample>{burst.body}.first(4U * block_symbols - 40U);
    const auto partial = screen_reencoded(all_but_a_frame, burst.mode, burst.payload, burst.training_frequency_hz, burst.delay_spread_symbols, ReencodeScreenOptions{}, workspace);
    REQUIRE(partial.measured);
    CHECK(partial.blocks == 3U);
    CHECK(partial.consistent);
}
