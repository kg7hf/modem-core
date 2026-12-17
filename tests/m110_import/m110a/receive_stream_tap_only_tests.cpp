// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// receive_stream_tap_only_tests.cpp - BodyReceiveStream with its FEC off
// (BodyReceiveStreamConfig::decode_payload).
// -----------------------------------------------------------------------------
// The terminal's second receiver taps its symbols for the host turbo decoder and has
// no use for the stream's own Viterbi, which the primary already runs. With the FEC off
// the stream must still acquire, train and equalize exactly as before: its tap hears
// the same symbols and the same completed blocks as a stream that decodes, and it
// emits no payload of its own. One 600L burst on a clean line, fed through both.
// =============================================================================

#include "modem/m110a/body_receive_stream.hpp"
#include "tests/m110_import/support/receive_stream_storage.hpp"
#include "tests/m110_import/support/test_waveform.hpp"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <vector>

using ::modem::common::BodyInterleave;
using ::modem::common::DataRate;
using ::modem::common::IQSample;
using ::modem::common::SampleSpan;
using ::modem::common::Status;
using ::modem::common::StreamingViterbiK7;
using ::modem::m110a::BodyMode;
using ::modem::m110a::BodyReceiveBurstContext;
using ::modem::m110a::BodyReceiveBurstTap;
using ::modem::m110a::BodyReceiveEvent;
using ::modem::m110a::BodyReceiveEventSink;
using ::modem::m110a::BodyReceiveEventType;
using ::modem::m110a::BodyReceiveFault;
using ::modem::m110a::BodyReceiveStream;
using ::modem::m110a::BodyReceiveStreamConfig;
using ::modem::m110a::BodyReceiveWorkspace;
using ::modem_test::make_test_waveform;
using ::modem_test::ReceiveStreamStorage;
using ::modem_test::WaveformSpec;

namespace
{

constexpr std::size_t audio_block_samples = 240U; // 5 ms at 48 kHz, the terminal's block
constexpr std::size_t lead_samples = 24000U;      // half a second of line before the burst
constexpr std::size_t tail_samples = 96000U;      // two seconds after it
constexpr std::size_t payload_bytes = 64U;
constexpr std::uint64_t waveform_seed = 7U;

// What the burst tap heard: every symbol, each completed block, and the first burst's end.
struct RecordingTap final : BodyReceiveBurstTap
{
    struct Symbol
    {
        std::uint64_t index{};
        IQSample early{};
        IQSample on_time{};
        bool operator==(const Symbol&) const = default;
    };

    std::vector<Symbol> symbols{};
    std::vector<std::size_t> blocks{};
    std::size_t begins{};
    std::size_t ends{};
    std::size_t symbols_at_first_end{};
    BodyReceiveFault first_end_reason{BodyReceiveFault::none};

    void on_symbol(std::uint64_t symbol_index, IQSample early, IQSample on_time) noexcept override { symbols.push_back(Symbol{symbol_index, early, on_time}); }
    void on_burst_begin(const BodyReceiveBurstContext& /*burst*/) noexcept override { ++begins; }
    void on_block_complete(std::size_t block_index) noexcept override { blocks.push_back(block_index); }
    void on_burst_end(BodyReceiveFault reason, bool /*eom_found*/, std::size_t /*blocks_completed*/) noexcept override
    {
        if (ends++ == 0U)
        {
            symbols_at_first_end = symbols.size();
            first_end_reason = reason;
        }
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

void feed(std::span<const float> audio, bool decode_payload, RecordingSink& sink, RecordingTap& tap)
{
    ReceiveStreamStorage storage{};
    auto stream = std::make_unique<BodyReceiveStream>();
    BodyReceiveStreamConfig config{};
    config.decode_payload = decode_payload;
    REQUIRE(stream->initialize(config, storage.workspace()).is_ok());
    stream->set_burst_tap(&tap);

    bool processed = true;
    for (std::size_t offset = 0U; processed && offset < audio.size(); offset += audio_block_samples)
    {
        const SampleSpan block = audio.subspan(offset, std::min(audio_block_samples, audio.size() - offset));
        processed = stream->process_audio_block(block, sink).is_ok();
    }
    REQUIRE(processed);
}

} // namespace

TEST_CASE("Without its FEC the receive stream taps the same symbols and blocks and emits no payload", "[receive_stream]")
{
    WaveformSpec spec;
    spec.mode = BodyMode{DataRate::bps600, BodyInterleave::long_block};
    spec.random_payload_bytes = payload_bytes;
    spec.seed = waveform_seed;
    const auto made = make_test_waveform(spec);
    REQUIRE(made.error().is_ok());
    const auto& waveform = made.value();

    std::vector<float> audio(lead_samples, 0.0F);
    audio.insert(audio.end(), waveform.audio.begin(), waveform.audio.end());
    audio.insert(audio.end(), tail_samples, 0.0F);

    RecordingSink decoding_sink;
    RecordingTap decoding_tap;
    feed(audio, true, decoding_sink, decoding_tap);
    RecordingSink tap_only_sink;
    RecordingTap tap_only_tap;
    feed(audio, false, tap_only_sink, tap_only_tap);

    // The decoding stream reads the burst exactly and ends it on the EOM.
    CHECK(decoding_sink.payload == waveform.bursts.front().payload);
    CHECK(decoding_tap.begins == 1U);
    REQUIRE(decoding_tap.ends >= 1U);
    CHECK(decoding_tap.first_end_reason == BodyReceiveFault::none);

    // The tap-only stream acquires the same burst and emits nothing.
    CHECK(tap_only_sink.payload.empty());
    CHECK(tap_only_tap.begins >= 1U);

    // Up to the decoding stream's EOM both taps heard the same symbols, sample for
    // sample, and the same completed blocks: nothing upstream of the FEC depends on it.
    const auto heard = decoding_tap.symbols_at_first_end;
    REQUIRE(heard > 0U);
    REQUIRE(tap_only_tap.symbols.size() >= heard);
    CHECK(std::equal(decoding_tap.symbols.begin(), decoding_tap.symbols.begin() + static_cast<std::ptrdiff_t>(heard), tap_only_tap.symbols.begin()));
    REQUIRE(tap_only_tap.blocks.size() >= decoding_tap.blocks.size());
    CHECK(std::equal(decoding_tap.blocks.begin(), decoding_tap.blocks.end(), tap_only_tap.blocks.begin()));

    // A block retired undecoded never trips the bank's decode deadline.
    CHECK(tap_only_tap.first_end_reason != BodyReceiveFault::internal_error);
}
