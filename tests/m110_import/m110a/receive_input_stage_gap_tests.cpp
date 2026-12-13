// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// receive_input_stage_gap_tests - a capture gap through the stage lands on the same symbol
// =============================================================================
// The stage holds the first delay_samples() back and then hands out each raw sample's
// conditioned twin at the same position, and a device event back where that stream reaches
// its raw position. So a burst with a cut in its body, the cut announced as the hosts
// announce it, must come out of the receiver the same way through the stage (the
// band-limiting pre-filter and the canceller, and) as from the raw audio: the same
// first body symbol, the gap on the same symbol, the same relock, the same payload; only the
// clock time differs.
// =============================================================================

#include "modem/m110a/body_receive_stream.hpp"
#include "modem/m110a/receive_input_stage.hpp"
#include "tests/m110_import/support/receive_stream_storage.hpp"
#include "tests/m110_import/support/test_waveform.hpp"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <vector>

#if M110_CW_TONE_CANCELLER
using ::modem::common::BodyInterleave;
using ::modem::common::DataRate;
using ::modem::common::SampleSpan;
using ::modem::common::Status;
using ::modem::m110a::BodyMode;
using ::modem::m110a::BodyReceiveBurstContext;
using ::modem::m110a::BodyReceiveBurstTap;
using ::modem::m110a::BodyReceiveEvent;
using ::modem::m110a::BodyReceiveEventSink;
using ::modem::m110a::BodyReceiveEventType;
using ::modem::m110a::BodyReceiveStream;
using ::modem::m110a::BodyReceiveStreamConfig;
using ::modem::m110a::ReceiveInputEvent;
using ::modem::m110a::ReceiveInputSettings;
using ::modem::m110a::ReceiveInputStage;
using ::modem_test::line_noise;
using ::modem_test::make_test_waveform;
using ::modem_test::ReceiveStreamStorage;
using ::modem_test::WaveformSpec;

namespace
{

constexpr std::size_t audio_block_samples = 240U; // the terminal's block
constexpr std::size_t samples_per_symbol = 20U;
constexpr std::size_t lead_samples = 24000U;
constexpr std::size_t tail_samples = 48000U;
constexpr std::size_t cut_samples = 480U;             // two blocks of audio lost
constexpr std::size_t cut_into_body_samples = 19200U; // 0.4 s into the body
constexpr float line_sigma = 0.01F;
constexpr std::size_t payload_bytes = 32U;
constexpr std::uint64_t waveform_seed = 93U;
constexpr std::uint32_t noise_seed = 0x93A1U;

// What the receiver told about one run: the payload, and the gap and relock symbols
// counted from the burst's first body symbol.
struct RunRecord final : BodyReceiveEventSink, BodyReceiveBurstTap
{
    std::vector<std::uint8_t> payload;
    std::optional<std::uint64_t> first_body_symbol;
    std::optional<std::int64_t> gap_symbol;
    std::uint32_t gap_frames{};
    std::optional<std::int64_t> relock_symbol;
    int relock_missing_half_symbols{};
    std::size_t faults{};

    [[nodiscard]] Status on_event(const BodyReceiveEvent& event) noexcept override
    {
        if (event.type == BodyReceiveEventType::decoded_data)
        {
            payload.insert(payload.end(), event.payload.begin(), event.payload.begin() + static_cast<std::ptrdiff_t>(event.size));
        }
        if (event.type == BodyReceiveEventType::fault)
        {
            ++faults;
        }
        return Status::success();
    }

    void on_burst_begin(const BodyReceiveBurstContext& burst) noexcept override
    {
        if (!first_body_symbol)
        {
            first_body_symbol = burst.first_body_symbol;
        }
    }

    void on_capture_gap(std::uint64_t symbol_index, std::uint32_t estimated_missing_frames) noexcept override
    {
        if (first_body_symbol && !gap_symbol)
        {
            gap_symbol = static_cast<std::int64_t>(symbol_index) - static_cast<std::int64_t>(*first_body_symbol);
            gap_frames = estimated_missing_frames;
        }
    }

    void on_capture_relock(std::uint64_t symbol_index, int missing_half_symbols) noexcept override
    {
        if (first_body_symbol && !relock_symbol)
        {
            relock_symbol = static_cast<std::int64_t>(symbol_index) - static_cast<std::int64_t>(*first_body_symbol);
            relock_missing_half_symbols = missing_half_symbols;
        }
    }
};

struct CutCapture
{
    std::vector<float> audio; // the line, the burst with the cut, the tail
    std::size_t cut_offset{}; // where the cut is, in the audio as captured
    std::vector<std::uint8_t> truth;
};

CutCapture make_cut_capture()
{
    WaveformSpec spec;
    spec.mode = BodyMode{DataRate::bps600, BodyInterleave::short_block};
    spec.random_payload_bytes = payload_bytes;
    spec.seed = waveform_seed;
    const auto made = make_test_waveform(spec);
    REQUIRE(made.has_value());
    const auto& burst = made.value().bursts.at(0);
    const auto& audio = made.value().audio;
    CutCapture capture;
    capture.truth = burst.payload;
    const std::size_t body_start = burst.first_sample + burst.preamble_symbols * samples_per_symbol;
    const std::size_t cut_at = body_start + cut_into_body_samples;
    REQUIRE(cut_at + cut_samples < audio.size());
    auto line = line_noise(lead_samples + audio.size() - cut_samples + tail_samples, line_sigma, noise_seed);
    for (std::size_t index = 0U; index < cut_at; ++index)
    {
        line[lead_samples + index] += audio[index];
    }
    for (std::size_t index = cut_at + cut_samples; index < audio.size(); ++index)
    {
        line[lead_samples + index - cut_samples] += audio[index];
    }
    capture.audio = std::move(line);
    // The hosts announce a gap at a block boundary before the block it falls in.
    capture.cut_offset = (lead_samples + cut_at) / audio_block_samples * audio_block_samples;
    return capture;
}

std::unique_ptr<BodyReceiveStream> make_stream(ReceiveStreamStorage& storage, RunRecord& record)
{
    auto stream = std::make_unique<BodyReceiveStream>();
    BodyReceiveStreamConfig config{};
    config.anchor_minimum_path_delay_symbols = 3U;
    REQUIRE(stream->initialize(config, storage.workspace()).is_ok());
    stream->set_burst_tap(&record);
    return stream;
}

// The capture straight into the receiver, the gap notified at the cut.
RunRecord run_plain(const CutCapture& capture)
{
    RunRecord record;
    ReceiveStreamStorage storage{};
    auto stream = make_stream(storage, record);
    for (std::size_t offset = 0U; offset < capture.audio.size(); offset += audio_block_samples)
    {
        if (offset == capture.cut_offset)
        {
            stream->notify_capture_gap(cut_samples, cut_samples);
        }
        const SampleSpan block = std::span<const float>{capture.audio}.subspan(offset, std::min(audio_block_samples, capture.audio.size() - offset));
        REQUIRE(stream->process_audio_block(block, record).is_ok());
    }
    return record;
}

// A conditioned block into the receiver, the stage's due events told where they fall.
void feed_conditioned(BodyReceiveStream& stream, RunRecord& record, std::span<const float> conditioned, std::span<const ReceiveInputEvent> events)
{
    std::size_t fed = 0U;
    for (const auto& event : events)
    {
        if (event.offset > fed)
        {
            REQUIRE(stream.process_audio_block(conditioned.subspan(fed, event.offset - fed), record).is_ok());
            fed = event.offset;
        }
        if (event.kind == ReceiveInputEvent::Kind::capture_gap)
        {
            stream.notify_capture_gap(event.report_frames, event.lower_bound_frames);
        }
        else
        {
            stream.notify_discontinuity();
        }
    }
    if (fed < conditioned.size())
    {
        REQUIRE(stream.process_audio_block(conditioned.subspan(fed), record).is_ok());
    }
}

// The capture through the stage with the canceller enabled, the gap announced to the stage
// at the cut and told to the receiver where the stage says.
RunRecord run_through_stage(const CutCapture& capture)
{
    RunRecord record;
    ReceiveStreamStorage storage{};
    auto stream = make_stream(storage, record);
    ReceiveInputStage stage;
    ReceiveInputSettings settings;
    settings.cw_cancel = true;
    stage.configure(settings, audio_block_samples);
    REQUIRE(stage.delay_samples() > 0U);
    for (std::size_t offset = 0U; offset < capture.audio.size(); offset += audio_block_samples)
    {
        if (offset == capture.cut_offset)
        {
            stage.announce_capture_gap(cut_samples, cut_samples);
        }
        const SampleSpan block = std::span<const float>{capture.audio}.subspan(offset, std::min(audio_block_samples, capture.audio.size() - offset));
        const auto conditioned = stage.process(block);
        feed_conditioned(*stream, record, conditioned, stage.due_events());
    }
    // The end: what the stage still holds, in blocks the receiver takes.
    const auto tail = stage.flush();
    const auto events = stage.due_events();
    for (std::size_t offset = 0U; offset < tail.size(); offset += audio_block_samples)
    {
        const std::size_t count = std::min(audio_block_samples, tail.size() - offset);
        std::vector<ReceiveInputEvent> here;
        for (const auto& event : events)
        {
            if (event.offset >= offset && event.offset < offset + count)
            {
                here.push_back(event);
                here.back().offset -= offset;
            }
        }
        feed_conditioned(*stream, record, tail.subspan(offset, count), here);
    }
    return record;
}

} // namespace

TEST_CASE("input stage: a capture gap is repaired at the same body symbol with the stage enabled as without", "[input_stage][gap]")
{
    const auto capture = make_cut_capture();
    const auto plain = run_plain(capture);
    const auto staged = run_through_stage(capture);

    REQUIRE(plain.first_body_symbol.has_value());
    REQUIRE(staged.first_body_symbol.has_value());
    // The receiver's own count is the same: conditioned sample n is raw sample n, cleaned.
    CHECK(plain.first_body_symbol.value_or(0U) == staged.first_body_symbol.value_or(0U));

    REQUIRE(plain.gap_symbol.has_value());
    REQUIRE(staged.gap_symbol.has_value());
    CHECK(plain.gap_symbol.value_or(0) == staged.gap_symbol.value_or(0));
    CHECK(plain.gap_frames == staged.gap_frames);
    CHECK(plain.relock_symbol == staged.relock_symbol);
    CHECK(plain.relock_missing_half_symbols == staged.relock_missing_half_symbols);
    CHECK(plain.faults == staged.faults);
    CHECK(plain.payload == staged.payload);
    // And the repair worked: the payload is the one sent.
    CHECK(plain.payload == capture.truth);
}

#endif
