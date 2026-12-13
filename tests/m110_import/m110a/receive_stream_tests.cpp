// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// receive_stream_tests.cpp - BodyReceiveStream (m110a streaming receiver) tests.
//
// The streaming receiver is what the terminal runs, yet no m110a suite fed it audio: the
// portable suite covers the batch receiver only. Each case here renders one serial-tone burst
// at half full scale and feeds a lead-in, the burst, one second of quiet line, the same burst
// again and one more second of quiet line through process_audio_block in 5 ms blocks. Both
// bursts must come back exactly: two DCD cycles, each carrying the exact payload and ending
// in a clean release, and no fault event.
//
// The lead-in and the quiet line are either exact digital silence or Gaussian noise 60 dB
// below the burst RMS, so the receiver sees a large level step at every burst start. That is
// the condition the removed impulse blanker got wrong: it learned its level from the quiet
// line and then blanked the start of the burst itself. Every feed runs under the default
// configuration and under each optional receiver setting (CW canceller, type-2 timing
// tracker, seed channel estimate, and all three together), so a front-end stage that
// mistakes a level step for interference fails here, whichever setting enables it.
//
// The idle-line cases leave the receiver in search for five minutes of line noise before a
// 2400L burst, with the type-2 timing tracker on, and check that its rate integrator stays
// at zero through search, tracks the burst's clock and re-arms afterwards; a front-end case
// checks the same hold on BodyAudioStreamFrontend alone. They are described where they are
// defined.
//
// The burst-tap cases install a recording BodyReceiveBurstTap, the seam a host whole-burst
// engine uses. The tap only observes: the same feed yields the same events with and without
// it. It must hear every symbol once in stream order, and per burst one begin, each completed
// block in order, then one end. The pairing must also hold when the sink rejects the DCD
// event, the one path where a burst the tap was told about never reaches the body.
//
// Run with the argument "level-invariance" (the ctest entry modem.m110a.level_invariance),
// the executable instead checks that the stream decodes a burst 30 dB down like one at full
// level, and across a new-preamble handoff. The whole-block decoder's
// cases moved to Catch2 (tests/m110a/serial_burst_decode_tests.cpp).

#include "modem/common/bits.hpp"
#include "modem/common/convert.hpp"
#include "modem/m110a/body_receive_stream.hpp"
#include "modem/m110a/probe_health_window.hpp"
#include "modem/m110a/probe_relock.hpp"
#include "modem/m110a/serial_burst_decode.hpp"
#include "modem/m110a/serial_gap_repair.hpp"
#include "modem/m110a/transmitter.hpp"
#include "tests/m110_import/support/impairments.hpp"
#include "tests/m110_import/test_helpers.hpp"
#include "tests/m110_import/test_support.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iterator>
#include <memory>
#include <numeric>
#include <optional>
#include <span>
#include <utility>
#include <vector>

namespace
{

using ::modem::common::BodyInterleave;
using ::modem::common::DataRate;
using ::modem::common::IQSample;
using ::modem::common::SampleSpan;
using ::modem::common::Status;
using ::modem::common::StatusCode;
using ::modem::common::StreamingViterbiK7;
using ::modem::m110a::body_audio_sample_rate_hz;
using ::modem::m110a::body_transmission_plan;
using ::modem::m110a::BodyMode;
using ::modem::m110a::BodyReceiveBurstContext;
using ::modem::m110a::BodyReceiveBurstTap;
using ::modem::m110a::BodyReceiveCounters;
using ::modem::m110a::BodyReceiveEvent;
using ::modem::m110a::BodyReceiveEventSink;
using ::modem::m110a::BodyReceiveEventType;
using ::modem::m110a::BodyReceiveFault;
using ::modem::m110a::BodyReceiveStream;
using ::modem::m110a::BodyReceiveStreamConfig;
using ::modem::m110a::BodyReceiveWorkspace;
using ::modem::m110a::generate_body_transmission_audio;
using ::modem_test::DeterministicRng;

// --- feed geometry, in 48 kHz samples ---
constexpr std::size_t lead_in_samples = body_audio_sample_rate_hz / 2U; // 0.5 s before the first burst
constexpr std::size_t quiet_line_samples = body_audio_sample_rate_hz;   // 1 s after each burst
constexpr std::size_t bursts_per_feed = 2U;
// 5 ms audio blocks (240 samples at 48 kHz), the block size a host audio callback delivers.
constexpr std::size_t audio_block_samples = 240U;

// --- levels ---
constexpr float burst_peak_full_scale = 0.5F;
// Gaussian quiet-line noise 60 dB below the burst RMS: an amplitude ratio of 10^(-60/20).
constexpr float quiet_noise_amplitude_ratio = 1.0e-3F;
constexpr std::uint64_t quiet_noise_seed = 1234U;

// The payload is an ascending octet ramp starting here (printable ASCII, no EOM pattern).
constexpr std::uint8_t payload_first_octet = 0x21U;

// --- receiver workspace: the reference sizes documented on BodyReceiveWorkspace ---
constexpr std::size_t half_symbol_ring_capacity = 8192U; // 4096 symbols, ~1.7 s; a power of two
constexpr std::size_t training_capacity = 2U * BodyReceiveStream::maximum_training_symbols;
constexpr std::size_t symbol_scratch_capacity = BodyReceiveStream::maximum_training_symbols + 16U;
constexpr std::size_t expected_tribits_capacity = BodyReceiveStream::maximum_training_symbols;
constexpr std::size_t frame_window_capacity = 160U;
constexpr std::size_t equalized_scratch_capacity = 64U;
constexpr std::size_t metric_bank_capacity = 2UZ * 23040UZ; // two 2400L rate-1/2 banks
constexpr std::size_t viterbi_window_capacity = StreamingViterbiK7::default_traceback_depth;

struct BurstCase
{
    const char* name{};
    BodyMode mode{};
    std::size_t payload_octets{};
};

// Short payloads keep the suite fast; the long-interleave case still spans a whole
// 4.8 s interleaver block behind its 4.8 s preamble.
constexpr std::array burst_cases{
    BurstCase{"2400S", {DataRate::bps2400, BodyInterleave::short_block}, 64U},
    BurstCase{"4800Z", {DataRate::bps4800, BodyInterleave::zero}, 64U},
    BurstCase{"75S", {DataRate::bps75, BodyInterleave::short_block}, 8U},
    BurstCase{"600L", {DataRate::bps600, BodyInterleave::long_block}, 32U},
};

enum class QuietLine : std::uint8_t
{
    silence,
    noise_60_db_down,
};

constexpr std::array quiet_lines{QuietLine::silence, QuietLine::noise_60_db_down};

const char* quiet_line_name(QuietLine quiet_line) noexcept
{
    return quiet_line == QuietLine::silence ? "silence" : "noise 60 dB down";
}

struct ReceiverSetting
{
    const char* name{};
    bool timing_track{};
    bool seed_channel_estimate{};
};

// The seed channel estimate needs the CIR engine; where it is compiled out the receiver
// refuses the setting (checked separately below), so the combined case drops it.
// The CW canceller is no receiver setting since phase 1: ReceiveInputStage conditions the
// audio ahead of the stream, and receive_input_stage_tests cover it.
constexpr std::array receiver_settings{
    ReceiverSetting{"default", false, false},
    ReceiverSetting{"timing_track", true, false},
#if M110_BODY_RECEIVER_CIR_ENGINE
    ReceiverSetting{"seed_channel_estimate", false, true},
    ReceiverSetting{"all", true, true},
#else
    ReceiverSetting{"all", true, false},
#endif
};

// One DCD cycle as the event sink saw it.
struct BurstRecord
{
    std::vector<std::uint8_t> payload;
    bool released{};
    BodyReceiveFault release_fault{BodyReceiveFault::none};
};

// One event exactly as the sink received it, for the with/without-tap comparison.
struct EventRecord
{
    BodyReceiveEventType type{};
    DataRate data_rate{};
    BodyInterleave interleave{};
    BodyReceiveFault fault{BodyReceiveFault::none};
    std::vector<std::uint8_t> payload;

    friend bool operator==(const EventRecord&, const EventRecord&) = default;
};

// The stream reaches the recorder through the typed sink interface, so nothing recovers it
// by a cast.
class RecordingSink final : public BodyReceiveEventSink
{
public:
    [[nodiscard]] Status on_event(const BodyReceiveEvent& event) noexcept override;

    std::vector<BurstRecord> bursts;
    std::vector<EventRecord> events;
    std::size_t fault_events{};
    std::size_t data_outside_burst{};
};

Status RecordingSink::on_event(const BodyReceiveEvent& event) noexcept
{
    const auto carried = std::span{event.payload}.first(event.size);
    events.push_back({event.type, event.mode.data_rate, event.mode.interleave, event.fault, {carried.begin(), carried.end()}});

    switch (event.type)
    {
    case BodyReceiveEventType::dcd_asserted:
        bursts.emplace_back();
        break;

    case BodyReceiveEventType::decoded_data:
        if (bursts.empty() || bursts.back().released)
        {
            ++data_outside_burst;
            break;
        }

        std::ranges::copy(std::span{event.payload}.first(event.size), std::back_inserter(bursts.back().payload));
        break;

    case BodyReceiveEventType::dcd_released:
        if (!bursts.empty())
        {
            bursts.back().released = true;
            bursts.back().release_fault = event.fault;
        }

        break;

    case BodyReceiveEventType::fault:
        ++fault_events;
        break;

    case BodyReceiveEventType::diagnostic:
        break;
    }

    return Status::success();
}

// Refuses every DCD event, so no burst ever reaches the body, and counts any burst data or
// release that arrives anyway.
class DcdRejectingSink final : public BodyReceiveEventSink
{
public:
    [[nodiscard]] Status on_event(const BodyReceiveEvent& event) noexcept override;

    std::size_t rejected{};
    std::size_t burst_events{};
};

Status DcdRejectingSink::on_event(const BodyReceiveEvent& event) noexcept
{
    if (event.type == BodyReceiveEventType::dcd_asserted)
    {
        ++rejected;
        return {StatusCode::busy, "test sink refuses every burst"};
    }

    if (event.type == BodyReceiveEventType::decoded_data || event.type == BodyReceiveEventType::dcd_released)
    {
        ++burst_events;
    }

    return Status::success();
}

// One burst as the tap saw it: the begin context, the stream position when it arrived, each
// completed block in the order reported, and the end.
struct TapBurst
{
    BodyMode mode{};
    std::size_t dcd_hold_block_limit{};
    std::uint64_t first_body_symbol{};
    std::uint64_t symbols_at_begin{};
    std::vector<std::size_t> blocks;
    bool ended{};
    BodyReceiveFault end_reason{BodyReceiveFault::none};
    bool end_eom_found{};
    std::size_t end_blocks_completed{};
};

// Records every tap moment. A block or end with no open burst, or a begin while one is
// still open, is counted as out of order.
class RecordingTap final : public BodyReceiveBurstTap
{
public:
    void on_symbol(std::uint64_t symbol_index, IQSample early, IQSample on_time) noexcept override;
    void on_burst_begin(const BodyReceiveBurstContext& burst) noexcept override;
    void on_block_complete(std::size_t block_index) noexcept override;
    void on_burst_end(BodyReceiveFault reason, bool eom_found, std::size_t blocks_completed) noexcept override;

    std::uint64_t symbols{};
    bool symbols_contiguous{true};
    std::vector<TapBurst> bursts;
    std::size_t out_of_order{};

private:
    [[nodiscard]] bool burst_open() const noexcept { return !bursts.empty() && !bursts.back().ended; }
};

class AlignmentTap final : public BodyReceiveBurstTap
{
public:
    void on_symbol(std::uint64_t, IQSample early, IQSample on_time) noexcept override
    {
        half_symbols.push_back(early);
        half_symbols.push_back(on_time);
    }
    void on_burst_begin(const BodyReceiveBurstContext& burst) noexcept override
    {
        first_body_symbol = burst.first_body_symbol;
        begun = true;
    }
    void on_block_complete(std::size_t) noexcept override {}
    void on_burst_end(BodyReceiveFault, bool, std::size_t) noexcept override {}

    std::vector<IQSample> half_symbols;
    std::uint64_t first_body_symbol{};
    bool begun{};
};

void RecordingTap::on_symbol(std::uint64_t symbol_index, IQSample /*early*/, IQSample /*on_time*/) noexcept
{
    symbols_contiguous = symbols_contiguous && symbol_index == symbols;
    ++symbols;
}

void RecordingTap::on_burst_begin(const BodyReceiveBurstContext& burst) noexcept
{
    if (burst_open())
    {
        ++out_of_order;
    }

    TapBurst record{};
    record.mode = burst.mode;
    record.dcd_hold_block_limit = burst.dcd_hold_block_limit;
    record.first_body_symbol = burst.first_body_symbol;
    record.symbols_at_begin = symbols;
    bursts.push_back(record);
}

void RecordingTap::on_block_complete(std::size_t block_index) noexcept
{
    if (!burst_open())
    {
        ++out_of_order;
        return;
    }

    bursts.back().blocks.push_back(block_index);
}

void RecordingTap::on_burst_end(BodyReceiveFault reason, bool eom_found, std::size_t blocks_completed) noexcept
{
    if (!burst_open())
    {
        ++out_of_order;
        return;
    }

    auto& burst = bursts.back();
    burst.ended = true;
    burst.end_reason = reason;
    burst.end_eom_found = eom_found;
    burst.end_blocks_completed = blocks_completed;
}

// Caller-owned receiver storage, sized to the reference workspace.
struct ReceiverStorage
{
    std::vector<IQSample> half_symbol_ring = std::vector<IQSample>(half_symbol_ring_capacity);
    std::vector<IQSample> training_half_symbols = std::vector<IQSample>(training_capacity);
    std::vector<IQSample> symbol_scratch = std::vector<IQSample>(symbol_scratch_capacity);
    std::vector<std::uint8_t> expected_tribits = std::vector<std::uint8_t>(expected_tribits_capacity);
    std::vector<IQSample> frame_window = std::vector<IQSample>(frame_window_capacity);
    std::vector<IQSample> equalized_scratch = std::vector<IQSample>(equalized_scratch_capacity);
    std::vector<std::int8_t> metric_bank = std::vector<std::int8_t>(metric_bank_capacity);
    std::vector<std::uint64_t> viterbi_window = std::vector<std::uint64_t>(viterbi_window_capacity);

    [[nodiscard]] BodyReceiveWorkspace workspace() noexcept
    {
        return {half_symbol_ring, training_half_symbols, symbol_scratch, expected_tribits, frame_window, equalized_scratch, metric_bank, viterbi_window};
    }
};

BodyReceiveStreamConfig make_config(const ReceiverSetting& setting) noexcept
{
    BodyReceiveStreamConfig config{};
    config.timing_track_enabled = setting.timing_track;
    config.seed_channel_estimate = setting.seed_channel_estimate;
    return config;
}

std::vector<std::uint8_t> make_payload(std::size_t octets)
{
    std::vector<std::uint8_t> payload(octets);
    std::ranges::iota(payload, payload_first_octet);
    return payload;
}

// The burst's transmitted audio, scaled so its peak sits at burst_peak_full_scale.
std::vector<float> render_burst(BodyMode mode, std::span<const std::uint8_t> payload)
{
    const auto plan_result = body_transmission_plan(mode, payload.size());

    if (!plan_result)
    {
        return {};
    }

    const auto& plan = plan_result.value();
    std::vector<std::uint8_t> framed(plan.framed_bits);
    std::vector<std::uint8_t> transmitted(plan.transmitted_symbols);
    std::vector<std::uint8_t> coded(plan.block.coded_bits);
    std::vector<std::uint8_t> matrix(plan.block.coded_bits);
    std::vector<std::uint8_t> interleaved(plan.block.coded_bits);
    std::vector<float> audio(plan.audio_samples);

    if (!generate_body_transmission_audio(plan, payload, {framed, transmitted, coded, matrix, interleaved}, audio).is_ok())
    {
        return {};
    }

    float peak = 0.0F;

    for (const float sample : audio)
    {
        peak = std::max(peak, std::fabs(sample));
    }

    const float gain = burst_peak_full_scale / peak;
    std::ranges::transform(audio, audio.begin(), [gain](float sample) { return gain * sample; });
    return audio;
}

float root_mean_square(std::span<const float> samples) noexcept
{
    float energy = 0.0F;
    float count = 0.0F;

    for (const float sample : samples)
    {
        energy += sample * sample;
        count += 1.0F;
    }

    return count > 0.0F ? std::sqrt(energy / count) : 0.0F;
}

// lead-in, burst, quiet line, burst, quiet line; the noise (if any) covers the whole feed.
std::vector<float> make_feed(std::span<const float> burst, QuietLine quiet_line)
{
    std::vector<float> feed(lead_in_samples, 0.0F);

    for (std::size_t copy = 0U; copy < bursts_per_feed; ++copy)
    {
        feed.insert(feed.end(), burst.begin(), burst.end());
        feed.insert(feed.end(), quiet_line_samples, 0.0F);
    }

    if (quiet_line == QuietLine::noise_60_db_down)
    {
        const float sigma = quiet_noise_amplitude_ratio * root_mean_square(burst);
        DeterministicRng rng{quiet_noise_seed};

        for (auto& sample : feed)
        {
            sample += sigma * rng.gaussian();
        }
    }

    return feed;
}

// How one feed went through a fresh receiver.
struct FeedRun
{
    bool initialized{};
    bool processed{};
    BodyReceiveCounters counters{};
};

// Streams one feed through a fresh receiver into the sink, with the burst tap installed when
// one is given (nullptr = no tap).
FeedRun stream_feed(const ReceiverSetting& setting, std::span<const float> feed, BodyReceiveEventSink& sink, BodyReceiveBurstTap* tap)
{
    ReceiverStorage storage{};
    auto stream = std::make_unique<BodyReceiveStream>();
    FeedRun run{};
    run.initialized = stream->initialize(make_config(setting), storage.workspace()).is_ok();
    stream->set_burst_tap(tap);
    run.processed = run.initialized;

    for (std::size_t offset = 0U; run.processed && offset < feed.size(); offset += audio_block_samples)
    {
        const SampleSpan block = feed.subspan(offset, std::min(audio_block_samples, feed.size() - offset));
        run.processed = stream->process_audio_block(block, sink).is_ok();
    }

    run.counters = stream->counters();
    return run;
}

FeedRun stream_feed_with_capture_gap(const ReceiverSetting& setting, std::span<const float> feed, std::size_t cut_offset, std::uint32_t estimate_frames, BodyReceiveEventSink& sink,
                                     std::size_t maximum_payload_octets = 4096U, std::uint32_t position_lower_bound_frames = 0U)
{
    ReceiverStorage storage{};
    auto stream = std::make_unique<BodyReceiveStream>();
    FeedRun run{};
    auto config = make_config(setting);
    config.maximum_payload_octets = maximum_payload_octets;
    run.initialized = stream->initialize(config, storage.workspace()).is_ok();
    run.processed = run.initialized;
    for (std::size_t offset = 0U; run.processed && offset < feed.size(); offset += audio_block_samples)
    {
        if (offset == cut_offset)
        {
            stream->notify_capture_gap(estimate_frames, position_lower_bound_frames);
        }
        const SampleSpan block = feed.subspan(offset, std::min(audio_block_samples, feed.size() - offset));
        run.processed = stream->process_audio_block(block, sink).is_ok();
    }
    run.counters = stream->counters();
    return run;
}

// Streams one feed through a fresh receiver and requires both bursts back exactly.
void check_two_bursts(const BurstCase& burst_case, QuietLine quiet_line, const ReceiverSetting& setting, std::span<const float> feed, std::span<const std::uint8_t> payload)
{
    RecordingSink sink{};
    const auto run = stream_feed(setting, feed, sink, nullptr);
    CHECK(run.initialized);
    const bool processed = run.processed;
    CHECK(processed);
    CHECK(sink.bursts.size() == bursts_per_feed);
    bool exact = processed && sink.bursts.size() == bursts_per_feed;

    for (std::size_t index = 0U; index < bursts_per_feed; ++index)
    {
        const bool present = index < sink.bursts.size();
        const bool released_cleanly = present && sink.bursts[index].released && sink.bursts[index].release_fault == BodyReceiveFault::none;
        const bool payload_exact = present && std::ranges::equal(sink.bursts[index].payload, payload);
        CHECK(released_cleanly);
        CHECK(payload_exact);
        exact = exact && released_cleanly && payload_exact;
    }

    CHECK(sink.fault_events == 0U && sink.data_outside_burst == 0U);
    CHECK(run.counters.bursts_completed == bursts_per_feed);

    if (!exact)
    {
        std::fprintf(stderr, "  receive_stream: %s after %s, setting %s: %zu burst(s) seen, %zu fault event(s)\n", burst_case.name, quiet_line_name(quiet_line), setting.name, sink.bursts.size(),
                     sink.fault_events);
    }
}

void test_two_bursts_after_quiet_line()
{
    for (const auto& burst_case : burst_cases)
    {
        const auto payload = make_payload(burst_case.payload_octets);
        const auto burst = render_burst(burst_case.mode, payload);
        CHECK(!burst.empty());

        for (const auto quiet_line : quiet_lines)
        {
            const auto feed = make_feed(burst, quiet_line);

            for (const auto& setting : receiver_settings)
            {
                check_two_bursts(burst_case, quiet_line, setting, feed, payload);
            }
        }
    }
}

// Reproduce the PC time-step fault with ordinary 48 kHz audio. A raw cut
// removes elapsed time; a same-length zero span keeps the symbol timeline.
// This is an intentionally separate command so the default receiver suite
// stays fast while the recovery path is being developed.
void test_capture_time_step_baseline()
{
    const BodyMode mode{DataRate::bps600, BodyInterleave::long_block};
    const auto payload = make_payload(320U);
    const auto burst = render_burst(mode, payload);
    CHECK(!burst.empty());
    if (burst.empty())
    {
        return;
    }

    const auto preamble = modem::m110a::body_preamble_symbols(mode.interleave) * 20U;
    const auto cut_at = preamble + 48000U;
    constexpr std::size_t cut_samples = 480U;
    CHECK(cut_at + cut_samples < burst.size());
    if (cut_at + cut_samples >= burst.size())
    {
        return;
    }

    std::vector<float> raw(lead_in_samples, 0.0F);
    raw.insert(raw.end(), burst.begin(), burst.begin() + static_cast<std::ptrdiff_t>(cut_at));
    raw.insert(raw.end(), burst.begin() + static_cast<std::ptrdiff_t>(cut_at + cut_samples), burst.end());
    raw.insert(raw.end(), quiet_line_samples, 0.0F);

    std::vector<float> filled(lead_in_samples, 0.0F);
    filled.insert(filled.end(), burst.begin(), burst.begin() + static_cast<std::ptrdiff_t>(cut_at));
    filled.insert(filled.end(), cut_samples, 0.0F);
    filled.insert(filled.end(), burst.begin() + static_cast<std::ptrdiff_t>(cut_at + cut_samples), burst.end());
    filled.insert(filled.end(), quiet_line_samples, 0.0F);

    RecordingSink raw_sink{};
    RecordingSink filled_sink{};
    AlignmentTap raw_tap{};
    const auto raw_run = stream_feed(receiver_settings[0], raw, raw_sink, &raw_tap);
    const auto filled_run = stream_feed(receiver_settings[0], filled, filled_sink, nullptr);
    RecordingSink repaired_sink{};
    const auto repaired_run = stream_feed_with_capture_gap(receiver_settings[0], raw, lead_in_samples + cut_at, cut_samples, repaired_sink);
    CHECK(raw_run.initialized && raw_run.processed);
    CHECK(filled_run.initialized && filled_run.processed);
    CHECK(repaired_run.initialized && repaired_run.processed);
    const auto raw_exact = raw_sink.bursts.size() == 1U && std::ranges::equal(raw_sink.bursts[0].payload, payload);
    const auto filled_exact = filled_sink.bursts.size() == 1U && std::ranges::equal(filled_sink.bursts[0].payload, payload);
    CHECK(!raw_exact);
    CHECK(filled_exact);
    const auto repaired_exact = repaired_sink.bursts.size() == 1U && std::ranges::equal(repaired_sink.bursts[0].payload, payload);
    CHECK(repaired_run.counters.capture_gaps == 1U);
    CHECK(repaired_run.counters.capture_relocks == 1U);
    CHECK(repaired_exact);
    std::fprintf(stderr, "  streaming relock: gaps=%u relocks=%u failures=%u bytes=%zu exact=%s\n", repaired_run.counters.capture_gaps, repaired_run.counters.capture_relocks,
                 repaired_run.counters.capture_relock_failures, repaired_sink.bursts.empty() ? 0U : repaired_sink.bursts[0].payload.size(), repaired_exact ? "yes" : "no");
#if M110_BODY_RECEIVER_CIR_ENGINE
    // A second probe peak is separated by the scrambler/probe period. Check
    // whether the existing whole-burst decoder distinguishes the two fills.
    std::vector<float> alias(lead_in_samples, 0.0F);
    alias.insert(alias.end(), burst.begin(), burst.begin() + static_cast<std::ptrdiff_t>(cut_at));
    alias.insert(alias.end(), 3680U, 0.0F);
    alias.insert(alias.end(), burst.begin() + static_cast<std::ptrdiff_t>(cut_at + cut_samples), burst.end());
    alias.insert(alias.end(), quiet_line_samples, 0.0F);
    auto good_decode = modem::m110a::decode_serial_burst(filled, {});
    auto alias_decode = modem::m110a::decode_serial_burst(alias, {});
    const std::array<std::size_t, 2U> candidates{3680U, cut_samples};
    const auto repair = modem::m110a::decode_serial_burst_gap_candidates(raw, lead_in_samples + cut_at, candidates);
    CHECK(good_decode);
    CHECK(alias_decode);
    CHECK(repair);
    if (repair)
    {
        CHECK(repair.value().phase_resolved);
        CHECK(repair.value().inserted_samples == cut_samples);
        CHECK(std::ranges::equal(repair.value().decode.payload, payload));
    }
    if (good_decode && alias_decode)
    {
        std::fprintf(stderr, "  block evidence: good probe=%.3f bytes=%zu alias probe=%.3f bytes=%zu\n", static_cast<double>(good_decode.value().mean_probe_error), good_decode.value().payload.size(),
                     static_cast<double>(alias_decode.value().mean_probe_error), alias_decode.value().payload.size());
        CHECK(std::ranges::equal(good_decode.value().payload, payload));
        CHECK(!std::ranges::equal(alias_decode.value().payload, payload));
    }
#endif
    CHECK(raw_tap.begun);
    const auto plan = modem::m110a::body_block_plan(mode);
    CHECK(plan);
    if (plan && raw_tap.begun)
    {
        // This frame follows the cut by five complete probe frames. The true
        // shift is -24 channel symbols, or -48 half-symbol samples.
        const auto lock = modem::m110a::search_body_probes({raw_tap.half_symbols, 0U, raw_tap.half_symbols.size(), false}, raw_tap.first_body_symbol, plan.value(), 65U, -448, 352);
        CHECK(lock.found);
        CHECK(lock.shift_half_symbols == -48);
        CHECK(lock.ambiguous);
        std::fprintf(stderr, "  probe relock: shift=%d score=%.3f runner=%.3f ambiguous=%s\n", lock.shift_half_symbols, static_cast<double>(lock.score), static_cast<double>(lock.runner_up_score),
                     lock.ambiguous ? "yes" : "no");
    }
    std::fprintf(stderr, "  capture step 600L 10 ms: raw=%s fill=%s raw bytes=%zu filled bytes=%zu\n", raw_exact ? "exact" : "lost", filled_exact ? "exact" : "lost",
                 raw_sink.bursts.empty() ? 0U : raw_sink.bursts[0].payload.size(), filled_sink.bursts.empty() ? 0U : filled_sink.bursts[0].payload.size());
}

void test_large_gap_candidate_decoder()
{
#if M110_BODY_RECEIVER_CIR_ENGINE
    const BodyMode mode{DataRate::bps600, BodyInterleave::long_block};
    const auto payload = make_payload(32U);
    const auto burst = render_burst(mode, payload);
    const auto cut_at = modem::m110a::body_preamble_symbols(mode.interleave) * 20U + 48000U;
    constexpr std::size_t cut_samples = 4800U;
    CHECK(cut_at + cut_samples < burst.size());
    if (cut_at + cut_samples >= burst.size())
    {
        return;
    }
    std::vector<float> raw(lead_in_samples, 0.0F);
    raw.insert(raw.end(), burst.begin(), burst.begin() + static_cast<std::ptrdiff_t>(cut_at));
    raw.insert(raw.end(), burst.begin() + static_cast<std::ptrdiff_t>(cut_at + cut_samples), burst.end());
    raw.insert(raw.end(), quiet_line_samples, 0.0F);
    const std::array<std::size_t, 3U> candidates{480U, 1600U, cut_samples};
    const auto repair = modem::m110a::decode_serial_burst_gap_candidates(raw, lead_in_samples + cut_at, candidates);
    CHECK(repair);
    if (repair)
    {
        std::fprintf(stderr, "  100 ms/10 ms candidates: chosen=%zu resolved=%d probe=%.4f runner=%.4f bytes=%zu\n", repair.value().inserted_samples, repair.value().phase_resolved ? 1 : 0,
                     static_cast<double>(repair.value().decode.mean_probe_error), static_cast<double>(repair.value().runner_up_probe_error), repair.value().decode.payload.size());
        CHECK(repair.value().phase_resolved);
        CHECK(repair.value().inserted_samples == cut_samples);
        CHECK(std::ranges::equal(repair.value().decode.payload, payload));
    }

#endif
}

void test_capture_relock_matrix()
{
    constexpr std::array modes{
        BodyMode{DataRate::bps2400, BodyInterleave::long_block}, BodyMode{DataRate::bps1200, BodyInterleave::long_block}, BodyMode{DataRate::bps600, BodyInterleave::long_block},
        BodyMode{DataRate::bps300, BodyInterleave::long_block},  BodyMode{DataRate::bps150, BodyInterleave::long_block},
    };
    constexpr std::array cut_samples{144U, 288U, 480U, 960U, 1920U, 2880U, 4800U};
    const auto payload = make_payload(32U);
    for (const auto mode : modes)
    {
        const auto burst = render_burst(mode, payload);
        CHECK(!burst.empty());
        if (burst.empty())
        {
            continue;
        }
        const auto cut_at = modem::m110a::body_preamble_symbols(mode.interleave) * 20U + (mode.interleave == BodyInterleave::long_block ? 48000U : 9600U);
        for (const auto cut : cut_samples)
        {
            CHECK(cut_at + cut < burst.size());
            if (cut_at + cut >= burst.size())
            {
                continue;
            }
            std::vector<float> raw(lead_in_samples, 0.0F);
            raw.insert(raw.end(), burst.begin(), burst.begin() + static_cast<std::ptrdiff_t>(cut_at));
            raw.insert(raw.end(), burst.begin() + static_cast<std::ptrdiff_t>(cut_at + cut), burst.end());
            raw.insert(raw.end(), quiet_line_samples, 0.0F);
            RecordingSink sink{};
            const auto run = stream_feed_with_capture_gap(receiver_settings[0], raw, lead_in_samples + cut_at, cut, sink);
            const auto exact = sink.bursts.size() == 1U && std::ranges::equal(sink.bursts[0].payload, payload);
            std::fprintf(stderr, "  matrix %uL cut=%u: relock=%u fail=%u exact=%s bytes=%zu\n", static_cast<unsigned>(mode.data_rate), cut, run.counters.capture_relocks,
                         run.counters.capture_relock_failures, exact ? "yes" : "no", sink.bursts.empty() ? 0U : sink.bursts[0].payload.size());
            CHECK(run.initialized && run.processed);
            CHECK(run.counters.capture_gaps == 1U);
            CHECK(run.counters.capture_relocks == 1U);
            CHECK(run.counters.capture_messages_completed == 1U);
            CHECK(exact);
        }
    }
}

void test_uncoded_capture_continues()
{
    const BodyMode mode{DataRate::bps4800, BodyInterleave::zero};
    const auto payload = make_payload(1024U);
    const auto burst = render_burst(mode, payload);
    const auto cut_at = modem::m110a::body_preamble_symbols(mode.interleave) * 20U + 48000U;
    constexpr std::uint32_t cut = 480U;
    CHECK(cut_at + cut < burst.size());
    if (cut_at + cut >= burst.size())
    {
        return;
    }
    std::vector<float> raw(lead_in_samples, 0.0F);
    raw.insert(raw.end(), burst.begin(), burst.begin() + static_cast<std::ptrdiff_t>(cut_at));
    raw.insert(raw.end(), burst.begin() + static_cast<std::ptrdiff_t>(cut_at + cut), burst.end());
    raw.insert(raw.end(), quiet_line_samples, 0.0F);
    RecordingSink sink{};
    const auto run = stream_feed_with_capture_gap(receiver_settings[0], raw, lead_in_samples + cut_at, cut, sink);
    const auto has_payload = sink.bursts.size() == 1U && sink.bursts[0].payload.size() == payload.size();
    const auto suffix_exact = has_payload && std::equal(sink.bursts[0].payload.end() - 16, sink.bursts[0].payload.end(), payload.end() - 16);
    std::fprintf(stderr, "  uncoded 4800Z 10 ms: relock=%u completed=%u bytes=%zu suffix=%s\n", run.counters.capture_relocks, run.counters.capture_messages_completed,
                 sink.bursts.empty() ? 0U : sink.bursts[0].payload.size(), suffix_exact ? "exact" : "wrong");
    CHECK(run.initialized && run.processed);
    CHECK(run.counters.capture_relocks == 1U);
    CHECK(suffix_exact);
}

void test_short_and_75_capture_relock()
{
    constexpr std::array modes{
        BodyMode{DataRate::bps2400, BodyInterleave::short_block}, BodyMode{DataRate::bps1200, BodyInterleave::short_block}, BodyMode{DataRate::bps600, BodyInterleave::short_block},
        BodyMode{DataRate::bps300, BodyInterleave::short_block},  BodyMode{DataRate::bps150, BodyInterleave::short_block},  BodyMode{DataRate::bps75, BodyInterleave::short_block},
        BodyMode{DataRate::bps75, BodyInterleave::long_block},
    };
    constexpr std::uint32_t cut = 480U;
    for (const auto mode : modes)
    {
        const auto payload = make_payload(mode.data_rate == DataRate::bps75 && mode.interleave == BodyInterleave::short_block ? 32U : 8U);
        const auto burst = render_burst(mode, payload);
        const auto cut_at = modem::m110a::body_preamble_symbols(mode.interleave) * 20U + (mode.interleave == BodyInterleave::long_block ? 48000U : 9600U);
        CHECK(cut_at + cut < burst.size());
        if (cut_at + cut >= burst.size())
        {
            continue;
        }
        std::vector<float> raw(lead_in_samples, 0.0F);
        raw.insert(raw.end(), burst.begin(), burst.begin() + static_cast<std::ptrdiff_t>(cut_at));
        raw.insert(raw.end(), burst.begin() + static_cast<std::ptrdiff_t>(cut_at + cut), burst.end());
        raw.insert(raw.end(), quiet_line_samples, 0.0F);
        RecordingSink sink{};
        const auto run = stream_feed_with_capture_gap(receiver_settings[0], raw, lead_in_samples + cut_at, cut, sink);
        const bool exact = sink.bursts.size() == 1U && std::ranges::equal(sink.bursts[0].payload, payload);
        const bool suffix_exact =
            sink.bursts.size() == 1U && sink.bursts[0].payload.size() == payload.size() && std::equal(sink.bursts[0].payload.end() - 8, sink.bursts[0].payload.end(), payload.end() - 8);
        std::fprintf(stderr, "  other %u%c 10 ms: relock=%u shift=%d failure=%u bytes=%zu exact=%s suffix=%s\n", static_cast<unsigned>(mode.data_rate),
                     mode.interleave == BodyInterleave::long_block ? 'L' : 'S', run.counters.capture_relocks, run.counters.last_capture_relock_half_symbols, run.counters.capture_relock_failures,
                     sink.bursts.empty() ? 0U : sink.bursts[0].payload.size(), exact ? "yes" : "no", suffix_exact ? "yes" : "no");
        CHECK(run.initialized && run.processed);
        CHECK(run.counters.capture_relocks == 1U);
        CHECK(exact);
    }
}

void test_large_75_short_capture_relock()
{
    const BodyMode mode{DataRate::bps75, BodyInterleave::short_block};
    const auto payload = make_payload(32U);
    const auto burst = render_burst(mode, payload);
    const auto cut_at = modem::m110a::body_preamble_symbols(mode.interleave) * 20U + 48000U;
    constexpr std::uint32_t cut = 4800U;
    CHECK(cut_at + cut < burst.size());
    if (cut_at + cut >= burst.size())
    {
        return;
    }
    std::vector<float> raw(lead_in_samples, 0.0F);
    raw.insert(raw.end(), burst.begin(), burst.begin() + static_cast<std::ptrdiff_t>(cut_at));
    raw.insert(raw.end(), burst.begin() + static_cast<std::ptrdiff_t>(cut_at + cut), burst.end());
    raw.insert(raw.end(), quiet_line_samples, 0.0F);
    RecordingSink sink{};
    const auto run = stream_feed_with_capture_gap(receiver_settings[0], raw, lead_in_samples + cut_at, cut, sink);
    const bool exact = sink.bursts.size() == 1U && std::ranges::equal(sink.bursts[0].payload, payload);
    std::fprintf(stderr, "  75S 100 ms exact report: relock=%u completed=%u exact=%s\n", run.counters.capture_relocks, run.counters.capture_messages_completed, exact ? "yes" : "no");
    CHECK(run.initialized && run.processed);
    CHECK(run.counters.capture_relocks == 1U);
    CHECK(run.counters.capture_messages_completed == 1U);
    CHECK(exact);
#if M110_BODY_RECEIVER_CIR_ENGINE
    const std::array<std::size_t, 3U> candidate_frames{480U, 1600U, cut};
    const auto phase = modem::m110a::decode_serial_burst_gap_candidates(raw, lead_in_samples + cut_at, candidate_frames);
    CHECK(phase);
    if (phase)
    {
        CHECK(phase.value().phase_resolved);
        CHECK(phase.value().inserted_samples == cut);
        const auto replay = modem::m110a::replay_serial_capture_gap(raw, lead_in_samples + cut_at, static_cast<std::uint32_t>(phase.value().inserted_samples));
        CHECK(replay);
        if (replay)
        {
            CHECK(replay.value().mode.data_rate == DataRate::bps75);
            CHECK(replay.value().eom_found);
            CHECK(std::ranges::equal(replay.value().payload, payload));
        }
    }
#endif
}

void test_large_75_long_capture_relock()
{
    const BodyMode mode{DataRate::bps75, BodyInterleave::long_block};
    const auto payload = make_payload(8U);
    const auto burst = render_burst(mode, payload);
    const auto cut_at = modem::m110a::body_preamble_symbols(mode.interleave) * 20U + 48000U;
    constexpr std::uint32_t cut = 4800U;
    CHECK(cut_at + cut < burst.size());
    if (cut_at + cut >= burst.size())
    {
        return;
    }
    std::vector<float> raw(lead_in_samples, 0.0F);
    raw.insert(raw.end(), burst.begin(), burst.begin() + static_cast<std::ptrdiff_t>(cut_at));
    raw.insert(raw.end(), burst.begin() + static_cast<std::ptrdiff_t>(cut_at + cut), burst.end());
    raw.insert(raw.end(), quiet_line_samples, 0.0F);
    RecordingSink sink{};
    const auto run = stream_feed_with_capture_gap(receiver_settings[0], raw, lead_in_samples + cut_at, cut, sink);
    const bool exact = sink.bursts.size() == 1U && std::ranges::equal(sink.bursts[0].payload, payload);
    std::fprintf(stderr, "  75L 100 ms exact report: relock=%u completed=%u exact=%s\n", run.counters.capture_relocks, run.counters.capture_messages_completed, exact ? "yes" : "no");
    CHECK(run.initialized && run.processed);
    CHECK(run.counters.capture_relocks == 1U);
    CHECK(run.counters.capture_messages_completed == 1U);
    CHECK(exact);
}

void test_capture_relock_inferred_matrix(bool minimum_report)
{
    std::size_t unresolved{};
    constexpr std::array modes{
        BodyMode{DataRate::bps2400, BodyInterleave::long_block},
        BodyMode{DataRate::bps1200, BodyInterleave::long_block},
        BodyMode{DataRate::bps600, BodyInterleave::long_block},
        BodyMode{DataRate::bps150, BodyInterleave::long_block},
    };
    constexpr std::array cut_samples{144U, 288U, 480U, 960U, 1920U, 2880U, 4800U};
    const auto payload = make_payload(32U);
    for (const auto mode : modes)
    {
        const auto burst = render_burst(mode, payload);
        const auto cut_at = modem::m110a::body_preamble_symbols(mode.interleave) * 20U + 48000U;
        CHECK(cut_at + cut_samples.back() < burst.size());
        for (const auto cut : cut_samples)
        {
            std::vector<float> raw(lead_in_samples, 0.0F);
            raw.insert(raw.end(), burst.begin(), burst.begin() + static_cast<std::ptrdiff_t>(cut_at));
            raw.insert(raw.end(), burst.begin() + static_cast<std::ptrdiff_t>(cut_at + cut), burst.end());
            raw.insert(raw.end(), quiet_line_samples, 0.0F);
            const auto estimate = minimum_report ? std::min(cut, 480U) : std::max(1U, cut / 2U);
            RecordingSink sink{};
            const auto run = stream_feed_with_capture_gap(receiver_settings[0], raw, lead_in_samples + cut_at, estimate, sink);
            const auto exact = sink.bursts.size() == 1U && std::ranges::equal(sink.bursts[0].payload, payload);
            std::fprintf(stderr, "  inferred %uL cut=%u estimate=%u: relock=%u fail=%u exact=%s bytes=%zu\n", static_cast<unsigned>(mode.data_rate), cut, estimate, run.counters.capture_relocks,
                         run.counters.capture_relock_failures, exact ? "yes" : "no", sink.bursts.empty() ? 0U : sink.bursts[0].payload.size());
            CHECK(run.initialized && run.processed);
            CHECK(run.counters.capture_gaps == 1U);
            if (!minimum_report)
            {
                CHECK(run.counters.capture_messages_completed == 1U);
                CHECK(exact);
            }
            else if (!exact)
            {
                ++unresolved;
            }
        }
    }
    if (minimum_report)
    {
        std::fprintf(stderr, "  minimum-report matrix: %zu unresolved or wrong payloads\n", unresolved);
        CHECK(unresolved == 0U);
    }
}

void test_capture_notice_without_time_step()
{
    const BodyMode mode{DataRate::bps600, BodyInterleave::long_block};
    const auto payload = make_payload(1024U);
    const auto burst = render_burst(mode, payload);
    const auto notice_at = modem::m110a::body_preamble_symbols(mode.interleave) * 20U + 48000U;
    CHECK(notice_at < burst.size());
    if (notice_at >= burst.size())
    {
        return;
    }
    std::vector<float> clean(lead_in_samples, 0.0F);
    clean.insert(clean.end(), burst.begin(), burst.end());
    clean.insert(clean.end(), quiet_line_samples, 0.0F);

    RecordingSink control_sink{};
    RecordingSink noticed_sink{};
    const auto control = stream_feed(receiver_settings[0], clean, control_sink, nullptr);
    const auto noticed = stream_feed_with_capture_gap(receiver_settings[0], clean, lead_in_samples + notice_at, 480U, noticed_sink);
    const bool control_exact = control_sink.bursts.size() == 1U && std::ranges::equal(control_sink.bursts[0].payload, payload);
    const bool noticed_exact = noticed_sink.bursts.size() == 1U && std::ranges::equal(noticed_sink.bursts[0].payload, payload);
    std::fprintf(stderr, "  false capture notice: control=%s noticed=%s shift=%d relocks=%u failures=%u bytes=%zu\n", control_exact ? "exact" : "lost", noticed_exact ? "exact" : "lost",
                 noticed.counters.last_capture_relock_half_symbols, noticed.counters.capture_relocks, noticed.counters.capture_relock_failures,
                 noticed_sink.bursts.empty() ? 0U : noticed_sink.bursts[0].payload.size());
    CHECK(control.initialized && control.processed && control_exact);
    CHECK(noticed.initialized && noticed.processed);
    CHECK(noticed.counters.capture_gaps == 1U);
    CHECK(noticed.counters.capture_relocks == 1U);
    CHECK(noticed.counters.last_capture_relock_half_symbols == 0);
    CHECK(noticed_exact);

    constexpr std::size_t cut = 240U;
    std::vector<float> shortened(lead_in_samples, 0.0F);
    shortened.insert(shortened.end(), burst.begin(), burst.begin() + static_cast<std::ptrdiff_t>(notice_at));
    shortened.insert(shortened.end(), burst.begin() + static_cast<std::ptrdiff_t>(notice_at + cut), burst.end());
    shortened.insert(shortened.end(), quiet_line_samples, 0.0F);
    RecordingSink overreported_sink{};
    const auto overreported = stream_feed_with_capture_gap(receiver_settings[0], shortened, lead_in_samples + notice_at, 480U, overreported_sink);
    const bool overreported_exact = overreported_sink.bursts.size() == 1U && std::ranges::equal(overreported_sink.bursts[0].payload, payload);
    std::fprintf(stderr, "  overreported capture cut: exact=%s shift=%d relocks=%u failures=%u bytes=%zu\n", overreported_exact ? "yes" : "no", overreported.counters.last_capture_relock_half_symbols,
                 overreported.counters.capture_relocks, overreported.counters.capture_relock_failures, overreported_sink.bursts.empty() ? 0U : overreported_sink.bursts[0].payload.size());
    CHECK(overreported.initialized && overreported.processed);
    CHECK(overreported.counters.capture_gaps == 1U);
    CHECK(overreported.counters.capture_relocks == 1U);
    CHECK(overreported.counters.last_capture_relock_half_symbols > 0);
    CHECK(overreported.counters.last_capture_relock_half_symbols < 48);
    CHECK(overreported_exact);

    // A device-position jump is a firm floor even when the QPC estimate is
    // larger. The receiver must not consider a zero-step probe alias.
    constexpr std::size_t firm_cut = 480U;
    std::vector<float> firm(lead_in_samples, 0.0F);
    firm.insert(firm.end(), burst.begin(), burst.begin() + static_cast<std::ptrdiff_t>(notice_at));
    firm.insert(firm.end(), burst.begin() + static_cast<std::ptrdiff_t>(notice_at + firm_cut), burst.end());
    firm.insert(firm.end(), quiet_line_samples, 0.0F);
    RecordingSink firm_sink{};
    const auto firm_run = stream_feed_with_capture_gap(receiver_settings[0], firm, lead_in_samples + notice_at, 960U, firm_sink, 4096U, 480U);
    const bool firm_exact = firm_sink.bursts.size() == 1U && std::ranges::equal(firm_sink.bursts[0].payload, payload);
    std::fprintf(stderr, "  firm 480-frame bound: exact=%s shift=%d relocks=%u failures=%u\n", firm_exact ? "yes" : "no", firm_run.counters.last_capture_relock_half_symbols,
                 firm_run.counters.capture_relocks, firm_run.counters.capture_relock_failures);
    CHECK(firm_run.initialized && firm_run.processed);
    CHECK(firm_run.counters.capture_relocks == 1U);
    CHECK(firm_run.counters.last_capture_relock_half_symbols >= 48);
    CHECK(firm_exact);
}

void test_recorded_capture(const char* wav_path, const char* reference_path, std::size_t frame_limit, std::size_t gap_frame, std::uint32_t estimated_gap_frames, std::size_t second_gap_frame = 0U,
                           std::uint32_t second_estimate_frames = 0U)
{
    std::ifstream wav{wav_path, std::ios::binary};
    std::array<std::uint8_t, 44U> header{};
    wav.read(reinterpret_cast<char*>(header.data()), header.size());
    const auto little16 = [&](std::size_t offset) { return static_cast<std::uint16_t>(header[offset] | (header[offset + 1U] << 8U)); };
    const auto little32 = [&](std::size_t offset) { return static_cast<std::uint32_t>(header[offset] | (header[offset + 1U] << 8U) | (header[offset + 2U] << 16U) | (header[offset + 3U] << 24U)); };
    const bool valid_wav = wav && std::memcmp(header.data(), "RIFF", 4U) == 0 && std::memcmp(header.data() + 8U, "WAVEfmt ", 8U) == 0 && std::memcmp(header.data() + 36U, "data", 4U) == 0 &&
                           little16(20U) == 1U && little16(22U) == 1U && little32(24U) == 48000U && little16(34U) == 24U;
    CHECK(valid_wav);
    if (!valid_wav || frame_limit == 0U || gap_frame >= frame_limit)
    {
        return;
    }
    const auto frames = std::min<std::size_t>(frame_limit, little32(40U) / 3U);
    std::vector<float> feed{};
    feed.reserve(frames);
    for (std::size_t frame = 0U; frame < frames; ++frame)
    {
        std::array<std::uint8_t, 3U> bytes{};
        wav.read(reinterpret_cast<char*>(bytes.data()), bytes.size());
        if (!wav)
        {
            break;
        }
        std::int32_t sample = static_cast<std::int32_t>(bytes[0] | (bytes[1] << 8U) | (bytes[2] << 16U));
        if ((sample & 0x800000) != 0)
        {
            sample |= ~0xFFFFFF;
        }
        feed.push_back(static_cast<float>(sample) / 8388608.0F);
    }
    CHECK(feed.size() == frames);
    std::ifstream reference{reference_path, std::ios::binary};
    std::vector<std::uint8_t> expected{std::istreambuf_iterator<char>{reference}, std::istreambuf_iterator<char>{}};
    CHECK(!expected.empty());
    if (expected.empty() || gap_frame % audio_block_samples != 0U)
    {
        return;
    }
    RecordingSink sink{};
    ReceiverStorage storage{};
    auto stream = std::make_unique<BodyReceiveStream>();
    auto config = make_config(receiver_settings[0]);
    config.maximum_payload_octets = 30000U;
    FeedRun run{};
    run.initialized = stream->initialize(config, storage.workspace()).is_ok();
    run.processed = run.initialized;
    for (std::size_t offset = 0U; run.processed && offset < feed.size(); offset += audio_block_samples)
    {
        if (offset == gap_frame)
        {
            stream->notify_capture_gap(estimated_gap_frames);
        }
        if (second_gap_frame != 0U && offset == second_gap_frame)
        {
            stream->notify_capture_gap(second_estimate_frames);
        }
        run.processed = stream->process_audio_block(std::span<const float>{feed}.subspan(offset, std::min(audio_block_samples, feed.size() - offset)), sink).is_ok();
    }
    run.counters = stream->counters();
    const auto actual = sink.bursts.empty() ? std::span<const std::uint8_t>{} : std::span<const std::uint8_t>{sink.bursts[0].payload};
    const auto prefix = std::min(actual.size(), expected.size());
    const bool prefix_exact = std::equal(actual.begin(), actual.begin() + static_cast<std::ptrdiff_t>(prefix), expected.begin());
    std::fprintf(stderr, "recorded capture frames=%zu gap=%zu estimate=%u bursts=%zu bytes=%zu prefix=%s relock=%u fail=%u\n", feed.size(), gap_frame, estimated_gap_frames, sink.bursts.size(),
                 actual.size(), prefix_exact ? "exact" : "wrong", run.counters.capture_relocks, run.counters.capture_relock_failures);
    CHECK(run.initialized && run.processed);
    CHECK(run.counters.capture_gaps == (second_gap_frame == 0U ? 1U : 2U));
    CHECK(run.counters.capture_relocks >= 1U);
    CHECK(run.counters.capture_relocks <= (second_gap_frame == 0U ? 1U : 2U));
    if (second_gap_frame != 0U)
    {
        CHECK(actual.size() > 5760U); // enough decoded bytes to cross the first affected block
    }
    CHECK(prefix_exact);
}

void test_capture_step_across_block_boundary()
{
    const BodyMode mode{DataRate::bps600, BodyInterleave::long_block};
    const auto payload = make_payload(1024U);
    const auto burst = render_burst(mode, payload);
    const auto cut_at = modem::m110a::body_preamble_symbols(mode.interleave) * 20U + 235U * 48U * 20U;
    CHECK(cut_at + 480U < burst.size());
    if (cut_at + 480U >= burst.size())
    {
        return;
    }
    std::vector<float> raw(lead_in_samples, 0.0F);
    raw.insert(raw.end(), burst.begin(), burst.begin() + static_cast<std::ptrdiff_t>(cut_at));
    raw.insert(raw.end(), burst.begin() + static_cast<std::ptrdiff_t>(cut_at + 480U), burst.end());
    raw.insert(raw.end(), quiet_line_samples, 0.0F);
    RecordingSink sink{};
    const auto run = stream_feed_with_capture_gap(receiver_settings[0], raw, lead_in_samples + cut_at, 480U, sink);
    const auto exact = sink.bursts.size() == 1U && std::ranges::equal(sink.bursts[0].payload, payload);
    std::fprintf(stderr, "  block-boundary capture step: relock=%u completed=%u exact=%s bytes=%zu\n", run.counters.capture_relocks, run.counters.capture_messages_completed, exact ? "yes" : "no",
                 sink.bursts.empty() ? 0U : sink.bursts[0].payload.size());
    CHECK(run.initialized && run.processed);
    CHECK(run.counters.capture_relocks == 1U);
    CHECK(run.counters.capture_messages_completed == 1U);
    CHECK(exact);
}

void test_two_capture_steps_in_one_long_block(std::size_t separation_samples, std::uint32_t expected_relocks)
{
    const BodyMode mode{DataRate::bps600, BodyInterleave::long_block};
    const auto payload = make_payload(320U);
    const auto burst = render_burst(mode, payload);
    CHECK(!burst.empty());
    if (burst.empty())
    {
        return;
    }
    const auto preamble = modem::m110a::body_preamble_symbols(mode.interleave) * 20U;
    const auto first_cut = preamble + 48000U;
    const auto second_cut = first_cut + separation_samples;
    constexpr std::size_t cut = 480U;
    std::vector<float> raw(lead_in_samples, 0.0F);
    raw.insert(raw.end(), burst.begin(), burst.begin() + static_cast<std::ptrdiff_t>(first_cut));
    raw.insert(raw.end(), burst.begin() + static_cast<std::ptrdiff_t>(first_cut + cut), burst.begin() + static_cast<std::ptrdiff_t>(second_cut));
    raw.insert(raw.end(), burst.begin() + static_cast<std::ptrdiff_t>(second_cut + cut), burst.end());
    raw.insert(raw.end(), quiet_line_samples, 0.0F);

    ReceiverStorage storage{};
    auto stream = std::make_unique<BodyReceiveStream>();
    RecordingSink sink{};
    CHECK(stream->initialize(make_config(receiver_settings[0]), storage.workspace()).is_ok());
    bool processed = true;
    for (std::size_t offset = 0U; processed && offset < raw.size(); offset += audio_block_samples)
    {
        if (offset == lead_in_samples + first_cut || offset == lead_in_samples + second_cut - cut)
        {
            stream->notify_capture_gap(cut);
        }
        const auto block = std::span<const float>{raw}.subspan(offset, std::min(audio_block_samples, raw.size() - offset));
        processed = stream->process_audio_block(block, sink).is_ok();
    }
    CHECK(processed);
    CHECK(stream->counters().capture_gaps == 2U);
    CHECK(stream->counters().capture_relocks == expected_relocks);
    const auto exact = sink.bursts.size() == 1U && std::ranges::equal(sink.bursts[0].payload, payload);
    CHECK(exact);
    std::fprintf(stderr, "  two capture steps separated=%zu: relocks=%u failures=%u exact=%s\n", separation_samples, stream->counters().capture_relocks, stream->counters().capture_relock_failures,
                 exact ? "yes" : "no");
}

void test_two_underreported_gap_candidates([[maybe_unused]] std::size_t payload_octets = 54U, [[maybe_unused]] std::size_t separation_samples = 48000U, [[maybe_unused]] bool plain_decode = false,
                                           [[maybe_unused]] bool staged_decode = false)
{
#if M110_BODY_RECEIVER_CIR_ENGINE
    const BodyMode mode{DataRate::bps600, BodyInterleave::long_block};
    const auto payload = make_payload(payload_octets);
    const auto burst = render_burst(mode, payload);
    const auto first_cut = modem::m110a::body_preamble_symbols(mode.interleave) * 20U + 48000U;
    const auto second_cut = first_cut + separation_samples;
    constexpr std::size_t removed = 4800U;
    CHECK(second_cut + removed < burst.size());
    if (second_cut + removed >= burst.size())
    {
        return;
    }
    std::vector<float> raw(lead_in_samples, 0.0F);
    raw.insert(raw.end(), burst.begin(), burst.begin() + static_cast<std::ptrdiff_t>(first_cut));
    raw.insert(raw.end(), burst.begin() + static_cast<std::ptrdiff_t>(first_cut + removed), burst.begin() + static_cast<std::ptrdiff_t>(second_cut));
    raw.insert(raw.end(), burst.begin() + static_cast<std::ptrdiff_t>(second_cut + removed), burst.end());
    raw.insert(raw.end(), quiet_line_samples, 0.0F);

    const std::array<std::size_t, 3U> fill_candidates{480U, 1600U, removed};
    const std::array<modem::m110a::SerialGapCandidateSet, 2U> gaps{{
        {lead_in_samples + first_cut, fill_candidates},
        {lead_in_samples + second_cut - removed, fill_candidates},
    }};
    modem::m110a::SerialBurstDecodeOptions options{};
    if (plain_decode)
    {
        options.data_aided_reanchor = false;
        options.geometry_race = false;
        options.sequence_detector = false;
    }
    const auto repaired = staged_decode ? modem::m110a::decode_serial_burst_gap_candidate_sets_staged(raw, gaps, options) : modem::m110a::decode_serial_burst_gap_candidate_sets(raw, gaps, options);
    CHECK(repaired);
    if (repaired)
    {
        CHECK(repaired.value().phase_resolved);
        CHECK(repaired.value().inserted_samples.size() == 2U);
        CHECK(repaired.value().inserted_samples[0] == removed);
        CHECK(repaired.value().inserted_samples[1] == removed);
        CHECK(std::ranges::equal(repaired.value().decode.payload, payload));
        const std::array<modem::m110a::SerialCaptureGapFill, 2U> replay_gaps{{
            {gaps[0].cut_sample_offset, static_cast<std::uint32_t>(repaired.value().inserted_samples[0])},
            {gaps[1].cut_sample_offset, static_cast<std::uint32_t>(repaired.value().inserted_samples[1])},
        }};
        const auto replay = modem::m110a::replay_serial_capture_gaps(raw, replay_gaps);
        CHECK(replay);
        if (replay)
        {
            CHECK(replay.value().eom_found);
            CHECK(std::ranges::equal(replay.value().payload, payload));
        }
        std::fprintf(stderr, "  two 100 ms/10 ms candidates: chosen=%zu,%zu resolved=%d bytes=%zu probe=%.4f runner=%.4f eom=%zu runner_eom=%zu runner_bytes=%zu\n",
                     repaired.value().inserted_samples[0], repaired.value().inserted_samples[1], repaired.value().phase_resolved ? 1 : 0, repaired.value().decode.payload.size(),
                     static_cast<double>(repaired.value().decode.mean_probe_error), static_cast<double>(repaired.value().runner_up_probe_error), repaired.value().decode.eom_bit_errors,
                     repaired.value().runner_up_eom_bit_errors, repaired.value().runner_up_payload_octets);
    }
#endif
}

void test_two_75_short_capture_gaps()
{
#if M110_BODY_RECEIVER_CIR_ENGINE
    const BodyMode mode{DataRate::bps75, BodyInterleave::short_block};
    const auto payload = make_payload(32U);
    const auto burst = render_burst(mode, payload);
    const auto first_cut = modem::m110a::body_preamble_symbols(mode.interleave) * 20U + 48000U;
    const auto second_cut = first_cut + 96000U;
    constexpr std::size_t removed = 4800U;
    CHECK(second_cut + removed < burst.size());
    if (second_cut + removed >= burst.size())
    {
        return;
    }
    std::vector<float> raw(lead_in_samples, 0.0F);
    raw.insert(raw.end(), burst.begin(), burst.begin() + static_cast<std::ptrdiff_t>(first_cut));
    raw.insert(raw.end(), burst.begin() + static_cast<std::ptrdiff_t>(first_cut + removed), burst.begin() + static_cast<std::ptrdiff_t>(second_cut));
    raw.insert(raw.end(), burst.begin() + static_cast<std::ptrdiff_t>(second_cut + removed), burst.end());
    raw.insert(raw.end(), quiet_line_samples, 0.0F);
    const std::array<modem::m110a::SerialCaptureGapFill, 2U> fills{{
        {lead_in_samples + first_cut, static_cast<std::uint32_t>(removed)},
        {lead_in_samples + second_cut - removed, static_cast<std::uint32_t>(removed)},
    }};
    const auto replay = modem::m110a::replay_serial_capture_gaps(raw, fills);
    CHECK(replay);
    if (replay)
    {
        CHECK(replay.value().eom_found);
        CHECK(std::ranges::equal(replay.value().payload, payload));
    }
    const std::array<std::size_t, 3U> fill_candidates{480U, 1600U, removed};
    const std::array<modem::m110a::SerialGapCandidateSet, 2U> gaps{{
        {fills[0].cut_sample_offset, fill_candidates},
        {fills[1].cut_sample_offset, fill_candidates},
    }};
    const auto repaired = modem::m110a::replay_serial_capture_gap_candidate_sets(raw, gaps);
    CHECK(repaired);
    if (repaired)
    {
        CHECK(repaired.value().phase_resolved);
        CHECK(repaired.value().eom_hypotheses == 1U);
        CHECK(repaired.value().inserted_samples.size() == 2U);
        CHECK(repaired.value().inserted_samples[0] == removed);
        CHECK(repaired.value().inserted_samples[1] == removed);
        CHECK(std::ranges::equal(repaired.value().replay.payload, payload));
        std::fprintf(stderr, "  75S two 100 ms/10 ms streaming candidates: chosen=%zu,%zu EOM hypotheses=%zu exact=%s\n", repaired.value().inserted_samples[0], repaired.value().inserted_samples[1],
                     repaired.value().eom_hypotheses, std::ranges::equal(repaired.value().replay.payload, payload) ? "yes" : "no");
    }
#endif
}

// The tap cases run the default receiver and every optional setting together (which, with
// the CIR engine, also seeds the begin context's channel estimate).
constexpr std::array tap_settings{receiver_settings.front(), receiver_settings.back()};

// The tap's view of a feed whose bursts all decoded cleanly: every symbol exactly once in
// stream order, and per burst one begin (after its first body symbol arrived), each completed
// block in order, then one end at the EOM that counts those blocks.
bool tap_saw_clean_bursts(const RecordingTap& tap, BodyMode mode, std::size_t expected_bursts)
{
    bool consistent = tap.symbols > 0U && tap.symbols_contiguous && tap.out_of_order == 0U && tap.bursts.size() == expected_bursts;
    CHECK(tap.symbols > 0U && tap.symbols_contiguous);
    CHECK(tap.out_of_order == 0U);
    CHECK(tap.bursts.size() == expected_bursts);

    for (const auto& burst : tap.bursts)
    {
        bool blocks_in_order = !burst.blocks.empty();

        for (std::size_t index = 0U; index < burst.blocks.size(); ++index)
        {
            blocks_in_order = blocks_in_order && burst.blocks[index] == index;
        }

        const bool begun = burst.mode.data_rate == mode.data_rate && burst.mode.interleave == mode.interleave && burst.first_body_symbol <= burst.symbols_at_begin;
        const bool ended_at_eom = burst.ended && burst.end_reason == BodyReceiveFault::none && burst.end_eom_found && burst.end_blocks_completed == burst.blocks.size();
        CHECK(begun);
        CHECK(blocks_in_order);
        CHECK(ended_at_eom);
        consistent = consistent && begun && blocks_in_order && ended_at_eom;
    }

    return consistent;
}

// The tap observes and never steers: the same feed with and without a tap produces the same
// events, payload included, and the tap's record is consistent.
void test_burst_tap_observes_without_steering()
{
    for (const auto& burst_case : burst_cases)
    {
        const auto payload = make_payload(burst_case.payload_octets);
        const auto burst = render_burst(burst_case.mode, payload);
        const auto feed = make_feed(burst, QuietLine::noise_60_db_down);

        for (const auto& setting : tap_settings)
        {
            RecordingSink untapped{};
            const auto plain = stream_feed(setting, feed, untapped, nullptr);
            RecordingSink tapped{};
            RecordingTap tap{};
            const auto observed = stream_feed(setting, feed, tapped, &tap);
            const bool same_events = plain.processed && observed.processed && !tapped.events.empty() && tapped.events == untapped.events;
            CHECK(same_events);
            CHECK(tapped.bursts.size() == bursts_per_feed);
            CHECK(observed.counters.bursts_completed == plain.counters.bursts_completed);

            if (!tap_saw_clean_bursts(tap, burst_case.mode, bursts_per_feed) || !same_events)
            {
                std::fprintf(stderr, "  receive_stream tap: %s, setting %s: %zu tap burst(s), %zu out of order, events %s\n", burst_case.name, setting.name, tap.bursts.size(), tap.out_of_order,
                             same_events ? "identical" : "DIFFER");
            }
        }
    }
}

// A burst whose DCD event the sink rejects never reaches the body, but the tap already heard
// its begin. Exactly one end (data_overflow, no EOM, no blocks) must follow it, and the
// rejected burst must not stop the receiver offering the next one.
void test_burst_tap_pairs_rejected_dcd()
{
    for (const auto& burst_case : burst_cases)
    {
        const auto payload = make_payload(burst_case.payload_octets);
        const auto burst = render_burst(burst_case.mode, payload);
        const auto feed = make_feed(burst, QuietLine::noise_60_db_down);

        DcdRejectingSink sink{};
        RecordingTap tap{};
        const auto run = stream_feed(receiver_settings.front(), feed, sink, &tap);
        CHECK(run.processed);
        CHECK(sink.rejected >= bursts_per_feed);
        CHECK(tap.bursts.size() == sink.rejected);
        CHECK(tap.out_of_order == 0U && tap.symbols_contiguous);
        CHECK(run.counters.data_overflows == sink.rejected);
        CHECK(sink.burst_events == 0U);
        bool paired = tap.bursts.size() == sink.rejected && tap.out_of_order == 0U;

        for (const auto& rejected : tap.bursts)
        {
            const bool overflow_end =
                rejected.ended && rejected.end_reason == BodyReceiveFault::data_overflow && !rejected.end_eom_found && rejected.end_blocks_completed == 0U && rejected.blocks.empty();
            CHECK(overflow_end);
            paired = paired && overflow_end;
        }

        if (!paired)
        {
            std::fprintf(stderr, "  receive_stream tap: %s with DCD rejected: %zu rejection(s), %zu tap burst(s), %zu out of order\n", burst_case.name, sink.rejected, tap.bursts.size(),
                         tap.out_of_order);
        }
    }
}

// -----------------------------------------------------------------------------
// Type-2 timing tracker on a long idle line
// -----------------------------------------------------------------------------
// A receiver left running sits in search for minutes between messages, and the type-2
// timing tracker's rate integrator must learn nothing there: on noise alone the
// closed-loop Gardner error is not zero-mean, and an integrator that ran through search
// walked to rates the next preamble could not pull in from. (the live host enables the
// tracker; its live receiver, idle for five minutes or more, missed every 2400L burst
// that a freshly reset one decoded.) So in search the integrator is held at zero and the
// loop is the tracker-off loop; it tracks from the first preamble candidate until the
// clock has had time to be learned (the learning window, and the body begun), is then
// judged once (retired to zero if it found no clock offset worth carrying, else kept
// tracking for the rest of the burst), and each return to search re-arms it.
//
// The feed: five minutes of white Gaussian line noise at -57 dBFS (the bench capture
// floor), one 2400L burst at -17.5 dBFS RMS (the bench canary level) whose transmit clock
// runs 1000 ppm fast, then one second of line, generated block by block. With the
// integrator running through search, nine noise seeds left it at +0.06 to +0.16 samples
// per symbol when the burst arrived, and every one lost the burst (DCD with no data, or
// no DCD). The tracker-off loop does not hold 1000 ppm across a long-interleave burst, so
// the exact decode also shows the tracker still pulls in after the hold. The control is
// the same burst after half a second of the same line. Under the timing_track setting
// and all settings together (the CW canceller with it, as the product runs), the receiver
// must decode the one burst exactly, keep the integrator at exactly zero in every block
// it entered in search, run it while the burst is tracked, keep it (not retire it) for a
// body whose clock is 1000 ppm off, moving it no faster than the gain allows, and hold it
// at zero again once the burst is released.
// The same burst with the short interleaver, whose preamble is shorter than the learning
// window, must decode exactly too; and the rate must come out bit for bit the same at
// every common sample however the audio is chunked, since the gate runs at stride
// boundaries only.

using ::modem::common::as_real;
using ::modem::m110a::BodyAudioStreamFrontend;
using ::modem::m110a::BodyFrontendSymbol;
using ::modem::m110a::BodyReceiveState;
using ::modem::m110a::TimingRateMode;
using ::modem_test::apply_clock_error;

constexpr std::size_t long_idle_samples = 300UZ * body_audio_sample_rate_hz; // five minutes
constexpr std::size_t short_lead_samples = body_audio_sample_rate_hz / 2U;
constexpr float idle_floor_dbfs = -57.0F;
constexpr float idle_burst_rms_dbfs = -17.5F;
constexpr float idle_clock_error_ppm = 1000.0F;
constexpr std::size_t clock_error_span_samples = 240U;
constexpr BodyMode idle_burst_mode{DataRate::bps2400, BodyInterleave::long_block};
constexpr std::size_t idle_payload_octets = 512U;         // the bench canary's length
constexpr std::size_t short_burst_payload_octets = 2048U; // a 2400S body long enough for the learning window to end in
// 1000 ppm at 20 samples per symbol is a rate of 0.02 samples per symbol; tracking it
// must move the integrator past half of that.
constexpr float tracked_rate_floor = 0.01F;

float amplitude_from_dbfs(float dbfs) noexcept
{
    return std::pow(10.0F, dbfs / 20.0F);
}

// The rendered burst through the transmit clock error, at the canary's RMS level.
std::vector<float> render_idle_test_burst(std::span<const std::uint8_t> payload, BodyMode mode = idle_burst_mode, float clock_error_ppm = idle_clock_error_ppm)
{
    const auto rendered = render_burst(mode, payload);

    if (rendered.size() < 2U)
    {
        return {};
    }

    // Real audio travels as IQ samples with a zero imaginary part and comes back real. The
    // resampler is streamed in short spans, as its contract asks (drop what it consumed,
    // keep the last sample, carry the phase): its position is a float, and in one long
    // call a 1000 ppm step rounds back to exactly one sample once the position passes
    // about 32768.
    std::vector<IQSample> sent(rendered.size());
    std::ranges::transform(rendered, sent.begin(), [](float sample) { return IQSample{sample, 0.0F}; });
    std::vector<IQSample> clocked;
    std::array<IQSample, clock_error_span_samples> written{};
    float input_phase = 0.0F;

    for (std::size_t start = 0U; start + 1U < sent.size();)
    {
        const auto input = std::span{sent}.subspan(start, std::min(clock_error_span_samples, sent.size() - start));
        const auto progress = apply_clock_error(input, clock_error_ppm, written, input_phase);

        if (!progress || progress.value().input_samples_consumed == 0U)
        {
            return {};
        }

        const auto produced = std::span{written}.first(progress.value().output_samples_written);
        clocked.insert(clocked.end(), produced.begin(), produced.end());
        start += progress.value().input_samples_consumed;
    }

    std::vector<float> burst(clocked.size());
    std::ranges::transform(clocked, burst.begin(), [](IQSample sample) { return sample.real(); });
    const float gain = amplitude_from_dbfs(idle_burst_rms_dbfs) / root_mean_square(burst);
    std::ranges::transform(burst, burst.begin(), [gain](float sample) { return gain * sample; });
    return burst;
}

// How one idle-line feed went, with the integrator observed after every block.
struct IdleLineRun
{
    bool initialized{};
    bool processed{};
    std::size_t search_blocks{};
    std::size_t carried_blocks{}; // blocks entered inside a burst (DCD) with the integrator tracking
    std::size_t retired_blocks{}; // blocks entered inside a burst with the integrator held
    float largest_search_rate{};
    float largest_tracked_rate{};
    bool carried_rate_bounded{true};
    bool tracked_after_retire{}; // a tracking block inside the burst after a retired one: the judgement is once
    bool searching_at_end{};
    float rate_at_end{};
    std::vector<std::pair<std::size_t, float>> rate_by_sample{}; // (samples fed, rate) after every block
};

// Streams lead_samples of line, the burst, then one second of line, with the line noise
// throughout, through a fresh receiver, in blocks of block_samples. A block entered in
// search runs the front end with the integrator held, so its rate after that block must
// be exactly zero; a block entered and left inside the burst with the integrator tracking
// may move its rate by at most the gain per symbol.
// The judgement ramp shortened so a burst of a few seconds reaches it (the defaults
// run from 20 to 40 s, for the long messages): the mean from 1 s, judged at 3, 4 and
// 5 s after the first candidate.
struct ShortJudgeWindows
{
    std::size_t mean_from_symbols{2400U};
    std::size_t early_judge_symbols{7200U};
    std::size_t judge_interval_symbols{2400U};
    std::size_t learning_symbols{12000U};
};

IdleLineRun stream_idle_line(const ReceiverSetting& setting, std::size_t lead_samples, std::span<const float> burst, BodyReceiveEventSink& sink, std::size_t block_samples = audio_block_samples,
                             std::optional<ShortJudgeWindows> windows = std::nullopt)
{
    ReceiverStorage storage{};
    auto stream = std::make_unique<BodyReceiveStream>();
    IdleLineRun run{};
    auto config = make_config(setting);

    if (windows)
    {
        config.timing_track_mean_from_symbols = windows->mean_from_symbols;
        config.timing_track_early_judge_symbols = windows->early_judge_symbols;
        config.timing_track_judge_interval_symbols = windows->judge_interval_symbols;
        config.timing_track_learning_symbols = windows->learning_symbols;
    }

    run.initialized = stream->initialize(config, storage.workspace()).is_ok();
    run.processed = run.initialized;
    const float sigma = amplitude_from_dbfs(idle_floor_dbfs);
    DeterministicRng rng{quiet_noise_seed};
    const std::size_t total = lead_samples + burst.size() + quiet_line_samples;
    std::vector<float> block(block_samples);
    // A block of N samples produces at most N / 20 + 2 symbols, each moving a tracking
    // integrator by at most the gain (a normalized error is at most 1).
    const float carried_bound = as_real(block_samples / 20U + 2U) * config.timing_track_integral_gain;

    for (std::size_t offset = 0U; run.processed && offset < total; offset += block_samples)
    {
        const std::size_t count = std::min(block_samples, total - offset);

        for (std::size_t index = 0U; index < count; ++index)
        {
            const std::size_t at = offset + index;
            const bool in_burst = at >= lead_samples && at - lead_samples < burst.size();
            block[index] = (in_burst ? burst[at - lead_samples] : 0.0F) + sigma * rng.gaussian();
        }

        const bool entered_in_search = stream->state() == BodyReceiveState::search;
        const bool entered_carried = stream->data_carrier_detected() && stream->frontend_timing_rate_mode() == TimingRateMode::tracking;
        const bool entered_retired = stream->data_carrier_detected() && stream->frontend_timing_rate_mode() == TimingRateMode::held;
        const float rate_before = stream->frontend_timing_rate();
        run.processed = stream->process_audio_block(SampleSpan{block}.first(count), sink).is_ok();
        const float rate = std::fabs(stream->frontend_timing_rate());

        if (entered_in_search)
        {
            ++run.search_blocks;
            run.largest_search_rate = std::max(run.largest_search_rate, rate);
        }
        else
        {
            run.largest_tracked_rate = std::max(run.largest_tracked_rate, rate);
        }

        if (entered_carried && stream->frontend_timing_rate_mode() == TimingRateMode::tracking)
        {
            ++run.carried_blocks;
            run.carried_rate_bounded = run.carried_rate_bounded && std::fabs(stream->frontend_timing_rate() - rate_before) <= carried_bound;
        }

        run.tracked_after_retire = run.tracked_after_retire || (entered_carried && run.retired_blocks > 0U);
        run.retired_blocks += entered_retired ? 1U : 0U;
        run.rate_by_sample.emplace_back(offset + count, stream->frontend_timing_rate());
    }

    run.searching_at_end = stream->state() == BodyReceiveState::search;
    run.rate_at_end = stream->frontend_timing_rate();
    return run;
}

void check_burst_after_idle_line(const ReceiverSetting& setting, std::size_t lead_samples, const char* lead_name, std::span<const float> burst, std::span<const std::uint8_t> payload)
{
    RecordingSink sink{};
    const auto run = stream_idle_line(setting, lead_samples, burst, sink);
    CHECK(run.initialized);
    CHECK(run.processed);
    const bool one_exact_burst =
        sink.bursts.size() == 1U && sink.bursts.front().released && sink.bursts.front().release_fault == BodyReceiveFault::none && std::ranges::equal(sink.bursts.front().payload, payload);
    CHECK(one_exact_burst);
    CHECK(sink.fault_events == 0U && sink.data_outside_burst == 0U);
    CHECK(run.search_blocks > 0U);
    const bool held_in_search = run.largest_search_rate == 0.0F;
    const bool tracked_the_clock = run.largest_tracked_rate > tracked_rate_floor;
    // A burst of seconds ends before the first judgement (20 s), so the integrator is
    // kept for the body and never retired; at 1000 ppm its rate (0.02 samples per symbol)
    // would pass the ramp anyway.
    const bool carried_through_body = run.carried_blocks > 0U && run.carried_rate_bounded && run.retired_blocks == 0U;
    const bool rearmed_after_release = run.searching_at_end && run.rate_at_end == 0.0F;
    CHECK(held_in_search);
    CHECK(tracked_the_clock);
    CHECK(carried_through_body);
    CHECK(rearmed_after_release);

    if (!one_exact_burst || !held_in_search || !tracked_the_clock || !carried_through_body || !rearmed_after_release)
    {
        std::fprintf(stderr,
                     "  receive_stream idle line: burst after %s, setting %s: %zu burst(s), largest rate %g in search, %g tracked, %zu carried blocks (bounded %d), %zu retired, %g at the end\n",
                     lead_name, setting.name, sink.bursts.size(), modem::common::widen<double>(run.largest_search_rate), modem::common::widen<double>(run.largest_tracked_rate), run.carried_blocks,
                     run.carried_rate_bounded ? 1 : 0, run.retired_blocks, modem::common::widen<double>(run.rate_at_end));
    }
}

// The rate after every sample both runs have reached: the number of such samples and
// whether the rates agree bit for bit at all of them.
std::pair<std::size_t, bool> rates_agree_where_aligned(const IdleLineRun& a, const IdleLineRun& b)
{
    std::size_t aligned{};
    bool agree = true;
    std::size_t j = 0U;

    for (const auto& [sample, rate] : a.rate_by_sample)
    {
        while (j < b.rate_by_sample.size() && b.rate_by_sample[j].first < sample)
        {
            ++j;
        }

        if (j < b.rate_by_sample.size() && b.rate_by_sample[j].first == sample)
        {
            ++aligned;
            agree = agree && b.rate_by_sample[j].second == rate;
        }
    }

    return {aligned, agree};
}

// The gate that learns and judges the rate runs at stride boundaries only, so the rate
// must be the same bit for bit at every sample two chunkings have in common, whether the
// audio arrives in whole strides, in pairs of them, or in blocks that straddle them (97
// samples: every 46560th sample is common with the 480-sample run), and so must the decode.
void check_timing_gate_chunk_invariant(const ReceiverSetting& setting, std::span<const float> burst, std::span<const std::uint8_t> payload)
{
    RecordingSink by_stride{};
    RecordingSink by_two{};
    RecordingSink straddling{};
    const auto stride_run = stream_idle_line(setting, short_lead_samples, burst, by_stride, 240U);
    const auto two_run = stream_idle_line(setting, short_lead_samples, burst, by_two, 480U);
    const auto straddling_run = stream_idle_line(setting, short_lead_samples, burst, straddling, 97U);
    const auto exact = [&](const RecordingSink& sink) { return sink.bursts.size() == 1U && std::ranges::equal(sink.bursts.front().payload, payload); };
    const bool all_exact = exact(by_stride) && exact(by_two) && exact(straddling);
    const bool all_carried = stride_run.carried_blocks > 0U && two_run.carried_blocks > 0U && straddling_run.carried_blocks > 0U;
    const auto [stride_aligned, stride_agree] = rates_agree_where_aligned(stride_run, two_run);
    const auto [straddle_aligned, straddle_agree] = rates_agree_where_aligned(straddling_run, two_run);
    const bool same_rates = stride_aligned >= 100U && stride_agree && straddle_aligned >= 2U && straddle_agree;
    CHECK(stride_run.processed && two_run.processed && straddling_run.processed);
    CHECK(all_exact);
    CHECK(all_carried);
    CHECK(same_rates);

    if (!all_exact || !all_carried || !same_rates)
    {
        std::fprintf(stderr,
                     "  receive_stream timing gate, setting %s: bursts %zu/%zu/%zu, carried blocks %zu/%zu/%zu, rates agree at %zu of %zu aligned samples (240 vs 480: %d) and %zu (97 vs 480: %d)\n",
                     setting.name, by_stride.bursts.size(), by_two.bursts.size(), straddling.bursts.size(), stride_run.carried_blocks, two_run.carried_blocks, straddling_run.carried_blocks,
                     stride_aligned, stride_run.rate_by_sample.size(), stride_agree ? 1 : 0, straddle_aligned, straddle_agree ? 1 : 0);
    }
}

// A burst whose clock is nominal, with the judgement windows shortened to fit it: the
// mean rate the integrator has learned by the judgement is below the retire threshold,
// so it is retired there, held at zero for the rest of the body (the type-1 loop, which
// keeps the decodes on slow fades) and never tracks again inside the burst, and the burst
// decodes exactly.
void check_burst_retires_integrator(const ReceiverSetting& setting, std::span<const float> burst, std::span<const std::uint8_t> payload)
{
    RecordingSink sink{};
    const auto run = stream_idle_line(setting, short_lead_samples, burst, sink, audio_block_samples, ShortJudgeWindows{});
    const bool one_exact_burst =
        sink.bursts.size() == 1U && sink.bursts.front().released && sink.bursts.front().release_fault == BodyReceiveFault::none && std::ranges::equal(sink.bursts.front().payload, payload);
    const bool tracked = run.largest_tracked_rate > 0.0F;
    const bool retired = run.retired_blocks > 0U && !run.tracked_after_retire;
    CHECK(run.processed);
    CHECK(one_exact_burst);
    CHECK(tracked);
    CHECK(retired);

    if (!one_exact_burst || !tracked || !retired)
    {
        std::fprintf(stderr, "  receive_stream retire, setting %s: %zu burst(s), largest tracked rate %g, %zu retired blocks, tracked after the retire %d\n", setting.name, sink.bursts.size(),
                     modem::common::widen<double>(run.largest_tracked_rate), run.retired_blocks, run.tracked_after_retire ? 1 : 0);
    }
}

// With the tracker off the gate still runs the front end's modes, but the integrator has
// no gain: the rate must read exactly zero in every block, burst and all.
void check_tracker_off_rate_stays_zero(const ReceiverSetting& setting, std::span<const float> burst)
{
    RecordingSink sink{};
    const auto run = stream_idle_line(setting, short_lead_samples, burst, sink);
    const bool always_zero = run.largest_search_rate == 0.0F && run.largest_tracked_rate == 0.0F && run.rate_at_end == 0.0F;
    CHECK(run.processed);
    CHECK(!setting.timing_track);
    CHECK(always_zero);

    if (!always_zero)
    {
        std::fprintf(stderr, "  receive_stream tracker off, setting %s: largest rate %g in search, %g otherwise, %g at the end\n", setting.name, modem::common::widen<double>(run.largest_search_rate),
                     modem::common::widen<double>(run.largest_tracked_rate), modem::common::widen<double>(run.rate_at_end));
    }
}

// The settings that enable the tracker: timing_track and all together.
constexpr std::array idle_line_settings{receiver_settings[1], receiver_settings.back()};

void test_timing_tracker_after_long_idle_line()
{
    CHECK(idle_line_settings.front().timing_track && idle_line_settings.back().timing_track);
    const auto payload = make_payload(idle_payload_octets);
    const auto burst = render_idle_test_burst(payload);
    CHECK(!burst.empty());
    // A burst with the short interleaver: its 0.6 s preamble is shorter than the learning
    // window, so the integrator tracks about four seconds into the body before it is
    // judged; 2048 bytes give it a body (6.8 s) long enough for that. It must decode
    // exactly at 1000 ppm too.
    const auto short_payload = make_payload(short_burst_payload_octets);
    const auto short_burst = render_idle_test_burst(short_payload, BodyMode{DataRate::bps2400, BodyInterleave::short_block});
    CHECK(!short_burst.empty());

    for (const auto& setting : idle_line_settings)
    {
        check_burst_after_idle_line(setting, short_lead_samples, "0.5 s of line", burst, payload);
        check_burst_after_idle_line(setting, long_idle_samples, "300 s of line", burst, payload);
        check_burst_after_idle_line(setting, short_lead_samples, "0.5 s of line (2400S)", short_burst, short_payload);
    }

    check_timing_gate_chunk_invariant(idle_line_settings.front(), short_burst, short_payload);
    check_tracker_off_rate_stays_zero(receiver_settings.front(), burst);

    // The same 2400L burst with its clock nominal: retired at the judgement.
    const auto nominal_burst = render_idle_test_burst(payload, idle_burst_mode, 0.0F);
    CHECK(!nominal_burst.empty());

    for (const auto& setting : idle_line_settings)
    {
        check_burst_retires_integrator(setting, nominal_burst, payload);
    }
}

// The same hold on the front end alone. Three front ends get the same -57 dBFS line in
// 5 ms blocks: one with the tracker configured, one without, and one frozen at a given
// rate (the bench's oracle). Held (its state after initialize), the tracker's front end
// must keep the rate at exactly zero and produce symbols bit-identical to the tracker-off
// front end's. Tracking, the integrator starts from zero (one block of N symbols moves it
// at most N times the integral gain, since a normalized Gardner error is at most 1 in
// magnitude) and noise alone then walks it. Frozen, it stands exactly where it was, and
// the oracle exactly where it was put. Holding zeroes it at once and keeps it there;
// reset() holds it as well, and the configured tracker survives reset(), so tracking
// again moves it again.
void test_frontend_timing_rate_hold()
{
    constexpr std::size_t phase_samples = 20UZ * body_audio_sample_rate_hz;
    constexpr std::size_t phases = 5U;
    constexpr float oracle_rate = 0.0125F;
    BodyAudioStreamFrontend tracker{};
    BodyAudioStreamFrontend plain{};
    BodyAudioStreamFrontend oracle{};
    CHECK(tracker.initialize().is_ok());
    CHECK(plain.initialize().is_ok());
    CHECK(oracle.initialize().is_ok());
    tracker.configure_timing_tracker(true);
    oracle.configure_timing_tracker(true);
    oracle.freeze_timing_rate(oracle_rate);

    const float sigma = amplitude_from_dbfs(idle_floor_dbfs);
    DeterministicRng rng{quiet_noise_seed};
    std::array<float, audio_block_samples> block{};
    std::array<BodyFrontendSymbol, BodyAudioStreamFrontend::maximum_block_symbols> tracked_symbols{};
    std::array<BodyFrontendSymbol, BodyAudioStreamFrontend::maximum_block_symbols> plain_symbols{};
    std::array<BodyFrontendSymbol, BodyAudioStreamFrontend::maximum_block_symbols> oracle_symbols{};
    bool held_matches_plain = true;
    bool held_at_zero = true;
    bool first_tracked_block_bounded = true;
    bool frozen_stands = true;
    bool oracle_stands = true;
    float tracked_rate = 0.0F;
    float tracking_travel = 0.0F;
    bool processed = true;

    for (std::size_t phase = 0U; phase < phases && processed; ++phase)
    {
        // Phases: 0 held (initial state), 1 tracking, 2 frozen, 3 held again, 4 held by reset().
        const bool tracking = phase == 1U;
        const bool frozen = phase == 2U;

        if (phase == 1U)
        {
            tracker.set_timing_rate_mode(TimingRateMode::tracking);
        }
        else if (phase == 2U)
        {
            tracker.set_timing_rate_mode(TimingRateMode::frozen);
        }
        else if (phase == 3U)
        {
            tracker.set_timing_rate_mode(TimingRateMode::held);
            held_at_zero = held_at_zero && tracker.timing_rate() == 0.0F;
        }
        else if (phase == 4U)
        {
            tracker.set_timing_rate_mode(TimingRateMode::tracking);
            std::size_t produced{};
            processed = processed && tracker.process(block, tracked_symbols, produced).is_ok();
            tracker.reset();
            held_at_zero = held_at_zero && tracker.timing_rate() == 0.0F;
        }

        for (std::size_t offset = 0U; offset < phase_samples && processed; offset += audio_block_samples)
        {
            for (auto& sample : block)
            {
                sample = sigma * rng.gaussian();
            }

            const float rate_before = tracker.timing_rate();
            std::size_t tracked_produced{};
            std::size_t plain_produced{};
            std::size_t oracle_produced{};
            processed = tracker.process(block, tracked_symbols, tracked_produced).is_ok() && plain.process(block, plain_symbols, plain_produced).is_ok() &&
                        oracle.process(block, oracle_symbols, oracle_produced).is_ok();
            oracle_stands = oracle_stands && oracle.timing_rate() == oracle_rate;

            if (tracking)
            {
                if (offset == 0U)
                {
                    first_tracked_block_bounded = std::fabs(tracker.timing_rate()) <= as_real(tracked_produced) * BodyAudioStreamFrontend::default_timing_integral_gain;
                }

                tracked_rate = tracker.timing_rate();
                tracking_travel += std::fabs(tracker.timing_rate() - rate_before);
            }
            else if (frozen)
            {
                frozen_stands = frozen_stands && tracker.timing_rate() == rate_before;
            }
            else
            {
                held_at_zero = held_at_zero && tracker.timing_rate() == 0.0F;
            }

            // Phase 0 shares the plain front end's whole history, so its symbols must match;
            // after tracking, the two timing positions differ and only the hold is checked.
            if (phase == 0U)
            {
                held_matches_plain = held_matches_plain && tracked_produced == plain_produced;

                for (std::size_t index = 0U; index < std::min(tracked_produced, plain_produced); ++index)
                {
                    held_matches_plain = held_matches_plain && tracked_symbols[index].early == plain_symbols[index].early && tracked_symbols[index].on_time == plain_symbols[index].on_time;
                }
            }
        }
    }

    // The configured tracker survives reset(): tracking again moves the integrator.
    tracker.set_timing_rate_mode(TimingRateMode::tracking);
    std::size_t produced{};
    processed = processed && tracker.process(block, tracked_symbols, produced).is_ok();
    const bool tracks_after_reset = tracker.timing_rate() != 0.0F;

    CHECK(processed);
    CHECK(held_matches_plain);
    CHECK(held_at_zero);
    CHECK(first_tracked_block_bounded);
    CHECK(tracked_rate != 0.0F);
    CHECK(frozen_stands);
    CHECK(oracle_stands);
    CHECK(tracks_after_reset);

    if (!held_matches_plain || !held_at_zero || !first_tracked_block_bounded || tracked_rate == 0.0F || !frozen_stands || !oracle_stands || !tracks_after_reset)
    {
        std::fprintf(stderr,
                     "  receive_stream front end: held matches plain %d, held at zero %d, first tracked block bounded %d, tracked rate %g (travel %g), frozen stands %d, "
                     "oracle stands %d, tracks after reset %d\n",
                     held_matches_plain ? 1 : 0, held_at_zero ? 1 : 0, first_tracked_block_bounded ? 1 : 0, modem::common::widen<double>(tracked_rate), modem::common::widen<double>(tracking_travel),
                     frozen_stands ? 1 : 0, oracle_stands ? 1 : 0, tracks_after_reset ? 1 : 0);
    }
}

#if !M110_BODY_RECEIVER_CIR_ENGINE
// Where the CIR engine is compiled out the seed estimate cannot be produced, and the
// receiver says so at initialize instead of silently running unseeded.
void test_seed_estimate_unavailable_without_cir_engine()
{
    ReceiverStorage storage{};
    auto stream = std::make_unique<BodyReceiveStream>();
    BodyReceiveStreamConfig config{};
    config.seed_channel_estimate = true;
    CHECK(stream->initialize(config, storage.workspace()).code == StatusCode::unavailable);
}
#endif

#if M110_BODY_RECEIVER_CIR_ENGINE
// -----------------------------------------------------------------------------
// Streaming receiver level invariance
// -----------------------------------------------------------------------------
// The whole-block decode's own cases (decode_serial_burst, its single-path gate and its
// level twin) moved to Catch2: tests/m110a/serial_burst_decode_tests.cpp.

// the receive chain must be level-invariant. Before per-burst input
// normalisation (input_normalization.hpp) a 5-6 dB quieter input on a fading channel
// pinned the CIR noise estimate to its absolute floor and froze anchors in every fade,
// so captures that decoded exactly at -22 dBFS collapsed near -26 dBFS. The same line
// 30 dB down must decode exactly like the line at full level, and the decoder reports
// the gain it applied (31.6x apart for 30 dB).
constexpr BodyMode level_mode{DataRate::bps2400, BodyInterleave::long_block};
constexpr float level_quiet_db = -30.0F;

// Live-path twins of the level test ( review): the streaming
// receiver on one burst at full level and 30 dB down, and on a new-preamble
// handoff where a truncated first burst stays in body until the second burst's
// preamble is found INSIDE the retained ring. The ring still carries the first
// burst's gain there, so the second gain must account for it; otherwise the
// second preamble and body would sit about 30 dB apart.
std::vector<float> scaled_line(std::span<const float> line, float level_db)
{
    std::vector<float> scaled(line.size());
    const auto factor = std::pow(10.0F, level_db / 20.0F);
    std::ranges::transform(line, scaled.begin(), [factor](float sample) { return sample * factor; });
    return scaled;
}

void test_stream_level_invariance()
{
    const auto payload = make_payload(1024U);
    const auto burst = render_burst(level_mode, payload);
    CHECK(!burst.empty());
    std::vector<float> line(lead_in_samples, 0.0F);
    line.insert(line.end(), burst.begin(), burst.end());
    line.insert(line.end(), quiet_line_samples, 0.0F);
    const auto quiet = scaled_line(line, level_quiet_db);
    RecordingSink loud_sink{};
    RecordingSink soft_sink{};
    const auto loud = stream_feed(receiver_settings[0], line, loud_sink, nullptr);
    const auto soft = stream_feed(receiver_settings[0], quiet, soft_sink, nullptr);
    const bool loud_exact = loud_sink.bursts.size() == 1U && std::ranges::equal(loud_sink.bursts[0].payload, payload);
    const bool soft_exact = soft_sink.bursts.size() == 1U && std::ranges::equal(soft_sink.bursts[0].payload, payload);
    std::fprintf(stderr, "  stream level invariance: full level %s (gain %.3f), 30 dB down %s (gain %.3f)\n", loud_exact ? "exact" : "lost",
                 modem::common::widen<double>(loud.counters.last_input_gain), soft_exact ? "exact" : "lost", modem::common::widen<double>(soft.counters.last_input_gain));
    CHECK(loud.initialized && loud.processed && loud_exact);
    CHECK(soft.initialized && soft.processed && soft_exact);
    CHECK(soft.counters.last_input_gain > 20.0F * loud.counters.last_input_gain);
    CHECK(soft.counters.last_input_gain < 50.0F * loud.counters.last_input_gain);
}

void test_stream_handoff_level_invariance()
{
    const auto first_payload = make_payload(8192U); // about six 2400L blocks, so a two-block cut leaves no EOM
    const auto second_payload = make_payload(777U);
    const auto first = render_burst(level_mode, first_payload);
    const auto second = render_burst(level_mode, second_payload);
    CHECK(!first.empty() && !second.empty());
    // The first burst is cut after its preamble and two blocks (no EOM), the
    // second follows at once: the receiver, kept in body by a huge loss-of-lock
    // allowance, hands off through release_on_new_preamble (S4).
    const auto truncated = (modem::m110a::body_preamble_symbols(level_mode.interleave) + 2U * 11520U) * 20U;
    CHECK(truncated < first.size());
    std::vector<float> line(lead_in_samples, 0.0F);
    line.insert(line.end(), first.begin(), first.begin() + static_cast<std::ptrdiff_t>(std::min(truncated, first.size())));
    line.insert(line.end(), second.begin(), second.end());
    line.insert(line.end(), quiet_line_samples, 0.0F);

    for (const float level_db : {0.0F, level_quiet_db})
    {
        const auto feed = scaled_line(line, level_db);
        ReceiverStorage storage{};
        auto stream = std::make_unique<BodyReceiveStream>();
        auto config = make_config(receiver_settings[0]);
        config.release_on_new_preamble = true;
        config.loss_of_lock_frames = 1000000U;
        config.unproductive_release_frames = 0U;
        config.maximum_payload_octets = 16384U;
        RecordingSink sink{};
        bool processed = stream->initialize(config, storage.workspace()).is_ok();
        for (std::size_t offset = 0U; processed && offset < feed.size(); offset += audio_block_samples)
        {
            processed = stream->process_audio_block(SampleSpan{feed}.subspan(offset, std::min(audio_block_samples, feed.size() - offset)), sink).is_ok();
        }
        // The first burst is released either by the new-preamble handoff or, since
        // the probe-health release (four seconds of bad probes) can win the race
        // against a long preamble's consensus, by loss of lock. Either way the
        // second preamble is found in a ring that still carries the first burst's
        // gain, which is what this case exercises; the path taken is reported.
        const auto counters = stream->counters();
        const bool first_released = sink.bursts.size() == 2U && sink.bursts[0].released;
        const bool second_exact = sink.bursts.size() == 2U && std::ranges::equal(sink.bursts[1].payload, second_payload);
        std::fprintf(stderr, "  stream handoff at %+.0f dB: bursts=%zu handoffs=%u loss_of_lock=%u second %s (gain %.3f)\n", modem::common::widen<double>(level_db), sink.bursts.size(),
                     counters.new_preamble_releases, counters.loss_of_lock, second_exact ? "exact" : "lost", modem::common::widen<double>(counters.last_input_gain));
        CHECK(processed);
        CHECK(first_released);
        CHECK(second_exact);
    }
}
#endif

void test_dcd_hold_budget(BodyMode mode, std::size_t payload_octets, std::size_t hold_octets, std::size_t expected_hold_blocks, std::size_t expected_blocks, bool expect_timeout)
{
    const auto payload = make_payload(payload_octets);
    const auto burst = render_burst(mode, payload);
    CHECK(!burst.empty());
    std::vector<float> feed(lead_in_samples, 0.0F);
    feed.insert(feed.end(), burst.begin(), burst.end());
    feed.insert(feed.end(), quiet_line_samples, 0.0F);

    ReceiverStorage storage{};
    auto stream = std::make_unique<BodyReceiveStream>();
    BodyReceiveStreamConfig config{};
    config.maximum_payload_octets = 1200000U;
    config.dcd_hold_equivalent_octets = hold_octets;
    config.loss_of_lock_frames = 1000000U;
    config.unproductive_release_frames = 0U;
    config.release_on_new_preamble = false;
    RecordingSink sink{};
    RecordingTap tap{};
    CHECK(stream->initialize(config, storage.workspace()).is_ok());
    stream->set_burst_tap(&tap);

    bool processed = true;

    for (std::size_t offset = 0U; processed && offset < feed.size(); offset += audio_block_samples)
    {
        processed = stream->process_audio_block(SampleSpan{feed}.subspan(offset, std::min(audio_block_samples, feed.size() - offset)), sink).is_ok();
    }

    CHECK(processed);
    CHECK(sink.bursts.size() == 1U);
    CHECK(tap.bursts.size() == 1U);

    if (sink.bursts.size() == 1U && tap.bursts.size() == 1U)
    {
        const auto expected_reason = expect_timeout ? BodyReceiveFault::dcd_hold_timeout : BodyReceiveFault::none;
        if (tap.bursts.front().end_reason != expected_reason)
        {
            std::fprintf(stderr, "  hold case rate=%u payload=%zu cap=%zu sink=%u tap=%u probe_health=%u\n", static_cast<unsigned>(mode.data_rate), payload_octets, hold_octets,
                         static_cast<unsigned>(sink.bursts.front().release_fault), static_cast<unsigned>(tap.bursts.front().end_reason), stream->counters().probe_health_releases);
        }
        CHECK(sink.bursts.front().released && sink.bursts.front().release_fault == expected_reason);
        CHECK(tap.bursts.front().ended && tap.bursts.front().end_reason == expected_reason);
        CHECK(tap.bursts.front().dcd_hold_block_limit == expected_hold_blocks);
        CHECK(tap.bursts.front().end_blocks_completed == expected_blocks);

        if (!expect_timeout)
        {
            CHECK(std::ranges::equal(sink.bursts.front().payload, payload));
        }
    }

    CHECK(stream->counters().dcd_hold_timeouts == (expect_timeout ? 1U : 0U));
}

void test_dcd_hold_budget()
{
    // At 4800, the one-octet policy gets a two-block minimum; a valid EOM in
    // the first block wins, while a longer burst releases after two blocks.
    test_dcd_hold_budget({DataRate::bps4800, BodyInterleave::zero}, 64U, 1U, 2U, 1U, false);
    test_dcd_hold_budget({DataRate::bps4800, BodyInterleave::zero}, 1000U, 1U, 2U, 2U, true);
    test_dcd_hold_budget({DataRate::bps4800, BodyInterleave::zero}, 1000U, 0U, 0U, 3U, false);
    // At 75 bps the same configured value takes five short blocks, proving
    // that the budget follows decoded mode rather than a fixed wall duration.
    test_dcd_hold_budget({DataRate::bps75, BodyInterleave::short_block}, 50U, 1U, 5U, 5U, true);
    // The shipped terminal value is about 120 seconds at 75L, while the same
    // budget becomes seconds at 2400L and 4800 without looking at output bytes.
    test_dcd_hold_budget({DataRate::bps75, BodyInterleave::long_block}, 8U, 1125U, 26U, 1U, false);
    test_dcd_hold_budget({DataRate::bps2400, BodyInterleave::long_block}, 64U, 1125U, 2U, 1U, false);
    test_dcd_hold_budget({DataRate::bps4800, BodyInterleave::zero}, 64U, 1125U, 4U, 1U, false);
    // EOM in the deadline block must beat the timeout for both the sink and tap.
    test_dcd_hold_budget({DataRate::bps4800, BodyInterleave::zero}, 1125U, 1125U, 4U, 4U, false);
    test_dcd_hold_budget({DataRate::bps2400, BodyInterleave::long_block}, 6000U, 0U, 0U, 5U, false);
    test_dcd_hold_budget({DataRate::bps600, BodyInterleave::long_block}, 2000U, 0U, 0U, 6U, false);
}

void test_terminal_profile_silence_probe_health()
{
    constexpr BodyMode mode{DataRate::bps2400, BodyInterleave::long_block};
    const auto burst = render_burst(mode, make_payload(4000U));
    CHECK(!burst.empty());
    const auto preamble_and_one_block = (modem::m110a::body_preamble_symbols(mode.interleave) + 11520U) * 20U;
    CHECK(burst.size() > preamble_and_one_block);
    for (const bool agc_level_noise : {false, true})
    {
        std::vector<float> feed(lead_in_samples, 0.0F);
        feed.insert(feed.end(), burst.begin(), burst.begin() + static_cast<std::ptrdiff_t>(preamble_and_one_block));
        const auto outage_first = feed.size();
        feed.insert(feed.end(), 8U * body_audio_sample_rate_hz, 0.0F);

        if (agc_level_noise)
        {
            DeterministicRng rng{quiet_noise_seed};
            const auto sigma = root_mean_square(burst);

            for (auto& sample : std::span<float>{feed}.subspan(outage_first))
            {
                sample = sigma * rng.gaussian();
            }
        }

        ReceiverStorage storage{};
        auto stream = std::make_unique<BodyReceiveStream>();
        BodyReceiveStreamConfig config{};
        config.maximum_payload_octets = 10000U;
        config.loss_of_lock_frames = 1000000U;     // the host's fade ride-through configuration
        config.unproductive_release_frames = 250U; // shipped backstop, not disabled
        config.dcd_hold_equivalent_octets = 0U;    // shipped terminal default
        RecordingSink sink{};
        CHECK(stream->initialize(config, storage.workspace()).is_ok());
        bool processed = true;

        for (std::size_t offset = 0U; processed && offset < feed.size(); offset += audio_block_samples)
        {
            processed = stream->process_audio_block(SampleSpan{feed}.subspan(offset, std::min(audio_block_samples, feed.size() - offset)), sink).is_ok();
        }

        CHECK(processed);
        CHECK(sink.bursts.size() == 1U);
        CHECK(stream->counters().probe_health_releases == 1U);
        CHECK(stream->counters().dcd_hold_timeouts == 0U);
        CHECK(stream->counters().maximum_consecutive_bad_frames < config.unproductive_release_frames);

        if (sink.bursts.size() == 1U)
        {
            CHECK(sink.bursts.front().released);
            CHECK(sink.bursts.front().release_fault == BodyReceiveFault::loss_of_lock);
        }
    }
}

void receive_stream_report(const char* expression, const char* test_name, int line) noexcept
{
    std::fprintf(stderr, "FAIL %s:%d: %s\n", test_name, line, expression);
}

} // namespace

// a 75 bps burst that loses the plot ends, and the burst after
// it is received. The 75 bps body has no probe frames, so until nothing counted a bad
// frame at that rate: a burst broken by an unannounced cut held DCD to the end of the capture
// and swallowed every later preamble. Now each 32-chip
// group's normalised decision margin is the bad-frame verdict, through the same backstop,
// health window and release-on-new-preamble gate as the probed modes. The default
// configuration here (loss_of_lock_frames 8) is the embedded profile's: at 75 bps the groups
// leave that fade ride-through knob alone, which the first case also checks.
void test_75_broken_burst_releases_for_the_next(BodyInterleave interleave)
{
    const BodyMode mode{DataRate::bps75, interleave};
    // 64 octets: 512 payload bits put the EOM in the second interleaver block at 75L (360
    // information bits a block), past the cut, so the broken burst cannot end on its EOM.
    const auto payload = make_payload(64U);
    const auto burst = render_burst(mode, payload);
    CHECK(!burst.empty());
    if (burst.empty())
    {
        return;
    }

    // The cut lands a third of the way into the body; 3000 samples (150 symbols) leave the
    // receiver's symbol alignment wrong for the rest of the burst.
    const auto preamble = modem::m110a::body_preamble_symbols(mode.interleave) * 20U;
    const auto cut_at = preamble + (burst.size() - preamble) / 3U;
    constexpr std::size_t cut_samples = 3000U;
    constexpr std::size_t gap_samples = 6U * body_audio_sample_rate_hz; // the broken burst must end within this
    CHECK(cut_at + cut_samples < burst.size());

    std::vector<float> feed(lead_in_samples, 0.0F);
    feed.insert(feed.end(), burst.begin(), burst.begin() + static_cast<std::ptrdiff_t>(cut_at));
    feed.insert(feed.end(), burst.begin() + static_cast<std::ptrdiff_t>(cut_at + cut_samples), burst.end());
    feed.insert(feed.end(), gap_samples, 0.0F);
    feed.insert(feed.end(), burst.begin(), burst.end());
    feed.insert(feed.end(), quiet_line_samples, 0.0F);

    const auto run_with = [&feed](BodyReceiveStreamConfig config, RecordingSink& sink)
    {
        ReceiverStorage storage{};
        auto stream = std::make_unique<BodyReceiveStream>();
        FeedRun run{};
        run.initialized = stream->initialize(config, storage.workspace()).is_ok();
        run.processed = run.initialized;
        for (std::size_t offset = 0U; run.processed && offset < feed.size(); offset += audio_block_samples)
        {
            run.processed = stream->process_audio_block(SampleSpan{feed}.subspan(offset, std::min(audio_block_samples, feed.size() - offset)), sink).is_ok();
        }
        run.counters = stream->counters();
        return run;
    };

    // With the rule: the broken burst is released and the second decodes exactly.
    RecordingSink sink{};
    const auto run = run_with(make_config(receiver_settings[0]), sink);
    CHECK(run.initialized && run.processed);
    CHECK(sink.bursts.size() == 2U);
    const bool first_released = sink.bursts.size() >= 1U && sink.bursts[0].released && sink.bursts[0].release_fault == BodyReceiveFault::loss_of_lock;
    const bool second_exact = sink.bursts.size() == 2U && std::ranges::equal(sink.bursts[1].payload, payload);
    CHECK(first_released);
    CHECK(second_exact);
    CHECK(run.counters.groups_observed > 0U);
    CHECK(run.counters.bad_groups > 0U);
    CHECK(run.counters.loss_of_lock == 1U);
    std::fprintf(stderr, "  75%c broken burst: bursts=%zu first_released=%s second_exact=%s groups=%u bad=%u consecutive_max=%zu probe_health_releases=%u\n",
                 interleave == BodyInterleave::long_block ? 'L' : 'S', sink.bursts.size(), first_released ? "yes" : "no", second_exact ? "yes" : "no", run.counters.groups_observed,
                 run.counters.bad_groups, run.counters.maximum_consecutive_bad_frames, run.counters.probe_health_releases);

    // Without it (the margin test off), under the terminal's shipped profile (the fade
    // ride-through at 1,000,000, the backstop at 250, no DCD hold budget), the broken burst never
    // ends and the second is never seen: the run-on of, kept as the record of what the rule
    // fixes. The default configuration's DCD hold budget would end it on its own.
    auto off = make_config(receiver_settings[0]);
    off.loss_of_lock_frames = 1000000U;
    off.unproductive_release_frames = 250U;
    off.dcd_hold_equivalent_octets = 0U;
    off.loss_of_lock_group_margin = -1.0F;
    RecordingSink off_sink{};
    const auto off_run = run_with(off, off_sink);
    CHECK(off_run.initialized && off_run.processed);
    std::fprintf(stderr, "  75%c rule off: bursts=%zu released=%s fault=%u loss_of_lock=%u dcd_hold_timeouts=%u maximum_duration=%u new_preamble=%u discontinuities=%u overflows=%u missing_eom=%u\n",
                 interleave == BodyInterleave::long_block ? 'L' : 'S', off_sink.bursts.size(), !off_sink.bursts.empty() && off_sink.bursts[0].released ? "yes" : "no",
                 off_sink.bursts.empty() ? 0U : static_cast<unsigned>(off_sink.bursts[0].release_fault), off_run.counters.loss_of_lock, off_run.counters.dcd_hold_timeouts,
                 off_run.counters.maximum_duration_exceeded, off_run.counters.new_preamble_releases, off_run.counters.stream_discontinuities, off_run.counters.data_overflows,
                 off_run.counters.missing_eom);
    CHECK(off_sink.bursts.size() == 1U);
    CHECK(off_sink.bursts.empty() || !off_sink.bursts[0].released);
    CHECK(off_run.counters.bad_groups == 0U);
    CHECK(off_run.counters.groups_observed > run.counters.groups_observed);
}

// The clean 75 bps vectors through the same default configuration decode exactly with the
// rule on: the groups' margins stay above the threshold on a clean channel.
void test_75_clean_bursts_untouched_by_the_group_rule()
{
    for (const auto interleave : {BodyInterleave::short_block, BodyInterleave::long_block})
    {
        const BodyMode mode{DataRate::bps75, interleave};
        const auto payload = make_payload(32U);
        const auto burst = render_burst(mode, payload);
        CHECK(!burst.empty());
        std::vector<float> feed(lead_in_samples, 0.0F);
        feed.insert(feed.end(), burst.begin(), burst.end());
        feed.insert(feed.end(), quiet_line_samples, 0.0F);
        RecordingSink sink{};
        const auto run = stream_feed(receiver_settings[0], feed, sink, nullptr);
        CHECK(run.initialized && run.processed);
        CHECK(sink.bursts.size() == 1U);
        CHECK(sink.bursts.size() == 1U && std::ranges::equal(sink.bursts[0].payload, payload));
        CHECK(run.counters.groups_observed > 0U);
        CHECK(run.counters.bad_groups == 0U);
        CHECK(run.counters.loss_of_lock == 0U);
    }
}

int main(int argc, char** argv)
{
    const bool stall_recorded = (argc == 7 || argc == 9) && std::strcmp(argv[1], "stall-recorded") == 0;
    const bool level_invariance = argc == 2 && std::strcmp(argv[1], "level-invariance") == 0;
    const bool stall_baseline = argc == 2 && std::strcmp(argv[1], "stall-baseline") == 0;
    const bool stall_matrix = argc == 2 && std::strcmp(argv[1], "stall-matrix") == 0;
    const bool stall_inferred = argc == 2 && std::strcmp(argv[1], "stall-inferred") == 0;
    const bool stall_min_report = argc == 2 && std::strcmp(argv[1], "stall-min-report") == 0;
    const bool stall_notice = argc == 2 && std::strcmp(argv[1], "stall-notice") == 0;
    const bool stall_hypotheses = argc == 2 && std::strcmp(argv[1], "stall-hypotheses") == 0;
    const bool stall_multi = argc == 2 && std::strcmp(argv[1], "stall-multi") == 0;
    const bool stall_multi_staged = argc == 2 && std::strcmp(argv[1], "stall-multi-staged") == 0;
    const bool stall_multi_long_plain = argc == 2 && std::strcmp(argv[1], "stall-multi-long-plain") == 0;
    const bool stall_multi_long_staged = argc == 2 && std::strcmp(argv[1], "stall-multi-long-staged") == 0;
    const bool stall_multi_75 = argc == 2 && std::strcmp(argv[1], "stall-multi-75") == 0;
    const bool hold_budget = argc == 2 && std::strcmp(argv[1], "hold-budget") == 0;
    const bool probe_health = argc == 2 && std::strcmp(argv[1], "probe-health") == 0;

    if (argc > 1 && !level_invariance && !stall_baseline && !stall_matrix && !stall_inferred && !stall_min_report && !stall_notice && !stall_hypotheses && !stall_multi && !stall_multi_staged &&
        !stall_multi_long_plain && !stall_multi_long_staged && !stall_multi_75 && !stall_recorded && !hold_budget && !probe_health)
    {
        std::fprintf(stderr,
                     "usage: modem_m110a_stream_tests [level-invariance|hold-budget|probe-health|stall-baseline|stall-matrix|stall-inferred|stall-min-report|stall-notice|\n"
                     "  stall-hypotheses|stall-multi|stall-multi-staged|stall-multi-long-plain|stall-multi-long-staged|stall-multi-75|stall-recorded wav reference frame-limit gap-frame estimate\n"
                     "  [second-gap-frame second-estimate]]\n");
        return 2;
    }

    modem_test::test_begin(&receive_stream_report);

    if (level_invariance)
    {
#if M110_BODY_RECEIVER_CIR_ENGINE
        test_stream_level_invariance();
        test_stream_handoff_level_invariance();
#else
        std::fprintf(stderr, "the level-invariance cases need the CIR engine (M110_BODY_RECEIVER_CIR_ENGINE=0)\n");
        return 2;
#endif
    }
    else if (hold_budget)
    {
        test_dcd_hold_budget();
    }
    else if (probe_health)
    {
        test_terminal_profile_silence_probe_health();
    }
    else if (stall_baseline)
    {
        test_capture_time_step_baseline();
    }
    else if (stall_matrix)
    {
        test_capture_relock_matrix();
        test_capture_step_across_block_boundary();
        test_two_capture_steps_in_one_long_block(48000U, 2U);
        test_two_capture_steps_in_one_long_block(2400U, 1U);
        test_two_underreported_gap_candidates();
        test_uncoded_capture_continues();
        test_short_and_75_capture_relock();
        test_large_75_short_capture_relock();
        test_large_75_long_capture_relock();
    }
    else if (stall_inferred)
    {
        test_capture_relock_inferred_matrix(false);
    }
    else if (stall_min_report)
    {
        test_capture_relock_inferred_matrix(true);
    }
    else if (stall_notice)
    {
        test_capture_notice_without_time_step();
    }
    else if (stall_hypotheses)
    {
        test_large_gap_candidate_decoder();
    }
    else if (stall_multi)
    {
        test_two_underreported_gap_candidates();
    }
    else if (stall_multi_staged)
    {
        test_two_underreported_gap_candidates(54U, 48000U, false, true);
    }
    else if (stall_multi_long_plain)
    {
        test_two_underreported_gap_candidates(1024U, 7U * 48000U, true);
    }
    else if (stall_multi_long_staged)
    {
        test_two_underreported_gap_candidates(1024U, 7U * 48000U, false, true);
    }
    else if (stall_multi_75)
    {
        test_two_75_short_capture_gaps();
    }
    else if (stall_recorded)
    {
        test_recorded_capture(argv[2], argv[3], static_cast<std::size_t>(std::strtoull(argv[4], nullptr, 10)), static_cast<std::size_t>(std::strtoull(argv[5], nullptr, 10)),
                              static_cast<std::uint32_t>(std::strtoul(argv[6], nullptr, 10)), argc == 9 ? static_cast<std::size_t>(std::strtoull(argv[7], nullptr, 10)) : 0U,
                              argc == 9 ? static_cast<std::uint32_t>(std::strtoul(argv[8], nullptr, 10)) : 0U);
    }
    else
    {
        test_two_bursts_after_quiet_line();
        test_75_clean_bursts_untouched_by_the_group_rule();
        test_75_broken_burst_releases_for_the_next(BodyInterleave::short_block);
        test_75_broken_burst_releases_for_the_next(BodyInterleave::long_block);
        test_burst_tap_observes_without_steering();
        test_burst_tap_pairs_rejected_dcd();
        test_timing_tracker_after_long_idle_line();
        test_frontend_timing_rate_hold();
#if !M110_BODY_RECEIVER_CIR_ENGINE
        test_seed_estimate_unavailable_without_cir_engine();
#endif
    }

    const auto summary = modem_test::test_summary();
    const char* const suite = level_invariance ? "level invariance" : stall_baseline ? "capture-stall baseline" : stall_matrix ? "capture-stall matrix" : "receive-stream";

    if (summary.failures == 0U)
    {
        std::printf("Modem m110a %s tests: PASS (%u checks)\n", suite, summary.checks);
        return 0;
    }

    std::fprintf(stderr, "Modem m110a %s tests: %u failure(s) across %u checks\n", suite, summary.failures, summary.checks);
    return 1;
}
