// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// streaming_burst_decoder_tests - the burst schedule of the streaming turbo decode
// (modem/m110a/streaming_burst_decoder.hpp step 2b).
// =============================================================================
// A burst from the real transmitter is played through a BodyReceiveStream once, and
// what its burst tap heard (symbols, gain, begin, blocks, end) is recorded with the
// capture position of each event. Each case replays the recording into the class at
// the granularity it wants, as a host would from its rings, and checks the schedule:
// when a window is planned, what the finalize does at the burst's end, the second
// lane's pairing, lag and failure, the short-interleave hold and its selection, the
// host's routes, and the threading contract (one plan's jobs on two threads). The
// decode itself is the window decoder's, proved by the terminal's stored-card sets;
// here the payload the sink receives is compared with what was sent.
// =============================================================================

#include "modem/m110a/burst_completion.hpp"
#include "modem/m110a/streaming_burst_decoder.hpp"

#include "modem/common/convert.hpp"
#include "modem/m110a/body_receive_stream.hpp"
#include "modem/m110a/lane_selection.hpp"
#include "modem/m110a/lane_stream_pass.hpp"
#include "modem/m110a/receive_prefix_fingerprint.hpp"
#include "modem/m110a/serial_burst_capture.hpp"
#include "modem/m110a/two_pass_receiver.hpp"
#include "tests/m110_import/m110a/two_pass_test_signals.hpp"
#include "tests/m110_import/support/receive_stream_storage.hpp"
#include "tests/m110_import/support/test_waveform.hpp"

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <span>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

using ::modem::common::BodyInterleave;
using ::modem::common::DataRate;
using ::modem::common::IQSample;
using ::modem::common::SampleSpan;
using ::modem::m110a::AgreementCount;
using ::modem::m110a::AudioRequest;
using ::modem::m110a::AudioRequestKind;
using ::modem::m110a::BeginReport;
using ::modem::m110a::BodyMode;
using ::modem::m110a::BodyReceiveBurstContext;
using ::modem::m110a::BodyReceiveBurstEnd;
using ::modem::m110a::BodyReceiveBurstTap;
using ::modem::m110a::BodyReceiveStream;
using ::modem::m110a::BodyReceiveStreamConfig;
using ::modem::m110a::BurstEnd;
using ::modem::m110a::BurstId;
using ::modem::m110a::BurstRoute;
using ::modem::m110a::BurstSnapshot;
using ::modem::m110a::CaptureWindow;
using ::modem::m110a::choose_two_pass;
using ::modem::m110a::DecodeSink;
using ::modem::m110a::HoldAction;
using ::modem::m110a::lane_count;
using ::modem::m110a::LaneId;
using ::modem::m110a::PassFigure;
using ::modem::m110a::PlanResult;
using ::modem::m110a::receive_prefix_fingerprint;
using ::modem::m110a::receive_prefix_fingerprint_seed;
using ::modem::m110a::ReceiveLane;
using ::modem::m110a::RouteLine;
using ::modem::m110a::RouteReport;
using ::modem::m110a::second_pass_wanted;
using ::modem::m110a::SecondPassOutcome;
using ::modem::m110a::SecondPassSkip;
using ::modem::m110a::select_body_receiver_geometry;
using ::modem::m110a::SerialBurstAudioCapture;
using ::modem::m110a::snapshot_burst;
using ::modem::m110a::StopReason;
using ::modem::m110a::StreamingBurstDecoder;
using ::modem::m110a::StreamingBurstDecoderOptions;
using ::modem::m110a::TurboWindowDecode;
using ::modem::m110a::TwoPassChoice;
using ::modem::m110a::window_back_guard;
using ::modem::m110a::window_emit_blocks;
using ::modem::m110a::window_total_blocks;
using ::modem::m110a::WindowPlan;
using ::modem::m110a::WindowReport;
using ::modem::m110a::WindowSpan;
using ::modem_test::ChannelSpec;
using ::modem_test::DiscardingSink;
using ::modem_test::FadingSpec;
using ::modem_test::make_clocked_capture;
using ::modem_test::make_test_waveform;
using ::modem_test::ReceiveGeometry;
using ::modem_test::ReceiveStreamStorage;
using ::modem_test::TwoPassSignal;
using ::modem_test::WaveformSpec;

namespace
{

constexpr std::size_t audio_block_samples = 240U; // 5 ms at 48 kHz, the terminal's block
constexpr std::size_t lead_samples = 24000U;      // half a second of line before the burst
constexpr std::size_t tail_samples = 96000U;      // two seconds after it
constexpr std::uint64_t waveform_seed = 11U;
// A 2400 bps short-interleave burst of this many octets runs about fourteen interleaver
// blocks: one window is emitted while it runs, the rest in its finalize.
constexpr std::size_t long_payload_octets = 2400U;
// A 600 bps long-interleave burst of this many octets is one block: nothing is emitted
// until its finalize.
constexpr std::size_t short_payload_octets = 64U;
// Blocks complete before the first window is planned: its emitted blocks, the back guard
// and one block of real look-ahead.
constexpr std::size_t first_window_blocks = window_emit_blocks + window_back_guard + 1U;
constexpr BodyMode mode_2400s{DataRate::bps2400, BodyInterleave::short_block};
constexpr BodyMode mode_600l{DataRate::bps600, BodyInterleave::long_block};
constexpr BurstId first_burst = 1U;
constexpr BurstId second_burst = 2U;
constexpr BurstId third_burst = 3U;
// The slot cases' newer bursts: sizes of their own, so the sink tells the bursts apart.
constexpr std::size_t slot_newer_octets = 90U;
constexpr std::size_t slot_newest_octets = 128U;

// One burst-tap event as the receiver delivered it, with the capture position it fired at.
struct TapEvent
{
    enum class Kind : std::uint8_t
    {
        symbol,
        gain,
        begin,
        block,
        end
    };

    Kind kind{};
    std::uint64_t index{}; // the symbol's, the gain's first symbol, or the block's
    IQSample early{};
    IQSample on_time{};
    float factor{};
    BurstSnapshot snapshot{};
    BurstEnd end{};
};

// Two tap events alike but for the capture position the host stamped them at.
[[nodiscard]] bool same_event(const TapEvent& a, const TapEvent& b)
{
    if (a.kind != b.kind || a.index != b.index || a.early != b.early || a.on_time != b.on_time || a.factor != b.factor)
    {
        return false;
    }
    const auto& x = a.snapshot;
    const auto& y = b.snapshot;
    const bool begins_alike = x.mode.data_rate == y.mode.data_rate && x.mode.interleave == y.mode.interleave && x.first_body_symbol == y.first_body_symbol && x.block_limit == y.block_limit &&
                              x.feedforward_taps == y.feedforward_taps && x.cursor == y.cursor && x.tail == y.tail && x.tail_size == y.tail_size &&
                              x.training_frequency_hz == y.training_frequency_hz && x.delay_spread_symbols == y.delay_spread_symbols;
    const bool ends_alike = a.end.reason == b.end.reason && a.end.eom_found == b.end.eom_found && a.end.blocks_completed == b.end.blocks_completed && a.end.message_bits == b.end.message_bits &&
                            a.end.locked_blocks == b.end.locked_blocks;
    return begins_alike && ends_alike;
}

struct RecordingTap final : BodyReceiveBurstTap
{
    std::vector<TapEvent> events{};
    std::uint64_t capture_sample{}; // the position of the audio block being processed

    void on_symbol(std::uint64_t symbol_index, IQSample early, IQSample on_time) noexcept override
    {
        TapEvent event{};
        event.kind = TapEvent::Kind::symbol;
        event.index = symbol_index;
        event.early = early;
        event.on_time = on_time;
        events.push_back(event);
    }
    void on_input_gain(std::uint64_t first_symbol_index, float factor) noexcept override
    {
        TapEvent event{};
        event.kind = TapEvent::Kind::gain;
        event.index = first_symbol_index;
        event.factor = factor;
        events.push_back(event);
    }
    void on_burst_begin(const BodyReceiveBurstContext& burst) noexcept override
    {
        TapEvent event{};
        event.kind = TapEvent::Kind::begin;
        event.snapshot = snapshot_burst(burst, capture_sample, false);
        events.push_back(event);
    }
    void on_block_complete(std::size_t block_index) noexcept override
    {
        TapEvent event{};
        event.kind = TapEvent::Kind::block;
        event.index = block_index;
        events.push_back(event);
    }
    void on_burst_ended(const BodyReceiveBurstEnd& end) noexcept override
    {
        TapEvent event{};
        event.kind = TapEvent::Kind::end;
        event.end = BurstEnd{end.reason, end.eom_found, end.blocks_completed, end.message_bits, end.locked_blocks, capture_sample};
        events.push_back(event);
    }
};

// A burst played through the receive stream once: its tap events, its audio as a host's
// capture ring would hold it, and the truth.
struct RecordedBurst
{
    std::vector<TapEvent> events{};
    std::vector<float> audio{};
    std::vector<std::uint8_t> payload{};
    std::size_t begin_at{}; // the index of the begin event
    std::size_t end_at{};   // the index of the end event

    [[nodiscard]] const BurstSnapshot& snapshot() const { return events[begin_at].snapshot; }
    // Where the burst began: the stamp less the receiver's lag on reporting it.
    [[nodiscard]] std::uint64_t begun_at() const { return snapshot().capture_sample - snapshot().begin_lag_samples; }
    [[nodiscard]] const BurstEnd& end() const { return events[end_at].end; }
    // The event index just past the completion of block `block`: replaying [0, block_at(b))
    // delivers b + 1 complete blocks.
    [[nodiscard]] std::size_t block_at(std::size_t block) const
    {
        for (std::size_t i = 0U; i < events.size(); ++i)
        {
            if (events[i].kind == TapEvent::Kind::block && events[i].index == block)
            {
                return i + 1U;
            }
        }
        return events.size();
    }
};

// A cycle counter that advances one cycle a read: under a budget of one cycle the stream's
// preamble training yields after every step, as a loaded processor makes it.
std::uint32_t one_cycle_a_read() noexcept
{
    static std::uint32_t cycles = 0U;
    return ++cycles;
}

// How a recording feeds the receive stream: the preamble training's budget, in cycles of
// one_cycle_a_read (0: the training finishes in one stride), and the blocks' sizes (240
// samples, or random sizes up to largest_split_block from a seed).
struct RecordFeed
{
    std::uint32_t preamble_budget_cycles{};
    std::uint32_t split_seed{};
    ReceiveGeometry geometry{::modem_test::embedded_geometry}; // the receiver's ring and scratch
};
// The geometries the round-4 cases record on: the embedded reference and the hosts' (what ships on the PC).
[[nodiscard]] RecordFeed feed_on(bool host)
{
    RecordFeed feed{};
    feed.geometry = host ? ::modem_test::host_geometry : ::modem_test::embedded_geometry;
    return feed;
}
constexpr std::size_t largest_split_block = 960U;
// The pseudo-random sequences' generator in this file (a linear congruential one, Numerical
// Recipes' constants).
constexpr std::uint32_t lcg_multiplier = 1664525U;
constexpr std::uint32_t lcg_increment = 1013904223U;

// A capture played through the receive stream: nullopt when the receiver never began a
// burst in it or never ended one (a capture too noisy to acquire).
std::optional<RecordedBurst> try_record_audio(std::vector<float> audio, std::vector<std::uint8_t> payload, const RecordFeed& feed = {})
{
    RecordedBurst burst;
    burst.payload = std::move(payload);
    burst.audio = std::move(audio);

    ReceiveStreamStorage storage{feed.geometry};
    auto stream = std::make_unique<BodyReceiveStream>();
    BodyReceiveStreamConfig config{};
    config.seed_channel_estimate = true; // the preamble channel seed the windows decode from
    if (feed.preamble_budget_cycles != 0U)
    {
        config.cycle_counter = &one_cycle_a_read;
        config.preamble_callback_budget_cycles = feed.preamble_budget_cycles;
    }
    REQUIRE(stream->initialize(config, storage.workspace()).is_ok());
    RecordingTap tap;
    stream->set_burst_tap(&tap);
    DiscardingSink sink;
    const std::span<const float> audio_view{burst.audio};
    std::uint32_t state = feed.split_seed;
    for (std::size_t offset = 0U; offset < audio_view.size();)
    {
        std::size_t size = audio_block_samples;
        if (feed.split_seed != 0U)
        {
            state = state * lcg_multiplier + lcg_increment;
            size = 1U + state % largest_split_block;
        }
        tap.capture_sample = offset;
        const SampleSpan block = audio_view.subspan(offset, std::min(size, audio_view.size() - offset));
        REQUIRE(stream->process_audio_block(block, sink).is_ok());
        offset += block.size();
    }
    burst.events = std::move(tap.events);

    bool begun = false;
    bool ended = false;
    for (std::size_t i = 0U; i < burst.events.size() && !ended; ++i)
    {
        if (!begun && burst.events[i].kind == TapEvent::Kind::begin)
        {
            burst.begin_at = i;
            begun = true;
        }
        else if (begun && burst.events[i].kind == TapEvent::Kind::end)
        {
            burst.end_at = i;
            ended = true;
        }
    }
    if (!begun || !ended)
    {
        return std::nullopt;
    }
    return burst;
}

RecordedBurst record_audio(std::vector<float> audio, std::vector<std::uint8_t> payload, const RecordFeed& feed = {})
{
    auto burst = try_record_audio(std::move(audio), std::move(payload), feed);
    REQUIRE(burst.has_value());
    return std::move(burst).value_or(RecordedBurst{});
}

// A burst from the transmitter on a silent line, half a second of it before the burst and
// two seconds after.
RecordedBurst record(BodyMode mode, std::size_t payload_octets, const RecordFeed& feed = {})
{
    WaveformSpec spec;
    spec.mode = mode;
    spec.random_payload_bytes = payload_octets;
    spec.seed = waveform_seed;
    const auto made = make_test_waveform(spec);
    REQUIRE(made.error().is_ok());
    const auto& waveform = made.value();

    std::vector<float> audio(lead_samples, 0.0F);
    audio.insert(audio.end(), waveform.audio.begin(), waveform.audio.end());
    audio.insert(audio.end(), tail_samples, 0.0F);
    return record_audio(std::move(audio), waveform.bursts.front().payload, feed);
}

// The host's DTE side: what the class delivered and which bursts it settled.
struct CollectingSink final : DecodeSink
{
    std::vector<std::uint8_t> received{};
    std::size_t settled{};
    BurstId last_settled{};
    bool refuse{}; // a late burst or a full ring: nothing is taken

    std::vector<std::vector<std::uint8_t>> alternates{}; // the candidates offered after the burst's octets
    std::vector<::modem::m110a::AlternateLabel> alternate_labels{};
    std::vector<std::size_t> alternate_indices{};
    [[nodiscard]] std::size_t alternate_octets(BurstId /*burst*/, std::span<const std::uint8_t> candidate, std::size_t index, const ::modem::m110a::AlternateLabel& label) noexcept override
    {
        alternates.emplace_back(candidate.begin(), candidate.end());
        alternate_labels.push_back(label);
        alternate_indices.push_back(index);
        return candidate.size();
    }
    BurstId refuse_burst{};     // refuse this burst's octets only (0: none)
    std::size_t take_at_most{}; // take at most this many octets a call (0: all)
    [[nodiscard]] std::size_t octets(BurstId burst, std::span<const std::uint8_t> chunk) noexcept override
    {
        if (refuse || (refuse_burst != 0U && burst == refuse_burst))
        {
            return 0U;
        }
        const auto taken = take_at_most != 0U ? std::min(take_at_most, chunk.size()) : chunk.size();
        received.insert(received.end(), chunk.begin(), chunk.begin() + ::modem::common::to_offset(taken));
        return taken;
    }
    void burst_settled(BurstId burst) noexcept override
    {
        ++settled;
        last_settled = burst;
    }
};

// One window the primary lane decoded: the blocks it ran and emitted, and the decode.
struct DecodedWindow
{
    WindowSpan window{};
    TurboWindowDecode decode{};
};

// The class under a host that replays a recording into it and runs every window due.
struct Rig
{
    CollectingSink sink{};
    StreamingBurstDecoder decoder;
    bool two_threads{};                              // a plan's second job runs on another thread
    bool fail_primary{};                             // the host's job for the primary fails (its decode is not run)
    bool fail_second{};                              // the same for the second lane
    std::optional<std::size_t> fail_second_window{}; // the second lane's job fails on this window of its own (0-based) only
    bool flatter_second_after_failure{};             // after that failure the second lane's decodes read a perfect quality (the arbiter would take them)
    std::size_t second_jobs{};
    std::size_t corrupt_second_bits{}; // bit errors put into each of the second lane's decodes (its first bits), the EOM untouched
    bool hide_second_eom{};            // the second lane's window decodes read no EOM (the class's own whole decode of the lane still does)
    std::vector<BeginReport> begins{};
    std::vector<PlanResult> plans{}; // the results that carried a plan or a finalize edge
    std::vector<WindowReport> reports{};
    std::vector<DecodedWindow> primary_windows{};  // each window the primary lane decoded, with its span
    std::optional<std::size_t> first_plan_block{}; // the block whose completion planned the first window

    explicit Rig(const StreamingBurstDecoderOptions& options = {}) : decoder(sink, options) {}

    WindowReport run(const WindowPlan& plan)
    {
        std::array<TurboWindowDecode, lane_count> decodes{};
        const auto job = [&](std::size_t index)
        {
            const auto& planned = ::modem::common::at(plan.jobs, ::modem::common::to_offset(index));
            auto& out = ::modem::common::at(decodes, ::modem::common::to_offset(index));
            const bool skip = planned.lane == LaneId::primary ? fail_primary : fail_second;
            bool flatter = false;
            bool fail_this = false; // the decode runs (the lane's decoder is configured, its carry stale) and is reported failed
            if (planned.lane == LaneId::second)
            {
                fail_this = fail_second_window && *fail_second_window == second_jobs;
                flatter = flatter_second_after_failure && fail_second_window && second_jobs > *fail_second_window;
                ++second_jobs;
            }
            if (!skip)
            {
                [[maybe_unused]] const bool ok = decoder.run_job(planned, out);
                if (ok && planned.lane == LaneId::second && corrupt_second_bits != 0U)
                {
                    for (std::size_t bit = 0U; bit < std::min(corrupt_second_bits, out.bits.size()); ++bit)
                    {
                        out.bits[bit] ^= 1U;
                    }
                }
                if (ok && planned.lane == LaneId::second && hide_second_eom)
                {
                    out.eom_bit = out.bits.size();
                    out.eom_bit_errors = 99U;
                    out.exact_eom_flush = false;
                }
                if (fail_this)
                {
                    out.ok = false;
                }
                if (ok && flatter)
                {
                    out.quality.mismatches = 0U; // reads better than the primary's: the arbiter would switch to it
                    out.quality.compared = std::max<std::size_t>(out.quality.compared, 1U);
                }
            }
        };
        if (two_threads && plan.job_count == 2U)
        {
            std::thread other([&] { job(1U); });
            job(0U);
            other.join();
        }
        else
        {
            for (std::size_t index = 0U; index < plan.job_count; ++index)
            {
                job(index);
            }
        }
        if (plan.job_count > 0U && !fail_primary)
        {
            primary_windows.push_back({plan.jobs.front().request.window, decodes.front()});
        }
        reports.push_back(decoder.commit_window(plan, std::span<const TurboWindowDecode>{decodes}.first(plan.job_count)));
        return reports.back();
    }

    // The window due now, if any: plan, run, commit. False when nothing was planned.
    bool step()
    {
        auto result = decoder.plan_window();
        if (result.plan || result.finalize_started || result.finalize_done || result.second_dropped_behind)
        {
            plans.push_back(result);
        }
        if (!result.plan)
        {
            return false;
        }
        run(*result.plan);
        return true;
    }

    // Every window due now: plan, run, commit, until nothing is planned.
    void pump()
    {
        while (step())
        {
        }
    }

    // The host's answer to an audio request: the recording's samples of the range the class
    // asked for (its end clamped to what was recorded), with the capture window's flags.
    // The completion job (D9) whose selection ran and whose pass is still to run: the rig
    // serves the two halves on two requests, as the class once asked for them, so a case
    // can look between them. The pass's request is the rig's own: the job's window under
    // another sequence.
    std::shared_ptr<::modem::m110a::BurstCompletion> pending_job;
    static constexpr std::uint32_t pass_sequence_offset = 1000U;

    [[nodiscard]] AudioRequest pass_request() const
    {
        auto request = pending_job->request();
        request.kind = AudioRequestKind::second_pass;
        request.sequence += pass_sequence_offset;
        return request;
    }

    RouteReport serve(const AudioRequest& request, const RecordedBurst& burst, bool truncated = false, bool dropped = false, bool empty = false)
    {
        if (request.kind == AudioRequestKind::second_pass && !pending_job)
        {
            // A long burst's pass: its job decided at the hand-off and waits for the audio.
            RouteReport report{};
            const auto first = ::modem::common::narrow<std::size_t>(request.first_sample);
            const auto last = std::min(::modem::common::narrow<std::size_t>(request.last_sample), burst.audio.size());
            std::vector<float> capture;
            if (first < last)
            {
                capture.assign(burst.audio.begin() + ::modem::common::to_offset(first), burst.audio.begin() + ::modem::common::to_offset(last));
            }
            static_cast<void>(decoder.complete_audio(request, capture, CaptureWindow{request.first_sample, request.last_sample, truncated, dropped}));
            auto job = decoder.runnable_job();
            if (!job)
            {
                return report;
            }
            if (empty)
            {
                job->drop_audio();
            }
            job->run_passes(decoder.completion_workspace());
            report.second_passed = true;
            report.second_pass = job->second_pass_outcome();
            decoder.job_done(job);
            return report;
        }
        if (request.kind == AudioRequestKind::second_pass)
        {
            RouteReport report{};
            if (request.sequence != pass_request().sequence)
            {
                return report; // another sequence: nothing of the job's
            }
            pending_job->override_window(CaptureWindow{request.first_sample, request.last_sample, truncated, dropped});
            if (empty)
            {
                pending_job->drop_audio();
            }
            pending_job->run_passes(decoder.completion_workspace());
            report.second_passed = true;
            report.second_pass = pending_job->second_pass_outcome();
            decoder.job_done(pending_job);
            pending_job.reset();
            return report;
        }
        const auto first = ::modem::common::narrow<std::size_t>(request.first_sample);
        const auto last = std::min(::modem::common::narrow<std::size_t>(request.last_sample), burst.audio.size());
        std::vector<float> capture;
        if (first < last)
        {
            capture.assign(burst.audio.begin() + ::modem::common::to_offset(first), burst.audio.begin() + ::modem::common::to_offset(last));
        }
        auto report = decoder.complete_audio(request, capture, CaptureWindow{request.first_sample, request.last_sample, truncated, dropped});
        if (request.kind != AudioRequestKind::selection)
        {
            return report;
        }
        auto job = decoder.runnable_job();
        if (!job)
        {
            return report; // no job took that audio
        }
        job->run_selection(decoder.completion_workspace());
        report.selected = true;
        report.selection = job->selection_outcome();
        if (job->second_pass_pending())
        {
            pending_job = job;
            static_cast<void>(decoder.drain_deliveries());
        }
        else
        {
            decoder.job_done(job);
        }
        return report;
    }

    // The pass half on audio of the case's own (a clipped copy), in the job's window.
    RouteReport serve_pass_audio(const AudioRequest& request, std::vector<float>& audio)
    {
        RouteReport report{};
        if (!pending_job || request.sequence != pass_request().sequence)
        {
            return report;
        }
        pending_job->take_audio(audio, CaptureWindow{request.first_sample, request.last_sample, false, false});
        pending_job->run_passes(decoder.completion_workspace());
        report.second_passed = true;
        report.second_pass = pending_job->second_pass_outcome();
        decoder.job_done(pending_job);
        pending_job.reset();
        return report;
    }

    // The outstanding request of `kind`, or nullopt when the class asks for something else or nothing.
    [[nodiscard]] std::optional<AudioRequest> request_of(AudioRequestKind kind) const
    {
        if (kind == AudioRequestKind::second_pass)
        {
            if (pending_job)
            {
                return pass_request();
            }
            // A long burst's pass: the job's own request, decided at the hand-off.
            auto request = decoder.audio_request();
            if (request && request->kind == AudioRequestKind::selection && decoder.second_pass_pending())
            {
                request->kind = AudioRequestKind::second_pass;
                return request;
            }
            return std::nullopt;
        }
        const auto request = decoder.audio_request();
        if (request && request->kind == kind)
        {
            return request;
        }
        return std::nullopt;
    }

    // The same, for a request that must be there.
    [[nodiscard]] AudioRequest require_request(AudioRequestKind kind) const
    {
        const auto request = request_of(kind);
        REQUIRE(request.has_value());
        return request.value_or(AudioRequest{});
    }

    RouteReport serve_selection(const RecordedBurst& burst, bool truncated = false, bool dropped = false) { return serve(require_request(AudioRequestKind::selection), burst, truncated, dropped); }

    RouteReport serve_second_pass(const RecordedBurst& burst, bool truncated = false, bool dropped = false) { return serve(require_request(AudioRequestKind::second_pass), burst, truncated, dropped); }

    // Replays events [from, to) of the recording into a lane, pumping after each block; a
    // burst's end is delivered without a pump, so a case can look between the two.
    void replay(const RecordedBurst& burst, LaneId lane, BurstId id, std::size_t from, std::size_t to, const std::function<void(BurstSnapshot&)>& adjust = {})
    {
        for (std::size_t i = from; i < std::min(to, burst.events.size()); ++i)
        {
            const auto& event = burst.events[i];
            switch (event.kind)
            {
            case TapEvent::Kind::symbol:
            {
                const std::array<IQSample, 2U> pair{event.early, event.on_time};
                decoder.symbols(lane, event.index, pair);
                break;
            }
            case TapEvent::Kind::gain:
                decoder.input_gain(lane, event.index, event.factor);
                break;
            case TapEvent::Kind::begin:
            {
                auto snapshot = event.snapshot;
                if (adjust)
                {
                    adjust(snapshot);
                }
                begins.push_back(decoder.begin(lane, id, snapshot));
                break;
            }
            case TapEvent::Kind::block:
            {
                decoder.block_complete(lane, static_cast<std::size_t>(event.index));
                const auto before = reports.size();
                pump();
                if (!first_plan_block && reports.size() > before)
                {
                    first_plan_block = event.index;
                }
                break;
            }
            case TapEvent::Kind::end:
                decoder.end(lane, event.end);
                break;
            }
        }
    }

    // The whole recording into a lane, its end included, and the finalize after it.
    void replay_all(const RecordedBurst& burst, LaneId lane, BurstId id, const std::function<void(BurstSnapshot&)>& adjust = {})
    {
        replay(burst, lane, id, 0U, burst.end_at + 1U, adjust);
        pump();
    }

    [[nodiscard]] std::size_t held() const
    {
        std::size_t total = 0U;
        for (const auto& report : reports)
        {
            total += report.octets_held;
        }
        return total;
    }
    [[nodiscard]] std::size_t emitted() const
    {
        std::size_t total = 0U;
        for (const auto& report : reports)
        {
            total += report.octets_emitted;
        }
        return total;
    }
    [[nodiscard]] bool finalize_started() const
    {
        return std::ranges::any_of(plans, [](const PlanResult& result) { return result.finalize_started; });
    }
    [[nodiscard]] bool any_second_dropped_behind() const
    {
        return std::ranges::any_of(plans, [](const PlanResult& result) { return result.second_dropped_behind; });
    }
    [[nodiscard]] bool every_window_arbitrated() const
    {
        return !reports.empty() && std::ranges::all_of(reports, [](const WindowReport& report) { return report.arbitrated && report.lanes[0].decoded && report.lanes[1].decoded; });
    }
    [[nodiscard]] bool no_window_arbitrated() const
    {
        return std::ranges::none_of(reports, [](const WindowReport& report) { return report.arbitrated; });
    }
};

// The class with a capture ring, and the second pass on or off as the case says.
StreamingBurstDecoderOptions with_capture(bool second_pass)
{
    StreamingBurstDecoderOptions options{};
    options.capture_enabled = true;
    options.second_pass = second_pass;
    return options;
}

// ----------------------------------------------------------------------------- the second pass

constexpr BodyMode mode_150l{DataRate::bps150, BodyInterleave::long_block};
// 150 bps long-interleave bursts of these octets run 8, 9, 10 and 11 interleaver blocks (90 octets
// a block). A burst of at most 9 blocks delivers everything at its end today; the 10-block burst is
// the first whose first window is emitted while it runs.
constexpr std::size_t first_long_blocks = 8U;
constexpr std::size_t ten_block_octets = 830U;
constexpr std::size_t eleven_block_octets = 920U;
constexpr std::array<std::size_t, 4U> long_block_octets{650U, 740U, ten_block_octets, eleven_block_octets};
// A 2400 bps short-interleave burst of this many octets is 3 blocks, 2.4 s of body.
constexpr std::size_t weak_short_octets = 512U;
// The impaired captures' seeds: the payload's, and the channel's noise.
constexpr std::uint64_t impaired_payload_seed = 5U;
constexpr std::uint64_t impaired_channel_seed = 21U;
// Noise 3 dB over the signal in 3 kHz: a 150 bps burst still decodes there, and its re-encode
// agreement reads about 0.99, under the second pass's gate of 0.995.
constexpr float weak_long_snr_db = -3.0F;
// The pass's clock search stops at its grid's edge, 1000 ppm.
constexpr double second_pass_clock_limit_ppm = 1000.0;
// A burst of 8 blocks or more is long enough for the clock fit to land within this of the injected clock.
constexpr double long_clock_tolerance_ppm = 5.0;
// A gap a second into the burst, relocked a hundred symbols into the body and ten milliseconds of audio later.
constexpr std::uint64_t audio_samples_per_second = 48000U;
constexpr std::uint64_t relock_symbols_after_body_start = 100U;
constexpr std::uint64_t relock_audio_delay_samples = 480U;
// The clock and the signal-to-noise ratio of an impaired capture.
struct Impairment
{
    double clock_ppm{};
    float snr_db{};
};
// A short burst at 300 ppm and 14 dB: noisy, and still a strong product (agreement 0.9994).
constexpr Impairment strong_short_impairment{300.0, 14.0F};
// 512-octet 2400 bps short-interleave bursts whose product is weak (the agreement reads 0.9 to 0.95,
// or no exact EOM), found by searching clocks and signal-to-noise ratios with the seeds above. Their
// two candidates differ in bytes, or in the EOM flag, and rule C picks the second pass on some and
// the product on others. -600 ppm at 6 dB is the product over other bytes; +600 ppm at 6 dB was,
// only while pass 2 read a burst this short at the grid's 256 ppm edge.
struct WeakShortBurst
{
    const char* name{""};
    Impairment impairment{};
};
constexpr std::array<WeakShortBurst, 3U> weak_short_bursts{{
    {"+300 ppm at 5 dB", {300.0, 5.0F}},
    {"-600 ppm at 6 dB", {-600.0, 6.0F}},
    {"-300 ppm at 5 dB", {-300.0, 5.0F}},
}};

// A burst from the transmitter with its clock warped and noise added, between the same lead and
// tail of line as `record` gives, played through the receive stream.
RecordedBurst record_impaired(BodyMode mode, std::size_t payload_octets, const Impairment& impairment, const RecordFeed& feed = {})
{
    ChannelSpec channel{};
    channel.snr_db = impairment.snr_db;
    channel.seed = impaired_channel_seed;
    auto signal = make_clocked_capture(mode, payload_octets, impaired_payload_seed, impairment.clock_ppm, lead_samples, tail_samples, channel);
    return record_audio(std::move(signal.capture), std::move(signal.payload), feed);
}

// The figures rule C and the gate read, from the counts an outcome carries.
PassFigure product_figure(const SecondPassOutcome& outcome)
{
    return PassFigure{outcome.product_exact_eom, AgreementCount{outcome.product_agreeing, outcome.product_counted}.ratio()};
}

PassFigure second_figure(const SecondPassOutcome& outcome)
{
    return PassFigure{outcome.second_exact_eom, AgreementCount{outcome.second_agreeing, outcome.second_counted}.ratio()};
}

// After a second pass that ran: both candidates' figures and a measured clock, rule C's choice
// from those figures, and exactly the chosen candidate at the sink.
void check_second_pass_delivery(const Rig& rig, const SecondPassOutcome& outcome)
{
    CHECK(outcome.ran);
    CHECK(outcome.skip == SecondPassSkip::none);
    CHECK(outcome.product_counted > 0U);
    CHECK(outcome.second_counted > 0U);
    CHECK(outcome.second_octets > 0U);
    CHECK(outcome.clock_windows > 0U);
    CHECK(outcome.clock_quality > 0.0F);
    CHECK(outcome.anchored); // the begin placed the preamble, inside the capture
    CHECK(std::fabs(outcome.clock_error_ppm) <= second_pass_clock_limit_ppm);
    CHECK(outcome.chose_second == (choose_two_pass(product_figure(outcome), second_figure(outcome)) == TwoPassChoice::second_pass));
    CHECK(rig.decoder.second_pass_outcome().chose_second == outcome.chose_second);
    CHECK(rig.decoder.second_pass_outcome().second_hash == outcome.second_hash);
    CHECK(rig.sink.received.size() == (outcome.chose_second ? outcome.second_octets : outcome.product_octets));
    CHECK(receive_prefix_fingerprint(rig.sink.received) == (outcome.chose_second ? outcome.second_hash : outcome.product_hash));
    CHECK_FALSE(rig.decoder.second_pass_pending());
    CHECK_FALSE(rig.decoder.audio_request().has_value());
    CHECK_FALSE(rig.decoder.owes_more());
    CHECK(rig.sink.settled == 1U);
    const auto& counters = rig.decoder.selection_counters();
    CHECK(counters.second_pass_runs == 1U);
    CHECK(counters.second_pass_chosen == (outcome.chose_second ? 1U : 0U));
    CHECK(counters.second_pass_failed == 0U);
    CHECK(counters.second_pass_dropped == 0U);
}

} // namespace

TEST_CASE("History options reject unsafe ring shapes before construction", "[streaming_burst_decoder][configuration]")
{
    StreamingBurstDecoderOptions options{};
    CHECK(::modem::m110a::validate_streaming_burst_options(options).is_ok());
    for (const auto size : {0U, 3U, 8191U})
    {
        options.history_symbols = size;
        CHECK(::modem::m110a::validate_streaming_burst_options(options).code == ::modem::common::StatusCode::invalid_argument);
    }
    options.history_symbols = (std::numeric_limits<std::size_t>::max() / 2U) + 1U;
    CHECK(::modem::m110a::validate_streaming_burst_options(options).code == ::modem::common::StatusCode::invalid_argument);

    options.history_symbols = 1U;
    REQUIRE(::modem::m110a::validate_streaming_burst_options(options).is_ok());
    CollectingSink sink;
    StreamingBurstDecoder decoder{sink, options};
    const std::array<IQSample, 4U> pairs{IQSample{1.0F, 0.0F}, IQSample{2.0F, 0.0F}, IQSample{3.0F, 0.0F}, IQSample{4.0F, 0.0F}};
    decoder.symbols(LaneId::primary, 0U, pairs);
    CHECK(decoder.tapped_history_sample(LaneId::primary, 1U, false) == pairs[2]);
    CHECK(decoder.tapped_history_sample(LaneId::primary, 1U, true) == pairs[3]);
}

TEST_CASE("A tapped phase seam aligns seeded history and later arrivals without changing on-time samples", "[streaming_burst_decoder][acquisition_half]")
{
    const auto early_half = GENERATE(false, true);
    const auto burst = record(mode_2400s, long_payload_octets);
    auto snapshot = burst.snapshot();
    constexpr std::uint64_t first_body = 100U;
    constexpr std::uint64_t begin_at = 150U;
    constexpr std::uint64_t seam = 200U;
    snapshot.first_body_symbol = first_body;
    snapshot.timing_alignment = {seam, early_half};
    Rig rig;
    const auto end = first_body + first_window_blocks * snapshot.plan.transmitted_symbols;
    for (std::uint64_t symbol = 0U; symbol < end; ++symbol)
    {
        if (symbol == begin_at)
        {
            REQUIRE(rig.decoder.begin(LaneId::primary, first_burst, snapshot).armed);
        }
        const std::array<IQSample, 2U> pair{IQSample{::modem::common::as_real(2U * symbol), 0.0F}, IQSample{::modem::common::as_real(2U * symbol + 1U), 0.0F}};
        rig.decoder.symbols(LaneId::primary, symbol, pair);
    }
    rig.decoder.block_complete(LaneId::primary, first_window_blocks - 1U);
    const auto planned = rig.decoder.plan_window();
    REQUIRE(planned.plan.has_value());
    const auto& request = planned.plan->jobs[0].request;
    const auto first = first_body - request.first_body_symbol;
    for (std::size_t half = 0U; half < request.stream.size(); ++half)
    {
        const auto absolute = 2U * first + half;
        const auto expected = early_half && absolute / 2U < seam ? absolute - 1U : absolute;
        CHECK(request.stream[half] == IQSample{::modem::common::as_real(expected), 0.0F});
    }
}

TEST_CASE("Paired lanes retain independent acquisition halves and seams", "[streaming_burst_decoder][acquisition_half][lanes]")
{
    const auto primary_early = GENERATE(false, true);
    const auto second_early = GENERATE(false, true);
    const auto burst = record(mode_2400s, long_payload_octets);
    auto primary = burst.snapshot();
    constexpr std::uint64_t first_body = 100U;
    constexpr std::uint64_t begin_at = 150U;
    constexpr std::uint64_t primary_seam = 200U;
    constexpr std::uint64_t second_seam = 220U;
    constexpr std::uint64_t second_marker = 100000U;
    primary.first_body_symbol = first_body;
    primary.timing_alignment = {primary_seam, primary_early};
    auto second = primary;
    second.timing_alignment = {second_seam, second_early};
    Rig rig;
    const auto end = first_body + first_window_blocks * primary.plan.transmitted_symbols;
    for (std::uint64_t symbol = 0U; symbol < end; ++symbol)
    {
        if (symbol == begin_at)
        {
            CHECK_FALSE(rig.decoder.begin(LaneId::second, first_burst, second).paired);
            const auto begun = rig.decoder.begin(LaneId::primary, first_burst, primary);
            REQUIRE(begun.armed);
            REQUIRE(begun.paired);
        }
        for (const auto lane : {LaneId::primary, LaneId::second})
        {
            const auto marker = lane == LaneId::second ? second_marker : 0U;
            const std::array<IQSample, 2U> pair{IQSample{::modem::common::as_real(marker + 2U * symbol), 0.0F}, IQSample{::modem::common::as_real(marker + 2U * symbol + 1U), 0.0F}};
            rig.decoder.symbols(lane, symbol, pair);
        }
    }
    rig.decoder.block_complete(LaneId::primary, first_window_blocks - 1U);
    rig.decoder.block_complete(LaneId::second, first_window_blocks - 1U);
    const auto planned = rig.decoder.plan_window();
    REQUIRE(planned.plan.has_value());
    REQUIRE(planned.plan->job_count == 2U);
    for (const auto& job : planned.plan->jobs)
    {
        const auto is_second = job.lane == LaneId::second;
        const auto early = is_second ? second_early : primary_early;
        const auto seam = is_second ? second_seam : primary_seam;
        const auto marker = is_second ? second_marker : 0U;
        const auto& request = job.request;
        const auto first = first_body - request.first_body_symbol;
        for (std::size_t half = 0U; half < request.stream.size(); ++half)
        {
            const auto absolute = 2U * first + half;
            const auto expected = marker + (early && absolute / 2U < seam ? absolute - 1U : absolute);
            CHECK(request.stream[half] == IQSample{::modem::common::as_real(expected), 0.0F});
        }
    }
}

TEST_CASE("A burst streams a window once its blocks and a look-ahead block are complete, and its finalize ends at the EOM", "[streaming_burst_decoder]")
{
    const auto burst = record(mode_2400s, long_payload_octets);
    REQUIRE(burst.end().blocks_completed > first_window_blocks);
    Rig rig;

    // While the burst runs: the first window at exactly first_window_blocks complete blocks.
    rig.replay(burst, LaneId::primary, first_burst, 0U, burst.end_at);
    REQUIRE(rig.begins.size() == 1U);
    CHECK(rig.begins[0].route == BurstRoute::windowed);
    CHECK(rig.begins[0].armed);
    CHECK_FALSE(rig.begins[0].paired);
    REQUIRE(rig.first_plan_block.has_value());
    CHECK(rig.first_plan_block.value_or(0U) == first_window_blocks - 1U);
    REQUIRE(!rig.reports.empty());
    CHECK(rig.reports[0].lanes[0].decoded);
    CHECK_FALSE(rig.reports[0].arbitrated);
    CHECK(rig.reports[0].octets_emitted > 0U);
    CHECK(rig.reports[0].octets_held == 0U);
    CHECK_FALSE(rig.reports[0].windows_done);
    CHECK(rig.sink.received.size() == rig.emitted());
    CHECK(rig.decoder.next_emit_block() == window_emit_blocks * rig.reports.size());
    CHECK(rig.decoder.owes_more());
    CHECK(rig.sink.settled == 0U);
    CHECK_FALSE(rig.decoder.audio_request().has_value()); // no capture ring: nothing is held

    // The end, on the receiver's EOM: the finalize runs the remaining windows to the EOM.
    const auto windows_while_running = rig.reports.size();
    rig.replay(burst, LaneId::primary, first_burst, burst.end_at, burst.end_at + 1U);
    REQUIRE(burst.end().eom_found);
    CHECK(rig.decoder.ended());
    CHECK(rig.decoder.owes_more());
    rig.pump();
    CHECK(rig.finalize_started());
    CHECK(rig.reports.size() > windows_while_running);
    CHECK(rig.reports.back().windows_done);
    CHECK(rig.reports.back().range.message_ended);
    CHECK(rig.decoder.finalized());
    CHECK_FALSE(rig.decoder.armed());
    CHECK_FALSE(rig.decoder.owes_more());
    CHECK(rig.sink.settled == 1U);
    CHECK(rig.sink.last_settled == first_burst);
    CHECK(rig.sink.received == burst.payload);
    CHECK(std::ranges::equal(rig.decoder.emitted_payload(), burst.payload));
    CHECK_FALSE(rig.decoder.plan_window().plan.has_value());
}

TEST_CASE("A burst shorter than a window is decoded whole in its finalize", "[streaming_burst_decoder]")
{
    const auto burst = record(mode_600l, short_payload_octets);
    Rig rig;
    rig.replay(burst, LaneId::primary, first_burst, 0U, burst.end_at + 1U);
    CHECK_FALSE(rig.first_plan_block.has_value());
    CHECK(rig.reports.empty());
    CHECK(rig.sink.received.empty());
    rig.pump();
    REQUIRE(!rig.plans.empty());
    CHECK(rig.plans.front().finalize_started);
    REQUIRE(rig.reports.size() == 1U);
    CHECK(rig.reports[0].windows_done);
    CHECK(rig.sink.received == burst.payload);
    CHECK(rig.sink.settled == 1U);
    CHECK_FALSE(rig.decoder.owes_more());
}

TEST_CASE("The second receiver's lane pairs with the primary's burst, and one plan's jobs run on two threads", "[streaming_burst_decoder]")
{
    const auto burst = record(mode_2400s, long_payload_octets);
    Rig rig;
    rig.two_threads = true;

    // The second receiver runs just ahead of the primary: its burst is there first, unpaired,
    // and its end comes after the primary's.
    rig.replay(burst, LaneId::second, first_burst, 0U, burst.end_at);
    REQUIRE(rig.begins.size() == 1U);
    CHECK_FALSE(rig.begins[0].paired);
    CHECK(rig.reports.empty());
    CHECK_FALSE(rig.decoder.lane_in_burst(LaneId::second));

    // The primary's begin completes the pair; every window is decoded by both lanes.
    rig.replay(burst, LaneId::primary, first_burst, 0U, burst.end_at + 1U);
    REQUIRE(rig.begins.size() == 2U);
    CHECK(rig.begins[1].armed);
    CHECK(rig.begins[1].paired);
    CHECK(rig.begins[1].pair_distance_samples == 0U);
    CHECK(rig.every_window_arbitrated());

    // The finalize waits for the second receiver's end, then decodes with both lanes.
    rig.pump();
    CHECK_FALSE(rig.finalize_started());
    rig.replay(burst, LaneId::second, first_burst, burst.end_at, burst.end_at + 1U);
    rig.pump();
    CHECK(rig.finalize_started());
    CHECK(rig.every_window_arbitrated());
    CHECK(rig.reports.back().windows_done);
    CHECK(rig.reports.back().dual.windows == rig.reports.size());
    CHECK(rig.sink.received == burst.payload);
    CHECK(rig.sink.settled == 1U);
}

TEST_CASE("The finalize waits for the second lane's end no longer than the host's wait", "[streaming_burst_decoder]")
{
    const auto burst = record(mode_2400s, long_payload_octets);
    Rig rig;
    rig.replay(burst, LaneId::second, first_burst, 0U, burst.end_at); // every block, no end
    rig.replay(burst, LaneId::primary, first_burst, 0U, burst.end_at + 1U);
    REQUIRE(rig.begins.size() == 2U);
    REQUIRE(rig.begins[1].paired);
    rig.pump();
    CHECK_FALSE(rig.finalize_started());
    CHECK(rig.decoder.owes_more());
    rig.decoder.second_lane_wait_expired();
    rig.pump();
    CHECK(rig.finalize_started());
    CHECK(rig.reports.back().windows_done);
    CHECK(rig.sink.received == burst.payload);
    CHECK(rig.sink.settled == 1U);
}

TEST_CASE("A second lane that falls behind the primary leaves the burst", "[streaming_burst_decoder]")
{
    const auto burst = record(mode_2400s, long_payload_octets);
    Rig rig;
    rig.replay(burst, LaneId::second, first_burst, 0U, burst.block_at(3U)); // four blocks, then nothing more
    rig.replay_all(burst, LaneId::primary, first_burst);
    REQUIRE(rig.begins.size() == 2U);
    CHECK(rig.begins[1].paired);
    CHECK(rig.any_second_dropped_behind());
    CHECK_FALSE(rig.decoder.lane_in_burst(LaneId::second));
    CHECK(rig.no_window_arbitrated());
    CHECK(rig.sink.received == burst.payload);
    CHECK(rig.sink.settled == 1U);
}

TEST_CASE("A second lane that leaves the burst after its first window has an incomplete product: no candidate", "[streaming_burst_decoder][lanes]")
{
    // item 1: the lane's product stops growing where it leaves; a short prefix read as
    // complete would be judged against the whole message and can read better on the screen.
    // The burst runs past a second window, so the second lane falls behind while it runs.
    // deliver_all puts every judged candidate in the sink, so a judged prefix would arrive.
    const auto burst = record(mode_2400s, 3U * long_payload_octets / 2U);
    auto options = with_capture(false);
    options.lane_selection_options.deliver_all = true;
    Rig rig{options};
    rig.replay(burst, LaneId::second, first_burst, 0U, burst.block_at(first_window_blocks + 1U)); // the first window, then nothing more
    rig.replay_all(burst, LaneId::primary, first_burst);
    REQUIRE(rig.begins.size() == 2U);
    REQUIRE(rig.begins[1].paired);
    CHECK(rig.any_second_dropped_behind());
    CHECK_FALSE(rig.no_window_arbitrated()); // the first window had both lanes
    rig.pump();
    CHECK(rig.sink.received.empty()); // held for the selection
    static_cast<void>(rig.serve_selection(burst));
    const auto& selection = rig.decoder.lane_selection();
    CAPTURE(selection.octets[0], selection.octets[1], selection.judged, selection.order_count, rig.sink.alternates.size());
    CHECK(selection.ran);
    REQUIRE(selection.octets[1] > 0U);
    CHECK(selection.octets[1] < burst.payload.size()); // the prefix it decoded before it left
    CHECK(std::ranges::find(std::span{selection.order.data(), selection.order_count}, std::size_t{1}) ==
          std::span{selection.order.data(), selection.order_count}.end()); // never judged, so never in the order
    CHECK(std::ranges::none_of(rig.sink.alternates, [&](const std::vector<std::uint8_t>& alternate) { return alternate.size() == selection.octets[1]; }));
    CHECK(rig.sink.received.size() == burst.payload.size());
    CHECK((rig.sink.received == burst.payload));
}

TEST_CASE("A lane whose job fails stays in the burst with no decode of that window; the primary's failure ends the windows", "[streaming_burst_decoder]")
{
    const auto burst = record(mode_2400s, long_payload_octets);

    SECTION("the second lane")
    {
        // Two-lane D2: the second lane's failed window is reported, but the lane stays in
        // the burst (its product is incomplete and no candidate) so it can outlive the
        // primary's loss of lock.
        Rig rig;
        rig.fail_second = true;
        rig.replay(burst, LaneId::second, first_burst, 0U, burst.end_at);
        rig.replay(burst, LaneId::primary, first_burst, 0U, burst.end_at + 1U);
        rig.replay(burst, LaneId::second, first_burst, burst.end_at, burst.end_at + 1U);
        rig.pump();
        REQUIRE(!rig.reports.empty());
        CHECK(rig.reports[0].second_dropped);
        CHECK_FALSE(rig.reports[0].arbitrated);
        CHECK_FALSE(rig.reports[0].lanes[1].decoded);
        CHECK(rig.no_window_arbitrated());
        CHECK(rig.sink.received == burst.payload);
        CHECK(rig.sink.settled == 1U);
        CHECK_FALSE(rig.decoder.lane_selection().ran);
    }

    SECTION("the primary")
    {
        Rig rig;
        rig.fail_primary = true;
        rig.replay(burst, LaneId::primary, first_burst, 0U, burst.end_at);
        REQUIRE(rig.reports.size() == 1U);
        CHECK(rig.reports[0].primary_failed);
        CHECK(rig.reports[0].windows_done);
        CHECK_FALSE(rig.decoder.armed());
        CHECK(rig.sink.received.empty());
        // Owing nothing more, the burst settles at its end.
        rig.replay(burst, LaneId::primary, first_burst, burst.end_at, burst.end_at + 1U);
        CHECK(rig.sink.settled == 1U);
        rig.pump();
        CHECK(rig.reports.size() == 1U);
    }
}

TEST_CASE("A held burst the next burst's begin cuts short has incomplete lane products: no candidate", "[streaming_burst_decoder][lanes]")
{
    // item 4: the windows still to run are never run, so each lane's product is a prefix
    // of the message; read as complete it would be judged against the whole-burst decode.
    const auto held = record(mode_2400s, long_payload_octets);
    const auto next = record(mode_2400s, short_payload_octets);
    auto options = with_capture(false);
    options.lane_selection_options.deliver_all = true; // a judged prefix would reach the sink
    Rig rig{options};
    const auto cut = held.block_at(first_window_blocks + 2U); // past the first window, before the end
    rig.replay(held, LaneId::second, first_burst, 0U, cut);
    rig.replay(held, LaneId::primary, first_burst, 0U, cut);
    REQUIRE(rig.begins.size() == 2U);
    REQUIRE(rig.begins[1].paired);
    REQUIRE_FALSE(rig.no_window_arbitrated());
    rig.replay(next, LaneId::primary, second_burst, 0U, next.begin_at + 1U); // a new preamble while the burst runs
    REQUIRE(rig.begins.size() == 3U);
    REQUIRE(rig.begins.back().completion_queued);
    REQUIRE(rig.begins.back().completion_cut_short);

    rig.pump();
    REQUIRE(rig.serve_selection(held).selected);
    const auto& counters = rig.decoder.selection_counters();
    CAPTURE(counters.lanes_compared, counters.lanes_incomplete, rig.decoder.lane_selection().ran, rig.sink.received.size(), rig.sink.alternates.size());
    CHECK(counters.lanes_compared == 1U);
    CHECK(counters.lanes_incomplete == 1U); // neither lane's prefix is a candidate
    CHECK(rig.sink.alternates.empty());
    CHECK_FALSE(rig.sink.received.empty());
    CHECK(rig.sink.received.size() < held.payload.size());
    CHECK(rig.sink.received.size() == rig.decoder.selection_outcome().whole_octets); // the capture's whole-burst decode
    CHECK(std::equal(rig.sink.received.begin(), rig.sink.received.end(), held.payload.begin()));
}

TEST_CASE("A short-interleave burst's output is held for the selection, and its capture's whole-burst decode delivers the message", "[streaming_burst_decoder]")
{
    // Run with the second pass off and on: this burst's product is strong, so the pass does not run and
    // the class delivers what it delivers with the pass off.
    const bool second_pass = GENERATE(false, true);
    const auto burst = record(mode_2400s, long_payload_octets);
    Rig rig{with_capture(second_pass)};

    rig.replay(burst, LaneId::primary, first_burst, 0U, burst.end_at);
    CHECK(rig.decoder.holding_for_selection());
    REQUIRE(!rig.reports.empty());
    CHECK(rig.reports[0].octets_held > 0U);
    CHECK(rig.emitted() == 0U);
    CHECK(rig.sink.received.empty());
    CHECK(rig.decoder.held_octets() == rig.held());
    CHECK_FALSE(rig.decoder.audio_request().has_value()); // not before the burst's end
    CHECK_FALSE(rig.decoder.selection_pending());

    // The end alone arms nothing: the windowed side is still running. Once its finalize is
    // done the burst's completion is a job (D9), and the job asks for the capture range.
    rig.replay(burst, LaneId::primary, first_burst, burst.end_at, burst.end_at + 1U);
    CHECK_FALSE(rig.decoder.selection_pending());
    CHECK_FALSE(rig.decoder.audio_request().has_value());
    rig.pump();
    CHECK(rig.decoder.selection_pending());
    CHECK(rig.decoder.jobs_outstanding() == 1U);
    REQUIRE(rig.decoder.audio_request().has_value());
    const auto request = rig.decoder.audio_request().value_or(AudioRequest{});
    CHECK(request.kind == AudioRequestKind::selection);
    CHECK(request.ready);
    CHECK_FALSE(request.open_ended);
    CHECK_FALSE(request.immediate);
    const auto lead = SerialBurstAudioCapture::lead_samples(BodyInterleave::short_block);
    const auto& snapshot = burst.snapshot();
    CHECK(request.first_sample == (snapshot.capture_sample >= lead ? snapshot.capture_sample - lead : 0U));
    const auto margin = burst.end().eom_found ? StreamingBurstDecoder::selection_margin_samples : 0U;
    CHECK(request.last_sample == burst.end().capture_sample + SerialBurstAudioCapture::tail_samples() + margin);
    CHECK(request.wait_samples == std::optional<std::uint64_t>{margin + StreamingBurstDecoder::tail_wait_samples});
    CHECK(rig.decoder.held_octets() == 0U); // the job holds the windows' octets now
    CHECK(rig.decoder.last_job() == nullptr);
    CHECK(rig.sink.received.empty());
    CHECK(rig.decoder.owes_more());
    CHECK(rig.sink.settled == 0U);

    // The host hands over the capture and runs the job: the whole-burst decode is judged
    // against the windows and one of them is delivered, whole.
    const auto report = rig.serve(request, burst);
    REQUIRE(report.selected);
    const auto& outcome = report.selection;
    CHECK(outcome.whole_decoded);
    CHECK(outcome.turbo_decoded);
    CHECK(outcome.windowed_octets == burst.payload.size());
    CHECK(outcome.whole_octets == burst.payload.size());
    CHECK(rig.sink.received == burst.payload);
    CHECK_FALSE(rig.decoder.holding_for_selection());
    CHECK(rig.decoder.held_octets() == 0U);
    CHECK_FALSE(rig.decoder.audio_request().has_value());
    CHECK(rig.decoder.selection_counters().selections == 1U);
    CHECK_FALSE(rig.decoder.owes_more());
    CHECK(rig.sink.settled == 1U);
    CHECK_FALSE(rig.decoder.second_pass_pending());
    CHECK_FALSE(rig.decoder.second_pass_outcome().ran);
    CHECK(rig.decoder.second_pass_outcome().skip == (second_pass ? SecondPassSkip::strong : SecondPassSkip::off));
    CHECK(rig.decoder.selection_counters().second_pass_runs == 0U);
}

TEST_CASE("A held burst that outgrows the capture streams what it held, and the rest goes straight to the sink", "[streaming_burst_decoder]")
{
    const bool second_pass = GENERATE(false, true);
    const auto burst = record(mode_2400s, long_payload_octets);
    auto options = with_capture(second_pass);
    options.capture_capacity_samples = 1U; // a ring no burst fits
    Rig rig{options};
    rig.replay(burst, LaneId::primary, first_burst, 0U, burst.block_at(first_window_blocks - 1U));
    REQUIRE(rig.reports.size() == 1U);
    const auto held = rig.decoder.held_octets();
    REQUIRE(held > 0U);

    // The capture position reaches the ring's end: the held output streams from here.
    const auto release = rig.decoder.tick(burst.snapshot().capture_sample).released;
    CHECK(release.released);
    CHECK(release.octets == held);
    CHECK(rig.sink.received.size() == held);
    CHECK_FALSE(rig.decoder.holding_for_selection());
    CHECK(rig.decoder.selection_counters().streamed_early == 1U);
    CHECK(rig.decoder.second_pass_outcome().skip == (second_pass ? SecondPassSkip::streamed : SecondPassSkip::off));
    CHECK_FALSE(rig.decoder.tick(burst.snapshot().capture_sample).released.released); // nothing held twice

    rig.replay(burst, LaneId::primary, first_burst, burst.block_at(first_window_blocks - 1U), burst.end_at + 1U);
    rig.pump();
    CHECK(rig.reports.back().octets_emitted > 0U);
    CHECK(rig.reports.back().octets_held == 0U);
    CHECK_FALSE(rig.decoder.audio_request().has_value());
    CHECK(rig.sink.received == burst.payload);
    CHECK(rig.sink.settled == 1U);
    CHECK(rig.decoder.selection_counters().second_pass_runs == 0U);
}

TEST_CASE("A held burst inside the capture is not released by the capture position", "[streaming_burst_decoder]")
{
    const bool second_pass = GENERATE(false, true);
    const auto burst = record(mode_2400s, long_payload_octets);
    auto options = with_capture(second_pass);
    options.capture_capacity_samples = 240U * 48000U; // the product's ring
    Rig rig{options};
    rig.replay(burst, LaneId::primary, first_burst, 0U, burst.block_at(first_window_blocks - 1U));
    REQUIRE(rig.decoder.held_octets() > 0U);
    CHECK_FALSE(rig.decoder.tick(burst.snapshot().capture_sample + 48000U).released.released);
    CHECK(rig.decoder.holding_for_selection());
    // Without a capacity the rule never fires (a host without a ring holds nothing anyway).
    Rig unbounded{with_capture(second_pass)};
    unbounded.replay(burst, LaneId::primary, first_burst, 0U, burst.block_at(first_window_blocks - 1U));
    CHECK_FALSE(unbounded.decoder.tick(burst.snapshot().capture_sample + 48000U * 1000U).released.released);
}

TEST_CASE("A new burst leaves the completion job of the one before it to run: nothing is dropped", "[streaming_burst_decoder][completion]")
{
    const bool second_pass = GENERATE(false, true);
    const auto burst = record(mode_2400s, long_payload_octets);
    Rig rig{with_capture(second_pass)};
    rig.replay_all(burst, LaneId::primary, first_burst);
    REQUIRE(rig.decoder.jobs_outstanding() == 1U); // the windows are done: the completion is a job
    REQUIRE(rig.decoder.held_octets() == 0U);
    REQUIRE(rig.decoder.audio_request().has_value());
    const auto request = rig.decoder.audio_request().value_or(AudioRequest{});

    const auto report = rig.decoder.begin(LaneId::primary, second_burst, burst.snapshot());
    CHECK_FALSE(report.completion_queued); // queued before the begin, at the finalize
    CHECK_FALSE(report.completion_cut_short);
    CHECK_FALSE(report.repair_withheld);
    CHECK_FALSE(report.hold_from_begin);
    CHECK(rig.decoder.burst() == second_burst);
    CHECK(rig.decoder.jobs_outstanding() == 1U);
    CHECK(rig.decoder.selection_counters().dropped == 0U);
    CHECK(rig.decoder.selection_counters().completion_jobs == 1U);
    CHECK(rig.sink.received.empty());

    // The job still asks for its audio, and delivers its burst after the new one began.
    REQUIRE(rig.decoder.audio_request().has_value());
    CHECK(rig.decoder.audio_request().value_or(AudioRequest{}).sequence == request.sequence);
    REQUIRE(rig.serve(request, burst).selected);
    if (rig.decoder.second_pass_pending())
    {
        static_cast<void>(rig.serve_second_pass(burst));
    }
    CHECK(rig.sink.received == burst.payload);
    CHECK(rig.sink.settled == 1U);
    CHECK(rig.sink.last_settled == first_burst);
    CHECK(rig.decoder.jobs_outstanding() == 0U);
    CHECK(rig.decoder.burst() == second_burst);
}

TEST_CASE("A capture gap pauses the windows until the relock, and streams a held output", "[streaming_burst_decoder]")
{
    const auto burst = record(mode_2400s, long_payload_octets);
    const auto& snapshot = burst.snapshot();
    const auto gap_sample = snapshot.capture_sample + 48000U; // a second into the burst
    constexpr std::uint32_t gap_estimate_frames = 192U;

    SECTION("the schedule pauses and resumes")
    {
        Rig rig;
        rig.replay(burst, LaneId::primary, first_burst, 0U, burst.block_at(4U));
        const auto release = rig.decoder.capture_gap(LaneId::primary, gap_sample, gap_estimate_frames);
        CHECK_FALSE(release.released); // nothing held without a capture ring
        CHECK(rig.decoder.capture_gap_pending());
        CHECK(rig.decoder.recorded_gaps() == 1U); // the lane is active: the gap counts against the burst
        CHECK(rig.decoder.gap_damaged());
        rig.replay(burst, LaneId::primary, first_burst, burst.block_at(4U), burst.block_at(first_window_blocks + 1U));
        CHECK(rig.reports.empty()); // a window was due, and waited for the relock
        const auto relock = rig.decoder.capture_relock(LaneId::primary, snapshot.first_body_symbol + 100U, gap_sample + 480U, 0, false, 0U, receive_prefix_fingerprint_seed);
        CHECK(relock.adjusted);
        CHECK_FALSE(relock.armed_75);
        CHECK_FALSE(rig.decoder.capture_gap_pending());
        CHECK_FALSE(rig.decoder.validation_requested()); // the host did not want the validation: the windows resume
        rig.pump();
        REQUIRE(rig.reports.size() == 1U);
        rig.replay(burst, LaneId::primary, first_burst, burst.block_at(first_window_blocks + 1U), burst.end_at + 1U);
        rig.pump();
        CHECK(rig.sink.received == burst.payload);
        CHECK(rig.sink.settled == 1U);
        CHECK_FALSE(rig.decoder.audio_request().has_value()); // a relocked, unvalidated gap asks for nothing
    }

    SECTION("a relock outside the stream disarms the windows")
    {
        Rig rig;
        rig.replay(burst, LaneId::primary, first_burst, 0U, burst.block_at(4U));
        rig.decoder.capture_gap(LaneId::primary, gap_sample, gap_estimate_frames);
        CHECK_FALSE(rig.decoder.capture_relock(LaneId::primary, snapshot.first_body_symbol + 10000000U, gap_sample + 480U, 2, false, 0U, receive_prefix_fingerprint_seed).adjusted);
        CHECK_FALSE(rig.decoder.armed());
        CHECK_FALSE(rig.decoder.capture_gap_pending());
    }

    SECTION("a held output streams at the gap: the repair works on what reached the DTE")
    {
        const bool second_pass = GENERATE(false, true);
        Rig rig{with_capture(second_pass)};
        rig.replay(burst, LaneId::primary, first_burst, 0U, burst.block_at(first_window_blocks - 1U));
        const auto held = rig.decoder.held_octets();
        REQUIRE(held > 0U);
        const auto release = rig.decoder.capture_gap(LaneId::primary, gap_sample, gap_estimate_frames);
        CHECK(release.released);
        CHECK(release.octets == held);
        CHECK(rig.sink.received.size() == held);
        CHECK_FALSE(rig.decoder.holding_for_selection());
        CHECK(rig.decoder.second_pass_outcome().skip == (second_pass ? SecondPassSkip::gap : SecondPassSkip::off));
    }

    SECTION("a validated relock stops the windows: the repair delivers the rest")
    {
        const bool second_pass = GENERATE(false, true);
        Rig rig{with_capture(second_pass)};
        rig.replay(burst, LaneId::primary, first_burst, 0U, burst.block_at(first_window_blocks - 1U));
        REQUIRE(rig.reports.size() == 1U);
        rig.decoder.capture_gap(LaneId::primary, gap_sample, gap_estimate_frames);
        const auto relock = rig.decoder.capture_relock(LaneId::primary, snapshot.first_body_symbol + 100U, gap_sample + 480U, 60, true, 0U, receive_prefix_fingerprint_seed);
        CHECK(relock.adjusted);
        CHECK(rig.decoder.validation_requested());
        rig.replay(burst, LaneId::primary, first_burst, burst.block_at(first_window_blocks - 1U), burst.end_at);
        CHECK(rig.reports.size() == 1U); // no window since the relock
        CHECK(rig.decoder.owes_more());
        CHECK_FALSE(rig.decoder.audio_request().has_value()); // the repair waits for the end
        const auto end = rig.decoder.end(LaneId::primary, burst.end());
        CHECK_FALSE(end.lift_hold_now);
        rig.pump();
        CHECK(rig.reports.size() == 1U); // no finalize either
        REQUIRE(rig.decoder.audio_request().has_value());
        const auto request = rig.decoder.audio_request().value_or(AudioRequest{});
        CHECK(request.kind == AudioRequestKind::gap_repair);
        CHECK(request.last_sample == burst.end().capture_sample + SerialBurstAudioCapture::tail_samples());
        CHECK(request.wait_samples == std::optional<std::uint64_t>{StreamingBurstDecoder::tail_wait_samples});
        CHECK(rig.sink.settled == 0U);
        // The host's copy has lost the burst: the repair gives up, the windows stop, the
        // hold lifts after the drain, a failed validation is counted.
        std::vector<float> none;
        const auto report = rig.decoder.complete_audio(request, none, CaptureWindow{request.first_sample, request.last_sample, true, false});
        CHECK(report.stopped);
        CHECK(report.stop_reason == StopReason::validation_gave_up);
        CHECK(report.actions.hold == HoldAction::lift_after_drain);
        CHECK(report.actions.failed_validation);
        CHECK_FALSE(report.actions.request_release);
        REQUIRE(report.line_count == 3U);
        CHECK(report.lines[0] == RouteLine::gap_capture_unavailable);
        CHECK(report.lines[1] == RouteLine::dual_counters);
        CHECK(report.lines[2] == RouteLine::gap_inconclusive);
        CHECK(report.gap.gaps == 1U);
        CHECK(report.gap.truncated);
        CHECK(rig.decoder.finalized());
        CHECK_FALSE(rig.decoder.validation_requested());
        CHECK_FALSE(rig.decoder.owes_more());
        CHECK(rig.sink.settled == 1U);
        CHECK_FALSE(rig.decoder.audio_request().has_value());
        CHECK(rig.decoder.selection_counters().second_pass_runs == 0U);
    }
}

TEST_CASE("The host's routes: whole-block and 75 bps bursts take no windows, stop_windows ends the schedule, reset discards the burst", "[streaming_burst_decoder]")
{
    const auto burst = record(mode_2400s, long_payload_octets);

    SECTION("the whole-block route")
    {
        const bool second_pass = GENERATE(false, true);
        Rig rig{with_capture(second_pass)};
        rig.replay(burst, LaneId::primary, first_burst, 0U, burst.end_at + 1U, [](BurstSnapshot& snapshot) { snapshot.whole_block = true; });
        REQUIRE(rig.begins.size() == 1U);
        CHECK(rig.begins[0].route == BurstRoute::whole_block);
        CHECK(rig.begins[0].hold_from_begin); // the NO DCD is held from the begin
        CHECK_FALSE(rig.begins[0].armed);
        CHECK(rig.decoder.second_pass_outcome().skip == (second_pass ? SecondPassSkip::route : SecondPassSkip::off));
        CHECK(rig.reports.empty());
        CHECK(rig.decoder.owes_more()); // the whole-block decode at the end
        CHECK(rig.sink.settled == 0U);
        REQUIRE(rig.decoder.audio_request().has_value());
        const auto request = rig.decoder.audio_request().value_or(AudioRequest{});
        CHECK(request.kind == AudioRequestKind::whole_block_end);
        CHECK(request.last_sample == burst.end().capture_sample + SerialBurstAudioCapture::tail_samples());
        CHECK(request.wait_samples == std::optional<std::uint64_t>{StreamingBurstDecoder::tail_wait_samples});
        // An empty copy: the burst's audio is unavailable, the hold lifts now, the class owes nothing more.
        std::vector<float> none;
        const auto report = rig.decoder.complete_audio(request, none, CaptureWindow{request.first_sample, request.first_sample, true, false});
        CHECK(report.actions.hold == HoldAction::lift_now);
        REQUIRE(report.line_count == 1U);
        CHECK(report.lines[0] == RouteLine::whole_block_audio_unavailable);
        CHECK_FALSE(rig.decoder.owes_more());
        CHECK(rig.sink.settled == 1U);
        CHECK_FALSE(rig.decoder.audio_request().has_value());
    }

    SECTION("the 75 bps route")
    {
        Rig rig;
        rig.replay(burst, LaneId::primary, first_burst, 0U, burst.end_at + 1U, [](BurstSnapshot& snapshot) { snapshot.mode.data_rate = DataRate::bps75; });
        REQUIRE(rig.begins.size() == 1U);
        CHECK(rig.begins[0].route == BurstRoute::adaptive_payload);
        CHECK_FALSE(rig.begins[0].armed);
        CHECK_FALSE(rig.begins[0].hold_from_begin);
        CHECK(rig.reports.empty());
        CHECK(rig.sink.settled == 1U); // the adaptive stream owns the payload: nothing owed
        CHECK_FALSE(rig.decoder.audio_request().has_value());
    }

    SECTION("stop_windows")
    {
        Rig rig;
        rig.replay(burst, LaneId::primary, first_burst, 0U, burst.block_at(first_window_blocks - 1U));
        REQUIRE(rig.reports.size() == 1U);
        const auto stop = rig.decoder.stop_windows(StopReason::repair_delivered);
        CHECK(stop.reason == StopReason::repair_delivered);
        CHECK_FALSE(rig.decoder.armed());
        CHECK(rig.decoder.finalized());
        rig.replay(burst, LaneId::primary, first_burst, burst.block_at(first_window_blocks - 1U), burst.end_at + 1U);
        rig.pump();
        CHECK(rig.reports.size() == 1U);
        CHECK(rig.sink.settled == 1U);
    }

    SECTION("reset")
    {
        const bool second_pass = GENERATE(false, true);
        Rig rig{with_capture(second_pass)};
        rig.replay(burst, LaneId::primary, first_burst, 0U, burst.block_at(first_window_blocks - 1U));
        REQUIRE(rig.decoder.held_octets() > 0U);
        [[maybe_unused]] const auto dual = rig.decoder.reset();
        CHECK(rig.decoder.held_octets() == 0U);
        CHECK_FALSE(rig.decoder.armed());
        CHECK_FALSE(rig.decoder.ended());
        CHECK_FALSE(rig.decoder.holding_for_selection());
        CHECK_FALSE(rig.decoder.holding_for_second_pass());
        CHECK_FALSE(rig.decoder.second_pass_pending());
        CHECK_FALSE(rig.decoder.plan_window().plan.has_value());
    }

    SECTION("drop_lane takes the second lane out of the burst")
    {
        Rig rig;
        rig.replay(burst, LaneId::second, first_burst, 0U, burst.end_at);
        rig.replay(burst, LaneId::primary, first_burst, 0U, burst.block_at(2U));
        REQUIRE(rig.begins.size() == 2U);
        CHECK(rig.begins[1].paired);
        CHECK(rig.decoder.lane_in_burst(LaneId::second));
        rig.decoder.drop_lane(LaneId::second);
        CHECK_FALSE(rig.decoder.lane_in_burst(LaneId::second));
        rig.replay(burst, LaneId::primary, first_burst, burst.block_at(2U), burst.end_at + 1U);
        rig.replay(burst, LaneId::second, first_burst, burst.end_at, burst.end_at + 1U);
        rig.pump();
        CHECK(rig.no_window_arbitrated());
        CHECK(rig.sink.received == burst.payload);
    }
}

TEST_CASE("Only the octets the sink takes count as emitted", "[streaming_burst_decoder]")
{
    const auto burst = record(mode_2400s, long_payload_octets);
    Rig rig;
    rig.sink.refuse = true;
    rig.replay(burst, LaneId::primary, first_burst, 0U, burst.block_at(first_window_blocks - 1U));
    REQUIRE(rig.reports.size() == 1U);
    CHECK(rig.reports[0].octets_emitted == 0U);
    CHECK(rig.decoder.emitted_payload().empty());
    CHECK(rig.sink.received.empty());
}

// The windowed decode's agreement figure counts the blocks a window emits, not its guards
//: the front guard is run-in and the back guard has a
// free end, so both read lower than the interior, and a burst's pooled figure must not weigh
// them in. The window decoder fixes its observer's options, so the counts are checked against
// the span the window ran and emitted; the equality with an observer's last report is the
// whole-burst case's (turbo_equalizer_tests).
TEST_CASE("A window's agreement counts the blocks it emits, not its guards", "[streaming_burst_decoder]")
{
    const auto burst = record(mode_2400s, long_payload_octets);
    Rig rig;
    rig.replay_all(burst, LaneId::primary, first_burst);
    REQUIRE(rig.primary_windows.size() > 1U);
    const auto information_bits = burst.snapshot().plan.information_bits;
    bool back_guard_seen = false;
    bool front_guard_seen = false;

    for (const auto& decoded : rig.primary_windows)
    {
        const auto& window = decoded.window;
        const auto& agreement = decoded.decode.agreement;
        REQUIRE(decoded.decode.ok);
        const auto emitted_coded_bits = 2U * (window.emit_end - window.emit_start) * information_bits;
        const auto run_coded_bits = 2U * (window.last - window.first) * information_bits;
        CHECK(agreement.counted > 0U);
        CHECK(agreement.counted <= emitted_coded_bits);
        CHECK(agreement.agreeing <= agreement.counted);
        // The burst is rendered without noise, so no coded bit has a zero figure and every
        // emitted bit is counted: a range cut short or shifted would count fewer.
        CHECK(agreement.counted == emitted_coded_bits);

        // A window that decodes more blocks than it emits counts fewer coded bits than it ran.
        if (window.last > window.emit_end)
        {
            back_guard_seen = true;
            CHECK(agreement.counted < run_coded_bits);
        }

        if (window.emit_start > window.first)
        {
            front_guard_seen = true;
            CHECK(agreement.counted < run_coded_bits);
        }
    }

    CHECK(back_guard_seen);
    CHECK(front_guard_seen);
}

// A burst shorter than a window is one window with no guards: it runs the blocks it emits,
// so every coded bit it ran is counted.
TEST_CASE("A window that emits every block it ran counts them all", "[streaming_burst_decoder]")
{
    const auto burst = record(mode_600l, short_payload_octets);
    Rig rig;
    rig.replay_all(burst, LaneId::primary, first_burst);
    REQUIRE(rig.primary_windows.size() == 1U);
    const auto& decoded = rig.primary_windows.front();
    const auto& window = decoded.window;
    REQUIRE(decoded.decode.ok);
    CHECK(window.first == window.emit_start);
    CHECK(window.last == window.emit_end);
    const auto run_coded_bits = 2U * (window.last - window.first) * burst.snapshot().plan.information_bits;
    CHECK(decoded.decode.agreement.counted > 0U);
    CHECK(decoded.decode.agreement.counted == run_coded_bits);
}

// =============================================================================
// The second pass in the class
// =============================================================================

TEST_CASE("A strong short-interleave burst skips the second pass, and the class delivers what it delivers with the pass off", "[streaming_burst_decoder][second_pass]")
{
    // A silent line, and a noisy clocked capture whose product still reads an agreement over 0.995.
    const bool noisy = GENERATE(false, true);
    const auto burst = noisy ? record_impaired(mode_2400s, weak_short_octets, strong_short_impairment) : record(mode_2400s, long_payload_octets);
    Rig off{with_capture(false)};
    Rig on{with_capture(true)};
    for (auto* rig : {&off, &on})
    {
        rig->replay_all(burst, LaneId::primary, first_burst);
        CHECK(rig->decoder.holding_for_selection());
        CHECK(rig->sink.received.empty());
        CHECK(rig->serve_selection(burst).selected);
    }

    // The same octets in the same order, delivered at the selection; the pass is neither raised nor run.
    CHECK_FALSE(on.sink.received.empty());
    CHECK(on.sink.received == off.sink.received);
    CHECK(on.sink.settled == 1U);
    CHECK(off.sink.settled == 1U);
    CHECK(on.reports.size() == off.reports.size());
    CHECK(on.held() == off.held());
    CHECK_FALSE(on.decoder.second_pass_pending());
    CHECK_FALSE(on.request_of(AudioRequestKind::second_pass).has_value());
    CHECK_FALSE(on.decoder.audio_request().has_value());
    CHECK_FALSE(on.decoder.owes_more());
    CHECK(off.decoder.second_pass_outcome().skip == SecondPassSkip::off);
    CHECK_FALSE(off.decoder.second_pass_pending());

    const auto& outcome = on.decoder.second_pass_outcome();
    CHECK(outcome.skip == SecondPassSkip::strong);
    CHECK_FALSE(outcome.ran);
    CHECK(outcome.product_exact_eom);
    CHECK_FALSE(second_pass_wanted(product_figure(outcome)));
    CHECK(outcome.product_octets == on.sink.received.size());
    CHECK(outcome.product_hash == receive_prefix_fingerprint(on.sink.received));
    CHECK(outcome.second_counted == 0U); // nothing of pass 2 was computed
    CHECK(on.decoder.selection_counters().second_pass_runs == 0U);
    CHECK(on.decoder.selection_counters().second_pass_chosen == 0U);
    CHECK(on.decoder.selection_counters().selections == off.decoder.selection_counters().selections);
    CHECK(off.decoder.selection_counters().second_pass_runs == 0U);

    // A windowed product's figure pools the windows' own counts.
    if (!outcome.product_whole_burst)
    {
        std::size_t agreeing = 0U;
        std::size_t counted = 0U;
        for (const auto& report : on.reports)
        {
            agreeing += report.agreement.agreeing;
            counted += report.agreement.counted;
        }
        CHECK(outcome.product_agreeing == agreeing);
        CHECK(outcome.product_counted == counted);
    }
}

// The weak bursts of weak_short_bursts: the selection completes and holds, one second_pass request
// follows with the selection's range, serving it runs the pass, and the sink gets the candidate
// rule C chose, and nothing before.
TEST_CASE("A weak short-interleave burst runs the second pass after its selection, and the sink gets the candidate rule C chose", "[streaming_burst_decoder][second_pass]")
{
    std::size_t chose_second = 0U;
    std::size_t chose_product = 0U;
    std::size_t second_over_other_bytes = 0U;
    std::size_t product_over_other_bytes = 0U;
    for (const auto& weak : weak_short_bursts)
    {
        INFO("burst: " << weak.name);
        const auto burst = record_impaired(mode_2400s, weak_short_octets, weak.impairment);
        Rig rig{with_capture(true)};
        rig.replay_all(burst, LaneId::primary, first_burst);
        CHECK(rig.decoder.holding_for_selection());
        CHECK(rig.sink.received.empty());
        const auto selection = rig.require_request(AudioRequestKind::selection);
        CHECK_FALSE(rig.request_of(AudioRequestKind::second_pass).has_value());

        // The selection completes, and the output stays held: no octets reach the sink yet.
        const auto selected = rig.serve(selection, burst);
        REQUIRE(selected.selected);
        CHECK_FALSE(selected.second_passed);
        CHECK(rig.sink.received.empty());
        CHECK(rig.sink.settled == 0U);
        CHECK(rig.decoder.owes_more());
        CHECK_FALSE(rig.decoder.holding_for_selection());
        CHECK_FALSE(rig.decoder.selection_pending());
        REQUIRE(rig.decoder.second_pass_pending());
        const auto decided = rig.decoder.second_pass_outcome();
        CHECK(decided.skip == SecondPassSkip::none);
        CHECK_FALSE(decided.ran);
        CHECK(decided.product_octets > 0U);
        CHECK(decided.product_counted > 0U);
        CHECK(second_pass_wanted(product_figure(decided))); // no exact EOM, or an agreement under 0.995
        CHECK(rig.decoder.selection_counters().selections == 1U);
        CHECK(rig.decoder.selection_counters().second_pass_runs == 0U);

        // One second_pass request, over the selection's range and wait.
        const auto request = rig.require_request(AudioRequestKind::second_pass);
        CHECK_FALSE(rig.request_of(AudioRequestKind::selection).has_value());
        CHECK(request.ready);
        CHECK_FALSE(request.open_ended);
        CHECK_FALSE(request.immediate);
        CHECK(request.sequence != selection.sequence);
        CHECK(request.first_sample == selection.first_sample);
        CHECK(request.last_sample == selection.last_sample);
        CHECK(request.wait_samples == selection.wait_samples);

        // Serving it completes the pass.
        const auto passed = rig.serve(request, burst);
        REQUIRE(passed.second_passed);
        CHECK_FALSE(passed.selected);
        const auto& outcome = passed.second_pass;
        check_second_pass_delivery(rig, outcome);
        CHECK(outcome.product_hash == decided.product_hash); // the product is the one the selection made
        CHECK(outcome.product_octets == decided.product_octets);
        CHECK(outcome.clock_error_ppm * weak.impairment.clock_ppm > 0.0); // the clock measured has the injected clock's sign

        // The product is what the class delivers with the pass off, and the pass off asks for nothing.
        Rig off{with_capture(false)};
        off.replay_all(burst, LaneId::primary, first_burst);
        REQUIRE(off.serve_selection(burst).selected);
        CHECK_FALSE(off.decoder.audio_request().has_value());
        CHECK(off.sink.received.size() == outcome.product_octets);
        CHECK(receive_prefix_fingerprint(off.sink.received) == outcome.product_hash);
        if (!outcome.chose_second)
        {
            CHECK(rig.sink.received == off.sink.received);
        }
        const bool bytes_differ = outcome.product_hash != outcome.second_hash;
        chose_second += outcome.chose_second ? 1U : 0U;
        chose_product += outcome.chose_second ? 0U : 1U;
        second_over_other_bytes += outcome.chose_second && bytes_differ ? 1U : 0U;
        product_over_other_bytes += !outcome.chose_second && bytes_differ ? 1U : 0U;
    }
    // The bursts cover both of rule C's choices, and each over candidates that differ in bytes, so
    // the sink check above tells the two apart.
    CHECK(chose_second > 0U);
    CHECK(chose_product > 0U);
    CHECK(second_over_other_bytes > 0U);
    CHECK(product_over_other_bytes > 0U);
}

namespace
{

// What a host's run of one recording makes of it: the completion job's window, the second
// pass's anchor and two candidates, and what the sink got.
struct JobRun
{
    std::uint64_t first_sample{};
    std::uint64_t last_sample{};
    std::uint64_t preamble_sample{};
    std::uint64_t product_hash{};
    std::uint64_t second_hash{};
    bool chose_second{};
    std::vector<std::uint8_t> received{};
};

JobRun run_job_of(const RecordedBurst& burst)
{
    JobRun run{};
    Rig rig{with_capture(true)};
    rig.replay_all(burst, LaneId::primary, first_burst);
    const auto selection = rig.require_request(AudioRequestKind::selection);
    run.first_sample = selection.first_sample;
    run.last_sample = selection.last_sample;
    REQUIRE(rig.serve(selection, burst).selected);
    REQUIRE(rig.decoder.second_pass_pending());
    const auto passed = rig.serve(rig.require_request(AudioRequestKind::second_pass), burst);
    REQUIRE(passed.second_passed);
    run.preamble_sample = passed.second_pass.preamble_sample;
    run.product_hash = passed.second_pass.product_hash;
    run.second_hash = passed.second_pass.second_hash;
    run.chose_second = passed.second_pass.chose_second;
    run.received = rig.sink.received;
    return run;
}

// A 2400 bps short-interleave burst behind two equal paths 5 ms apart (12 symbols, over the
// default geometry's 6): the receiver's training finishes with a long-delay retrain, one
// stride after its first even with no budget.
RecordedBurst record_long_delay(const RecordFeed& feed = {})
{
    constexpr float long_delay_ms = 5.0F;
    constexpr float slow_fading_hz = 0.1F;
    constexpr float long_delay_snr_db = 15.0F;
    ChannelSpec channel{};
    channel.snr_db = long_delay_snr_db;
    channel.fading = FadingSpec{long_delay_ms, slow_fading_hz};
    channel.seed = impaired_channel_seed;
    auto signal = make_clocked_capture(mode_2400s, weak_short_octets, impaired_payload_seed, 0.0, lead_samples, tail_samples, channel);
    return record_audio(std::move(signal.capture), std::move(signal.payload), feed);
}

} // namespace

TEST_CASE("A preamble training spread over strides by its budget begins the burst where one stride would: the same begin, job window and pass bytes", "[streaming_burst_decoder][second_pass]")
{
    // The receiver gives its preamble training a per-callback budget: on a loaded
    // processor the training yields and finishes strides later, with the same decode. The
    // class takes the receiver's lag on reporting the begin off the host's stamp and off the
    // symbols tapped, so the completion job's window, the pass's preamble anchor and the pass,
    // which resamples from the window's first sample, do not depend on the load. On 174540Z
    // the terminal's window started 240 to 720 samples late with the load, and the pass's
    // bytes changed with it.
    constexpr RecordFeed yield_every_step{1U, 0U};       // one cycle: one_cycle_a_read passes it at the first check
    constexpr std::uint32_t loaded_budget_cycles = 128U; // reads of one_cycle_a_read: about that many training steps a stride
    constexpr std::size_t loaded_lag_limit_strides = 8U;
    for (const auto& weak : weak_short_bursts)
    {
        INFO("burst: " << weak.name);
        const auto at_once = record_impaired(mode_2400s, weak_short_octets, weak.impairment);
        const auto yielding = record_impaired(mode_2400s, weak_short_octets, weak.impairment, yield_every_step);
        CHECK(at_once.snapshot().begin_lag_samples == 0U);
        CHECK(at_once.snapshot().begin_lag_symbols == 0U);
        REQUIRE(yielding.snapshot().begin_lag_samples > 0U); // the training did take more than one stride
        CHECK(yielding.snapshot().begin_lag_samples % audio_block_samples == 0U);
        CHECK(yielding.begun_at() == at_once.begun_at());
        CHECK(yielding.end().capture_sample == at_once.end().capture_sample);

        const auto one = run_job_of(at_once);
        const auto spread = run_job_of(yielding);
        CHECK(spread.first_sample == one.first_sample);
        CHECK(spread.last_sample == one.last_sample);
        CHECK(spread.preamble_sample == one.preamble_sample);
        CHECK(spread.product_hash == one.product_hash);
        CHECK(spread.second_hash == one.second_hash);
        CHECK(spread.chose_second == one.chose_second);
        CHECK(spread.received == one.received);
    }

    // A long-delay retrain: a host with no budget still reads no lag (the training's second
    // stride is where it finishes with no budget), and one whose training yields over a few
    // strides, as the terminal's 3 ms budget does on a loaded processor, the same begin, end,
    // window and anchor. (A budget of one cycle stretches this training past the short burst's
    // whole body: its end is then reported when the body's backlog is worked off, later than
    // with no budget. The end carries no lag; a few strides never reach it.)
    constexpr RecordFeed loaded{loaded_budget_cycles, 0U};
    const auto at_once = record_long_delay();
    const auto yielding = record_long_delay(loaded);
    REQUIRE(at_once.snapshot().feedforward_taps == select_body_receiver_geometry(::modem::m110a::body_receiver_default_delay_symbols + 1U).feedforward_taps); // retrained
    CHECK(at_once.snapshot().begin_lag_samples == 0U);
    CHECK(at_once.snapshot().begin_lag_symbols == 0U);
    REQUIRE(yielding.snapshot().begin_lag_samples > 0U);
    CHECK(yielding.snapshot().begin_lag_samples <= loaded_lag_limit_strides * audio_block_samples); // a few strides
    CHECK(yielding.begun_at() == at_once.begun_at());
    CHECK(yielding.end().capture_sample == at_once.end().capture_sample);
    Rig one{with_capture(true)};
    Rig spread{with_capture(true)};
    one.replay_all(at_once, LaneId::primary, first_burst);
    spread.replay_all(yielding, LaneId::primary, first_burst);
    const auto one_window = one.require_request(AudioRequestKind::selection);
    const auto spread_window = spread.require_request(AudioRequestKind::selection);
    CHECK(spread_window.first_sample == one_window.first_sample);
    CHECK(spread_window.last_sample == one_window.last_sample);
    CHECK(spread.decoder.second_pass_outcome().preamble_sample == one.decoder.second_pass_outcome().preamble_sample);
}

TEST_CASE("The receive stream hears the same burst however the host splits its audio", "[streaming_burst_decoder]")
{
    // A guard : the stream keys its work to its own
    // position in the audio, so blocks of random sizes give the tap the same symbols, the same
    // begin, the same blocks and the same end, in the same order, as 240-sample blocks. Only
    // the capture position the host stamps an event with follows the host's blocks. The
    // terminal's blocks follow its input stage's pulls.
    constexpr RecordFeed split{0U, 31U};
    const auto& weak = weak_short_bursts.front();
    const auto whole = record_impaired(mode_2400s, weak_short_octets, weak.impairment);
    const auto pieces = record_impaired(mode_2400s, weak_short_octets, weak.impairment, split);
    REQUIRE(pieces.events.size() == whole.events.size());
    std::size_t differing = 0U;
    for (std::size_t i = 0U; i < whole.events.size(); ++i)
    {
        differing += same_event(pieces.events[i], whole.events[i]) ? 0U : 1U;
    }
    CHECK(differing == 0U);
    CHECK(pieces.begin_at == whole.begin_at);
    CHECK(pieces.end_at == whole.end_at);
}

// A 10 s burst is long enough for the clock fit to resolve: the class's pass measures the clock
// the capture was warped by to under 1 ppm, as the offline tool does (two_pass_receiver_tests),
// which only holds if the begin's preamble sample and the end sample bound the search correctly.
TEST_CASE("The second pass in the class measures the clock of a 10 s burst", "[streaming_burst_decoder][second_pass]")
{
    constexpr std::size_t ten_second_octets = 3000U;
    constexpr double clock_ppm = 300.0;
    constexpr double resolution_ppm = 1.0;
    const auto burst = record_impaired(mode_2400s, ten_second_octets, Impairment{clock_ppm, 10.0F});
    Rig rig{with_capture(true)};
    rig.replay_all(burst, LaneId::primary, first_burst);
    REQUIRE(rig.serve_selection(burst).selected);
    REQUIRE(rig.decoder.second_pass_pending());
    const auto passed = rig.serve_second_pass(burst);
    REQUIRE(passed.second_passed);
    check_second_pass_delivery(rig, passed.second_pass);
    CHECK(std::fabs(passed.second_pass.clock_error_ppm - clock_ppm) < resolution_ppm);
    CHECK(passed.second_pass.clock_converged);
}

// The anchor at the capture's start (the gate's P29b clk1000/mod600-+1000-66010). The begin
// counts the tapped symbols back over the preamble at the nominal rate, so a clock moves the
// anchor by its share of the preamble: about 230 samples over 600L's 4.8 s at 1000 ppm, early
// on a fast clock. A burst that began within that of the capture's first sample was counted back
// past it and not anchored, and the pass searched the whole capture: on 600L's 24 repeating
// segments it found the reference 10 segments late.
TEST_CASE("A burst at the capture's first sample is anchored there, and the count back stays far inside the bound", "[streaming_burst_decoder][second_pass][issue92]")
{
    constexpr double clock_ppm = 1000.0; // past the few hundred ppm of a PC's clock
    constexpr auto count_back_limit_samples = ::modem::m110a::preamble_count_back_limit_samples;
    const auto begin_outcome = [](TwoPassSignal signal)
    {
        const auto burst = record_audio(std::move(signal.capture), std::move(signal.payload));
        Rig rig{with_capture(true)};
        rig.replay(burst, LaneId::primary, first_burst, 0U, burst.begin_at + 1U);
        return rig.decoder.second_pass_outcome();
    };

    // After a lead of line, at both signs of the clock: the count back errs by the clock's share.
    for (const auto ppm : {clock_ppm, -clock_ppm})
    {
        const std::uint64_t lead = lead_samples;
        const auto outcome = begin_outcome(make_clocked_capture(mode_600l, short_payload_octets, waveform_seed, ppm, lead_samples, tail_samples));
        const auto error = outcome.preamble_sample > lead ? outcome.preamble_sample - lead : lead - outcome.preamble_sample;
        INFO(ppm << " ppm: anchored " << outcome.anchored << " at " << outcome.preamble_sample << ", " << error << " samples from the burst's first");
        CHECK(outcome.anchored);
        CHECK(error < count_back_limit_samples);
    }

    // At the capture's first sample on a fast clock: counted back past it, and anchored there.
    const auto at_start = begin_outcome(make_clocked_capture(mode_600l, short_payload_octets, waveform_seed, clock_ppm, 0U, tail_samples));
    CHECK(at_start.anchored);
    CHECK(at_start.preamble_sample == 0U);

    // A capture that starts two segments into the preamble: its first sample is no anchor.
    auto cut = make_clocked_capture(mode_600l, short_payload_octets, waveform_seed, 0.0, 0U, tail_samples);
    constexpr auto cut_samples = 2U * ::modem::m110a::body_preamble_segment_symbols * ::modem::m110a::body_audio_samples_per_symbol;
    cut.capture.erase(cut.capture.begin(), cut.capture.begin() + ::modem::common::to_offset(cut_samples));
    const auto cut_outcome = begin_outcome(std::move(cut));
    CHECK_FALSE(cut_outcome.anchored);
}

TEST_CASE("A long-interleave burst is held to its end with the second pass on, and streams as before with it off", "[streaming_burst_decoder][second_pass][.long]")
{
    for (std::size_t index = 0U; index < long_block_octets.size(); ++index)
    {
        const auto octets = ::modem::common::at(long_block_octets, ::modem::common::to_offset(index));
        const auto blocks = first_long_blocks + index;
        INFO("a burst of " << blocks << " blocks");
        const auto burst = record(mode_150l, octets);
        REQUIRE(burst.end().blocks_completed == blocks);
        REQUIRE(burst.end().eom_found);
        const bool window_while_running = blocks >= first_window_blocks;
        Rig off{with_capture(false)};
        Rig on{with_capture(true)};

        // While the burst runs: off streams the first window of a burst of 10 blocks or more, on holds
        // the same octets, and neither emits anything of a shorter burst.
        off.replay(burst, LaneId::primary, first_burst, 0U, burst.end_at);
        on.replay(burst, LaneId::primary, first_burst, 0U, burst.end_at);
        CHECK_FALSE(off.decoder.holding_for_second_pass());
        CHECK(on.decoder.holding_for_second_pass());
        CHECK_FALSE(on.decoder.holding_for_selection());
        CHECK(on.reports.size() == off.reports.size());
        CHECK(on.emitted() == 0U);
        CHECK(on.sink.received.empty());
        CHECK(off.sink.received.size() == off.emitted());
        if (window_while_running)
        {
            CHECK_FALSE(off.reports.empty());
            CHECK(off.emitted() > 0U);
            CHECK(on.held() == off.emitted());
            CHECK(on.decoder.held_octets() == on.held());
        }
        else
        {
            CHECK(off.reports.empty());
            CHECK(on.reports.empty());
            CHECK(off.sink.received.empty());
            CHECK(on.decoder.held_octets() == 0U);
        }

        // The end: the windows are not done yet, so on still delivers nothing, and asks for nothing.
        off.replay(burst, LaneId::primary, first_burst, burst.end_at, burst.end_at + 1U);
        on.replay(burst, LaneId::primary, first_burst, burst.end_at, burst.end_at + 1U);
        CHECK(on.sink.received.empty());
        CHECK(on.decoder.holding_for_second_pass());
        CHECK(on.decoder.owes_more());
        CHECK_FALSE(on.decoder.audio_request().has_value());

        // The windows run to the EOM; on delivers at the last one, and a strong product is delivered whole.
        while (!on.decoder.finalized())
        {
            CHECK(on.sink.received.empty());
            if (!on.step())
            {
                break;
            }
        }
        off.pump();
        CHECK(on.decoder.finalized());
        CHECK_FALSE(on.decoder.holding_for_second_pass());
        CHECK(on.decoder.second_pass_outcome().skip == SecondPassSkip::strong);
        CHECK(off.decoder.second_pass_outcome().skip == SecondPassSkip::off);
        CHECK(on.sink.received == off.sink.received);
        CHECK(on.sink.received == burst.payload);
        CHECK_FALSE(on.decoder.second_pass_pending());
        CHECK_FALSE(on.request_of(AudioRequestKind::second_pass).has_value());
        CHECK_FALSE(on.decoder.audio_request().has_value());
        CHECK_FALSE(off.decoder.audio_request().has_value());
        CHECK_FALSE(on.decoder.owes_more());
        CHECK(on.sink.settled == 1U);
        CHECK(off.sink.settled == 1U);
        CHECK(on.decoder.selection_counters().second_pass_runs == 0U);
        CHECK(on.decoder.selection_counters().selections == 0U); // a long interleaver has no selection

        // Each window reports the agreement over the blocks it emitted.
        for (const auto& report : on.reports)
        {
            CHECK(report.agreement.counted > 0U);
            CHECK(report.emitted_blocks > 0U);
        }
        CHECK(on.reports.size() == off.reports.size());
    }
}

TEST_CASE("A weak long-interleave burst raises the second pass at its end, and the pass is served from the capture", "[streaming_burst_decoder][second_pass][.long]")
{
    for (std::size_t index = 0U; index < long_block_octets.size(); ++index)
    {
        const auto octets = ::modem::common::at(long_block_octets, ::modem::common::to_offset(index));
        const auto blocks = first_long_blocks + index;
        INFO("a burst of " << blocks << " blocks");
        const auto burst = record_impaired(mode_150l, octets, Impairment{0.0, weak_long_snr_db});
        REQUIRE(burst.end().blocks_completed == blocks);
        Rig on{with_capture(true)};

        // Held while the burst runs and through its finalize.
        on.replay(burst, LaneId::primary, first_burst, 0U, burst.end_at + 1U);
        CHECK(on.sink.received.empty());
        CHECK(on.decoder.holding_for_second_pass());
        CHECK_FALSE(on.decoder.audio_request().has_value());
        while (!on.decoder.finalized())
        {
            CHECK(on.sink.received.empty());
            if (!on.step())
            {
                break;
            }
        }
        REQUIRE(on.decoder.finalized());

        // The windows are done: the product is decided as weak, and the pass is raised, not run.
        CHECK_FALSE(on.decoder.holding_for_second_pass());
        REQUIRE(on.decoder.second_pass_pending());
        const auto decided = on.decoder.second_pass_outcome();
        CHECK(decided.skip == SecondPassSkip::none);
        CHECK_FALSE(decided.ran);
        CHECK(decided.product_octets > 0U);
        CHECK_FALSE(decided.product_whole_burst);
        CHECK(second_pass_wanted(product_figure(decided)));
        CHECK(on.sink.received.empty());
        CHECK(on.sink.settled == 0U);
        CHECK(on.decoder.owes_more());
        CHECK(on.decoder.selection_counters().selections == 0U);

        // The request: from one lead before the begin to the tail past the end, and the EOM margin.
        const auto request = on.require_request(AudioRequestKind::second_pass);
        const auto lead = SerialBurstAudioCapture::lead_samples(BodyInterleave::long_block);
        const auto& snapshot = burst.snapshot();
        const auto margin = burst.end().eom_found ? StreamingBurstDecoder::selection_margin_samples : 0U;
        CHECK(request.ready);
        CHECK_FALSE(request.open_ended);
        CHECK_FALSE(request.immediate);
        CHECK(request.first_sample == (snapshot.capture_sample >= lead ? snapshot.capture_sample - lead : 0U));
        CHECK(request.last_sample == burst.end().capture_sample + SerialBurstAudioCapture::tail_samples() + margin);
        CHECK(request.wait_samples == std::optional<std::uint64_t>{margin + StreamingBurstDecoder::tail_wait_samples});

        // With the pass off the same burst streams, and its octets are the product.
        Rig off{with_capture(false)};
        off.replay_all(burst, LaneId::primary, first_burst);
        CHECK_FALSE(off.decoder.audio_request().has_value());
        CHECK(off.sink.received.size() == decided.product_octets);
        CHECK(receive_prefix_fingerprint(off.sink.received) == decided.product_hash);

        // Serving it runs the pass (8 s of work on the longest), and the sink gets what rule C chose.
        // The shortest and the longest of the four are served, to bound the test's time.
        if (index != 0U && index + 1U != long_block_octets.size())
        {
            continue;
        }
        const auto passed = on.serve(request, burst);
        REQUIRE(passed.second_passed);
        check_second_pass_delivery(on, passed.second_pass);
        CHECK(std::fabs(passed.second_pass.clock_error_ppm) < long_clock_tolerance_ppm); // the burst's clock is true
        CHECK(passed.second_pass.product_hash == decided.product_hash);
        if (!passed.second_pass.chose_second)
        {
            CHECK(on.sink.received == off.sink.received);
        }
    }
}

TEST_CASE("Inside a tie a strong candidate leads over main, and main leads among strong ones", "[streaming_burst_decoder][lanes]")
{
    using ::modem::m110a::LaneCandidate;
    using ::modem::m110a::LaneRule;
    using ::modem::m110a::LaneSelectionOptions;
    using ::modem::m110a::LaneSource;
    using ::modem::m110a::LaneSymbols;
    using ::modem::m110a::ReencodeScreenWorkspace;
    using ::modem::m110a::select_lane_candidates;
    const auto mode = mode_2400s;
    constexpr std::size_t octets_per_block = 90U;
    std::vector<std::uint8_t> main_octets(720U);
    std::vector<std::uint8_t> strong_octets(720U);
    std::uint32_t state = 0x2545F491U;
    for (std::size_t index = 0U; index < main_octets.size(); ++index)
    {
        state = state * lcg_multiplier + lcg_increment;
        main_octets[index] = static_cast<std::uint8_t>(state >> 24U);
        strong_octets[index] = main_octets[index] ^ static_cast<std::uint8_t>(index < 600U ? 0U : 0x5AU); // they differ in the last blocks
    }
    const LaneSelectionOptions options{};
    ReencodeScreenWorkspace workspace{};
    // No streams: nothing is measured, so every judged candidate is one tie (unresolved).
    const std::array<LaneSymbols, 2> streams{};

    SECTION("a strong copy of lane B's whole decode leads over main's product without an EOM (224600Z)")
    {
        std::array<LaneCandidate, 4> candidates{LaneCandidate{main_octets, true, false, AgreementCount{978U, 1000U}, LaneSource::mixed},
                                                LaneCandidate{strong_octets, true, true, AgreementCount{982U, 1000U}, LaneSource::second_whole},
                                                LaneCandidate{strong_octets, true, true, AgreementCount{998U, 1000U}, LaneSource::product_stream_pass},
                                                LaneCandidate{main_octets, true, false, AgreementCount{978U, 1000U}, LaneSource::second}};
        const auto selection = select_lane_candidates(candidates, 0U, streams, mode, octets_per_block, options, workspace);
        REQUIRE(selection.ran);
        CHECK(selection.strong[1]); // strong through its pass's copy
        CHECK(selection.strong[2]);
        CHECK_FALSE(selection.strong[0]);
        REQUIRE(selection.order_count >= 2U);
        CHECK(selection.order[0] == 1U);
        CHECK(selection.order[1] == 0U);
    }

    SECTION("an EOM alone is not strong: main keeps the lead")
    {
        std::array<LaneCandidate, 2> candidates{LaneCandidate{main_octets, true, false, AgreementCount{978U, 1000U}, LaneSource::mixed},
                                                LaneCandidate{strong_octets, true, true, AgreementCount{982U, 1000U}, LaneSource::second_whole}};
        const auto selection = select_lane_candidates(candidates, 0U, streams, mode, octets_per_block, options, workspace);
        REQUIRE(selection.ran);
        CHECK_FALSE(selection.strong[1]);
        REQUIRE(selection.order_count == 2U);
        CHECK(selection.order[0] == 0U);
    }

    SECTION("two strong candidates: the no-harm order, main first")
    {
        std::array<LaneCandidate, 2> candidates{LaneCandidate{main_octets, true, true, AgreementCount{996U, 1000U}, LaneSource::mixed},
                                                LaneCandidate{strong_octets, true, true, AgreementCount{999U, 1000U}, LaneSource::second_whole}};
        const auto selection = select_lane_candidates(candidates, 0U, streams, mode, octets_per_block, options, workspace);
        REQUIRE(selection.ran);
        CHECK(selection.strong[0]);
        CHECK(selection.strong[1]);
        CHECK(selection.rule == LaneRule::strong); // a strong main is delivered as it is, nothing judged (D4b)
        REQUIRE(selection.order_count == 1U);
        CHECK(selection.order[0] == 0U);
    }
}

TEST_CASE("A tie with a candidate that reports no agreement orders the same whatever order the candidates come in", "[streaming_burst_decoder][lanes]")
{
    // A over B by the agreement, B with C by nothing (C, a stream's own payload, reports no
    // agreement), C over A by the EOM: read pair by pair that is no order, and the sort put
    // A between B and C on some orders. With one tied candidate unreported the agreement
    // orders none of them: main (preferred) first, then the EOM, then the source.
    using ::modem::m110a::LaneCandidate;
    using ::modem::m110a::LaneSelectionOptions;
    using ::modem::m110a::LaneSource;
    using ::modem::m110a::LaneSymbols;
    using ::modem::m110a::ReencodeScreenWorkspace;
    using ::modem::m110a::select_lane_candidates;
    constexpr std::size_t octets_per_block = 90U;
    constexpr std::size_t message_octets = 720U;
    constexpr std::size_t copies = 4U;
    std::array<std::vector<std::uint8_t>, copies> octets{};
    std::uint32_t state = 0x2545F491U;
    for (std::size_t index = 0U; index < message_octets; ++index)
    {
        state = state * lcg_multiplier + lcg_increment;
        for (std::size_t copy = 0U; copy < copies; ++copy)
        {
            const bool differs = copy != 0U && index >= message_octets - copy * octets_per_block; // each copy differs from main in its last blocks
            octets[copy].push_back(static_cast<std::uint8_t>((state >> 24U) ^ (differs ? 0x5AU + copy : 0U)));
        }
    }
    const LaneCandidate main{octets[0], true, false, AgreementCount{950U, 1000U}, LaneSource::mixed};
    const std::array<LaneCandidate, 3> others{LaneCandidate{octets[1], true, false, AgreementCount{990U, 1000U}, LaneSource::primary}, // A
                                              LaneCandidate{octets[2], true, true, AgreementCount{980U, 1000U}, LaneSource::second},   // B
                                              LaneCandidate{octets[3], true, true, AgreementCount{}, LaneSource::second_stream}};      // C
    constexpr std::size_t a = 0U;
    constexpr std::size_t b = 1U;
    constexpr std::size_t c = 2U;
    constexpr std::size_t main_identity = 3U;
    const LaneSelectionOptions options{};
    ReencodeScreenWorkspace workspace{};
    const std::array<LaneSymbols, 2> streams{}; // nothing measured: every judged candidate is one tie
    std::array<std::size_t, 3> given{a, b, c};
    std::size_t orders = 0U;
    do
    {
        const std::array<LaneCandidate, 4> candidates{main, others[given[0]], others[given[1]], others[given[2]]};
        const auto selection = select_lane_candidates(candidates, 0U, streams, mode_2400s, octets_per_block, options, workspace);
        REQUIRE(selection.ran);
        REQUIRE(selection.order_count == candidates.size());
        std::array<std::size_t, 4> delivered{};
        for (std::size_t index = 0U; index < delivered.size(); ++index)
        {
            const auto candidate = selection.order[index];
            delivered[index] = candidate == 0U ? main_identity : given[candidate - 1U];
        }
        CAPTURE(given, delivered);
        CHECK(delivered == std::array<std::size_t, 4>{main_identity, b, c, a});
        ++orders;
    } while (std::ranges::next_permutation(given).found);
    CHECK(orders == 6U);
}

TEST_CASE("The deadline delivers main's product as it is when the job has not decided, and the job's own copy follows as an alternate at most", "[streaming_burst_decoder][completion]")
{
    const auto burst = record(mode_2400s, long_payload_octets);
    auto options = with_capture(true);
    const auto bound = options.completion_deadline_samples;
    REQUIRE(bound != 0U);
    Rig rig{options};
    rig.replay_all(burst, LaneId::primary, first_burst);
    REQUIRE(rig.decoder.jobs_outstanding() == 1U);
    REQUIRE(rig.decoder.audio_request().has_value());
    const auto request = rig.decoder.audio_request().value_or(AudioRequest{});
    const auto end_last = burst.end().capture_sample; // one lane: the last end is the primary's

    // Before the bound nothing goes out; at it, the windows' output does (rule bound).
    CHECK(rig.decoder.tick(end_last + bound - 1U).deadlines.empty());
    CHECK(rig.sink.received.empty());
    const auto tick = rig.decoder.tick(end_last + bound);
    REQUIRE(tick.deadlines.size() == 1U);
    CHECK(tick.deadlines[0].burst == first_burst);
    CHECK(tick.deadlines[0].octets == burst.payload.size());
    CHECK(rig.sink.received == burst.payload);
    CHECK(rig.decoder.selection_counters().completion_deadline_hits == 1U);
    CHECK(rig.decoder.tick(end_last + 2U * bound).deadlines.empty()); // claimed once

    // The job still runs on its audio, and the same copy is not offered again.
    REQUIRE(rig.serve(request, burst).selected);
    if (rig.decoder.second_pass_pending())
    {
        static_cast<void>(rig.serve_second_pass(burst));
    }
    CHECK(rig.sink.received == burst.payload);
    for (const auto& alternate : rig.sink.alternates)
    {
        CHECK(alternate != burst.payload);
    }
    CHECK(rig.decoder.jobs_outstanding() == 0U);
    CHECK(rig.sink.settled == 1U);
}

TEST_CASE("A deadline with nothing of main's to deliver leaves the first delivery to the job: its copy goes out as the burst's octets", "[streaming_burst_decoder][completion]")
{
    // The primary's windows fail, so main's product is empty. The deadline sends nothing and
    // must not take the claim: the whole decode's copy of the message then went out as an
    // alternate, and the burst delivered nothing.
    const bool host = GENERATE(false, true);
    CAPTURE(host);
    const auto burst = record(mode_2400s, short_payload_octets, feed_on(host));
    const auto options = with_capture(false);
    REQUIRE(options.completion_deadline_samples != 0U);
    Rig rig{options};
    rig.fail_primary = true;
    rig.replay_all(burst, LaneId::primary, first_burst);
    REQUIRE(rig.decoder.jobs_outstanding() == 1U);
    REQUIRE(rig.decoder.jobs().front()->main_product().empty());
    const auto request = rig.decoder.audio_request().value_or(AudioRequest{});
    REQUIRE(request.ready);
    const auto deadline = rig.decoder.jobs().front()->deadline_sample();
    REQUIRE(deadline != 0U);

    const auto tick = rig.decoder.tick(deadline);
    REQUIRE(tick.deadlines.size() == 1U);
    CHECK(tick.deadlines[0].octets == 0U);
    CHECK(rig.sink.received.empty());
    CHECK(rig.decoder.selection_counters().completion_deadline_hits == 1U);
    CHECK_FALSE(rig.decoder.jobs().front()->first_claimed());
    CHECK(rig.decoder.tick(deadline + options.completion_deadline_samples).deadlines.empty()); // counted once

    const auto served = rig.serve(request, burst);
    REQUIRE(served.selected);
    CHECK(served.selection.whole_octets == burst.payload.size());
    CHECK(rig.sink.received == burst.payload);
    CHECK(rig.sink.alternates.empty());
    CHECK(rig.decoder.selection_counters().completion_deadline_hits == 1U);
    CHECK(rig.decoder.jobs_outstanding() == 0U);
}

TEST_CASE("A host's stop with nothing of main's to deliver claims nothing, and counts the deadline once", "[streaming_burst_decoder][completion]")
{
    const auto burst = record(mode_2400s, short_payload_octets);
    Rig rig{with_capture(false)};
    rig.fail_primary = true;
    rig.replay_all(burst, LaneId::primary, first_burst);
    REQUIRE(rig.decoder.jobs_outstanding() == 1U);
    const auto job = rig.decoder.jobs().front();
    REQUIRE(job->main_product().empty());
    CHECK(rig.decoder.finish_jobs_now() == 0U); // nothing went out
    CHECK_FALSE(job->first_claimed());
    CHECK(rig.sink.received.empty());
    CHECK(rig.decoder.selection_counters().completion_deadline_hits == 1U);
    CHECK(rig.decoder.jobs_outstanding() == 0U);
    CHECK(rig.sink.settled == 1U);
}

TEST_CASE("First deliveries leave in burst order: a newer burst decided at once waits for the older burst's job", "[streaming_burst_decoder][completion]")
{
    // An older short burst's job waits for its audio; a newer strong long burst decides its
    // product inline at the hand-off. Its octets wait in its job until the older burst's go
    // out, so the DTE never gets burst N+1 ahead of burst N (the terminal's ring would hold
    // N+1 at its head behind N's DCD, and N's octets behind N+1's).
    const bool host = GENERATE(false, true);
    CAPTURE(host);
    const auto older = record(mode_2400s, short_payload_octets, feed_on(host));
    const auto newer = record(mode_600l, short_payload_octets, feed_on(host));
    Rig rig{with_capture(true)};
    rig.replay_all(older, LaneId::primary, first_burst);
    REQUIRE(rig.decoder.jobs_outstanding() == 1U);
    const auto request = rig.decoder.audio_request().value_or(AudioRequest{});
    REQUIRE(request.ready);
    rig.replay_all(newer, LaneId::primary, second_burst);
    CHECK(rig.sink.received.empty()); // the newer burst's octets wait in its job
    REQUIRE(rig.decoder.jobs_outstanding() == 2U);
    CHECK(rig.decoder.jobs().front()->burst() == first_burst);
    CHECK(rig.decoder.jobs().back()->first_claimed());
    CHECK(rig.sink.settled == 0U);

    REQUIRE(rig.serve(request, older).selected);
    if (rig.pending_job)
    {
        static_cast<void>(rig.serve(rig.pass_request(), older));
    }
    auto expected = older.payload;
    expected.insert(expected.end(), newer.payload.begin(), newer.payload.end());
    CHECK(rig.sink.received == expected);
    CHECK(rig.decoder.jobs_outstanding() == 0U);
    CHECK(rig.sink.settled == 2U);
    CHECK(rig.sink.last_settled == second_burst);
}

// The first-delivery slot : a deadline with nothing of main's to send leaves the
// slot open, the bursts after it wait, and a newer burst's own deadline closes an older slot
// still open (counted), so every burst meets its deadline and order never breaks.
TEST_CASE("An empty deadline leaves the slot open: the older burst's recovery goes first, then the newer burst decided at once", "[streaming_burst_decoder][completion]")
{
    const auto older = record(mode_2400s, short_payload_octets);
    const auto newer = record(mode_600l, slot_newer_octets);
    Rig rig{with_capture(true)};
    rig.fail_primary = true; // main's product of the older burst is empty
    rig.replay_all(older, LaneId::primary, first_burst);
    rig.fail_primary = false;
    REQUIRE(rig.decoder.jobs_outstanding() == 1U);
    const auto request = rig.decoder.audio_request().value_or(AudioRequest{});
    REQUIRE(request.ready);
    const auto older_deadline = rig.decoder.jobs().front()->deadline_sample();
    REQUIRE(rig.decoder.tick(older_deadline).deadlines.size() == 1U); // nothing sent
    rig.replay_all(newer, LaneId::primary, second_burst);
    REQUIRE(rig.decoder.jobs_outstanding() == 2U);
    CHECK(rig.decoder.jobs().back()->first_claimed());
    CHECK(rig.sink.received.empty()); // the newer burst waits behind the open slot

    REQUIRE(rig.serve(request, older).selected);
    auto expected = older.payload;
    expected.insert(expected.end(), newer.payload.begin(), newer.payload.end());
    CHECK(rig.sink.received == expected);
    CHECK(rig.sink.alternates.empty());
    CHECK(rig.decoder.selection_counters().completion_forced_closures == 0U);
    CHECK(rig.decoder.jobs_outstanding() == 0U);
}

TEST_CASE("A newer burst's own deadline closes the older open slot: it goes out on time, and the older burst's recovery is an alternate", "[streaming_burst_decoder][completion]")
{
    const auto older = record(mode_2400s, short_payload_octets);
    const auto newer = record(mode_600l, slot_newer_octets);
    Rig rig{with_capture(true)};
    rig.fail_primary = true;
    rig.replay_all(older, LaneId::primary, first_burst);
    rig.fail_primary = false;
    const auto request = rig.decoder.audio_request().value_or(AudioRequest{});
    REQUIRE(request.ready);
    rig.replay_all(newer, LaneId::primary, second_burst);
    REQUIRE(rig.decoder.jobs_outstanding() == 2U);
    const auto newer_deadline = rig.decoder.jobs().back()->deadline_sample();
    REQUIRE(newer_deadline >= rig.decoder.jobs().front()->deadline_sample());

    static_cast<void>(rig.decoder.tick(newer_deadline));
    static_cast<void>(rig.decoder.drain_deliveries()); // the host's drain after its tick
    CHECK(rig.sink.received == newer.payload);
    CHECK(rig.decoder.selection_counters().completion_forced_closures == 1U);

    REQUIRE(rig.serve(request, older).selected); // the older burst recovers after all
    CHECK(rig.sink.received == newer.payload);
    REQUIRE(rig.sink.alternates.size() == 1U);
    CHECK(rig.sink.alternates.front() == older.payload);
    CHECK(rig.decoder.jobs_outstanding() == 0U);
}

TEST_CASE("The forced closure keys on the waiting burst's own deadline, even where an older burst's comes later", "[streaming_burst_decoder][completion]")
{
    // A long older burst (twice its length on the air) has a later deadline than a short newer
    // one: the newer burst's deadline closes the older slot and delivers main's product on
    // time; the older burst's recovery is an alternate.
    auto options = with_capture(false);
    options.completion_deadline_samples = 48000U; // a one-second bound: the lengths decide
    const auto older = record(mode_2400s, long_payload_octets);
    const auto newer = record(mode_2400s, short_payload_octets);
    Rig rig{options};
    rig.fail_primary = true;
    rig.replay_all(older, LaneId::primary, first_burst);
    rig.fail_primary = false;
    const auto older_request = rig.decoder.audio_request().value_or(AudioRequest{});
    REQUIRE(older_request.ready);
    rig.replay_all(newer, LaneId::primary, second_burst);
    REQUIRE(rig.decoder.jobs_outstanding() == 2U);
    const auto older_deadline = rig.decoder.jobs().front()->deadline_sample();
    const auto newer_deadline = rig.decoder.jobs().back()->deadline_sample();
    REQUIRE(newer_deadline < older_deadline);

    const auto tick = rig.decoder.tick(newer_deadline);
    CHECK(rig.sink.received == newer.payload); // main's product of the newer burst, on time
    CHECK(rig.decoder.selection_counters().completion_forced_closures == 1U);
    CHECK(tick.deadlines.size() == 2U); // the older slot closed (counted once), the newer delivered
    CHECK(rig.decoder.jobs().front()->first_claimed());

    REQUIRE(rig.serve(older_request, older).selected);
    REQUIRE(rig.sink.alternates.size() == 1U);
    CHECK(rig.sink.alternates.front() == older.payload);
}

TEST_CASE("A first delivery claimed and queued behind an open slot drains before a newer burst's deadline delivery", "[streaming_burst_decoder][completion]")
{
    // Three bursts: the oldest's slot open (main empty), the middle one decided at once (its
    // first delivery claimed and queued behind the oldest), the newest waiting for its job. At
    // the newest burst's deadline the oldest slot closes; the middle burst's queued copy goes
    // out before the newest burst's deadline copy, which follows on the next pass.
    auto options = with_capture(true);
    options.completion_deadline_samples = 48000U;
    const auto oldest = record(mode_2400s, short_payload_octets);
    const auto middle = record(mode_600l, slot_newer_octets);
    const auto newest = record(mode_2400s, slot_newest_octets);
    Rig rig{options};
    rig.fail_primary = true;
    rig.replay_all(oldest, LaneId::primary, first_burst);
    rig.fail_primary = false;
    rig.replay_all(middle, LaneId::primary, second_burst);
    rig.replay_all(newest, LaneId::primary, third_burst);
    REQUIRE(rig.decoder.jobs_outstanding() == 3U);
    REQUIRE(rig.decoder.jobs()[1]->first_claimed());
    REQUIRE_FALSE(rig.decoder.jobs()[2]->first_claimed());
    const auto newest_deadline = rig.decoder.jobs()[2]->deadline_sample();
    REQUIRE(newest_deadline < rig.decoder.jobs()[1]->deadline_sample());
    CHECK(rig.sink.received.empty());

    static_cast<void>(rig.decoder.tick(newest_deadline));
    CHECK(rig.sink.received.empty()); // the middle burst's copy is still queued: the newest waits
    static_cast<void>(rig.decoder.drain_deliveries());
    CHECK(rig.sink.received == middle.payload);
    static_cast<void>(rig.decoder.tick(newest_deadline));
    auto expected = middle.payload;
    expected.insert(expected.end(), newest.payload.begin(), newest.payload.end());
    CHECK(rig.sink.received == expected);
    CHECK(rig.decoder.selection_counters().completion_forced_closures == 1U);
}

TEST_CASE("A forced fallback never passes an older first delivery the job claimed and queued, and a claimed slot is never closed", "[streaming_burst_decoder][completion]")
{
    // Three short bursts, deadlines A after B after C (their lengths decide with a one-second
    // bound). A's job has claimed and queued its copy (as the completion thread does) and not
    // drained it; B is open with main's product; C is due. The forced copy of B went out
    // before A's (B, A, C). The scan now stops at A, which keeps its slot; after the host's
    // drain the next pass closes B and delivers C: A, B, C.
    auto options = with_capture(false);
    options.completion_deadline_samples = 48000U;
    const auto a = record(mode_2400s, long_payload_octets);
    const auto b = record(mode_2400s, weak_short_octets);
    const auto c = record(mode_2400s, short_payload_octets);
    Rig rig{options};
    rig.replay_all(a, LaneId::primary, first_burst);
    const auto request_a = rig.decoder.audio_request().value_or(AudioRequest{});
    REQUIRE(request_a.ready);
    rig.replay_all(b, LaneId::primary, second_burst);
    rig.replay_all(c, LaneId::primary, third_burst);
    REQUIRE(rig.decoder.jobs_outstanding() == 3U);
    const auto deadline_a = rig.decoder.jobs()[0]->deadline_sample();
    const auto deadline_b = rig.decoder.jobs()[1]->deadline_sample();
    const auto deadline_c = rig.decoder.jobs()[2]->deadline_sample();
    REQUIRE(deadline_c < deadline_b);
    REQUIRE(deadline_b < deadline_a);

    // A's job runs its selection and claims its first delivery; nothing drains it yet.
    const auto first = ::modem::common::narrow<std::size_t>(request_a.first_sample);
    const auto last = std::min(::modem::common::narrow<std::size_t>(request_a.last_sample), a.audio.size());
    std::vector<float> capture(a.audio.begin() + ::modem::common::to_offset(first), a.audio.begin() + ::modem::common::to_offset(last));
    static_cast<void>(rig.decoder.complete_audio(request_a, capture, CaptureWindow{request_a.first_sample, request_a.last_sample, false, false}));
    const auto job_a = rig.decoder.runnable_job();
    REQUIRE(job_a != nullptr);
    REQUIRE(job_a->burst() == first_burst);
    job_a->run_selection(rig.decoder.completion_workspace());
    REQUIRE(job_a->first_claimed());
    REQUIRE(rig.sink.received.empty());

    static_cast<void>(rig.decoder.tick(deadline_c));
    CHECK(rig.sink.received.empty());  // neither B's forced copy nor C passes A's queued one
    CHECK_FALSE(job_a->slot_closed()); // the claim was the job's: its slot is not closed under it
    CHECK(rig.decoder.selection_counters().completion_forced_closures == 0U);

    static_cast<void>(rig.decoder.drain_deliveries());
    CHECK(rig.sink.received == a.payload);
    static_cast<void>(rig.decoder.tick(deadline_c));
    auto expected = a.payload;
    expected.insert(expected.end(), b.payload.begin(), b.payload.end());
    expected.insert(expected.end(), c.payload.begin(), c.payload.end());
    CHECK(rig.sink.received == expected);
    CHECK(rig.decoder.selection_counters().completion_forced_closures == 1U);
}

TEST_CASE("A first delivery the sink does not take stays queued and goes out whole on the next offer, ahead of the bursts after it", "[streaming_burst_decoder][completion]")
{
    // A host that refused a first delivery (a quarantine) used to lose it: the class counted it
    // made and let the next burst go. It is made only when all of it is taken.
    const auto older = record(mode_2400s, short_payload_octets);
    const auto newer = record(mode_600l, slot_newer_octets);
    Rig rig{with_capture(true)};
    rig.replay_all(older, LaneId::primary, first_burst);
    const auto request = rig.decoder.audio_request().value_or(AudioRequest{});
    REQUIRE(request.ready);
    rig.sink.refuse = true;
    REQUIRE(rig.serve(request, older).selected); // the job decides; the sink refuses its first delivery
    CHECK(rig.sink.received.empty());
    REQUIRE(rig.decoder.jobs_outstanding() == 1U); // not retired: its first delivery is still to go
    CHECK_FALSE(rig.decoder.jobs().front()->first_delivered());
    rig.replay_all(newer, LaneId::primary, second_burst); // decided at once, waits behind it
    CHECK(rig.sink.received.empty());

    rig.sink.refuse = false;
    static_cast<void>(rig.decoder.drain_deliveries());
    auto expected = older.payload;
    expected.insert(expected.end(), newer.payload.begin(), newer.payload.end());
    CHECK(rig.sink.received == expected); // the older burst's whole copy, once, then the newer
    CHECK(rig.decoder.jobs_outstanding() == 0U);
}

TEST_CASE("A deadline copy the sink refuses keeps the order: the newer burst waits until that copy is taken", "[streaming_burst_decoder][completion]")
{
    const auto older = record(mode_2400s, short_payload_octets);
    const auto newer = record(mode_600l, slot_newer_octets);
    Rig rig{with_capture(true)};
    rig.replay_all(older, LaneId::primary, first_burst);  // its job waits for audio; main's product is its windows'
    rig.replay_all(newer, LaneId::primary, second_burst); // decided at once, queued behind it
    REQUIRE(rig.decoder.jobs_outstanding() == 2U);
    const auto newer_deadline = rig.decoder.jobs().back()->deadline_sample();
    rig.sink.refuse = true;
    static_cast<void>(rig.decoder.tick(newer_deadline)); // the older slot closes at its own deadline: its copy is refused
    static_cast<void>(rig.decoder.drain_deliveries());
    CHECK(rig.sink.received.empty()); // the newer burst's queued copy does not pass the refused one
    CHECK_FALSE(rig.decoder.jobs().front()->first_delivered());
    rig.sink.refuse = false;
    static_cast<void>(rig.decoder.tick(newer_deadline));
    static_cast<void>(rig.decoder.drain_deliveries());
    auto expected = older.payload;
    expected.insert(expected.end(), newer.payload.begin(), newer.payload.end());
    CHECK(rig.sink.received == expected);
}

TEST_CASE("A forced closure whose copy the sink refuses keeps blocking: the newer burst waits until that copy is taken", "[streaming_burst_decoder][completion]")
{
    // A long older burst (its deadline later) and a short newer one: the newer burst's deadline
    // forces the older slot, whose copy the sink refuses. The newer copy went out first ([2, 1]).
    auto options = with_capture(false);
    options.completion_deadline_samples = 48000U;
    const auto older = record(mode_2400s, long_payload_octets);
    const auto newer = record(mode_2400s, short_payload_octets);
    Rig rig{options};
    rig.replay_all(older, LaneId::primary, first_burst);
    rig.replay_all(newer, LaneId::primary, second_burst);
    REQUIRE(rig.decoder.jobs_outstanding() == 2U);
    const auto newer_deadline = rig.decoder.jobs().back()->deadline_sample();
    REQUIRE(newer_deadline < rig.decoder.jobs().front()->deadline_sample());
    rig.sink.refuse = true;
    static_cast<void>(rig.decoder.tick(newer_deadline));
    static_cast<void>(rig.decoder.drain_deliveries());
    CHECK(rig.sink.received.empty());
    CHECK(rig.decoder.selection_counters().completion_forced_closures == 1U);
    rig.sink.refuse = false;
    static_cast<void>(rig.decoder.drain_deliveries());
    CHECK(rig.sink.received == older.payload); // the older copy first
    static_cast<void>(rig.decoder.tick(newer_deadline));
    auto expected = older.payload;
    expected.insert(expected.end(), newer.payload.begin(), newer.payload.end());
    CHECK(rig.sink.received == expected);
}

TEST_CASE("A stop drains while it moves, and counts what the sink still refuses as undelivered", "[streaming_burst_decoder][completion]")
{
    const auto burst = record(mode_2400s, short_payload_octets);
    Rig rig{with_capture(true)};
    rig.replay_all(burst, LaneId::primary, first_burst);
    rig.sink.refuse = true;
    CHECK(rig.decoder.finish_jobs_now() == 1U); // main's product offered, refused
    CHECK(rig.sink.received.empty());
    const auto counters = rig.decoder.selection_counters();
    CHECK(counters.completion_stop_undelivered_bursts == 1U);
    CHECK(counters.completion_stop_undelivered_octets == burst.payload.size());
    CHECK(rig.decoder.jobs_outstanding() == 0U);
    CHECK(rig.sink.settled == 1U);
}

TEST_CASE("A stop offers in burst order: a refused older burst keeps a newer one behind it, and both are counted", "[streaming_burst_decoder][completion]")
{
    const auto older = record(mode_2400s, short_payload_octets);
    const auto newer = record(mode_2400s, weak_short_octets);
    Rig rig{with_capture(true)};
    rig.replay_all(older, LaneId::primary, first_burst);
    rig.replay_all(newer, LaneId::primary, second_burst);
    REQUIRE(rig.decoder.jobs_outstanding() == 2U);
    rig.sink.refuse_burst = first_burst; // the sink takes burst 2, refuses burst 1
    static_cast<void>(rig.decoder.finish_jobs_now());
    CHECK(rig.sink.received.empty()); // burst 2 never goes ahead of burst 1
    const auto counters = rig.decoder.selection_counters();
    CHECK(counters.completion_stop_undelivered_bursts == 2U);
    CHECK(counters.completion_stop_undelivered_octets == older.payload.size() + newer.payload.size());
    CHECK(rig.decoder.jobs_outstanding() == 0U);
}

TEST_CASE("A stop drains while octets move: a sink that takes one octet a call receives all of it, nothing counted", "[streaming_burst_decoder][completion]")
{
    const auto burst = record(mode_2400s, short_payload_octets);
    Rig rig{with_capture(true)};
    rig.replay_all(burst, LaneId::primary, first_burst);
    rig.sink.take_at_most = 1U;
    CHECK(rig.decoder.finish_jobs_now() == 1U);
    CHECK(rig.sink.received == burst.payload);
    const auto counters = rig.decoder.selection_counters();
    CHECK(counters.completion_stop_undelivered_bursts == 0U);
    CHECK(counters.completion_stop_undelivered_octets == 0U);
}

TEST_CASE("A completion job's records read on the host's thread are as seeded, then as its selection left them, then as its passes left them", "[streaming_burst_decoder][completion][second_pass]")
{
    // The host reads a job's records on its decode thread while the job runs on another (the
    // holds, the pass flags, the counters it folds, the outcomes it logs): each read gets a
    // copy the job published, never the members it is writing.
    const bool host = GENERATE(false, true);
    CAPTURE(host);
    const auto burst = record_impaired(mode_2400s, weak_short_octets, weak_short_bursts.front().impairment, feed_on(host));
    Rig rig{with_capture(true)};
    rig.replay_all(burst, LaneId::primary, first_burst);
    REQUIRE(rig.decoder.jobs_outstanding() == 1U);
    const auto job = rig.decoder.jobs().front();
    CHECK_FALSE(job->selection_ran());
    CHECK(job->counters().selections == 0U);
    CHECK(rig.decoder.holding_for_selection());
    CHECK(rig.decoder.selection_pending());

    REQUIRE(rig.serve_selection(burst).selected);
    REQUIRE(rig.pending_job == job);
    CHECK(job->selection_ran());
    CHECK_FALSE(rig.decoder.holding_for_selection());
    CHECK(job->counters().selections == 1U);
    CHECK(job->counters().second_pass_runs == 0U);
    REQUIRE(job->second_pass_pending());
    CHECK_FALSE(job->second_pass_outcome().ran);
    const auto choice = job->selection_outcome().choice;

    // The passes on another thread, the decode thread reading meanwhile: the selection's
    // record until the job is done, then the passes'.
    std::atomic<bool> finished{false};
    std::thread passes(
        [&]
        {
            job->run_passes(rig.decoder.completion_workspace());
            finished.store(true, std::memory_order_release);
        });
    std::size_t reads = 0U;
    bool steady = true;
    while (!finished.load(std::memory_order_acquire))
    {
        const auto runs = rig.decoder.selection_counters().second_pass_runs;
        steady = steady && (runs == 0U || job->done()) && rig.decoder.selection_outcome().choice == choice && !rig.decoder.holding_for_selection();
        ++reads;
    }
    passes.join();
    CHECK(steady);
    CHECK(reads > 0U);
    CHECK(job->done());
    CHECK(job->second_pass_outcome().ran);
    CHECK_FALSE(job->second_pass_pending());
    CHECK(job->counters().second_pass_runs == 1U);
    rig.decoder.job_done(job);
    rig.pending_job.reset();
    CHECK(rig.decoder.jobs_outstanding() == 0U);
    CHECK(rig.decoder.selection_counters().second_pass_runs == 1U);
}

TEST_CASE("The completion deadline is a backstop: the bound after a short burst's end, twice the burst's length after a long one's", "[streaming_burst_decoder][completion]")
{
    // The 224600Z, 224806Z and 234526Z 300L re-cuts (8 to 15 blocks) took about 19 s of
    // processor for their whole completion and met a fixed 30 s deadline with three monitors
    // sharing the processor: main's copy went out first and the verified one as an alternate.
    // The deadline is a backstop (best decoder first): 120 s, or twice the length on the air.
    using ::modem::m110a::completion_deadline_sample;
    constexpr std::uint64_t rate = 48000U;
    constexpr std::uint64_t bound = ::modem::m110a::completion_deadline_bound_seconds * rate;
    STATIC_REQUIRE(bound == 120U * rate);
    constexpr std::uint64_t begin = 10U * rate;
    constexpr std::uint64_t short_end = begin + 3U * rate;
    constexpr std::uint64_t long_end = begin + 62U * rate;
    constexpr std::uint64_t longer_end = begin + 100U * rate;
    STATIC_CHECK(completion_deadline_sample(begin, short_end, bound) == short_end + bound);
    STATIC_CHECK(completion_deadline_sample(begin, begin + 60U * rate, bound) == begin + 60U * rate + bound); // twice the length is the bound
    STATIC_CHECK(completion_deadline_sample(begin, long_end, bound) == long_end + 124U * rate);
    STATIC_CHECK(completion_deadline_sample(begin, longer_end, bound) == longer_end + 200U * rate);
    STATIC_CHECK(completion_deadline_sample(begin, long_end, 0U) == 0U); // no bound, no deadline

    // The class sets it so: a recorded 2400S burst of 64 octets gets the bound after its end.
    const auto burst = record(mode_2400s, short_payload_octets);
    Rig rig{with_capture(true)};
    rig.replay_all(burst, LaneId::primary, first_burst);
    REQUIRE(rig.decoder.jobs_outstanding() == 1U);
    const auto& job = *rig.decoder.jobs().front();
    CHECK(job.deadline_sample() == completion_deadline_sample(burst.begun_at(), job.end_last_sample(), rig.decoder.completion_deadline_samples()));
    CHECK(job.deadline_sample() == job.end_last_sample() + rig.decoder.completion_deadline_samples());
}

TEST_CASE("A host's stop delivers every outstanding job's main product as it is", "[streaming_burst_decoder][completion]")
{
    const auto burst = record(mode_2400s, long_payload_octets);
    Rig rig{with_capture(true)};
    rig.replay_all(burst, LaneId::primary, first_burst);
    REQUIRE(rig.decoder.jobs_outstanding() == 1U);
    CHECK(rig.sink.received.empty());
    CHECK(rig.decoder.finish_jobs_now() == 1U);
    CHECK(rig.sink.received == burst.payload);
    CHECK(rig.decoder.jobs_outstanding() == 0U);
    CHECK(rig.sink.settled == 1U);
    CHECK(rig.decoder.selection_counters().completion_deadline_hits == 1U);
    CHECK_FALSE(rig.decoder.audio_request().has_value());
}

TEST_CASE("A begin while the second pass is pending leaves the pass to its job, and the sink gets both bursts in order", "[streaming_burst_decoder][second_pass][completion]")
{
    const auto weak = record_impaired(mode_2400s, weak_short_octets, weak_short_bursts.front().impairment);
    const auto next = record(mode_2400s, weak_short_octets);
    REQUIRE(next.payload != weak.payload);
    Rig rig{with_capture(true)};
    rig.replay_all(weak, LaneId::primary, first_burst);
    REQUIRE(rig.serve_selection(weak).selected);
    REQUIRE(rig.decoder.second_pass_pending());
    const auto stale = rig.require_request(AudioRequestKind::second_pass);
    const auto product_octets = rig.decoder.second_pass_outcome().product_octets;
    REQUIRE(product_octets > 0U);
    CHECK(rig.sink.received.empty());

    SECTION("a request of another sequence is ignored")
    {
        auto other = stale;
        ++other.sequence;
        const auto report = rig.serve(other, weak);
        CHECK_FALSE(report.second_passed);
        CHECK(rig.decoder.second_pass_pending());
        CHECK(rig.sink.received.empty());
        CHECK(rig.decoder.selection_counters().second_pass_runs == 0U);
    }

    SECTION("the next burst's begin")
    {
        rig.replay(next, LaneId::primary, second_burst, 0U, next.begin_at + 1U);
        REQUIRE(rig.begins.size() == 2U);
        const auto& begin = rig.begins.back();
        CHECK_FALSE(begin.completion_queued); // the job was there before the begin
        CHECK(rig.decoder.selection_counters().second_pass_dropped == 0U);
        CHECK(rig.decoder.selection_counters().dropped == 0U);
        CHECK(rig.decoder.selection_counters().second_pass_runs == 0U);
        CHECK(rig.decoder.second_pass_pending()); // the pass is the job's, and the job stays
        CHECK(rig.decoder.jobs_outstanding() == 1U);
        CHECK(rig.decoder.burst() == second_burst);
        CHECK(rig.sink.received.empty());

        // The old burst's pass runs after the begin, and the sink gets its delivery.
        const auto late = rig.serve(stale, weak);
        REQUIRE(late.second_passed);
        CHECK(rig.decoder.selection_counters().second_pass_runs == 1U);
        const auto first_delivery = rig.sink.received;
        CHECK_FALSE(first_delivery.empty());
        CHECK(rig.sink.settled == 1U);
        CHECK(rig.sink.last_settled == first_burst);
        CHECK(rig.decoder.jobs_outstanding() == 0U);

        // The next burst runs on, and the sink gets it after the old one.
        rig.replay(next, LaneId::primary, second_burst, next.begin_at + 1U, next.end_at + 1U);
        rig.pump();
        REQUIRE(rig.serve_selection(next).selected);
        REQUIRE(rig.sink.received.size() == first_delivery.size() + next.payload.size());
        CHECK(std::equal(next.payload.begin(), next.payload.end(), rig.sink.received.begin() + ::modem::common::to_offset(first_delivery.size())));
        CHECK(rig.sink.settled == 2U);
        CHECK(rig.sink.last_settled == second_burst);
        CHECK_FALSE(rig.decoder.audio_request().has_value());
        CHECK(rig.decoder.second_pass_outcome().skip == SecondPassSkip::strong);
    }

    SECTION("the pass off queues nothing at the begin")
    {
        Rig off{with_capture(false)};
        off.replay_all(weak, LaneId::primary, first_burst);
        REQUIRE(off.serve_selection(weak).selected);
        CHECK_FALSE(off.decoder.second_pass_pending());
        const auto begin = off.decoder.begin(LaneId::primary, second_burst, next.snapshot());
        CHECK_FALSE(begin.completion_queued);
        CHECK(off.decoder.selection_counters().second_pass_dropped == 0U);
        CHECK(off.decoder.jobs_outstanding() == 0U);
    }
}

TEST_CASE("A begin while a long burst is held cuts its windows short into a completion job, and its output still goes out", "[streaming_burst_decoder][second_pass][completion]")
{
    const auto burst = record(mode_150l, ten_block_octets);
    Rig rig{with_capture(true)};
    rig.replay(burst, LaneId::primary, first_burst, 0U, burst.block_at(first_window_blocks - 1U));
    REQUIRE(rig.reports.size() == 1U);
    const auto held = rig.decoder.held_octets();
    REQUIRE(held > 0U);
    CHECK(rig.decoder.holding_for_second_pass());
    CHECK(rig.sink.received.empty());

    const auto report = rig.decoder.begin(LaneId::primary, second_burst, burst.snapshot());
    CHECK(report.completion_queued);
    CHECK(report.completion_cut_short); // its windows were not done
    CHECK(rig.decoder.held_octets() == 0U);
    CHECK(rig.decoder.jobs_outstanding() == 1U);
    CHECK(rig.decoder.selection_counters().completion_jobs == 1U);
    CHECK(rig.decoder.selection_counters().completion_cut_short == 1U);
    CHECK(rig.decoder.selection_counters().dropped == 0U);
    CHECK(rig.decoder.selection_counters().second_pass_dropped == 0U);
    CHECK(rig.sink.received.empty());

    // The job asks for the burst's audio to its cut, runs, and delivers what the windows held.
    REQUIRE(rig.decoder.audio_request().has_value());
    const auto request = rig.decoder.audio_request().value_or(AudioRequest{});
    CHECK(request.kind == AudioRequestKind::selection);
    REQUIRE(rig.serve(request, burst).selected);
    if (rig.decoder.second_pass_pending())
    {
        static_cast<void>(rig.serve_second_pass(burst));
    }
    CHECK_FALSE(rig.sink.received.empty());
    CHECK(rig.sink.settled == 1U);
    CHECK(rig.sink.last_settled == first_burst);
    CHECK(rig.decoder.jobs_outstanding() == 0U);
}

// The ring is outgrown before the burst ends, so the burst cannot be rebuilt whole: what is held
// streams, the rest of the burst streams, and no pass is asked for.
TEST_CASE("A held burst that outgrows the capture ring streams early, and gets no second pass", "[streaming_burst_decoder][second_pass]")
{
    const bool long_interleave = GENERATE(false, true);
    // After the first window, when octets are held, and at the begin, when none are.
    const bool after_first_window = GENERATE(false, true);
    INFO("long interleave: " << long_interleave << ", after the first window: " << after_first_window);
    const auto burst = long_interleave ? record(mode_150l, eleven_block_octets) : record(mode_2400s, long_payload_octets);
    auto options = with_capture(true);
    options.capture_capacity_samples = 1U; // a ring no burst fits
    Rig rig{options};
    const auto to = after_first_window ? burst.block_at(first_window_blocks - 1U) : burst.begin_at + 1U;
    rig.replay(burst, LaneId::primary, first_burst, 0U, to);
    const auto held = rig.decoder.held_octets();
    CHECK((held > 0U) == after_first_window);
    CHECK(rig.decoder.holding_for_second_pass() == long_interleave);
    CHECK(rig.decoder.holding_for_selection() == !long_interleave);

    const auto release = rig.decoder.tick(burst.snapshot().capture_sample).released;
    CHECK(release.released);
    CHECK(release.octets == held);
    CHECK(rig.sink.received.size() == held);
    CHECK_FALSE(rig.decoder.holding_for_selection());
    CHECK_FALSE(rig.decoder.holding_for_second_pass());
    CHECK(rig.decoder.second_pass_outcome().skip == SecondPassSkip::streamed);
    CHECK(rig.decoder.selection_counters().streamed_early == 1U);

    // The rest streams window by window, and the burst ends with nothing owed to the capture.
    rig.replay(burst, LaneId::primary, first_burst, to, burst.end_at + 1U);
    CHECK_FALSE(rig.decoder.selection_pending());
    CHECK_FALSE(rig.decoder.second_pass_pending());
    rig.pump();
    CHECK(rig.sink.received == burst.payload);
    CHECK_FALSE(rig.decoder.audio_request().has_value());
    CHECK_FALSE(rig.decoder.owes_more());
    CHECK(rig.sink.settled == 1U);
    CHECK(rig.decoder.second_pass_outcome().skip == SecondPassSkip::streamed);
    CHECK(rig.decoder.selection_counters().second_pass_runs == 0U);
    CHECK(rig.decoder.selection_counters().selections == 0U);
}

// Design 9.1: no burst allocates the re-sampled buffer. A held burst streams early before its
// capture outgrows the ring, so the window pass 2 reads (one lead before the begin to the tail and
// the EOM margin past the end) stays under the capacity plus that margin, and the buffer is sized
// for it at construction. The burst here is the longest the ring holds.
TEST_CASE("The re-sampled buffer is sized once for the longest window the capture ring holds", "[streaming_burst_decoder][second_pass]")
{
    const auto burst = record_impaired(mode_2400s, weak_short_octets, weak_short_bursts.front().impairment);
    Rig unlimited{with_capture(true)};
    unlimited.replay_all(burst, LaneId::primary, first_burst);
    REQUIRE(unlimited.serve_selection(burst).selected);
    const auto unlimited_request = unlimited.require_request(AudioRequestKind::second_pass);
    const auto window_samples = unlimited_request.last_sample - unlimited_request.first_sample;
    REQUIRE(window_samples > ::modem::m110a::selection_margin_samples);

    auto options = with_capture(true);
    options.capture_capacity_samples = window_samples - ::modem::m110a::selection_margin_samples + 1U; // the smallest ring that still holds it
    Rig rig{options};
    const auto sized = rig.decoder.second_pass_buffer_samples();
    CHECK(sized == options.capture_capacity_samples + ::modem::m110a::selection_margin_samples);
    rig.replay_all(burst, LaneId::primary, first_burst);
    REQUIRE(rig.serve_selection(burst).selected);
    CHECK(rig.decoder.second_pass_outcome().skip == SecondPassSkip::none); // held to the end, not streamed early
    const auto request = rig.require_request(AudioRequestKind::second_pass);
    CHECK(request.last_sample - request.first_sample <= options.capture_capacity_samples + ::modem::m110a::selection_margin_samples);
    const auto passed = rig.serve(request, burst);
    REQUIRE(passed.second_passed);
    CHECK(passed.second_pass.ran);
    CHECK(rig.decoder.second_pass_buffer_samples() == sized); // the pass allocated nothing
}

// A long burst's output is held to its end for the pass, so it must be decided however its windows
// stop. Window 1 of an 11-block burst is held when the windows end early: the primary's decode fails
// in the finalize, or the host stops the windows (after the end, or while the burst runs). The held
// octets are then the product: with no exact EOM among them the pass is raised and rule C's choice
// is delivered, else they are delivered at once. They must not stay held with the burst settled.
TEST_CASE("A long burst held for the second pass is decided when its windows stop early", "[streaming_burst_decoder][second_pass][.long]")
{
    enum class Stop : std::uint8_t
    {
        primary_fails_in_finalize,
        host_stops_after_end,
        host_stops_while_running
    };
    const auto burst = record(mode_150l, eleven_block_octets);
    REQUIRE(burst.end().blocks_completed == first_long_blocks + 3U);

    // With the pass off, window 1 reaches the sink as it is decoded: the octets the held ones must match.
    Rig off{with_capture(false)};
    off.replay(burst, LaneId::primary, first_burst, 0U, burst.end_at);
    const auto first_window_octets = off.sink.received.size();
    REQUIRE(first_window_octets > 0U);
    REQUIRE(first_window_octets < burst.payload.size());
    CHECK(std::ranges::equal(off.sink.received, std::span<const std::uint8_t>{burst.payload}.first(first_window_octets)));

    for (const auto stop : {Stop::primary_fails_in_finalize, Stop::host_stops_after_end, Stop::host_stops_while_running})
    {
        INFO("stop: " << std::to_underlying(stop));
        Rig rig{with_capture(true)};
        rig.replay(burst, LaneId::primary, first_burst, 0U, burst.end_at);
        REQUIRE(rig.decoder.held_octets() == first_window_octets);
        CHECK(rig.decoder.holding_for_second_pass());
        CHECK(rig.sink.received.empty());

        switch (stop)
        {
        case Stop::primary_fails_in_finalize:
        {
            rig.fail_primary = true;
            rig.replay(burst, LaneId::primary, first_burst, burst.end_at, burst.end_at + 1U);
            rig.pump();
            REQUIRE(rig.reports.back().primary_failed);
            break;
        }
        case Stop::host_stops_after_end:
        {
            rig.replay(burst, LaneId::primary, first_burst, burst.end_at, burst.end_at + 1U);
            [[maybe_unused]] const auto stopped = rig.decoder.stop_windows(StopReason::repair_delivered);
            break;
        }
        case Stop::host_stops_while_running:
        {
            [[maybe_unused]] const auto stopped = rig.decoder.stop_windows(StopReason::repair_delivered);
            CHECK(rig.decoder.holding_for_second_pass()); // the burst has not ended: nothing is decided yet
            rig.replay(burst, LaneId::primary, first_burst, burst.end_at, burst.end_at + 1U);
            break;
        }
        }

        // The burst is decided on the window it has: nothing is held any longer.
        CHECK_FALSE(rig.decoder.holding_for_second_pass());
        CHECK(rig.decoder.held_octets() == 0U);
        if (rig.decoder.second_pass_pending())
        {
            // The EOM was in a window that did not run, so the product reads no exact EOM and the pass is raised.
            const auto decided = rig.decoder.second_pass_outcome();
            CHECK(decided.skip == SecondPassSkip::none);
            CHECK(decided.product_octets == first_window_octets);
            CHECK(second_pass_wanted(product_figure(decided)));
            CHECK(rig.sink.received.empty());
            CHECK(rig.sink.settled == 0U);
            const auto passed = rig.serve_second_pass(burst);
            REQUIRE(passed.second_passed);
            check_second_pass_delivery(rig, passed.second_pass);
            CHECK(passed.second_pass.product_hash == receive_prefix_fingerprint(off.sink.received));
            if (!passed.second_pass.chose_second)
            {
                CHECK(rig.sink.received == off.sink.received);
            }
        }
        else
        {
            CHECK(rig.sink.received == off.sink.received);
        }
        CHECK_FALSE(rig.sink.received.empty());
        CHECK_FALSE(rig.decoder.holding_for_second_pass());
        CHECK(rig.decoder.held_octets() == 0U);
        CHECK_FALSE(rig.decoder.audio_request().has_value());
        CHECK_FALSE(rig.decoder.owes_more());
        CHECK(rig.sink.settled == 1U);
    }
}

TEST_CASE("The second pass does not run on the routes that take no windows", "[streaming_burst_decoder][second_pass]")
{
    // The recorder's tap leaves the route to the snapshot, as the host's rules decide it; a patched
    // snapshot is the route (the fixtures have no 4800 bps waveform).
    const auto burst = record(mode_600l, short_payload_octets);

    SECTION("75 bps without the capture (with it, the burst is held for pass 2: #245's cases below)")
    {
        auto options = with_capture(true);
        options.capture_enabled = false;
        Rig rig{options};
        rig.replay(burst, LaneId::primary, first_burst, 0U, burst.end_at + 1U, [](BurstSnapshot& snapshot) { snapshot.mode.data_rate = DataRate::bps75; });
        REQUIRE(rig.begins.size() == 1U);
        CHECK(rig.begins[0].route == BurstRoute::adaptive_payload);
        CHECK_FALSE(rig.begins[0].hold_adaptive_payload);
        CHECK_FALSE(rig.decoder.take_adaptive_octets(first_burst, burst.payload));
        CHECK(rig.decoder.second_pass_outcome().skip == SecondPassSkip::route);
        CHECK_FALSE(rig.decoder.second_pass_outcome().ran);
        CHECK_FALSE(rig.decoder.holding_for_second_pass());
        CHECK_FALSE(rig.decoder.second_pass_pending());
        CHECK_FALSE(rig.decoder.audio_request().has_value());
        CHECK(rig.sink.settled == 1U); // the adaptive stream owns the payload: nothing owed
        CHECK(rig.sink.received.empty());
        CHECK(rig.decoder.selection_counters().second_pass_runs == 0U);
    }

    SECTION("4800 bps")
    {
        Rig rig{with_capture(true)};
        rig.replay(burst, LaneId::primary, first_burst, 0U, burst.end_at + 1U,
                   [](BurstSnapshot& snapshot)
                   {
                       snapshot.mode.data_rate = DataRate::bps4800;
                       snapshot.whole_block = true;
                   });
        REQUIRE(rig.begins.size() == 1U);
        CHECK(rig.begins[0].route == BurstRoute::whole_block);
        CHECK(rig.decoder.second_pass_outcome().skip == SecondPassSkip::route);
        CHECK_FALSE(rig.decoder.holding_for_second_pass());
        CHECK_FALSE(rig.decoder.second_pass_pending());
        // The one request is the whole-block decode's, and it is not a second pass.
        const auto request = rig.require_request(AudioRequestKind::whole_block_end);
        CHECK_FALSE(rig.request_of(AudioRequestKind::second_pass).has_value());
        std::vector<float> none;
        const auto report = rig.decoder.complete_audio(request, none, CaptureWindow{request.first_sample, request.first_sample, true, false});
        CHECK_FALSE(report.second_passed);
        CHECK(rig.decoder.second_pass_outcome().skip == SecondPassSkip::route);
        CHECK(rig.decoder.selection_counters().second_pass_runs == 0U);
    }
}

// A gap announced while the burst runs releases the held output at once (the repair works on what
// reached the DTE), so the burst is never decided and no pass is asked for, short or long. The
// reason the pass does not run is the gap.
// ----------------------------------------------------------------------------- 75 bps held for pass 2

constexpr BodyMode mode_75s{DataRate::bps75, BodyInterleave::short_block};
constexpr std::size_t seventy_five_octets = 24U;

// The host's part of a held 75 bps burst's end watch: every step the class asks for, served from
// the recording, until it asks for something else. Returns the steps served.
std::size_t serve_watch(Rig& rig, const RecordedBurst& burst)
{
    std::size_t steps = 0U;
    while (const auto request = rig.request_of(AudioRequestKind::second_pass_watch))
    {
        static_cast<void>(rig.serve(*request, burst));
        ++steps;
        REQUIRE(steps < 5000U);
    }
    return steps;
}

// The receiver let go halfway through the body with no EOM, as the 75 bps group gate
// does on a clock it cannot follow: the end a held burst then reports.
BurstEnd released_halfway(const RecordedBurst& burst)
{
    auto end = burst.end();
    end.reason = ::modem::m110a::BodyReceiveFault::loss_of_lock;
    end.eom_found = false;
    end.message_bits = 0U;
    end.blocks_completed = std::max<std::size_t>(end.blocks_completed / 2U, 1U);
    end.locked_blocks = end.blocks_completed;
    end.capture_sample = burst.begun_at() + (burst.end().capture_sample - burst.begun_at()) / 2U;
    return end;
}

TEST_CASE("A 75 bps burst with the second pass on is held to its end and decoded again", "[streaming_burst_decoder][second_pass][seventy_five]")
{
    const auto burst = record(mode_75s, seventy_five_octets);
    REQUIRE(burst.end().eom_found);
    Rig rig{with_capture(true)};
    rig.replay(burst, LaneId::primary, first_burst, 0U, burst.end_at); // all but the end
    REQUIRE(rig.begins.size() == 1U);
    CHECK(rig.begins[0].route == BurstRoute::adaptive_payload);
    CHECK(rig.begins[0].hold_adaptive_payload);
    CHECK_FALSE(rig.begins[0].armed);
    CHECK(rig.decoder.holding_for_second_pass());
    CHECK(rig.decoder.second_pass_outcome().anchored);
    CHECK(rig.decoder.second_pass_outcome().skip == SecondPassSkip::none);
    const std::span<const std::uint8_t> payload{burst.payload};
    const auto half = payload.size() / 2U;

    SECTION("an exact EOM: pass 2 decodes the burst's window, and equal copies go out once")
    {
        REQUIRE(rig.decoder.take_adaptive_octets(first_burst, payload));
        CHECK(rig.sink.received.empty());                                         // held, not at the DTE
        CHECK_FALSE(rig.decoder.take_adaptive_octets(first_burst + 1U, payload)); // another burst's: not this hold
        rig.replay(burst, LaneId::primary, first_burst, burst.end_at, burst.end_at + 1U);
        CHECK_FALSE(rig.request_of(AudioRequestKind::second_pass_watch).has_value()); // an EOM: no watch
        const auto passed = rig.serve_second_pass(burst);
        REQUIRE(passed.second_passed);
        CHECK(passed.second_pass.ran);
        CHECK(passed.second_pass.skip == SecondPassSkip::none); // no agreement at 75 bps, and the pass ran
        CHECK_FALSE(passed.second_pass.watched);
        CHECK(passed.second_pass.product_exact_eom);
        CHECK(passed.second_pass.second_exact_eom);
        CHECK_FALSE(passed.second_pass.chose_second); // both exact, no agreement, the nominal clock: a tie, the product
        static_cast<void>(rig.decoder.drain_deliveries());
        CHECK(rig.sink.received == burst.payload);
        CHECK(rig.sink.alternates.empty()); // the same octets: one copy
        CHECK(rig.sink.settled == 1U);
    }

    SECTION("a tie on the nominal clock with different copies: the product first, pass 2's copy after it")
    {
        std::vector<std::uint8_t> damaged{burst.payload};
        damaged[half] ^= 0x01U; // the receiver's copy, one bit wrong, as on Table 10.1 75L
        REQUIRE(rig.decoder.take_adaptive_octets(first_burst, damaged));
        rig.replay(burst, LaneId::primary, first_burst, burst.end_at, burst.end_at + 1U);
        const auto passed = rig.serve_second_pass(burst);
        REQUIRE(passed.second_passed);
        CHECK(passed.second_pass.product_exact_eom);
        CHECK(passed.second_pass.second_exact_eom);
        CHECK(passed.second_pass.second_hash == receive_prefix_fingerprint(payload));
        CHECK_FALSE(passed.second_pass.chose_second); // a tie, and the clock is nominal
        static_cast<void>(rig.decoder.drain_deliveries());
        CHECK(rig.sink.received == damaged);
        REQUIRE(rig.sink.alternates.size() == 1U); // every copy still goes out
        CHECK(rig.sink.alternates.front() == burst.payload);
        CHECK(rig.sink.alternate_labels.front().source == ::modem::m110a::LaneSource::product_pass);
        CHECK(rig.sink.alternate_labels.front().exact_eom);
    }

    SECTION("the octets the receiver flushes after its end join the product, which the pass rebuilds whole")
    {
        REQUIRE(rig.decoder.take_adaptive_octets(first_burst, payload.first(half)));
        rig.replay(burst, LaneId::primary, first_burst, burst.end_at, burst.end_at + 1U); // the EOM ends the burst
        CHECK(rig.decoder.take_adaptive_octets(first_burst, payload.subspan(half)));      // then the rest before the EOM
        CHECK(rig.sink.received.empty());
        const auto passed = rig.serve_second_pass(burst);
        REQUIRE(passed.second_passed);
        CHECK(passed.second_pass.product_octets == payload.size());
        CHECK(passed.second_pass.product_hash == receive_prefix_fingerprint(payload));
        static_cast<void>(rig.decoder.drain_deliveries());
        CHECK(rig.sink.received == burst.payload);
        CHECK(rig.sink.alternates.empty());
    }

    SECTION("released halfway with no EOM: the watch finds the transmission's end, and pass 2 reads to it")
    {
        REQUIRE(rig.decoder.take_adaptive_octets(first_burst, payload.first(half)));
        const auto early = released_halfway(burst);
        static_cast<void>(rig.decoder.end(LaneId::primary, early));
        CHECK(rig.sink.received.empty());
        CHECK(serve_watch(rig, burst) > 2U); // the line, the burst, then the windows after the release
        const auto request = rig.require_request(AudioRequestKind::second_pass);
        CHECK(request.last_sample > burst.end().capture_sample); // past the receiver's release, to the real end
        const auto passed = rig.serve_second_pass(burst);
        REQUIRE(passed.second_passed);
        CHECK(passed.second_pass.watched);
        CHECK(passed.second_pass.watch_quiet);
        CHECK_FALSE(passed.second_pass.watch_capped);
        CHECK(passed.second_pass.watch_end_sample > early.capture_sample);
        CHECK(passed.second_pass.ran);
        CHECK_FALSE(passed.second_pass.product_exact_eom);
        CHECK(passed.second_pass.second_exact_eom);
        CHECK(passed.second_pass.chose_second); // the exact EOM beats none
        static_cast<void>(rig.decoder.drain_deliveries());
        CHECK(rig.sink.received == burst.payload);
        CHECK(rig.sink.alternates.empty()); // not a tie: one copy
    }

    SECTION("the next burst begins during the watch: the window stops before its preamble")
    {
        REQUIRE(rig.decoder.take_adaptive_octets(first_burst, payload.first(half)));
        const auto early = released_halfway(burst);
        static_cast<void>(rig.decoder.end(LaneId::primary, early));
        REQUIRE(rig.request_of(AudioRequestKind::second_pass_watch).has_value());
        const auto next_begin = early.capture_sample + ::modem::m110a::body_audio_sample_rate_hz;
        rig.replay(burst, LaneId::primary, first_burst + 1U, burst.begin_at, burst.begin_at + 1U,
                   [&](BurstSnapshot& snapshot)
                   {
                       snapshot.capture_sample = next_begin;
                       snapshot.begin_lag_samples = 0U;
                   });
        CHECK_FALSE(rig.request_of(AudioRequestKind::second_pass_watch).has_value());
        const auto request = rig.require_request(AudioRequestKind::second_pass);
        const auto bound = next_begin - SerialBurstAudioCapture::lead_samples(mode_75s.interleave);
        CHECK(request.last_sample <= bound + SerialBurstAudioCapture::tail_samples());
    }

    SECTION("a capture gap streams the held octets, and the rest pass straight on through the class")
    {
        REQUIRE(rig.decoder.take_adaptive_octets(first_burst, payload.first(half)));
        const auto gap_sample = released_halfway(burst).capture_sample;
        const auto release = rig.decoder.capture_gap(LaneId::primary, gap_sample, 10U);
        CHECK(release.released);
        const std::vector<std::uint8_t> prefix(payload.begin(), payload.begin() + ::modem::common::to_offset(half));
        CHECK(rig.sink.received == prefix);
        CHECK(rig.decoder.second_pass_outcome().skip == SecondPassSkip::gap);
        const bool validated = GENERATE(false, true);
        // The relock: one that arms the 75 bps repair stops the receiver's later octets, as the
        // receiver stopped its own, and the repair's prefix is what the class sent.
        const auto relock = rig.decoder.capture_relock(LaneId::primary, 0U, gap_sample, 2, validated, 0U, receive_prefix_fingerprint_seed);
        CHECK(relock.armed_75 == validated);
        if (validated)
        {
            CHECK(relock.armed.prefix_octets == half);
        }
        CHECK(rig.decoder.take_adaptive_octets(first_burst, payload.subspan(half))); // the class's, never the host's
        CHECK(rig.sink.received == (validated ? prefix : burst.payload));
    }
}

TEST_CASE("A 75 bps burst with the second pass off is not held", "[streaming_burst_decoder][second_pass][seventy_five]")
{
    const auto burst = record(mode_75s, seventy_five_octets);
    Rig rig{with_capture(false)};
    rig.replay(burst, LaneId::primary, first_burst, 0U, burst.end_at);
    REQUIRE(rig.begins.size() == 1U);
    CHECK_FALSE(rig.begins[0].hold_adaptive_payload);
    CHECK_FALSE(rig.decoder.take_adaptive_octets(first_burst, burst.payload));
    CHECK(rig.decoder.second_pass_outcome().skip == SecondPassSkip::off);
    rig.replay(burst, LaneId::primary, first_burst, burst.end_at, burst.end_at + 1U);
    CHECK_FALSE(rig.decoder.audio_request().has_value());
    CHECK_FALSE(rig.decoder.owes_more());
    CHECK(rig.sink.settled == 1U);
}

TEST_CASE("A capture gap while a burst is held gets it no second pass", "[streaming_burst_decoder][second_pass]")
{
    const bool long_interleave = GENERATE(false, true);
    INFO("long interleave: " << long_interleave);
    const auto burst = long_interleave ? record(mode_150l, eleven_block_octets) : record(mode_2400s, long_payload_octets);
    const auto& snapshot = burst.snapshot();
    const auto gap_sample = snapshot.capture_sample + audio_samples_per_second; // a second into the burst
    constexpr std::uint32_t gap_estimate_frames = 192U;
    Rig rig{with_capture(true)};
    rig.replay(burst, LaneId::primary, first_burst, 0U, burst.block_at(first_window_blocks - 1U));
    const auto held = rig.decoder.held_octets();
    REQUIRE(held > 0U);
    CHECK(rig.sink.received.empty());

    const auto release = rig.decoder.capture_gap(LaneId::primary, gap_sample, gap_estimate_frames);
    CHECK(release.released);
    CHECK(release.octets == held);
    CHECK(rig.sink.received.size() == held);
    CHECK(rig.decoder.gap_damaged());
    const auto& outcome = rig.decoder.second_pass_outcome();
    CHECK_FALSE(outcome.ran);
    CHECK(outcome.skip == SecondPassSkip::gap);
    CHECK_FALSE(rig.decoder.holding_for_second_pass());
    CHECK_FALSE(rig.decoder.holding_for_selection());

    const auto relock = rig.decoder.capture_relock(LaneId::primary, snapshot.first_body_symbol + relock_symbols_after_body_start, gap_sample + relock_audio_delay_samples, 0, false, 0U,
                                                   receive_prefix_fingerprint_seed);
    CHECK(relock.adjusted);
    rig.replay(burst, LaneId::primary, first_burst, burst.block_at(first_window_blocks - 1U), burst.end_at + 1U);
    rig.pump();
    CHECK(rig.sink.received == burst.payload);
    CHECK(rig.sink.settled == 1U);
    CHECK_FALSE(rig.decoder.second_pass_pending());
    CHECK_FALSE(rig.decoder.audio_request().has_value());
    CHECK(rig.decoder.selection_counters().second_pass_runs == 0U);
    CHECK(rig.decoder.second_pass_outcome().skip == SecondPassSkip::gap);
    CHECK_FALSE(rig.decoder.second_pass_outcome().ran);
}

// A gap announced once the burst is decided and its pass is waiting for the capture is not a reason
// to skip the pass: it was decided on the product, the gap lies in the tail or after the end where
// the class records nothing, and rule C judges the result.
TEST_CASE("A capture gap after the selection leaves a pending second pass to run", "[streaming_burst_decoder][second_pass]")
{
    constexpr std::uint64_t samples_before_request_end = 1000U; // the gap falls inside the capture the pass reads
    constexpr std::uint32_t gap_estimate_frames = 192U;
    const auto burst = record_impaired(mode_2400s, weak_short_octets, weak_short_bursts.front().impairment);
    Rig rig{with_capture(true)};
    rig.replay_all(burst, LaneId::primary, first_burst);
    REQUIRE(rig.serve_selection(burst).selected);
    REQUIRE(rig.decoder.second_pass_pending());
    REQUIRE(rig.decoder.second_pass_outcome().skip == SecondPassSkip::none);
    const auto request = rig.require_request(AudioRequestKind::second_pass);
    CHECK(rig.sink.received.empty());

    // The gap changes nothing the pass depends on: nothing is held to release, the pass stays
    // pending with its request, and no reason to skip it is recorded.
    const auto release = rig.decoder.capture_gap(LaneId::primary, request.last_sample - samples_before_request_end, gap_estimate_frames);
    CHECK_FALSE(release.released);
    CHECK(rig.decoder.gap_damaged());
    CHECK(rig.decoder.second_pass_pending());
    CHECK(rig.decoder.second_pass_outcome().skip == SecondPassSkip::none);
    CHECK_FALSE(rig.decoder.second_pass_outcome().ran);
    CHECK(rig.sink.received.empty());
    const auto still = rig.require_request(AudioRequestKind::second_pass);
    CHECK(still.sequence == request.sequence);
    CHECK(still.first_sample == request.first_sample);
    CHECK(still.last_sample == request.last_sample);

    // Serving it runs the pass, and the sink gets what rule C chose.
    const auto passed = rig.serve(request, burst);
    REQUIRE(passed.second_passed);
    const auto& outcome = passed.second_pass;
    CHECK(outcome.ran);
    CHECK(outcome.skip == SecondPassSkip::none);
    check_second_pass_delivery(rig, outcome);
    CHECK(rig.decoder.second_pass_outcome().skip == SecondPassSkip::none);
    CHECK(rig.decoder.second_pass_outcome().ran);
}

// A pass that cannot run delivers the product the selection made, which is what the class
// delivers with the pass off.
TEST_CASE("A second pass that cannot run delivers the product", "[streaming_burst_decoder][second_pass]")
{
    const auto burst = record_impaired(mode_2400s, weak_short_octets, weak_short_bursts.front().impairment);
    Rig off{with_capture(false)};
    off.replay_all(burst, LaneId::primary, first_burst);
    REQUIRE(off.serve_selection(burst).selected);
    REQUIRE_FALSE(off.sink.received.empty());

    Rig rig{with_capture(true)};
    rig.replay_all(burst, LaneId::primary, first_burst);
    REQUIRE(rig.serve_selection(burst).selected);
    REQUIRE(rig.decoder.second_pass_pending());
    const auto request = rig.require_request(AudioRequestKind::second_pass);
    CHECK(rig.sink.received.empty());

    SECTION("the capture window comes back truncated")
    {
        const auto report = rig.serve(request, burst, true, false);
        REQUIRE(report.second_passed);
        CHECK(report.second_pass.skip == SecondPassSkip::truncated);
    }

    SECTION("the capture window comes back dropped")
    {
        const auto report = rig.serve(request, burst, false, true);
        REQUIRE(report.second_passed);
        CHECK(report.second_pass.skip == SecondPassSkip::truncated);
    }

    SECTION("the capture is empty")
    {
        const auto report = rig.serve(request, burst, false, false, true);
        REQUIRE(report.second_passed);
        CHECK(report.second_pass.skip == SecondPassSkip::truncated);
    }

    CHECK_FALSE(rig.decoder.second_pass_outcome().ran);
    CHECK(rig.sink.received == off.sink.received);
    CHECK(rig.sink.settled == 1U);
    CHECK_FALSE(rig.decoder.second_pass_pending());
    CHECK_FALSE(rig.decoder.audio_request().has_value());
    CHECK_FALSE(rig.decoder.owes_more());
    CHECK(rig.decoder.selection_counters().second_pass_runs == 0U);
    CHECK(rig.decoder.selection_counters().second_pass_chosen == 0U);
    CHECK(rig.decoder.selection_counters().second_pass_failed == 0U);
}

// A clock the search cannot reach: the grid narrowed to +-250 ppm, whose fine search ends near
// 506 ppm, on the -600 ppm weak burst. The reading lies at the search's outer end and is refused
//, and the record keeps it, so a gate can judge the refusal from the record.
TEST_CASE("A refused clock delivers the product, and the record keeps the reading", "[streaming_burst_decoder][second_pass]")
{
    constexpr std::uint32_t narrow_grid_ppm = 250U;
    constexpr double grid_edge_ppm = narrow_grid_ppm; // the grid's last start
    constexpr double fine_reach_ppm = 256.0;          // the fine search's span past it
    const auto& weak = weak_short_bursts[1];
    REQUIRE(weak.impairment.clock_ppm < -(grid_edge_ppm + fine_reach_ppm));
    const auto burst = record_impaired(mode_2400s, weak_short_octets, weak.impairment);
    Rig off{with_capture(false)};
    off.replay_all(burst, LaneId::primary, first_burst);
    REQUIRE(off.serve_selection(burst).selected);

    auto options = with_capture(true);
    options.second_pass_options.clock.grid_limit_ppm = narrow_grid_ppm;
    Rig rig{options};
    rig.replay_all(burst, LaneId::primary, first_burst);
    REQUIRE(rig.serve_selection(burst).selected);
    const auto request = rig.require_request(AudioRequestKind::second_pass);
    const auto report = rig.serve(request, burst);
    REQUIRE(report.second_passed);
    const auto& outcome = report.second_pass;
    INFO("read " << outcome.clock_error_ppm << " ppm, quality " << outcome.clock_quality << ", windows " << outcome.clock_windows);
    CHECK_FALSE(outcome.ran);
    CHECK(outcome.skip == SecondPassSkip::prepare_failed);
    CHECK(std::string_view{outcome.error_message}.find("did not converge") != std::string_view::npos);
    CHECK_FALSE(outcome.clock_converged);
    CHECK(outcome.clock_error_ppm < -grid_edge_ppm); // past the grid's last start, on the burst's side
    CHECK(outcome.clock_error_ppm > -(grid_edge_ppm + fine_reach_ppm + 1.0));
    CHECK(outcome.clock_quality > 0.0F);
    CHECK(outcome.clock_windows > 0U);
    CHECK(outcome.anchored);
    CHECK(rig.sink.received == off.sink.received);
    CHECK(rig.sink.settled == 1U);
    CHECK(rig.decoder.selection_counters().second_pass_runs == 1U);
    CHECK(rig.decoder.selection_counters().second_pass_failed == 1U);
    CHECK(rig.decoder.selection_counters().second_pass_chosen == 0U);
}

TEST_CASE("A second pass whose decode fails delivers the product, and is counted failed", "[streaming_burst_decoder][second_pass]")
{
    constexpr std::size_t short_capture_samples = 30000U; // 0.6 s, less than the burst's first body block
    const auto burst = record_impaired(mode_2400s, weak_short_octets, weak_short_bursts.front().impairment);
    Rig off{with_capture(false)};
    off.replay_all(burst, LaneId::primary, first_burst);
    REQUIRE(off.serve_selection(burst).selected);

    Rig rig{with_capture(true)};
    rig.replay_all(burst, LaneId::primary, first_burst);
    REQUIRE(rig.serve_selection(burst).selected);
    const auto request = rig.require_request(AudioRequestKind::second_pass);
    const auto first = ::modem::common::narrow<std::size_t>(request.first_sample);
    std::vector<float> clipped(burst.audio.begin() + ::modem::common::to_offset(first), burst.audio.begin() + ::modem::common::to_offset(first + short_capture_samples));
    const auto report = rig.serve_pass_audio(request, clipped); // the job's audio replaced by the clipped copy
    REQUIRE(report.second_passed);
    const auto& outcome = report.second_pass;
    CHECK_FALSE(outcome.ran);
    CHECK((outcome.skip == SecondPassSkip::prepare_failed || outcome.skip == SecondPassSkip::decode_failed));
    CHECK(std::string_view{outcome.error_message}.size() > 0U);
    CHECK(rig.sink.received == off.sink.received);
    CHECK(rig.sink.settled == 1U);
    CHECK_FALSE(rig.decoder.second_pass_pending());
    CHECK(rig.decoder.selection_counters().second_pass_runs == 1U);
    CHECK(rig.decoder.selection_counters().second_pass_failed == 1U);
    CHECK(rig.decoder.selection_counters().second_pass_chosen == 0U);
}

TEST_CASE("A product with no agreement figure is delivered without a second pass", "[streaming_burst_decoder][second_pass]")
{
    // The windows fail and the selection's capture is truncated: no decode of the burst exists, so
    // there is no agreement and nothing to rebuild from.
    const auto burst = record(mode_2400s, short_payload_octets);
    Rig rig{with_capture(true)};
    rig.fail_primary = true;
    rig.replay_all(burst, LaneId::primary, first_burst);
    REQUIRE(rig.serve(rig.require_request(AudioRequestKind::selection), burst, true, false).selected);
    CHECK(rig.decoder.second_pass_outcome().skip == SecondPassSkip::no_agreement);
    CHECK_FALSE(rig.decoder.second_pass_pending());
    CHECK_FALSE(rig.request_of(AudioRequestKind::second_pass).has_value());
    CHECK_FALSE(rig.decoder.audio_request().has_value());
    CHECK(rig.sink.received.empty());
    CHECK(rig.sink.settled == 1U);
    CHECK(rig.decoder.selection_counters().second_pass_runs == 0U);
}

// Each window's report carries the agreement over the blocks it emitted, and how many they were
//, whether or not the pass is on.
TEST_CASE("A window's report carries the agreement over the blocks it emitted and their count", "[streaming_burst_decoder][second_pass]")
{
    const auto burst = record(mode_2400s, long_payload_octets);
    Rig rig;
    rig.replay_all(burst, LaneId::primary, first_burst);
    REQUIRE(rig.reports.size() > 1U);
    REQUIRE(rig.primary_windows.size() == rig.reports.size());
    std::size_t blocks = 0U;
    for (std::size_t index = 0U; index < rig.reports.size(); ++index)
    {
        const auto& report = ::modem::common::at(rig.reports, ::modem::common::to_offset(index));
        const auto& decoded = ::modem::common::at(rig.primary_windows, ::modem::common::to_offset(index));
        INFO("window " << index);
        CHECK(report.emitted_blocks == decoded.window.emit_end - decoded.window.emit_start);
        CHECK(report.emitted_blocks > 0U);
        CHECK(report.agreement.counted > 0U);
        CHECK(report.agreement.agreeing <= report.agreement.counted);
        CHECK(report.agreement.agreeing == decoded.decode.agreement.agreeing);
        CHECK(report.agreement.counted == decoded.decode.agreement.counted);
        blocks += report.emitted_blocks;
    }
    CHECK(blocks == rig.decoder.next_emit_block());
}

// ----------------------------------------------------------------------------- the two lanes

namespace
{

// A primary end at block `block` on a loss of lock, as the receiver would report it.
[[nodiscard]] BurstEnd loss_of_lock_at(const RecordedBurst& burst, std::size_t block)
{
    BurstEnd end = burst.end();
    end.reason = ::modem::m110a::BodyReceiveFault::loss_of_lock;
    end.eom_found = false;
    end.message_bits = 0U;
    end.blocks_completed = block + 1U;
    end.locked_blocks = block;
    return end;
}

// The recording's on-time body symbols, as a lane's stream would hold them.
[[nodiscard]] std::vector<IQSample> on_time_body_symbols(const RecordedBurst& burst)
{
    std::vector<IQSample> symbols;
    const auto first_body = burst.snapshot().first_body_symbol;
    for (const auto& event : burst.events)
    {
        if (event.kind == TapEvent::Kind::symbol && event.index >= first_body)
        {
            symbols.push_back(event.on_time);
        }
    }
    return symbols;
}

} // namespace

TEST_CASE("The second receiver's begin of the next burst keeps its part of the held burst for that burst's job", "[streaming_burst_decoder][lanes]")
{
    // item 3: the hosts feed each block's second-receiver events before the primary's.
    // The second receiver's end and its begin of the next burst then come in one pass, before
    // the held burst's finalize ran and before the primary's begin, which hands the held burst
    // off cut short. The job must still have the second lane's part of the held burst.
    const auto held = record(mode_2400s, long_payload_octets);
    const auto next = record(mode_2400s, short_payload_octets);
    Rig rig{with_capture(false)};
    rig.replay(held, LaneId::second, first_burst, 0U, held.end_at);
    rig.replay(held, LaneId::primary, first_burst, 0U, held.end_at + 1U);
    REQUIRE(rig.begins.size() == 2U);
    REQUIRE(rig.begins[1].paired);
    CHECK_FALSE(rig.finalize_started());                                          // the finalize waits for the second lane's end
    rig.replay(held, LaneId::second, first_burst, held.end_at, held.end_at + 1U); // its end, no pump
    rig.replay(next, LaneId::second, second_burst, 0U, next.begin_at + 1U);       // its next begin, still first
    rig.replay(next, LaneId::primary, second_burst, 0U, next.begin_at + 1U);      // then the primary: the hand-off
    REQUIRE(rig.begins.size() == 4U);
    REQUIRE(rig.begins.back().completion_queued);
    CHECK(rig.decoder.burst() == second_burst);

    rig.pump();
    REQUIRE(rig.serve_selection(held).selected);
    const auto& counters = rig.decoder.selection_counters();
    const auto& selection = rig.decoder.lane_selection();
    CAPTURE(counters.lanes_compared, counters.lanes_incomplete, selection.ran, selection.octets[0], selection.octets[1], selection.candidates, rig.sink.received.size());
    // The held burst's job had its second lane: a product with windows, not the next burst's
    // empty one (on main the job compared no lanes). Whether either product is a candidate is
    // the cut-short rule's ( item 4), not this test's.
    CHECK(counters.lanes_compared == 1U);
    CHECK(rig.begins.back().completion_cut_short);
    CHECK((rig.sink.received == held.payload));
}

TEST_CASE("The second lane outlives the primary's loss of lock: the tail's windows are its own, and its product is the message", "[streaming_burst_decoder][lanes]")
{
    const auto burst = record(mode_2400s, long_payload_octets);
    const std::size_t lost_at = first_window_blocks + 2U; // the primary loses lock after the first window

    SECTION("streamed: the tail's windows reach the sink from the second lane")
    {
        Rig rig;
        rig.replay(burst, LaneId::second, first_burst, 0U, burst.end_at);
        rig.replay(burst, LaneId::primary, first_burst, 0U, burst.block_at(lost_at));
        rig.decoder.end(LaneId::primary, loss_of_lock_at(burst, lost_at));
        rig.pump();
        CHECK_FALSE(rig.finalize_started()); // the finalize waits for the second lane's own end
        CHECK(rig.decoder.lane_in_burst(LaneId::second));
        rig.replay(burst, LaneId::second, first_burst, burst.end_at, burst.end_at + 1U);
        rig.pump();
        CHECK(rig.finalize_started());
        REQUIRE(!rig.reports.empty());
        CHECK(rig.reports.back().windows_done);
        const auto& last = rig.reports.back();
        CHECK_FALSE(last.lanes[0].decoded); // past the primary's stream: no decode, no failure of the burst
        CHECK(last.lanes[1].decoded);
        CHECK(last.chosen == ReceiveLane::shadow);
        CHECK(rig.sink.received == burst.payload);
        CHECK(rig.sink.settled == 1U);
    }

    SECTION("held: the second lane's complete product is the product, the primary's incomplete one is no candidate")
    {
        Rig rig{with_capture(false)};
        rig.replay(burst, LaneId::second, first_burst, 0U, burst.end_at);
        rig.replay(burst, LaneId::primary, first_burst, 0U, burst.block_at(lost_at));
        rig.decoder.end(LaneId::primary, loss_of_lock_at(burst, lost_at));
        rig.replay(burst, LaneId::second, first_burst, burst.end_at, burst.end_at + 1U);
        rig.pump();
        CHECK(rig.sink.received.empty()); // held for the selection
        static_cast<void>(rig.serve_selection(burst));
        const auto& selection = rig.decoder.lane_selection();
        CAPTURE(selection.octets[0], selection.octets[1], selection.differing_blocks, selection.exact_eom_both, rig.decoder.selection_counters().lanes_incomplete, rig.reports.size(),
                rig.reports.back().lanes[0].decoded, rig.reports.back().lanes[1].decoded, rig.decoder.second_pass_outcome().product_octets);
        CHECK(selection.ran);
        CHECK(selection.rule == ::modem::m110a::LaneRule::single);
        CHECK(selection.winner == ReceiveLane::shadow);
        CHECK(rig.sink.received == burst.payload);
        CHECK(rig.sink.alternates.empty());
        CHECK(rig.decoder.selection_counters().lanes_compared == 1U);
        CHECK(rig.decoder.selection_counters().lanes_incomplete == 0U);
    }

    SECTION("the tail's cap ends the second lane's burst at the capture position")
    {
        Rig rig;
        rig.replay(burst, LaneId::second, first_burst, 0U, burst.end_at);
        rig.replay(burst, LaneId::primary, first_burst, 0U, burst.block_at(lost_at));
        const auto end = loss_of_lock_at(burst, lost_at);
        rig.decoder.end(LaneId::primary, end);
        rig.pump();
        CHECK_FALSE(rig.finalize_started());
        static_cast<void>(rig.decoder.tick(end.capture_sample + StreamingBurstDecoderOptions{}.second_tail_limit_samples));
        rig.pump();
        CHECK(rig.finalize_started());
        CHECK(rig.sink.received == burst.payload); // the second lane had every block by then
    }
}

TEST_CASE("Two complete lane products that are identical deliver once, with the selection off the same bytes", "[streaming_burst_decoder][lanes]")
{
    const auto burst = record(mode_2400s, long_payload_octets);
    std::vector<std::uint8_t> with_selection;
    for (const bool lanes_on : {true, false})
    {
        auto options = with_capture(false);
        options.lane_selection = lanes_on;
        Rig rig{options};
        rig.replay(burst, LaneId::second, first_burst, 0U, burst.end_at);
        rig.replay(burst, LaneId::primary, first_burst, 0U, burst.end_at + 1U);
        rig.replay(burst, LaneId::second, first_burst, burst.end_at, burst.end_at + 1U);
        rig.pump();
        static_cast<void>(rig.serve_selection(burst));
        CHECK(rig.sink.received == burst.payload);
        CHECK(rig.sink.alternates.empty());
        CHECK(rig.sink.settled == 1U);
        const auto& selection = rig.decoder.lane_selection();
        CHECK(selection.ran == lanes_on);
        if (lanes_on)
        {
            CHECK(selection.rule == ::modem::m110a::LaneRule::identical);
            CHECK(selection.differing_blocks == 0U);
            CHECK_FALSE(selection.deliver_both);
            CHECK(rig.decoder.selection_counters().lanes_identical == 1U);
            CHECK(rig.decoder.selection_counters().lanes_exact_differ == 0U);
            with_selection = rig.sink.received;
        }
        else
        {
            CHECK(rig.sink.received == with_selection);
        }
    }
}

TEST_CASE("The lane selection: the screen picks the candidate the symbols support, in either order; the agreement, the EOM and the delivery of both follow", "[streaming_burst_decoder][lanes]")
{
    using ::modem::m110a::LaneCandidate;
    using ::modem::m110a::LaneRule;
    using ::modem::m110a::LaneSelectionOptions;
    using ::modem::m110a::LaneSymbols;
    using ::modem::m110a::ReencodeScreenWorkspace;
    using ::modem::m110a::select_lane_product;

    const auto burst = record(mode_2400s, long_payload_octets);
    const auto symbols = on_time_body_symbols(burst);
    REQUIRE(symbols.size() > 1000U);
    const auto& right = burst.payload;
    auto wrong = right;
    for (std::size_t index = 100U; index < 108U; ++index)
    {
        wrong[index] ^= 0x01U; // eight bit errors in the body, the EOM intact
    }
    const auto mode = burst.snapshot().mode;
    const auto octets_per_block = burst.snapshot().plan.information_bits / 8U;
    const LaneSymbols lane_symbols{symbols, burst.snapshot().training_frequency_hz, burst.snapshot().delay_spread_symbols};
    const LaneSymbols no_symbols{};
    ReencodeScreenWorkspace workspace{};
    const LaneSelectionOptions options{};

    SECTION("both exact, different, the preferred strong: delivered as it is, nothing judged")
    {
        const LaneCandidate a{right, true, true, AgreementCount{1000U, 1000U}};
        const LaneCandidate b{wrong, true, true, AgreementCount{1000U, 1000U}};
        const auto ab = select_lane_product(a, b, lane_symbols, lane_symbols, mode, octets_per_block, options, workspace);
        CHECK(ab.ran);
        CHECK(ab.rule == LaneRule::strong);
        CHECK(ab.winner == ReceiveLane::primary);
        CHECK(ab.order_count == 1U);
        CHECK_FALSE(ab.deliver_both);
        CHECK(ab.exact_eom_both);
        CHECK(ab.differing_blocks >= 1U);
        CHECK(ab.range_count >= 1U);
        CHECK_FALSE(ab.scores[0].measured); // the screen did not run
        // The wrong one preferred and strong is delivered as it is too: the lanes never override a strong product.
        const auto ba = select_lane_product(b, a, lane_symbols, lane_symbols, mode, octets_per_block, options, workspace);
        CHECK(ba.rule == LaneRule::strong);
        CHECK(ba.winner == ReceiveLane::primary);
    }

    SECTION("both exact, different, under the strong line: the screen reads both consistent; the preferred first, the other tied after it")
    {
        // Eight bit errors in one block read 0.986 against 0.9999: both over the 0.45 line
        // and within the 0.09 margin of each other, so the preferred candidate is delivered
        // first whichever it is, and the other follows it.
        const LaneCandidate a{right, true, true, AgreementCount{990U, 1000U}};
        const LaneCandidate b{wrong, true, true, AgreementCount{990U, 1000U}};
        const auto ab = select_lane_product(a, b, lane_symbols, lane_symbols, mode, octets_per_block, options, workspace);
        CHECK(ab.ran);
        CHECK(ab.rule == LaneRule::consistent);
        CHECK(ab.winner == ReceiveLane::primary);
        CHECK(ab.scores[0].measured);
        CHECK(ab.scores[1].measured);
        CHECK(ab.scores[0].figure > 0.9);
        CHECK(ab.scores[0].figure > ab.scores[1].figure);
        CHECK(ab.scores[0].figure < ab.scores[1].figure + ::modem::m110a::lane_screen_tie_margin);
        CHECK(ab.deliver_both);
        CHECK(ab.order_count == 2U);
        CHECK(ab.order[0] == 0U);
        CHECK(ab.order[1] == 1U);
        const auto ba = select_lane_product(b, a, lane_symbols, lane_symbols, mode, octets_per_block, options, workspace);
        CHECK(ba.rule == LaneRule::consistent);
        CHECK(ba.winner == ReceiveLane::primary); // the wrong one, preferred and consistent, goes first; the right one follows
        CHECK(ba.order_count == 2U);
        CHECK(ba.order[1] == 1U);
    }

    SECTION("the preferred suspect: a consistent candidate past the margin wins the screen, the suspect one follows")
    {
        std::vector<std::uint8_t> other(right.size());
        std::uint32_t state = 0x9E3779B9U;
        for (auto& octet : other)
        {
            state = state * lcg_multiplier + lcg_increment;
            octet = static_cast<std::uint8_t>(state >> 24U);
        }
        const LaneCandidate suspect{other, true, true, AgreementCount{990U, 1000U}};
        const LaneCandidate good{right, true, false, AgreementCount{900U, 1000U}};
        const auto by_screen = select_lane_product(suspect, good, lane_symbols, lane_symbols, mode, octets_per_block, options, workspace);
        CAPTURE(by_screen.scores[0].figure, by_screen.scores[1].figure);
        CHECK(by_screen.rule == LaneRule::screen);
        CHECK(by_screen.winner == ReceiveLane::shadow);
        CHECK(by_screen.scores[0].figure < 0.45);
        CHECK(by_screen.scores[1].figure > 0.9);
        CHECK(by_screen.order_count == 2U); // the suspect preferred candidate is still delivered, after the winner
        CHECK(by_screen.order[0] == 1U);
        CHECK(by_screen.order[1] == 0U);
        CHECK(by_screen.deliver_both);

        // Several candidates (the lanes' products and the passes): the same, with the
        // duplicates judged once and the winner's lane reported.
        using ::modem::m110a::LaneSource;
        using ::modem::m110a::select_lane_candidates;
        std::array<LaneCandidate, 4> candidates{suspect, LaneCandidate{other, true, true, AgreementCount{990U, 1000U}, LaneSource::second},
                                                LaneCandidate{other, true, true, AgreementCount{990U, 1000U}, LaneSource::mixed},
                                                LaneCandidate{right, true, false, AgreementCount{900U, 1000U}, LaneSource::best_pass}};
        const std::array<LaneSymbols, 2> streams{lane_symbols, lane_symbols};
        const auto many = select_lane_candidates(candidates, 2U, streams, mode, octets_per_block, options, workspace);
        CHECK(many.ran);
        CHECK(many.candidates == 4U);
        CHECK(many.judged == 2U);
        CHECK(many.duplicate[1]);
        CHECK(many.duplicate[2]);
        CHECK_FALSE(many.duplicate[3]);
        CHECK(many.rule == LaneRule::screen);
        CHECK(many.winner == ReceiveLane::primary); // a pass is scored on both streams; its lane is the primary's
        CHECK(many.winner_index() == 3U);
        CHECK(many.order_count == 2U);
        CHECK(many.order[1] == 0U); // the preferred's duplicate stands for it
        CHECK(many.sources[3] == LaneSource::best_pass);
        CHECK(many.delivered_by_rule == 2U);

        // The gate's switch: every judged candidate follows the rules' order.
        LaneSelectionOptions all = options;
        all.deliver_all = true;
        const auto everything = select_lane_candidates(candidates, 2U, streams, mode, octets_per_block, all, workspace);
        CHECK(everything.rule == LaneRule::screen);
        CHECK(everything.order_count == 2U); // both judged candidates were delivered by the rules already
        CHECK(everything.delivered_by_rule == 2U);
        const auto strong_all = select_lane_product(LaneCandidate{right, true, true, AgreementCount{1000U, 1000U}}, LaneCandidate{other, true, true, AgreementCount{1000U, 1000U}}, lane_symbols,
                                                    lane_symbols, mode, octets_per_block, all, workspace);
        CHECK(strong_all.rule == LaneRule::strong);
        CHECK(strong_all.delivered_by_rule == 1U);
        CHECK(strong_all.order_count == 2U); // the withheld one follows
        CHECK(strong_all.order[1] == 1U);
    }

    SECTION("no symbols to screen on: the agreement, then the EOM, then both delivered")
    {
        const LaneCandidate strong{right, true, false, AgreementCount{999U, 1000U}};
        const LaneCandidate weak{wrong, true, false, AgreementCount{990U, 1000U}};
        // Unmeasured, every candidate ties: the preferred one is delivered first (the no-harm
        // rule), the agreement and the EOM order the rest after it.
        const auto by_agreement = select_lane_product(weak, strong, no_symbols, no_symbols, mode, octets_per_block, options, workspace);
        CHECK(by_agreement.rule == LaneRule::agreement);
        CHECK(by_agreement.winner == ReceiveLane::primary);
        CHECK(by_agreement.deliver_both);
        CHECK(by_agreement.order_count == 2U);
        CHECK(by_agreement.order[1] == 1U);
        const auto reversed = select_lane_product(strong, weak, no_symbols, no_symbols, mode, octets_per_block, options, workspace);
        CHECK(reversed.rule == LaneRule::agreement);
        CHECK(reversed.winner == ReceiveLane::primary);

        const LaneCandidate exact{right, true, true, AgreementCount{990U, 1000U}};
        const auto by_eom = select_lane_product(weak, exact, no_symbols, no_symbols, mode, octets_per_block, options, workspace);
        CHECK(by_eom.rule == LaneRule::eom);
        CHECK(by_eom.winner == ReceiveLane::primary);
        CHECK(by_eom.deliver_both);

        const LaneCandidate twin{wrong, true, true, AgreementCount{990U, 1000U}};
        const auto unresolved = select_lane_product(exact, twin, no_symbols, no_symbols, mode, octets_per_block, options, workspace);
        CHECK(unresolved.rule == LaneRule::unresolved);
        CHECK(unresolved.winner == ReceiveLane::primary);
        CHECK(unresolved.deliver_both);
        CHECK(unresolved.exact_eom_both);
    }

    SECTION("both suspect and tied on the screen: both delivered, whatever the agreement says")
    {
        // Two copies of another message, one bit apart: the screen reads both near 0.17,
        // under the 0.45 line and within the margin of each other; the agreement would
        // have separated them, and does not.
        std::vector<std::uint8_t> other(right.size());
        std::uint32_t state = 0x2545F491U;
        for (auto& octet : other)
        {
            state = state * lcg_multiplier + lcg_increment;
            octet = static_cast<std::uint8_t>(state >> 24U);
        }
        auto other_twin = other;
        other_twin[200] ^= 0x10U;
        const LaneCandidate a{other, true, true, AgreementCount{990U, 1000U}};
        const LaneCandidate b{other_twin, true, true, AgreementCount{900U, 1000U}};
        const auto both = select_lane_product(a, b, lane_symbols, lane_symbols, mode, octets_per_block, options, workspace);
        CAPTURE(both.scores[0].figure, both.scores[1].figure);
        CHECK(both.rule == LaneRule::both_suspect);
        CHECK(both.deliver_both);
        CHECK(both.scores[0].figure < 0.45);
        CHECK(both.scores[1].figure < 0.45);
        CHECK(both.exact_eom_both);
    }

    SECTION("one complete product wins outright; none complete, no selection")
    {
        const LaneCandidate whole{right, true, true, AgreementCount{}};
        const LaneCandidate part{wrong, false, true, AgreementCount{}};
        const auto single = select_lane_product(part, whole, no_symbols, no_symbols, mode, octets_per_block, options, workspace);
        CHECK(single.rule == LaneRule::single);
        CHECK(single.winner == ReceiveLane::shadow);
        const auto none = select_lane_product(part, part, no_symbols, no_symbols, mode, octets_per_block, options, workspace);
        CHECK_FALSE(none.ran);
        CHECK(none.rule == LaneRule::none);
    }
}

TEST_CASE("A second lane that failed a window leaves the arbitration: the mix is the single lane's bit for bit, however its later windows read", "[streaming_burst_decoder][lanes]")
{
    // The 300S-L186-105011 card: before the lanes, a second lane that failed a window left the
    // burst and the rest of the windows were the primary's; the lanes kept it, and its later
    // windows (decoded from a broken carry) were taken by the arbiter where they read better.
    // The rig fails the second lane's first window, then makes its decodes read perfect and
    // corrupts their bits: the delivery must still be the primary-only delivery, bit for bit.
    const auto burst = record(mode_2400s, long_payload_octets); // several windows
    Rig alone{with_capture(false)};
    alone.replay_all(burst, LaneId::primary, first_burst);
    static_cast<void>(alone.serve_selection(burst));
    REQUIRE_FALSE(alone.sink.received.empty());

    Rig rig{with_capture(false)};
    rig.fail_second_window = 0U; // its first window
    rig.flatter_second_after_failure = true;
    rig.corrupt_second_bits = 48U;
    rig.replay(burst, LaneId::second, first_burst, 0U, burst.end_at);
    rig.replay(burst, LaneId::primary, first_burst, 0U, burst.end_at + 1U);
    rig.replay(burst, LaneId::second, first_burst, burst.end_at, burst.end_at + 1U);
    rig.pump();
    static_cast<void>(rig.serve_selection(burst));
    REQUIRE(rig.second_jobs > 1U);
    bool dropped = false;
    bool from_second_after = false;
    std::size_t second_windows = 0U;
    for (const auto& report : rig.reports)
    {
        dropped = dropped || report.second_dropped;
        from_second_after = from_second_after || (dropped && report.chosen == ReceiveLane::shadow);
        second_windows += report.lanes[1].decoded ? 1U : 0U;
    }
    CHECK(dropped);
    CHECK(second_windows >= 1U); // the lane kept decoding after its failure
    CHECK_FALSE(from_second_after);
    CHECK(rig.sink.received == alone.sink.received);
    CHECK(rig.decoder.lane_in_burst(LaneId::second)); // it stayed in the burst (D2), only out of the arbitration
}

TEST_CASE("Two complete lane products that differ on a strong burst change nothing: the arbitrated windows are delivered as they are", "[streaming_burst_decoder][lanes]")
{
    // The second lane's decodes carry bit errors at their front (the rig's doing; only the
    // first window emits its front, so one block differs), so both products are complete
    // and differ; the arbitrated windows read an exact EOM and a full agreement, so they
    // are delivered as the single lane delivers them (the 300S-L186-105011 card: lanes on
    // must never change a burst where nothing failed), with no screen and no alternate.
    const auto burst = record(mode_2400s, long_payload_octets);
    Rig rig{with_capture(false)};
    rig.corrupt_second_bits = 48U;
    rig.replay(burst, LaneId::second, first_burst, 0U, burst.end_at);
    rig.replay(burst, LaneId::primary, first_burst, 0U, burst.end_at + 1U);
    rig.replay(burst, LaneId::second, first_burst, burst.end_at, burst.end_at + 1U);
    rig.pump();
    static_cast<void>(rig.serve_selection(burst));
    const auto& selection = rig.decoder.lane_selection();
    CAPTURE(::modem::m110a::lane_rule_name(selection.rule), selection.octets[0], selection.octets[1], selection.differing_blocks);
    CHECK(selection.ran);
    CHECK(selection.rule == ::modem::m110a::LaneRule::strong);
    CHECK(selection.winner == ReceiveLane::primary);
    CHECK((selection.winner_index() == 2U || selection.duplicate[2])); // the arbitrated windows (or the lane product they equal)
    CHECK(selection.sources[2] == ::modem::m110a::LaneSource::mixed);
    CHECK_FALSE(selection.scores[0].measured);
    CHECK(selection.differing_blocks >= 1U);
    CHECK_FALSE(selection.deliver_both);
    CHECK(rig.sink.received == burst.payload);
    CHECK(rig.sink.alternates.empty());
    CHECK(rig.decoder.selection_counters().lanes_strong == 1U);
    CHECK(rig.decoder.selection_counters().lanes_by_screen == 0U);
    CHECK(rig.decoder.selection_counters().lanes_whole_decodes == 0U); // a strong product costs no whole decode
    CHECK_FALSE(rig.decoder.lane_pass_pending());

    // The same bytes the single lane delivers, bit for bit.
    Rig single{with_capture(false)};
    single.replay_all(burst, LaneId::primary, first_burst);
    static_cast<void>(single.serve_selection(burst));
    CHECK(single.sink.received == rig.sink.received);
}

TEST_CASE("Two complete lane products that differ on a weak burst are screened on the lanes' own streams, and the second pass runs from each (D5)", "[streaming_burst_decoder][lanes][second_pass]")
{
    // A weak clocked burst (the product's agreement under 0.995), the second lane's decodes
    // corrupted at their front: the screen runs on both lanes' received symbols, the
    // arbitrated windows (the single lane's product) are preferred, and the passes run from
    // each lane's product; the first delivery is what the single lane delivers, since its
    // product reads consistent, and the delivered octets are the selection's winner.
    const auto burst = record_impaired(mode_2400s, weak_short_octets, weak_short_bursts.front().impairment);
    Rig rig{with_capture(true)};
    rig.corrupt_second_bits = 48U;
    rig.hide_second_eom = true; // the lane's windows miss the EOM; the class's whole decode over the lane's symbols finds it (224600Z)
    rig.replay(burst, LaneId::second, first_burst, 0U, burst.end_at);
    rig.replay(burst, LaneId::primary, first_burst, 0U, burst.end_at + 1U);
    rig.replay(burst, LaneId::second, first_burst, burst.end_at, burst.end_at + 1U);
    rig.pump();
    REQUIRE(rig.serve_selection(burst).selected);
    const auto first = rig.decoder.lane_selection();
    CAPTURE(::modem::m110a::lane_rule_name(first.rule), first.judged, first.scores[0].figure, first.scores[1].figure, first.scores[2].figure);
    CHECK(first.ran);
    CHECK(first.judged >= 2U);
    // The whole decodes over both lanes' symbols are candidates: lane B's windowed product
    // has no exact EOM, the whole decode over its symbols has one.
    CHECK(first.candidates == 6U);
    CHECK(first.sources[3] == ::modem::m110a::LaneSource::primary_whole);
    CHECK(first.sources[4] == ::modem::m110a::LaneSource::second_whole);
    CHECK(first.sources[5] == ::modem::m110a::LaneSource::second_stream);
    CHECK(first.octets[5] == 0U); // nothing appended: the rig's second lane has no stream payload
    CHECK_FALSE(first.exact_eom[1]);
    CHECK(first.octets[3] == 0U); // lane A's windows read the EOM: no whole decode of it
    CHECK(first.octets[4] > 0U);
    CHECK(first.exact_eom[4]);
    CHECK(rig.decoder.selection_counters().lanes_whole_decodes == 1U);
    CHECK(rig.decoder.selection_counters().lanes_whole_microseconds > 0U);
    CHECK((first.scores[2].measured || first.duplicate[2])); // the arbitrated windows judged, or the same as a lane's product
    CHECK(first.probe_fit[0] > 0.5);
    CHECK((first.rule == ::modem::m110a::LaneRule::consistent || first.rule == ::modem::m110a::LaneRule::screen || first.rule == ::modem::m110a::LaneRule::both_suspect));
    REQUIRE(rig.decoder.lane_pass_pending());
    REQUIRE(rig.decoder.second_pass_pending());
    CHECK(rig.sink.received.empty());

    const auto passed = rig.serve_second_pass(burst);
    REQUIRE(passed.second_passed);
    const auto& selection = rig.decoder.lane_selection();
    CAPTURE(::modem::m110a::lane_rule_name(selection.rule), selection.candidates, selection.judged, selection.order_count);
    const auto& counters = rig.decoder.selection_counters();
    CHECK_FALSE(rig.decoder.lane_pass_pending());
    CHECK_FALSE(rig.decoder.second_pass_pending());
    CHECK(counters.lanes_passes >= 1U); // from the best candidate, and from today's product where it differs
    CHECK(counters.second_pass_runs == counters.lanes_passes);
    CHECK(counters.lanes_pass_microseconds > 0U);
    CHECK(selection.candidates >= 3U);
    CHECK(selection.order_count >= 1U);
    CHECK(rig.sink.received.size() == selection.octets[selection.winner_index()]);
    CHECK(receive_prefix_fingerprint(rig.sink.received) == selection.hashes[selection.winner_index()]);
    CHECK(rig.sink.alternates.size() == selection.order_count - 1U);
    // Each alternate carries what it is: its source, its screen
    // figure and its EOM state, as the selection's order lists them, numbered from 1.
    REQUIRE(rig.sink.alternate_labels.size() == rig.sink.alternates.size());
    for (std::size_t position = 1U; position < selection.order_count; ++position)
    {
        const auto candidate = selection.order[position];
        const auto& label = rig.sink.alternate_labels.at(position - 1U);
        CHECK(label.source == selection.sources[candidate]);
        CHECK(label.figure == selection.scores[candidate].figure);
        CHECK(label.exact_eom == selection.exact_eom[candidate]);
        CHECK(rig.sink.alternate_indices.at(position - 1U) == position);
    }
    // The passes ran from the burst's end's best candidate and from today's product.
    bool a_pass = false;
    for (std::size_t index = 0U; index < selection.candidates; ++index)
    {
        a_pass = a_pass || ::modem::m110a::lane_source_is_pass(selection.sources[index]);
    }
    CHECK(a_pass);
    CHECK(rig.sink.settled == 1U);
    CHECK(passed.second_pass.chose_second == ::modem::m110a::lane_source_is_pass(selection.sources[selection.winner_index()]));

    // The no-harm rule: the single lane's delivery is the first delivery, or follows the
    // winner when the screen called it suspect.
    Rig single{with_capture(true)};
    single.replay_all(burst, LaneId::primary, first_burst);
    REQUIRE(single.serve_selection(burst).selected);
    if (single.decoder.second_pass_pending())
    {
        static_cast<void>(single.serve_second_pass(burst));
    }
    bool delivered = single.sink.received == rig.sink.received;
    for (const auto& alternate : rig.sink.alternates)
    {
        delivered = delivered || alternate == single.sink.received;
    }
    CHECK(delivered);
}

TEST_CASE("The whole decode over a lane's symbols spans a burst longer than a window's ten blocks", "[streaming_burst_decoder][lanes][second_pass]")
{
    // A weak 2400 bps short-interleave burst of about fourteen blocks, the second lane's
    // window decodes missing the EOM: the class's whole decode over that lane's symbols is
    // one window over every block, sized to them (a decoder sized to a window's ten blocks
    // refused the burst, and the candidate came out empty).
    const bool host = GENERATE(false, true);
    CAPTURE(host);
    const auto burst = record_impaired(mode_2400s, long_payload_octets, weak_short_bursts.front().impairment, feed_on(host));
    REQUIRE(burst.end().blocks_completed > window_total_blocks);
    Rig rig{with_capture(true)};
    rig.corrupt_second_bits = 48U;
    rig.hide_second_eom = true;
    rig.replay(burst, LaneId::second, first_burst, 0U, burst.end_at);
    rig.replay(burst, LaneId::primary, first_burst, 0U, burst.end_at + 1U);
    rig.replay(burst, LaneId::second, first_burst, burst.end_at, burst.end_at + 1U);
    rig.pump();
    REQUIRE(rig.serve_selection(burst).selected);
    const auto& selection = rig.decoder.lane_selection();
    CAPTURE(::modem::m110a::lane_rule_name(selection.rule), selection.candidates, selection.octets[3], selection.octets[4], burst.end().blocks_completed);
    REQUIRE(selection.ran);
    REQUIRE(selection.candidates == 6U);
    CHECK(selection.sources[4] == ::modem::m110a::LaneSource::second_whole);
    CHECK(selection.octets[4] == burst.payload.size());
    CHECK(rig.decoder.selection_counters().lanes_whole_decodes >= 1U);
}

namespace
{

// A second receiver's configuration for the lanes' stream pass: the type-1 timing loop (held),
// no release on a new preamble, its own payload decode, as the live tool's second_config.
[[nodiscard]] ::modem::m110a::BodyReceiveStreamConfig held_stream_config()
{
    ::modem::m110a::BodyReceiveStreamConfig config{};
    config.seed_channel_estimate = true;
    config.anchor_minimum_path_delay_symbols = 3U;
    config.loss_of_lock_frames = 1000000U;
    config.maximum_payload_octets = 1200000U;
    config.preamble_callback_budget_cycles = 0U;
    config.timing_track_enabled = false;
    config.release_on_new_preamble = false;
    config.decode_payload = true;
    return config;
}

} // namespace

TEST_CASE("The held stream aligns retained pairs across its acquisition seam for turbo and the screen", "[streaming_burst_decoder][acquisition_half][second_pass]")
{
    using ::modem::m110a::align_retained_body_stream;
    constexpr std::uint64_t retained_first = 11900U;
    constexpr std::uint64_t stream_start = 12000U;
    constexpr std::uint64_t first_body = 12016U;
    constexpr std::uint64_t seam = 12327U;
    constexpr std::size_t retained_symbols = 500U;
    std::vector<IQSample> history(2U * retained_symbols);
    for (std::size_t index = 0U; index < history.size(); ++index)
    {
        history[index] = IQSample{::modem::common::as_real(2U * retained_first + index), 0.0F};
    }
    const auto original = history;
    SECTION("early-half training uses its own retained samples, then skips the duplicate at the seam")
    {
        const auto aligned = align_retained_body_stream(history, retained_first, stream_start, {seam, true});
        REQUIRE(aligned.size() == 800U);
        CHECK(aligned.front() == IQSample{23999.0F, 0.0F});
        constexpr std::size_t body_offset = 2U * (first_body - stream_start);
        CHECK(aligned[body_offset] == IQSample{24031.0F, 0.0F});
        CHECK(aligned[body_offset + 1U] == IQSample{24032.0F, 0.0F});
        constexpr std::size_t seam_offset = 2U * (seam - stream_start);
        CHECK(aligned[seam_offset - 1U] == IQSample{24652.0F, 0.0F});
        CHECK(aligned[seam_offset] == IQSample{24654.0F, 0.0F});
        CHECK(aligned[seam_offset + 1U] == IQSample{24655.0F, 0.0F});
        CHECK(aligned.back() == original.back());
    }
    SECTION("on-time acquisition leaves every sample byte-identical")
    {
        const auto aligned = align_retained_body_stream(history, retained_first, stream_start, {});
        REQUIRE(aligned.size() == 800U);
        CHECK(history == original);
        CHECK(aligned.front() == IQSample{24000.0F, 0.0F});
    }
    SECTION("a view starting at the seam requires no preceding half")
    {
        const auto aligned = align_retained_body_stream(history, retained_first, seam, {seam, true});
        REQUIRE_FALSE(aligned.empty());
        CHECK(history == original);
        CHECK(aligned.front() == IQSample{24654.0F, 0.0F});
    }
    SECTION("missing predecessor or out-of-range start is rejected without mutation")
    {
        CHECK(align_retained_body_stream(history, retained_first, retained_first, {seam, true}).empty());
        CHECK(align_retained_body_stream(history, retained_first, retained_first - 1U, {}).empty());
        CHECK(align_retained_body_stream(history, retained_first, retained_first + retained_symbols, {}).empty());
        CHECK(history == original);
    }
}

TEST_CASE("The lanes' stream pass is the offline path: a held stream over the audio feeding one turbo window reads the payload, clean and clock-corrected",
          "[streaming_burst_decoder][lanes][second_pass]")
{
    using ::modem::m110a::LaneStreamPass;
    SECTION("a clean recording decodes whole")
    {
        const auto burst = record(mode_2400s, long_payload_octets);
        LaneStreamPass pass;
        pass.configure(held_stream_config(), 64U);
        const auto result = pass.decode(burst.audio);
        CHECK(result.decoded);
        CHECK(result.stream_ended);
        CHECK(result.exact_eom);
        CHECK(result.octets == burst.payload);
    }
    SECTION("a walking recording, re-sampled by the pass-2 clock from the true payload, decodes whole")
    {
        constexpr double clock_ppm = 300.0;
        const auto burst = record_impaired(mode_2400s, weak_short_octets, Impairment{clock_ppm, 14.0F});
        ::modem::m110a::FirstPassDecode first{};
        first.mode = burst.snapshot().mode;
        first.payload = burst.payload;
        first.message_complete = true;
        first.completed_blocks = burst.end().blocks_completed;
        first.first_preamble_sample = 0U;
        first.end_sample = static_cast<std::size_t>(burst.end().capture_sample);
        ::modem::m110a::TwoPassWorkspace workspace{};
        std::vector<float> resampled(burst.audio.size());
        const auto prepared = ::modem::m110a::prepare_second_pass(burst.audio, first, ::modem::m110a::SecondPassOptions{}, workspace, resampled);
        REQUIRE(prepared.has_value());
        CHECK(prepared.value().clock.converged);
        LaneStreamPass pass;
        pass.configure(held_stream_config(), 64U);
        const auto result = pass.decode(resampled);
        CHECK(result.decoded);
        CHECK(result.exact_eom);
        CHECK(result.octets == burst.payload);
    }
}

TEST_CASE("With the stream pass configured, the lanes' pass candidate is the held stream's decode of the re-sampled capture, bit for bit", "[streaming_burst_decoder][lanes][second_pass]")
{
    using ::modem::m110a::LaneSource;
    using ::modem::m110a::LaneStreamPass;
    // A walking weak burst, lane B's windows corrupted so the lanes differ and the passes run.
    const auto burst = record_impaired(mode_2400s, weak_short_octets, weak_short_bursts.front().impairment);
    auto options = with_capture(true);
    options.pass_stream = held_stream_config();
    options.lane_selection_options.deliver_all = true; // every judged candidate reaches the sink, in the order's index
    Rig rig{options};
    rig.corrupt_second_bits = 48U;
    rig.replay(burst, LaneId::second, first_burst, 0U, burst.end_at);
    rig.replay(burst, LaneId::primary, first_burst, 0U, burst.end_at + 1U);
    rig.replay(burst, LaneId::second, first_burst, burst.end_at, burst.end_at + 1U);
    rig.pump();
    REQUIRE(rig.serve_selection(burst).selected);
    REQUIRE(rig.decoder.lane_pass_pending());
    const auto request = rig.require_request(AudioRequestKind::second_pass);
    const auto passed = rig.serve(request, burst);
    REQUIRE(passed.second_passed);
    const auto& selection = rig.decoder.lane_selection();
    const auto& outcome = rig.decoder.second_pass_outcome();
    CAPTURE(::modem::m110a::lane_rule_name(selection.rule), selection.candidates, selection.order_count, outcome.pass_stream_blocks, outcome.clock_error_ppm);
    std::size_t pass_index = selection.candidates;
    for (std::size_t index = 0U; index < selection.candidates; ++index)
    {
        pass_index = selection.sources[index] == LaneSource::product_stream_pass ? index : pass_index;
    }
    REQUIRE(pass_index < selection.candidates);
    REQUIRE(selection.octets[pass_index] > 0U);
    CHECK(outcome.pass_stream_blocks > 0U);

    // The same pass by hand: the reference is the burst's end's best candidate, the
    // windows' winner, which deliver_all put in the sink at its place in the order.
    // The stream pass's reference is today's product: the whole-burst decode, else the
    // arbitrated windows (the mixed source).
    std::size_t best = selection.candidates;
    for (std::size_t index = 0U; index < selection.candidates; ++index)
    {
        if (selection.sources[index] == LaneSource::whole_burst || (best == selection.candidates && selection.sources[index] == LaneSource::mixed))
        {
            best = index;
        }
    }
    REQUIRE(best < selection.candidates);
    std::vector<std::uint8_t> reference;
    std::vector<std::uint8_t> pass_octets;
    for (std::size_t position = 0U; position < selection.order_count; ++position)
    {
        const auto candidate = selection.order[position];
        const auto& bytes = position == 0U ? rig.sink.received : rig.sink.alternates.at(position - 1U);
        if (selection.hashes[candidate] == selection.hashes[best]) // the reference, or the candidate it duplicates
        {
            reference = bytes;
        }
        if (selection.hashes[candidate] == selection.hashes[pass_index])
        {
            pass_octets = bytes;
        }
    }
    REQUIRE_FALSE(reference.empty());
    REQUIRE_FALSE(pass_octets.empty());
    ::modem::m110a::FirstPassDecode first{};
    first.mode = burst.snapshot().mode;
    first.payload = reference;
    first.message_complete = true;
    first.completed_blocks = burst.end().blocks_completed;
    first.first_preamble_sample = ::modem::common::narrow<std::size_t>(outcome.preamble_sample - request.first_sample);
    first.end_sample = ::modem::common::narrow<std::size_t>(burst.end().capture_sample - request.first_sample);
    const auto first_sample = ::modem::common::narrow<std::size_t>(request.first_sample);
    const auto last_sample = std::min(::modem::common::narrow<std::size_t>(request.last_sample), burst.audio.size());
    const std::span<const float> window{burst.audio.data() + first_sample, last_sample - first_sample};
    ::modem::m110a::TwoPassWorkspace workspace{};
    std::vector<float> resampled(window.size());
    const auto prepared = ::modem::m110a::prepare_second_pass(window, first, options.second_pass_options, workspace, resampled);
    REQUIRE(prepared.has_value());
    LaneStreamPass pass;
    pass.configure(held_stream_config(), 64U);
    const auto by_hand = pass.decode(resampled);
    CHECK(by_hand.decoded);
    CHECK(by_hand.octets == pass_octets);
}
