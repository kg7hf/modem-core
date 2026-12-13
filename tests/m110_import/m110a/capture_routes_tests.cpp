// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// capture_routes_tests - the receive routes that work from the host's capture ring
// (modem/m110a/capture_routes.hpp step 2c).
// =============================================================================
// The class is driven as the schedule drives it: synthetic events with a hand-built
// RouteContext and a collecting sink, so each decision is pinned on its own: the 4800
// bps hold from the begin, its end decode and its probe cadence; the gap list and the
// validated relock; the coded repair's skip and copy rules and its give-up; the
// no-relock watch's measurements, windows, end and limit, and the withhold at a new
// preamble; the 75 bps arming, its probes and its give-up; the one-request-at-a-time
// contract; owes_more and reset. The decodes themselves are the core's (gap_repair_tests,
// serial_burst_decode_tests); one coded repair runs on a real cut render so the route
// delivers through the class end to end.
// =============================================================================

#include "modem/m110a/capture_routes.hpp"

#include "modem/m110a/body_waveform.hpp"
#include "modem/m110a/receive_prefix_fingerprint.hpp"
#include "modem/m110a/serial_burst_capture.hpp"
#include "tests/m110_import/support/test_channel.hpp"
#include "tests/m110_import/support/test_waveform.hpp"

#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <optional>
#include <span>
#include <vector>

using ::modem::common::BodyInterleave;
using ::modem::common::DataRate;
using ::modem::m110a::AudioRequest;
using ::modem::m110a::AudioRequestKind;
using ::modem::m110a::body_audio_sample_rate_hz;
using ::modem::m110a::BodyMode;
using ::modem::m110a::BodyReceiveFault;
using ::modem::m110a::BurstEnd;
using ::modem::m110a::BurstId;
using ::modem::m110a::BurstRoute;
using ::modem::m110a::CaptureRoutes;
using ::modem::m110a::CaptureWindow;
using ::modem::m110a::DecodeSink;
using ::modem::m110a::end_quiet_windows;
using ::modem::m110a::end_repair_margin_samples;
using ::modem::m110a::end_watch_limit_samples;
using ::modem::m110a::end_window_samples;
using ::modem::m110a::HoldAction;
using ::modem::m110a::maximum_recorded_gaps;
using ::modem::m110a::receive_prefix_fingerprint;
using ::modem::m110a::receive_prefix_fingerprint_seed;
using ::modem::m110a::RouteContext;
using ::modem::m110a::RouteLine;
using ::modem::m110a::RouteReport;
using ::modem::m110a::SerialBurstAudioCapture;
using ::modem::m110a::SerialBurstDecodeOptions;
using ::modem::m110a::seventy_five_probe_cadence_samples;
using ::modem::m110a::StopReason;
using ::modem::m110a::tail_wait_samples;
using ::modem::m110a::whole_block_probe_minimum_span_samples;
using ::modem_test::apply_channel;
using ::modem_test::ChannelSpec;
using ::modem_test::make_test_waveform;
using ::modem_test::WaveformSpec;

namespace
{

constexpr BodyMode mode_600l{DataRate::bps600, BodyInterleave::long_block};
constexpr BodyMode mode_4800s{DataRate::bps4800, BodyInterleave::short_block};
constexpr BodyMode mode_75l{DataRate::bps75, BodyInterleave::long_block};
constexpr BurstId first_burst = 1U;
constexpr BurstId second_burst = 2U;
constexpr std::uint64_t begin_sample = 10U * body_audio_sample_rate_hz; // ten seconds into the capture
constexpr std::uint64_t one_second = body_audio_sample_rate_hz;
constexpr std::uint64_t tail_samples = SerialBurstAudioCapture::tail_samples();
constexpr std::uint32_t gap_estimate_frames = 192U;

struct CollectingSink final : DecodeSink
{
    std::vector<std::uint8_t> received{};
    std::size_t settled{};

    [[nodiscard]] std::size_t octets(BurstId /*burst*/, std::span<const std::uint8_t> chunk) noexcept override
    {
        received.insert(received.end(), chunk.begin(), chunk.end());
        return chunk.size();
    }
    void burst_settled(BurstId /*burst*/) noexcept override { ++settled; }
};

[[nodiscard]] RouteContext context_for(BodyMode mode, BurstId burst = first_burst)
{
    RouteContext context{};
    context.burst = burst;
    context.mode = mode;
    context.begin_sample = begin_sample;
    context.lane_active = true;
    return context;
}

[[nodiscard]] std::uint64_t window_start(const RouteContext& context)
{
    return context.begin_sample - SerialBurstAudioCapture::lead_samples(context.mode.interleave);
}

void end_burst(RouteContext& context, BodyReceiveFault reason, std::uint64_t capture_sample, bool eom_found = true)
{
    context.ended = true;
    context.end = BurstEnd{reason, eom_found, 10U, 0U, 10U, capture_sample};
}

[[nodiscard]] CaptureWindow whole(const AudioRequest& request)
{
    return CaptureWindow{request.first_sample, request.last_sample, false, false};
}

// A quarter second of the 1800 Hz carrier, at half scale: the band energy reads a burst.
[[nodiscard]] std::vector<float> tone(std::size_t samples)
{
    std::vector<float> audio(samples);
    for (std::size_t index = 0U; index < samples; ++index)
    {
        const auto phase = 2.0 * std::numbers::pi * 1800.0 * static_cast<double>(index) / static_cast<double>(body_audio_sample_rate_hz);
        audio[index] = static_cast<float>(0.5 * std::sin(phase));
    }
    return audio;
}

struct Rig
{
    CollectingSink sink{};
    CaptureRoutes routes;

    explicit Rig(bool capture_enabled = true) : routes(sink, SerialBurstDecodeOptions{}, capture_enabled) {}

    [[nodiscard]] AudioRequest request() const
    {
        const auto pending = routes.audio_request();
        REQUIRE(pending.has_value());
        return pending.value_or(AudioRequest{});
    }

    // Serves the pending request with the audio given, as the host would.
    RouteReport serve(const RouteContext& context, std::vector<float> audio, bool truncated = false)
    {
        const auto pending = request();
        CaptureWindow window{pending.first_sample, pending.open_ended ? pending.first_sample + audio.size() : pending.last_sample, truncated, false};
        return routes.complete_audio(context, pending, audio, window);
    }
};

} // namespace

TEST_CASE("The whole-block route holds the NO DCD from the begin and decodes the capture at the end", "[capture_routes]")
{
    Rig rig;
    auto context = context_for(mode_4800s);
    context.lane_active = false; // a whole-block burst arms no windows
    const auto notice = rig.routes.begin(0U, context, BurstRoute::whole_block);
    CHECK(notice.hold_from_begin);
    CHECK_FALSE(notice.repair_withheld);
    CHECK(rig.routes.whole_block_active());
    CHECK(rig.routes.owes_more());
    CHECK_FALSE(rig.routes.audio_request().has_value());

    SECTION("the end asks for the burst to its tail, and an empty copy lifts the hold now")
    {
        end_burst(context, BodyReceiveFault::none, begin_sample + 3U * one_second);
        const auto end = rig.routes.end(context);
        CHECK_FALSE(end.lift_hold_now);
        const auto request = rig.request();
        CHECK(request.kind == AudioRequestKind::whole_block_end);
        CHECK(request.first_sample == window_start(context));
        CHECK(request.last_sample == context.end.capture_sample + tail_samples);
        CHECK(request.wait_samples == std::optional<std::uint64_t>{tail_wait_samples});
        CHECK_FALSE(request.open_ended);
        CHECK_FALSE(request.immediate);
        const auto report = rig.serve(context, {});
        CHECK(report.actions.hold == HoldAction::lift_now);
        CHECK_FALSE(report.actions.request_release);
        REQUIRE(report.line_count == 1U);
        CHECK(report.lines[0] == RouteLine::whole_block_audio_unavailable);
        CHECK_FALSE(rig.routes.owes_more());
        CHECK_FALSE(rig.routes.whole_block_active());
        CHECK_FALSE(rig.routes.audio_request().has_value());
    }

    SECTION("the relocked gaps' corrections are applied to the copy before the decode")
    {
        rig.routes.capture_gap(context, begin_sample + one_second, gap_estimate_frames);
        CHECK(rig.routes.recorded_gaps() == 1U); // the route is active: the gap counts
        static_cast<void>(rig.routes.capture_relock(context, begin_sample + one_second + 480U, 3, false, 0U, receive_prefix_fingerprint_seed));
        end_burst(context, BodyReceiveFault::none, begin_sample + 2U * one_second);
        static_cast<void>(rig.routes.end(context));
        const auto request = rig.request();
        std::vector<float> audio(static_cast<std::size_t>(request.last_sample - request.first_sample), 0.0F);
        const auto before = audio.size();
        const auto report = rig.serve(context, audio);
        // Three missing half symbols: thirty frames of silence inserted at the gap; the
        // decode of silence fails and the hold lifts now.
        CHECK(report.whole_block.samples == before + 30U);
        CHECK(report.actions.hold == HoldAction::lift_now);
        REQUIRE(report.line_count == 1U);
        CHECK(report.lines[0] == RouteLine::whole_block_decode_failed);
    }

    SECTION("a gap without a relock makes the copy unrepairable")
    {
        rig.routes.capture_gap(context, begin_sample + one_second, gap_estimate_frames);
        end_burst(context, BodyReceiveFault::stream_discontinuity, begin_sample + 2U * one_second, false);
        const auto end = rig.routes.end(context);
        CHECK_FALSE(end.lift_hold_now); // a 4800 burst never watches: its decode is the whole-block one
        const auto request = rig.request();
        std::vector<float> audio(static_cast<std::size_t>(request.last_sample - request.first_sample), 0.0F);
        const auto report = rig.serve(context, audio);
        REQUIRE(report.line_count == 1U);
        CHECK(report.lines[0] == RouteLine::whole_block_repair_unavailable);
        CHECK(report.actions.hold == HoldAction::lift_now);
    }
}

TEST_CASE("The whole-block probe runs from two seconds on at a growing cadence, while the burst is open and no gap awaits its relock", "[capture_routes]")
{
    Rig rig;
    auto context = context_for(mode_4800s);
    context.lane_active = false;
    static_cast<void>(rig.routes.begin(0U, context, BurstRoute::whole_block));

    rig.routes.tick(context, begin_sample + whole_block_probe_minimum_span_samples - 1U);
    CHECK_FALSE(rig.routes.audio_request().has_value());
    rig.routes.tick(context, begin_sample + whole_block_probe_minimum_span_samples);
    const auto first = rig.request();
    CHECK(first.kind == AudioRequestKind::whole_block_probe);
    CHECK(first.open_ended);
    CHECK_FALSE(first.wait_samples.has_value());
    CHECK(first.first_sample == window_start(context));
    CHECK(first.last_sample == begin_sample + whole_block_probe_minimum_span_samples);
    // A second tick before the probe is served raises nothing new.
    rig.routes.tick(context, begin_sample + whole_block_probe_minimum_span_samples + 240U);
    CHECK(rig.request().sequence == first.sequence);
    // An empty copy is silent, and the slot is spent.
    const auto report = rig.serve(context, {});
    CHECK(report.line_count == 0U);
    CHECK(report.actions.hold == HoldAction::none);
    CHECK_FALSE(rig.routes.audio_request().has_value());
    // The next probe is two seconds on (the interval is max(2 s, span / 4)).
    rig.routes.tick(context, begin_sample + 2U * whole_block_probe_minimum_span_samples - 1U);
    CHECK_FALSE(rig.routes.audio_request().has_value());
    rig.routes.tick(context, begin_sample + 2U * whole_block_probe_minimum_span_samples);
    CHECK(rig.request().sequence == first.sequence + 1U);
    static_cast<void>(rig.serve(context, {}));
    // Twelve seconds in, the interval is a quarter of the span as it stands at each check:
    // at fifteen seconds the next probe is due at 12 + 15 / 4, not yet; at sixteen it is.
    rig.routes.tick(context, begin_sample + 12U * one_second);
    static_cast<void>(rig.serve(context, {}));
    rig.routes.tick(context, begin_sample + 14U * one_second);
    CHECK_FALSE(rig.routes.audio_request().has_value());
    rig.routes.tick(context, begin_sample + 15U * one_second);
    CHECK_FALSE(rig.routes.audio_request().has_value());
    rig.routes.tick(context, begin_sample + 16U * one_second);
    CHECK(rig.routes.audio_request().has_value());
    static_cast<void>(rig.serve(context, {}));

    SECTION("no probe while a gap awaits its relock, or once the burst has ended")
    {
        context.capture_gap_pending = true;
        rig.routes.tick(context, begin_sample + 30U * one_second);
        CHECK_FALSE(rig.routes.audio_request().has_value());
        context.capture_gap_pending = false;
        end_burst(context, BodyReceiveFault::none, begin_sample + 30U * one_second);
        static_cast<void>(rig.routes.end(context));
        CHECK(rig.request().kind == AudioRequestKind::whole_block_end);
        rig.routes.tick(context, begin_sample + 40U * one_second);
        CHECK(rig.request().kind == AudioRequestKind::whole_block_end); // the end decode stands
    }
}

TEST_CASE("A gap counts against the burst while a lane or a route is active, and a validated relock arms the repair", "[capture_routes]")
{
    Rig rig;
    auto context = context_for(mode_600l);
    static_cast<void>(rig.routes.begin(0U, context, BurstRoute::windowed));

    SECTION("an inactive lane records nothing, and the end lifts the hold at once")
    {
        context.lane_active = false;
        rig.routes.capture_gap(context, begin_sample + one_second, gap_estimate_frames);
        CHECK(rig.routes.recorded_gaps() == 0U);
        CHECK_FALSE(rig.routes.damaged());
        end_burst(context, BodyReceiveFault::stream_discontinuity, begin_sample + 2U * one_second, false);
        const auto end = rig.routes.end(context);
        CHECK(end.lift_hold_now); // released at a gap, nothing recorded: nothing to repair
        CHECK_FALSE(rig.routes.owes_more());
        CHECK_FALSE(rig.routes.audio_request().has_value());
    }

    SECTION("a relock the host did not validate resolves the gap and asks for nothing")
    {
        rig.routes.capture_gap(context, begin_sample + one_second, gap_estimate_frames);
        CHECK(rig.routes.recorded_gaps() == 1U);
        CHECK(rig.routes.damaged());
        const auto relock = rig.routes.capture_relock(context, begin_sample + one_second + 480U, 20, false, 0U, receive_prefix_fingerprint_seed);
        CHECK_FALSE(relock.armed_75);
        CHECK_FALSE(rig.routes.validation_requested());
        CHECK_FALSE(rig.routes.owes_more());
        end_burst(context, BodyReceiveFault::none, begin_sample + 3U * one_second);
        CHECK_FALSE(rig.routes.end(context).lift_hold_now);
        CHECK_FALSE(rig.routes.audio_request().has_value());
        CHECK(rig.routes.damaged()); // the gap stays recorded until the burst is reset
    }

    SECTION("a validated relock stops the windows and the end asks for the whole burst")
    {
        rig.routes.capture_gap(context, begin_sample + one_second, gap_estimate_frames);
        static_cast<void>(rig.routes.capture_relock(context, begin_sample + one_second + 480U, 60, true, 0U, receive_prefix_fingerprint_seed));
        CHECK(rig.routes.validation_requested());
        CHECK(rig.routes.owes_more());
        CHECK_FALSE(rig.routes.audio_request().has_value()); // not before the end
        end_burst(context, BodyReceiveFault::none, begin_sample + 3U * one_second);
        static_cast<void>(rig.routes.end(context));
        const auto request = rig.request();
        CHECK(request.kind == AudioRequestKind::gap_repair);
        CHECK(request.first_sample == window_start(context));
        CHECK(request.last_sample == context.end.capture_sample + tail_samples);
        CHECK(request.wait_samples == std::optional<std::uint64_t>{tail_wait_samples});

        SECTION("a truncated copy gives the burst up")
        {
            const auto report = rig.serve(context, {}, true);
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
            CHECK(report.gap.all_resolved);
            CHECK(report.gap.tap_eom);
            CHECK_FALSE(rig.routes.validation_requested());
            CHECK_FALSE(rig.routes.owes_more());
            CHECK(rig.sink.received.empty());
        }

        SECTION("a gap outside the copy gives the burst up too")
        {
            const auto pending = rig.request();
            std::vector<float> audio(100U, 0.0F);
            const CaptureWindow window{pending.last_sample - 100U, pending.last_sample, false, false};
            const auto report = rig.routes.complete_audio(context, pending, audio, window);
            REQUIRE(report.line_count == 3U);
            CHECK(report.lines[0] == RouteLine::gap_capture_unavailable);
        }
    }

    SECTION("several gaps with one unresolved are skipped at the end")
    {
        rig.routes.capture_gap(context, begin_sample + one_second, gap_estimate_frames);
        static_cast<void>(rig.routes.capture_relock(context, begin_sample + one_second + 480U, 60, true, 0U, receive_prefix_fingerprint_seed));
        rig.routes.capture_gap(context, begin_sample + 2U * one_second, gap_estimate_frames);
        CHECK(rig.routes.recorded_gaps() == 2U);
        end_burst(context, BodyReceiveFault::stream_discontinuity, begin_sample + 3U * one_second, false);
        static_cast<void>(rig.routes.end(context)); // the validation takes precedence over the watch
        const auto request = rig.request();
        CHECK(request.kind == AudioRequestKind::gap_repair);
        std::vector<float> audio(static_cast<std::size_t>(request.last_sample - request.first_sample), 0.0F);
        const auto report = rig.serve(context, audio);
        REQUIRE(report.line_count == 3U);
        CHECK(report.lines[0] == RouteLine::gap_skipped);
        CHECK(report.gap.gaps == 2U);
        CHECK_FALSE(report.gap.all_resolved);
        CHECK(report.stop_reason == StopReason::validation_gave_up);
    }

    SECTION("more gaps than the repair checks are skipped")
    {
        for (std::size_t index = 0U; index <= maximum_recorded_gaps; ++index)
        {
            rig.routes.capture_gap(context, begin_sample + one_second + static_cast<std::uint64_t>(index) * 4800U, gap_estimate_frames);
            static_cast<void>(rig.routes.capture_relock(context, begin_sample + one_second + static_cast<std::uint64_t>(index) * 4800U + 480U, 60, true, 0U, receive_prefix_fingerprint_seed));
        }
        CHECK(rig.routes.recorded_gaps() == maximum_recorded_gaps + 1U);
        end_burst(context, BodyReceiveFault::none, begin_sample + 200U * one_second);
        static_cast<void>(rig.routes.end(context));
        const auto request = rig.request();
        std::vector<float> audio(static_cast<std::size_t>(request.last_sample - request.first_sample), 0.0F);
        const auto report = rig.serve(context, audio);
        REQUIRE(report.line_count == 3U);
        CHECK(report.lines[0] == RouteLine::gap_skipped);
    }
}

TEST_CASE("A burst released at a gap it never relocked after waits for the transmission's end", "[capture_routes]")
{
    Rig rig;
    auto context = context_for(mode_600l);
    static_cast<void>(rig.routes.begin(0U, context, BurstRoute::windowed));
    const auto gap_sample = begin_sample + 5U * one_second;
    rig.routes.capture_gap(context, gap_sample, gap_estimate_frames);
    const auto release_sample = begin_sample + 6U * one_second;
    end_burst(context, BodyReceiveFault::stream_discontinuity, release_sample, false);
    const auto end = rig.routes.end(context);
    CHECK_FALSE(end.lift_hold_now);
    CHECK(rig.routes.awaiting_transmission_end());
    CHECK(rig.routes.owes_more());

    // The line over the second before the preamble, immediate.
    const auto line = rig.request();
    CHECK(line.kind == AudioRequestKind::end_watch_line);
    CHECK(line.immediate);
    CHECK_FALSE(line.wait_samples.has_value());
    CHECK(line.first_sample == window_start(context) - one_second);
    CHECK(line.last_sample == window_start(context));
    auto report = rig.serve(context, std::vector<float>(static_cast<std::size_t>(one_second), 0.0F));
    CHECK(report.line_count == 0U);

    // The burst over the two seconds before the gap, immediate.
    const auto burst = rig.request();
    CHECK(burst.kind == AudioRequestKind::end_watch_burst);
    CHECK(burst.immediate);
    CHECK(burst.first_sample == gap_sample - 2U * one_second);
    CHECK(burst.last_sample == gap_sample);

    SECTION("a burst clear of the line ends on eight quiet windows, and the repair follows")
    {
        report = rig.serve(context, tone(static_cast<std::size_t>(2U * one_second)));
        REQUIRE(report.line_count == 1U);
        CHECK(report.lines[0] == RouteLine::watch_started);
        CHECK(report.watch.line_known);
        CHECK(report.watch.line_energy == 0.0F);
        CHECK(report.watch.burst_energy > 0.0F);
        CHECK(report.watch.usable);
        CHECK(report.watch.threshold > 0.0F);
        CHECK(report.watch.threshold < report.watch.burst_energy);

        // Quarter-second windows from the release, read once captured, no wait.
        for (std::size_t window = 0U; window < end_quiet_windows; ++window)
        {
            const auto next = rig.request();
            CHECK(next.kind == AudioRequestKind::end_watch_window);
            CHECK_FALSE(next.immediate);
            CHECK_FALSE(next.wait_samples.has_value());
            CHECK(next.first_sample == release_sample + window * end_window_samples);
            CHECK(next.last_sample == next.first_sample + end_window_samples);
            report = rig.serve(context, std::vector<float>(static_cast<std::size_t>(end_window_samples), 0.0F));
            if (window + 1U < end_quiet_windows)
            {
                CHECK(report.line_count == 0U);
            }
        }
        REQUIRE(report.line_count == 1U);
        CHECK(report.lines[0] == RouteLine::repair_begins);
        const auto run_end = release_sample + end_quiet_windows * end_window_samples;
        CHECK(report.watch.ended_after_samples == 0U); // the quiet run began at the release
        CHECK(report.watch.repair_to_samples == run_end + end_repair_margin_samples - release_sample);
        CHECK_FALSE(rig.routes.awaiting_transmission_end());
        CHECK(rig.routes.validation_requested());
        const auto repair = rig.request();
        CHECK(repair.kind == AudioRequestKind::gap_repair);
        CHECK(repair.first_sample == window_start(context));
        CHECK(repair.last_sample == run_end + end_repair_margin_samples + tail_samples);
        CHECK(repair.wait_samples == std::optional<std::uint64_t>{tail_wait_samples});
        // A copy that lost the burst: the single no-relock gap is admitted, the copy is not.
        report = rig.serve(context, {}, true);
        REQUIRE(report.line_count == 3U);
        CHECK(report.lines[0] == RouteLine::gap_capture_unavailable);
        CHECK(report.actions.failed_validation);
        CHECK_FALSE(rig.routes.owes_more());
    }

    SECTION("a burst not clear of the line runs to the limit and is repaired to the watch's end")
    {
        report = rig.serve(context, std::vector<float>(static_cast<std::size_t>(2U * one_second), 0.0F));
        REQUIRE(report.line_count == 1U);
        CHECK(report.lines[0] == RouteLine::watch_started);
        CHECK_FALSE(report.watch.usable);
        const auto windows = end_watch_limit_samples / end_window_samples;
        for (std::uint64_t window = 0U; window < windows; ++window)
        {
            report = rig.serve(context, std::vector<float>(static_cast<std::size_t>(end_window_samples), 0.0F));
        }
        REQUIRE(report.line_count == 2U);
        CHECK(report.lines[0] == RouteLine::watch_limit);
        CHECK(report.lines[1] == RouteLine::repair_begins);
        CHECK(report.watch.limit_samples == end_watch_limit_samples);
        CHECK(report.watch.ended_after_samples == end_watch_limit_samples);
        CHECK(report.watch.repair_to_samples == end_watch_limit_samples);
        CHECK(rig.request().kind == AudioRequestKind::gap_repair);
        CHECK(rig.request().last_sample == release_sample + end_watch_limit_samples + tail_samples);
    }

    SECTION("a new preamble during the watch withholds the repair")
    {
        report = rig.serve(context, tone(static_cast<std::size_t>(2U * one_second)));
        REQUIRE(rig.routes.awaiting_transmission_end());
        auto next = context_for(mode_600l, second_burst);
        const auto notice = rig.routes.begin(first_burst, next, BurstRoute::windowed);
        CHECK(notice.repair_withheld);
        CHECK(notice.withheld_burst == first_burst);
        CHECK_FALSE(notice.hold_from_begin);
        CHECK_FALSE(rig.routes.awaiting_transmission_end());
        CHECK_FALSE(rig.routes.owes_more());
        CHECK_FALSE(rig.routes.audio_request().has_value());
        CHECK(rig.routes.recorded_gaps() == 0U);
    }

    SECTION("a short line window reads as unknown, and the threshold sits under the burst alone")
    {
        Rig early;
        auto near = context_for(mode_600l);
        near.begin_sample = SerialBurstAudioCapture::lead_samples(mode_600l.interleave) + 1000U; // the capture began just before the burst
        static_cast<void>(early.routes.begin(0U, near, BurstRoute::windowed));
        early.routes.capture_gap(near, near.begin_sample + 5U * one_second, gap_estimate_frames);
        end_burst(near, BodyReceiveFault::stream_discontinuity, near.begin_sample + 6U * one_second, false);
        static_cast<void>(early.routes.end(near));
        const auto short_line = early.request();
        CHECK(short_line.kind == AudioRequestKind::end_watch_line);
        CHECK(short_line.first_sample == 0U);
        CHECK(short_line.last_sample == 1000U);
        auto started = early.serve(near, std::vector<float>(1000U, 0.0F));
        CHECK(started.line_count == 0U);
        started = early.serve(near, tone(static_cast<std::size_t>(2U * one_second)));
        REQUIRE(started.line_count == 1U);
        CHECK_FALSE(started.watch.line_known);
        CHECK(started.watch.usable);
        CHECK(started.watch.threshold < started.watch.burst_energy);
    }
}

TEST_CASE("The no-relock watch needs the capture, a coded mode and the lane still active", "[capture_routes]")
{
    SECTION("the capture off: nothing to watch, the hold lifts now")
    {
        Rig rig{false};
        auto context = context_for(mode_600l);
        static_cast<void>(rig.routes.begin(0U, context, BurstRoute::windowed));
        rig.routes.capture_gap(context, begin_sample + one_second, gap_estimate_frames);
        end_burst(context, BodyReceiveFault::stream_discontinuity, begin_sample + 2U * one_second, false);
        CHECK_FALSE(rig.routes.end(context).lift_hold_now); // the rule needs the capture: await_end is false, nothing lifts
        CHECK_FALSE(rig.routes.audio_request().has_value());
    }

    SECTION("a lane no longer active lifts the hold now")
    {
        Rig rig;
        auto context = context_for(mode_600l);
        static_cast<void>(rig.routes.begin(0U, context, BurstRoute::windowed));
        rig.routes.capture_gap(context, begin_sample + one_second, gap_estimate_frames);
        context.lane_active = false;
        end_burst(context, BodyReceiveFault::stream_discontinuity, begin_sample + 2U * one_second, false);
        CHECK(rig.routes.end(context).lift_hold_now);
        CHECK_FALSE(rig.routes.audio_request().has_value());
    }

    SECTION("a release for another reason watches nothing")
    {
        Rig rig;
        auto context = context_for(mode_600l);
        static_cast<void>(rig.routes.begin(0U, context, BurstRoute::windowed));
        rig.routes.capture_gap(context, begin_sample + one_second, gap_estimate_frames);
        end_burst(context, BodyReceiveFault::loss_of_lock, begin_sample + 2U * one_second, false);
        CHECK_FALSE(rig.routes.end(context).lift_hold_now);
        CHECK_FALSE(rig.routes.audio_request().has_value());
        CHECK_FALSE(rig.routes.owes_more());
    }
}

TEST_CASE("The 75 bps route arms on a validated relock, probes every two seconds and once more at the end", "[capture_routes]")
{
    Rig rig;
    auto context = context_for(mode_75l);
    context.lane_active = false;
    static_cast<void>(rig.routes.begin(0U, context, BurstRoute::adaptive_payload));
    CHECK(rig.routes.seventy_five_active());
    CHECK_FALSE(rig.routes.owes_more()); // the adaptive stream owns the payload
    const auto gap_sample = begin_sample + 3U * one_second;
    const auto relock_sample = gap_sample + 960U;
    const std::vector<std::uint8_t> prefix{1U, 2U, 3U};
    const auto fingerprint = receive_prefix_fingerprint(prefix);
    rig.routes.capture_gap(context, gap_sample, gap_estimate_frames);
    CHECK(rig.routes.recorded_gaps() == 1U); // the route is active: the gap counts
    const auto relock = rig.routes.capture_relock(context, relock_sample, 96, true, prefix.size(), fingerprint);
    CHECK(relock.armed_75);
    CHECK(relock.armed.reported_frames == gap_estimate_frames);
    CHECK(relock.armed.missing_half_symbols == 96);
    CHECK(relock.armed.prefix_octets == prefix.size());
    CHECK(relock.armed.marker_sample == gap_sample);
    CHECK(rig.routes.validation_requested());
    CHECK(rig.routes.owes_more());

    // The first interim probe two seconds of capture after the relock, open-ended.
    rig.routes.tick(context, relock_sample + seventy_five_probe_cadence_samples - 1U);
    CHECK_FALSE(rig.routes.audio_request().has_value());
    rig.routes.tick(context, relock_sample + seventy_five_probe_cadence_samples);
    const auto interim = rig.request();
    CHECK(interim.kind == AudioRequestKind::gap_probe_75);
    CHECK(interim.open_ended);
    CHECK(interim.first_sample == window_start(context));

    SECTION("an empty interim copy is silent and the probe comes again two seconds on")
    {
        auto report = rig.serve(context, {});
        CHECK(report.line_count == 0U);
        CHECK(report.actions.hold == HoldAction::none);
        CHECK(rig.routes.seventy_five_active());
        rig.routes.tick(context, relock_sample + 2U * seventy_five_probe_cadence_samples - 1U);
        CHECK_FALSE(rig.routes.audio_request().has_value());
        rig.routes.tick(context, relock_sample + 2U * seventy_five_probe_cadence_samples);
        CHECK(rig.request().sequence == interim.sequence + 1U);
        report = rig.serve(context, {});
        // The end asks once more, to the tail, with the wait; an empty copy then gives up.
        end_burst(context, BodyReceiveFault::none, begin_sample + 20U * one_second);
        static_cast<void>(rig.routes.end(context));
        const auto final_probe = rig.request();
        CHECK(final_probe.kind == AudioRequestKind::gap_probe_75);
        CHECK_FALSE(final_probe.open_ended);
        CHECK(final_probe.last_sample == context.end.capture_sample + tail_samples);
        CHECK(final_probe.wait_samples == std::optional<std::uint64_t>{tail_wait_samples});
        rig.routes.tick(context, begin_sample + 30U * one_second);
        CHECK(rig.request().sequence == final_probe.sequence); // no interim probe past the end
        report = rig.serve(context, {});
        CHECK(report.gap_75.final_attempt);
        CHECK(report.actions.failed_validation);
        CHECK(report.actions.hold == HoldAction::lift_after_drain);
        CHECK(report.actions.request_release);
        CHECK_FALSE(report.stopped); // the 75 route never stops the windows
        REQUIRE(report.line_count == 1U);
        CHECK(report.lines[0] == RouteLine::gap_75_inconclusive);
        CHECK_FALSE(rig.routes.seventy_five_active());
        CHECK_FALSE(rig.routes.owes_more());
    }

    SECTION("a truncated interim copy gives the burst up at once")
    {
        const auto report = rig.serve(context, {}, true);
        CHECK_FALSE(report.gap_75.final_attempt);
        CHECK(report.actions.failed_validation);
        CHECK(report.actions.request_release);
        REQUIRE(report.line_count == 1U);
        CHECK(report.lines[0] == RouteLine::gap_75_inconclusive);
        CHECK_FALSE(rig.routes.validation_requested());
        rig.routes.tick(context, relock_sample + 10U * seventy_five_probe_cadence_samples);
        CHECK_FALSE(rig.routes.audio_request().has_value());
    }

    SECTION("without the capture the route never arms")
    {
        Rig off{false};
        auto plain = context_for(mode_75l);
        static_cast<void>(off.routes.begin(0U, plain, BurstRoute::adaptive_payload));
        CHECK_FALSE(off.routes.seventy_five_active());
        off.routes.capture_gap(plain, gap_sample, gap_estimate_frames);
        CHECK_FALSE(off.routes.capture_relock(plain, relock_sample, 96, true, 3U, fingerprint).armed_75);
        off.routes.tick(plain, relock_sample + 10U * seventy_five_probe_cadence_samples);
        CHECK_FALSE(off.routes.audio_request().has_value());
    }
}

TEST_CASE("One request at a time: a coded burst through its gap, relock, end and repair never offers two kinds between completions", "[capture_routes]")
{
    Rig rig;
    auto context = context_for(mode_600l);
    static_cast<void>(rig.routes.begin(0U, context, BurstRoute::windowed));
    std::vector<AudioRequest> seen{};
    const auto note = [&]
    {
        if (const auto request = rig.routes.audio_request(); request)
        {
            if (seen.empty() || seen.back().sequence != request->sequence)
            {
                seen.push_back(*request);
            }
            else
            {
                CHECK(seen.back().kind == request->kind);
                CHECK(seen.back().last_sample == request->last_sample);
            }
        }
    };
    note();
    rig.routes.capture_gap(context, begin_sample + one_second, gap_estimate_frames);
    note();
    rig.routes.tick(context, begin_sample + 2U * one_second);
    note();
    static_cast<void>(rig.routes.capture_relock(context, begin_sample + one_second + 480U, 60, true, 0U, receive_prefix_fingerprint_seed));
    note();
    rig.routes.tick(context, begin_sample + 4U * one_second);
    note();
    end_burst(context, BodyReceiveFault::none, begin_sample + 5U * one_second);
    static_cast<void>(rig.routes.end(context));
    note();
    rig.routes.tick(context, begin_sample + 6U * one_second);
    note();
    REQUIRE(seen.size() == 1U);
    CHECK(seen[0].kind == AudioRequestKind::gap_repair);
    static_cast<void>(rig.serve(context, {}, true));
    note();
    CHECK(seen.size() == 1U);
    CHECK_FALSE(rig.routes.audio_request().has_value());
}

TEST_CASE("reset clears every route's state and keeps the request numbering", "[capture_routes]")
{
    Rig rig;
    auto context = context_for(mode_600l);
    static_cast<void>(rig.routes.begin(0U, context, BurstRoute::windowed));
    rig.routes.capture_gap(context, begin_sample + one_second, gap_estimate_frames);
    static_cast<void>(rig.routes.capture_relock(context, begin_sample + one_second + 480U, 60, true, 0U, receive_prefix_fingerprint_seed));
    end_burst(context, BodyReceiveFault::none, begin_sample + 3U * one_second);
    static_cast<void>(rig.routes.end(context));
    const auto before = rig.request().sequence;
    CHECK(rig.routes.damaged());
    rig.routes.reset();
    CHECK_FALSE(rig.routes.damaged());
    CHECK_FALSE(rig.routes.owes_more());
    CHECK_FALSE(rig.routes.validation_requested());
    CHECK(rig.routes.recorded_gaps() == 0U);
    CHECK_FALSE(rig.routes.audio_request().has_value());
    // A stale request completes to nothing.
    AudioRequest stale{};
    stale.kind = AudioRequestKind::gap_repair;
    stale.sequence = before;
    std::vector<float> none;
    const auto report = rig.routes.complete_audio(context, stale, none, CaptureWindow{});
    CHECK(report.line_count == 0U);
    CHECK(report.actions.hold == HoldAction::none);
    // The next burst's requests keep counting up.
    auto next = context_for(mode_4800s, second_burst);
    static_cast<void>(rig.routes.begin(first_burst, next, BurstRoute::whole_block));
    end_burst(next, BodyReceiveFault::none, begin_sample + 3U * one_second);
    static_cast<void>(rig.routes.end(next));
    CHECK(rig.request().sequence > before);
}

TEST_CASE("The coded repair delivers a real burst cut at the capture through the class", "[capture_routes]")
{
    // A 600L burst of 512 random bytes at 20 dB with 3100 samples cut out two and a half
    // seconds into its body, as gap_repair_tests makes it; the host's capture holds a
    // tenth of a second of line before it and a second after.
    constexpr std::size_t removed_samples = 3100U;
    constexpr std::size_t lead = 4800U;
    constexpr std::size_t line_after = 48000U;
    WaveformSpec spec;
    spec.mode = mode_600l;
    spec.random_payload_bytes = 512U;
    spec.seed = 11U;
    const auto made = make_test_waveform(spec);
    REQUIRE(made.error().is_ok());
    auto audio = made.value().audio;
    ChannelSpec channel{.snr_db = 20.0F};
    channel.seed = 11U;
    REQUIRE(apply_channel(audio, channel).is_ok());
    const auto& burst = made.value().bursts.front();
    const auto body_start = burst.first_sample + burst.preamble_symbols * ::modem::m110a::body_audio_samples_per_symbol;
    const auto cut = body_start + static_cast<std::size_t>(2.5F * static_cast<float>(body_audio_sample_rate_hz));
    REQUIRE(cut + removed_samples < audio.size());
    std::vector<float> captured(lead, 0.0F);
    captured.insert(captured.end(), audio.begin(), audio.begin() + static_cast<std::ptrdiff_t>(cut));
    captured.insert(captured.end(), audio.begin() + static_cast<std::ptrdiff_t>(cut + removed_samples), audio.end());
    captured.insert(captured.end(), line_after, 0.0F);
    const auto cut_sample = lead + cut;

    // The capture's window starts at sample 0: the burst began one lead into it.
    Rig rig;
    auto context = context_for(mode_600l);
    context.begin_sample = SerialBurstAudioCapture::lead_samples(mode_600l.interleave);
    static_cast<void>(rig.routes.begin(0U, context, BurstRoute::windowed));
    rig.routes.capture_gap(context, cut_sample, static_cast<std::uint32_t>(removed_samples));
    // The receiver relocked and read the step as the cut's size, which the host validated.
    static_cast<void>(rig.routes.capture_relock(context, cut_sample + 480U, static_cast<int>(removed_samples / 10U), true, 0U, receive_prefix_fingerprint_seed));
    end_burst(context, BodyReceiveFault::none, captured.size() - tail_samples);
    static_cast<void>(rig.routes.end(context));
    const auto request = rig.request();
    REQUIRE(request.kind == AudioRequestKind::gap_repair);
    CHECK(request.first_sample == 0U);
    CHECK(request.last_sample == captured.size());

    const auto report = rig.routes.complete_audio(context, request, captured, whole(request));
    CHECK(report.gap.has_result);
    CHECK(report.gap.phase_resolved);
    CHECK(report.stopped);
    CHECK(report.stop_reason == StopReason::repair_delivered);
    CHECK(report.actions.hold == HoldAction::lift_after_drain);
    CHECK(report.actions.request_release);
    CHECK_FALSE(report.actions.failed_validation);
    REQUIRE(report.line_count == 2U);
    CHECK(report.lines[0] == RouteLine::dual_counters);
    CHECK(report.lines[1] == RouteLine::gap_single_delivered);
    REQUIRE(report.validated_fills.size() == 1U);
    CHECK(report.validated_fills[0] >= removed_samples - 300U);
    CHECK(report.validated_fills[0] <= removed_samples + 100U);
    CHECK(report.gap.fill == report.validated_fills[0]);
    CHECK(rig.sink.received == burst.payload);
    CHECK_FALSE(rig.routes.owes_more());
}
