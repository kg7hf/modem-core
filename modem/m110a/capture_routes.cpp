// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#include "modem/m110a/capture_routes.hpp"

#if M110_BODY_RECEIVER_CIR_ENGINE

#include "modem/common/convert.hpp"
#include "modem/m110a/capture_decode_options.hpp"
#include "modem/m110a/receive_prefix_fingerprint.hpp"
#include "modem/m110a/serial_burst_capture.hpp"

#include <algorithm>

namespace modem::m110a
{

using ::modem::common::advance_by;
using ::modem::common::at;
using ::modem::common::DataRate;
using ::modem::common::narrow;
using ::modem::common::Result;
using ::modem::common::to_offset;
using ::modem::common::to_subscript;
using ::modem::common::to_unsigned;
using ::modem::common::widen;

namespace
{

// The capture window's start for the burst: the lead before the receiver's begin instant.
[[nodiscard]] std::uint64_t window_start(const RouteContext& context) noexcept
{
    const auto lead = SerialBurstAudioCapture::lead_samples(context.mode.interleave);
    return context.begin_sample >= lead ? context.begin_sample - lead : 0U;
}

void add_line(RouteReport& report, RouteLine line) noexcept
{
    if (report.line_count < report.lines.size())
    {
        at(report.lines, to_offset(report.line_count)) = line;
        ++report.line_count;
    }
}

// A repair is accepted when its decode resolved the frame phase and agrees with the
// octets already at the DTE.
template <class Repaired> [[nodiscard]] bool repair_accepted(const Result<Repaired>& result, std::span<const std::uint8_t> emitted) noexcept
{
    if (!result || !result.value().phase_resolved)
    {
        return false;
    }
    const auto& payload = result.value().decode.payload;
    return payload.size() >= emitted.size() && std::equal(emitted.begin(), emitted.end(), payload.begin());
}

// The band energy over a measurement window the host copied, when the window and the
// copy hold at least a quarter second of it; none otherwise.
[[nodiscard]] std::optional<float> measured_energy(std::span<const float> audio, const CaptureWindow& window) noexcept
{
    if (audio.size() < end_window_samples || window.last_sample < window.first_sample + end_window_samples)
    {
        return std::nullopt;
    }
    return band_energy(audio);
}

[[nodiscard]] std::uint64_t samples_after(std::uint64_t sample, std::uint64_t start) noexcept
{
    return sample > start ? sample - start : 0U;
}

void fill_whole_block_outcome(WholeBlockOutcome& outcome, const SerialBurstDecodeResult& decoded) noexcept
{
    outcome.bytes = decoded.payload.size();
    outcome.blocks = decoded.blocks;
    outcome.eom_found = decoded.eom_found;
    outcome.provisional = decoded.provisional;
    outcome.reanchor_shift = decoded.reanchor_shift;
    outcome.geometry = decoded.geometry;
    outcome.probe_error = decoded.mean_probe_error;
}

void fill_several_result(GapRepairOutcome& outcome, const Result<SerialMultiGapRepairResult>& result) noexcept
{
    outcome.has_result = result.has_value();
    if (result)
    {
        const auto& repaired = result.value();
        outcome.phase_resolved = repaired.phase_resolved;
        outcome.bytes = repaired.decode.payload.size();
        outcome.probe_error = repaired.decode.mean_probe_error;
        outcome.runner_probe_error = repaired.runner_up_probe_error;
    }
    else
    {
        outcome.error_message = result.error().message;
    }
}

void fill_single_result(GapRepairOutcome& outcome, const Result<SerialGapRepairResult>& result) noexcept
{
    outcome.has_result = result.has_value();
    if (result)
    {
        const auto& repaired = result.value();
        outcome.phase_resolved = repaired.phase_resolved;
        outcome.fill = repaired.inserted_samples;
        outcome.bytes = repaired.decode.payload.size();
        outcome.probe_error = repaired.decode.mean_probe_error;
        outcome.eom_bit_errors = repaired.decode.eom_bit_errors;
        outcome.runner_probe_error = repaired.runner_up_probe_error;
        outcome.runner_fill = repaired.runner_up_inserted_samples;
        outcome.runner_bytes = repaired.runner_up_payload_octets;
        outcome.runner_eom_bit_errors = repaired.runner_up_eom_bit_errors;
    }
    else
    {
        outcome.error_message = result.error().message;
    }
}

void fill_75_several_result(Gap75Outcome& outcome, const Result<SerialMultiGapStreamRepairResult>& result) noexcept
{
    outcome.has_result = result.has_value();
    if (result)
    {
        outcome.phase_resolved = result.value().phase_resolved;
        outcome.eom_hypotheses = result.value().eom_hypotheses;
    }
    else
    {
        outcome.error_message = result.error().message;
    }
}

void fill_75_phase_result(Gap75Outcome& outcome, const Result<SerialGapRepairResult>& result) noexcept
{
    outcome.has_result = result.has_value();
    if (result)
    {
        const auto& phase = result.value();
        outcome.phase_resolved = phase.phase_resolved;
        outcome.fill = phase.inserted_samples;
        outcome.probe_error = phase.decode.mean_probe_error;
        outcome.runner_probe_error = phase.runner_up_probe_error;
        outcome.bytes = phase.decode.payload.size();
        outcome.runner_bytes = phase.runner_up_payload_octets;
        outcome.eom_bit_errors = phase.decode.eom_bit_errors;
        outcome.runner_eom_bit_errors = phase.runner_up_eom_bit_errors;
    }
    else
    {
        outcome.error_message = result.error().message;
    }
}

// A replay of several gaps is accepted when it resolved one EOM hypothesis and decoded
// a 75 bps burst of the burst's interleave, at least as long as the prefix at the DTE.
[[nodiscard]] bool replay_accepted(const Result<SerialMultiGapStreamRepairResult>& result, ::modem::common::BodyInterleave interleave, std::size_t prefix_octets) noexcept
{
    if (!result || !result.value().phase_resolved)
    {
        return false;
    }
    const auto& replay = result.value().replay;
    return replay.mode.data_rate == DataRate::bps75 && replay.mode.interleave == interleave && replay.payload.size() >= prefix_octets;
}

// A replay of one gap is accepted when it found the EOM of a 75 bps burst of the burst's
// interleave, at least as long as the prefix.
[[nodiscard]] bool replay_accepted(const Result<SerialGapStreamReplayResult>& result, ::modem::common::BodyInterleave interleave, std::size_t prefix_octets) noexcept
{
    if (!result || !result.value().eom_found)
    {
        return false;
    }
    const auto& replay = result.value();
    return replay.mode.data_rate == DataRate::bps75 && replay.mode.interleave == interleave && replay.payload.size() >= prefix_octets;
}

} // namespace

CaptureRoutes::CaptureRoutes(DecodeSink& sink, const SerialBurstDecodeOptions& whole_burst, bool capture_enabled) : mSink(sink), mWholeBurst(whole_burst), mCaptureEnabled(capture_enabled)
{
    mGaps.reserve(maximum_recorded_gaps);
}

// ----------------------------------------------------------------------------- events

CaptureRoutes::BeginNotice CaptureRoutes::begin(BurstId previous_burst, const RouteContext& context, BurstRoute route) noexcept
{
    BeginNotice notice{};
    if (mAwaitingTransmissionEnd)
    {
        // A new preamble began before the earlier transmission's end was seen. That
        // burst's NO DCD has gone out with this one's DCD, so a repaired payload would
        // read as this message's: withhold it, and spare this burst the search's delay.
        notice.repair_withheld = true;
        notice.withheld_burst = previous_burst;
    }
    reset();
    switch (route)
    {
    case BurstRoute::adaptive_payload:
        mSeventyFiveActive = mCaptureEnabled; // the receiver's adaptive stream owns the 75 bps payload
        break;
    case BurstRoute::whole_block:
        // 4800: the turbo engine does not carry the uncoded mode; the burst is decoded
        // whole from the captured audio at its end. The host holds the receiver's NO DCD
        // until that payload has reached the DTE.
        mWholeBlockActive = true;
        mWholeBlockProbeSample = context.begin_sample;
        notice.hold_from_begin = true;
        break;
    case BurstRoute::windowed:
        break;
    }
    return notice;
}

bool CaptureRoutes::route_or_lane_active(const RouteContext& context) const noexcept
{
    return context.lane_active || mWholeBlockActive || mSeventyFiveActive;
}

void CaptureRoutes::capture_gap(const RouteContext& context, std::uint64_t capture_sample, std::uint32_t estimated_missing_frames)
{
    mGapAwaitingRelock = true;
    if (route_or_lane_active(context))
    {
        mGaps.push_back(CaptureGap{capture_sample, 0, estimated_missing_frames, false});
    }
}

CaptureRoutes::RelockNotice CaptureRoutes::capture_relock(const RouteContext& context, std::uint64_t capture_sample, int missing_half_symbols, bool validation_wanted,
                                                          std::size_t adaptive_prefix_octets, std::uint64_t adaptive_prefix_fingerprint) noexcept
{
    RelockNotice notice{};
    mGapAwaitingRelock = false;
    if (route_or_lane_active(context) && !mGaps.empty())
    {
        mGaps.back().missing_half_symbols = missing_half_symbols;
        mGaps.back().resolved = true;
    }
    mValidationRequested = mValidationRequested || validation_wanted;
    if (mSeventyFiveActive && validation_wanted)
    {
        mSeventyFivePrefixOctets = adaptive_prefix_octets;
        mSeventyFivePrefixFingerprint = adaptive_prefix_fingerprint;
        mSeventyFiveProbeSample = capture_sample;
        notice.armed_75 = true;
        notice.armed.reported_frames = mGaps.empty() ? 0U : mGaps.back().estimated_missing_frames;
        notice.armed.missing_half_symbols = missing_half_symbols;
        notice.armed.prefix_octets = adaptive_prefix_octets;
        notice.armed.marker_sample = mGaps.empty() ? 0U : mGaps.back().sample;
    }
    return notice;
}

// Released at a capture gap the receiver could not relock after: the repair waits
// for the transmission's end, seconds on. Not the uncoded 4800 bps (its route is the
// whole-block decode), not 75 bps (its stream delivered its payload before the release).
bool CaptureRoutes::derive_await_end(const RouteContext& context) const noexcept
{
    return context.end.reason == BodyReceiveFault::stream_discontinuity && mGapAwaitingRelock && mCaptureEnabled && context.mode.data_rate != DataRate::bps4800 &&
           context.mode.data_rate != DataRate::bps75;
}

CaptureRoutes::EndNotice CaptureRoutes::end(const RouteContext& context) noexcept
{
    EndNotice notice{};
    const bool await_end = derive_await_end(context);
    mGapAwaitingRelock = false;
    if (mWholeBlockActive && !mWholeBlockProbeEmitted)
    {
        mWholeBlockPending = true;
        mWholeBlockEndSample = context.end.capture_sample + SerialBurstAudioCapture::tail_samples();
        raise(AudioRequestKind::whole_block_end, window_start(context), mWholeBlockEndSample, tail_wait_samples, false, false);
    }
    if (mValidationRequested)
    {
        arm_validation(context, context.end.capture_sample + SerialBurstAudioCapture::tail_samples());
    }
    else if (await_end && context.lane_active && mGaps.size() == 1U && !mGaps.front().resolved)
    {
        start_end_watch(context);
    }
    else if (await_end)
    {
        notice.lift_hold_now = true; // nothing here can repair it
    }
    return notice;
}

// The burst ended with a validated relock: once its tail is in (or the host's wait for
// it is over), the whole burst is decoded against the gaps, or, on the 75 bps route,
// probed once more.
void CaptureRoutes::arm_validation(const RouteContext& context, std::uint64_t repair_end_sample) noexcept
{
    mValidationRequested = true;
    mValidationPending = true;
    mValidationEndSample = repair_end_sample;
    raise(mSeventyFiveActive ? AudioRequestKind::gap_probe_75 : AudioRequestKind::gap_repair, window_start(context), repair_end_sample, tail_wait_samples, false, false);
}

void CaptureRoutes::tick(const RouteContext& context, std::uint64_t capture_written) noexcept
{
    tick_seventy_five_probe(context, capture_written);
    tick_whole_block_probe(context, capture_written);
}

// The 75 bps route probes the retained audio every two seconds of capture from the
// relock on, while the burst runs; the final probe comes at its end.
void CaptureRoutes::tick_seventy_five_probe(const RouteContext& context, std::uint64_t capture_written) noexcept
{
    if (mSeventyFiveActive && mValidationRequested && !mValidationPending && !context.ended && capture_written >= mSeventyFiveProbeSample + seventy_five_probe_cadence_samples)
    {
        mSeventyFiveProbeSample = capture_written;
        raise(AudioRequestKind::gap_probe_75, window_start(context), capture_written, std::nullopt, true, false);
    }
}

// The 4800 bps EOM probe while the burst is open and no gap awaits its relock; the
// cadence stamp advances before the probe, whatever its outcome.
void CaptureRoutes::tick_whole_block_probe(const RouteContext& context, std::uint64_t capture_written) noexcept
{
    if (!mWholeBlockActive || context.ended || mWholeBlockPending || mWholeBlockProbeEmitted || context.capture_gap_pending)
    {
        return;
    }
    const auto span = capture_written - context.begin_sample;
    const auto interval = std::max(whole_block_probe_minimum_span_samples, span / whole_block_probe_span_divisor);
    if (span >= whole_block_probe_minimum_span_samples && capture_written >= mWholeBlockProbeSample + interval)
    {
        mWholeBlockProbeSample = capture_written;
        raise(AudioRequestKind::whole_block_probe, window_start(context), capture_written, std::nullopt, true, false);
    }
}

// ----------------------------------------------------------------------------- the audio request

void CaptureRoutes::raise(AudioRequestKind kind, std::uint64_t first_sample, std::uint64_t last_sample, std::optional<std::uint64_t> wait_samples, bool open_ended, bool immediate) noexcept
{
    // One request at a time: the routes are exclusive per burst (a gap ends the
    // selection, the probes gate on no decode pending, the watch ends before it hands
    // the burst to the repair), so a new request never finds one outstanding.
    mPending = PendingRequest{kind, next_sequence(), first_sample, last_sample, wait_samples, open_ended, immediate};
}

std::optional<AudioRequest> CaptureRoutes::audio_request() const noexcept
{
    if (!mPending)
    {
        return std::nullopt;
    }
    AudioRequest request{};
    request.kind = mPending->kind;
    request.sequence = mPending->sequence;
    request.first_sample = mPending->first_sample;
    request.last_sample = mPending->last_sample;
    request.wait_samples = mPending->wait_samples;
    request.open_ended = mPending->open_ended;
    request.immediate = mPending->immediate;
    request.ready = true;
    return request;
}

RouteReport CaptureRoutes::complete_audio(const RouteContext& context, const AudioRequest& request, std::vector<float>& audio, const CaptureWindow& window)
{
    RouteReport report{};
    if (!mPending || mPending->sequence != request.sequence)
    {
        return report; // a request the class no longer holds (the burst was reset)
    }
    const bool final_attempt = !mPending->open_ended;
    mPending.reset();
    switch (request.kind)
    {
    case AudioRequestKind::whole_block_end:
        complete_whole_block_end(context, audio, window, report);
        break;
    case AudioRequestKind::whole_block_probe:
        complete_whole_block_probe(context, audio, window, report);
        break;
    case AudioRequestKind::gap_repair:
        complete_gap_repair(context, audio, window, report);
        break;
    case AudioRequestKind::gap_probe_75:
        complete_gap_probe_75(context, final_attempt, audio, window, report);
        break;
    case AudioRequestKind::end_watch_line:
        complete_end_watch_line(context, audio, window);
        break;
    case AudioRequestKind::end_watch_burst:
        complete_end_watch_burst(audio, window, report);
        break;
    case AudioRequestKind::end_watch_window:
        complete_end_watch_window(context, audio, window, report);
        break;
    case AudioRequestKind::selection:
    case AudioRequestKind::second_pass:
    case AudioRequestKind::second_pass_watch:
        break; // the schedule's
    }
    return report;
}

// ----------------------------------------------------------------------------- the whole-block route

// The relocked gaps' corrections, applied to the copied audio before it is decoded: a
// gap the receiver read as missing half symbols gets that many frames of silence at
// its position, a negative step loses them. False when a gap is unresolved or lies
// outside the copy.
bool CaptureRoutes::apply_gap_corrections(std::vector<float>& audio, std::uint64_t first_sample) const
{
    std::int64_t prior_correction{};
    for (const auto& gap : mGaps)
    {
        if (!gap.resolved || gap.sample < first_sample)
        {
            return false;
        }
        const auto position = narrow<std::int64_t>(gap.sample - first_sample) + prior_correction;
        const auto correction = widen<std::int64_t>(gap.missing_half_symbols) * frames_per_half_symbol;
        if (position < 0 || to_unsigned(position) > audio.size() || (correction < 0 && to_unsigned(-correction) > audio.size() - to_subscript(position)))
        {
            return false;
        }
        if (correction > 0)
        {
            audio.insert(advance_by(audio.begin(), to_subscript(position)), to_subscript(correction), 0.0F);
        }
        else if (correction < 0)
        {
            audio.erase(advance_by(audio.begin(), to_subscript(position)), advance_by(audio.begin(), to_subscript(position - correction)));
        }
        prior_correction += correction;
    }
    return true;
}

void CaptureRoutes::complete_whole_block_end(const RouteContext& context, std::vector<float>& audio, const CaptureWindow& window, RouteReport& report)
{
    mWholeBlockPending = false;
    mWholeBlockActive = false;
    auto& outcome = report.whole_block;
    outcome.window_first = window.first_sample;
    outcome.window_last = window.last_sample;
    outcome.truncated = window.truncated;
    outcome.dropped = window.dropped;
    if (audio.empty())
    {
        add_line(report, RouteLine::whole_block_audio_unavailable);
        report.actions.hold = HoldAction::lift_now;
        return;
    }
    if (!apply_gap_corrections(audio, window.first_sample))
    {
        add_line(report, RouteLine::whole_block_repair_unavailable);
        report.actions.hold = HoldAction::lift_now;
        return;
    }
    const auto result = decode_serial_burst(std::span<const float>{audio}, capture_decode_options(mWholeBurst, false));
    outcome.samples = audio.size();
    if (!result)
    {
        outcome.error_message = result.error().message;
        add_line(report, RouteLine::whole_block_decode_failed);
        report.actions.hold = HoldAction::lift_now;
        return;
    }
    const auto& decoded = result.value();
    static_cast<void>(mSink.octets(context.burst, decoded.payload));
    report.actions.hold = HoldAction::lift_after_drain; // once the host has drained these octets
    fill_whole_block_outcome(outcome, decoded);
    add_line(report, RouteLine::whole_block_delivered);
}

// A probe that finds the EOM delivers the message now and ends the burst: the receiver's
// release then carries only the NO DCD, held until these octets drain. Anything less is
// silent: the probe runs again at the next slot.
void CaptureRoutes::complete_whole_block_probe(const RouteContext& context, std::vector<float>& audio, const CaptureWindow& window, RouteReport& report)
{
    if (audio.empty() || !apply_gap_corrections(audio, window.first_sample))
    {
        return;
    }
    const auto result = decode_serial_burst(std::span<const float>{audio}, capture_decode_options(mWholeBurst, false));
    if (!result || !result.value().eom_found)
    {
        return;
    }
    const auto& decoded = result.value();
    static_cast<void>(mSink.octets(context.burst, decoded.payload));
    mWholeBlockProbeEmitted = true;
    report.actions.hold = HoldAction::lift_after_drain;
    report.actions.request_release = true;
    auto& outcome = report.whole_block;
    outcome.window_first = window.first_sample;
    outcome.window_last = window.last_sample;
    outcome.truncated = window.truncated;
    outcome.dropped = window.dropped;
    outcome.samples = audio.size();
    fill_whole_block_outcome(outcome, decoded);
    add_line(report, RouteLine::whole_block_probe_delivered);
}

// ----------------------------------------------------------------------------- the coded gap repair

// The whole burst against its gaps. The uncoded 4800 bps mode never reaches it: its
// relock is never validated and its release never watched, since its route is the
// whole-block decode with the relocked corrections applied to the copy.
void CaptureRoutes::complete_gap_repair(const RouteContext& context, std::span<const float> audio, const CaptureWindow& window, RouteReport& report)
{
    mValidationPending = false;
    auto& outcome = report.gap;
    outcome.gaps = mGaps.size();
    outcome.all_resolved = std::ranges::all_of(mGaps, [](const CaptureGap& gap) { return gap.resolved; });
    outcome.tap_eom = context.end.eom_found;
    outcome.truncated = window.truncated;
    outcome.dropped = window.dropped;
    outcome.samples = audio.size();
    outcome.window_first = window.first_sample;
    outcome.window_last = window.last_sample;
    outcome.prefix = context.emitted_payload.size();
    if (!repair_qualifies())
    {
        add_line(report, RouteLine::gap_skipped);
        give_up_repair(report);
        return;
    }
    if (!repair_window_usable(audio, window))
    {
        add_line(report, RouteLine::gap_capture_unavailable);
        give_up_repair(report);
        return;
    }
    if (mGaps.size() > 1U)
    {
        repair_several_gaps(context, audio, window, report);
    }
    else
    {
        repair_single_gap(context, audio, window, report);
    }
}

// Every gap relocked, or the one gap of a no-relock burst; at most the checked
// count of them.
bool CaptureRoutes::repair_qualifies() const noexcept
{
    const bool single_without_relock = mGaps.size() == 1U && !mGaps.front().resolved;
    const bool any_unresolved = std::ranges::any_of(mGaps, [](const CaptureGap& gap) { return !gap.resolved; });
    return !mGaps.empty() && mGaps.size() <= maximum_recorded_gaps && (single_without_relock || !any_unresolved);
}

bool CaptureRoutes::repair_window_usable(std::span<const float> audio, const CaptureWindow& window) const noexcept
{
    const bool gap_outside = std::ranges::any_of(mGaps, [&](const CaptureGap& gap) { return gap.sample < window.first_sample || gap.sample > window.last_sample; });
    return !window.truncated && !window.dropped && !audio.empty() && !gap_outside;
}

// Each gap's candidate sizes and its cut in the copy, for the core's search over their
// combinations; empty when a gap has no candidate at all.
std::span<const SerialGapCandidateSet> CaptureRoutes::candidate_sets(std::uint64_t window_first)
{
    const bool narrow_search = mGaps.size() > narrow_search_above_gaps;
    for (std::size_t index = 0U; index < mGaps.size(); ++index)
    {
        const auto& item = at(mGaps, to_offset(index));
        auto& sizes = at(mSizeStorage, to_offset(index));
        sizes = gap_sizes_among_several(item.evidence(), narrow_search);
        if (sizes.empty())
        {
            return {};
        }
        at(mSets, to_offset(index)) = SerialGapCandidateSet{narrow<std::size_t>(item.sample - window_first), sizes.sizes()};
    }
    return std::span<const SerialGapCandidateSet>{mSets}.first(mGaps.size());
}

void CaptureRoutes::repair_several_gaps(const RouteContext& context, std::span<const float> audio, const CaptureWindow& window, RouteReport& report)
{
    const auto candidates = candidate_sets(window.first_sample);
    if (candidates.empty())
    {
        give_up_repair(report);
        return;
    }
    const auto result = decode_serial_burst_gap_candidate_sets_staged(audio, candidates, capture_decode_options(mWholeBurst, true));
    fill_several_result(report.gap, result);
    if (!repair_accepted(result, context.emitted_payload))
    {
        add_line(report, RouteLine::gap_several_rejected);
        give_up_repair(report);
        return;
    }
    deliver_repair(context, result.value().decode.payload, result.value().inserted_samples, report);
    add_line(report, RouteLine::gap_several_delivered);
}

// Without a relock there is no probe-inferred size, so a spread over the sizes a
// fill may take stands in for it (gap_sizes.hpp). The host's estimates seed a bounded
// search for the gap's size: the whole-burst decoder accepts a size within about
// a hundred samples of the truth, and the estimates disagreed by a factor of sixteen
// on the first spontaneous stall caught on the bench.
void CaptureRoutes::repair_single_gap(const RouteContext& context, std::span<const float> audio, const CaptureWindow& window, RouteReport& report)
{
    const auto& gap = mGaps.front();
    const auto candidates = single_gap_sizes(gap.evidence());
    if (candidates.empty())
    {
        give_up_repair(report);
        return;
    }
    report.gap.candidate_count = candidates.sizes().size();
    const auto result = decode_serial_burst_gap_search(audio, narrow<std::size_t>(gap.sample - window.first_sample), candidates.sizes(), capture_decode_options(mWholeBurst, true));
    fill_single_result(report.gap, result);
    if (!repair_accepted(result, context.emitted_payload))
    {
        add_line(report, RouteLine::gap_single_rejected);
        give_up_repair(report);
        return;
    }
    const std::array fills{result.value().inserted_samples};
    deliver_repair(context, result.value().decode.payload, fills, report);
    add_line(report, RouteLine::gap_single_delivered);
}

// The decode agrees with the prefix at the DTE: the suffix goes out, the windows stop,
// the hold lifts once the host has drained it, and the receiver is asked to release.
void CaptureRoutes::deliver_repair(const RouteContext& context, std::span<const std::uint8_t> payload, std::span<const std::size_t> fills, RouteReport& report)
{
    static_cast<void>(mSink.octets(context.burst, payload.subspan(context.emitted_payload.size())));
    report.stopped = true;
    report.stop_reason = StopReason::repair_delivered;
    add_line(report, RouteLine::dual_counters);
    mValidationRequested = false;
    report.actions.hold = HoldAction::lift_after_drain;
    report.validated_fills = keep_fills(fills);
    report.actions.request_release = true;
}

// Nothing agreed: the speculative turbo suffix is withheld, the windows stop, the hold
// lifts after the drain.
void CaptureRoutes::give_up_repair(RouteReport& report) noexcept
{
    mValidationRequested = false;
    report.actions.failed_validation = true;
    report.stopped = true;
    report.stop_reason = StopReason::validation_gave_up;
    add_line(report, RouteLine::dual_counters);
    report.actions.hold = HoldAction::lift_after_drain;
    add_line(report, RouteLine::gap_inconclusive);
}

// ----------------------------------------------------------------------------- the 75 bps route

void CaptureRoutes::complete_gap_probe_75(const RouteContext& context, bool final_attempt, std::span<const float> audio, const CaptureWindow& window, RouteReport& report)
{
    auto& outcome = report.gap_75;
    outcome.final_attempt = final_attempt;
    outcome.gaps = mGaps.size();
    outcome.prefix = mSeventyFivePrefixOctets;
    if (!probe_75_qualifies())
    {
        fail_probe_75(final_attempt, report);
        return;
    }
    if (window.truncated || window.dropped)
    {
        finish_75_unrecovered(report); // whatever the attempt: the capture has lost the burst
        return;
    }
    if (!probe_75_window_usable(audio, window))
    {
        fail_probe_75(final_attempt, report);
        return;
    }
    if (mGaps.size() > 1U)
    {
        probe_75_several(context, final_attempt, audio, window, report);
    }
    else
    {
        probe_75_single(context, final_attempt, audio, window, report);
    }
}

// Every gap relocked, at most the checked count of them.
bool CaptureRoutes::probe_75_qualifies() const noexcept
{
    const bool any_unresolved = std::ranges::any_of(mGaps, [](const CaptureGap& gap) { return !gap.resolved; });
    return !mGaps.empty() && mGaps.size() <= maximum_recorded_gaps && !any_unresolved;
}

bool CaptureRoutes::probe_75_window_usable(std::span<const float> audio, const CaptureWindow& window) const noexcept
{
    const bool gap_outside = std::ranges::any_of(mGaps, [&](const CaptureGap& gap) { return gap.sample < window.first_sample || gap.sample >= window.last_sample; });
    return !audio.empty() && !gap_outside;
}

void CaptureRoutes::probe_75_several(const RouteContext& context, bool final_attempt, std::span<const float> audio, const CaptureWindow& window, RouteReport& report)
{
    const auto candidates = candidate_sets(window.first_sample);
    if (candidates.empty())
    {
        fail_probe_75(final_attempt, report);
        return;
    }
    const auto repaired = replay_serial_capture_gap_candidate_sets(audio, candidates);
    fill_75_several_result(report.gap_75, repaired);
    if (!replay_accepted(repaired, context.mode.interleave, mSeventyFivePrefixOctets))
    {
        add_line(report, RouteLine::gap_75_several_unresolved);
        fail_probe_75(final_attempt, report);
        return;
    }
    const auto& payload = repaired.value().replay.payload;
    if (!prefix_matches(payload))
    {
        fail_probe_75(final_attempt, report);
        return;
    }
    deliver_75(context, payload, repaired.value().inserted_samples, report);
    report.gap_75.bytes = payload.size();
    add_line(report, RouteLine::gap_75_several_delivered);
}

// One gap, every gap here relocked: the phase search over the estimate, the probe's
// size and its aliases, then the erasure-aware replay at the size it found, which
// keeps the 75 bps Walsh and FEC behavior the whole-burst scorer does not.
void CaptureRoutes::probe_75_single(const RouteContext& context, bool final_attempt, std::span<const float> audio, const CaptureWindow& window, RouteReport& report)
{
    const auto& gap = mGaps.front();
    const auto candidates = single_gap_sizes(gap.evidence());
    if (candidates.empty())
    {
        fail_probe_75(final_attempt, report);
        return;
    }
    const auto marker = narrow<std::size_t>(gap.sample - window.first_sample);
    const auto phase = decode_serial_burst_gap_search(audio, marker, candidates.sizes(), capture_decode_options(mWholeBurst, false));
    fill_75_phase_result(report.gap_75, phase);
    if (!phase || !phase.value().phase_resolved)
    {
        add_line(report, RouteLine::gap_75_phase_unresolved);
        fail_probe_75(final_attempt, report);
        return;
    }
    const auto replay = replay_serial_capture_gap(audio, marker, narrow<std::uint32_t>(phase.value().inserted_samples));
    if (!replay_accepted(replay, context.mode.interleave, mSeventyFivePrefixOctets))
    {
        fail_probe_75(final_attempt, report);
        return;
    }
    const auto& payload = replay.value().payload;
    if (!prefix_matches(payload))
    {
        add_line(report, RouteLine::gap_75_replay_conflicts);
        fail_probe_75(final_attempt, report);
        return;
    }
    const std::array fills{phase.value().inserted_samples};
    deliver_75(context, payload, fills, report);
    report.gap_75.fill = phase.value().inserted_samples;
    report.gap_75.bytes = payload.size();
    add_line(report, RouteLine::gap_75_single_delivered);
}

// The replay's first octets must fingerprint to what the adaptive stream delivered.
bool CaptureRoutes::prefix_matches(std::span<const std::uint8_t> payload) const noexcept
{
    return receive_prefix_fingerprint(payload.first(mSeventyFivePrefixOctets)) == mSeventyFivePrefixFingerprint;
}

void CaptureRoutes::deliver_75(const RouteContext& context, std::span<const std::uint8_t> payload, std::span<const std::size_t> fills, RouteReport& report)
{
    static_cast<void>(mSink.octets(context.burst, payload.subspan(mSeventyFivePrefixOctets)));
    report.validated_fills = keep_fills(fills);
    mValidationPending = false;
    mValidationRequested = false;
    mSeventyFiveActive = false;
    report.actions.hold = HoldAction::lift_after_drain;
    report.actions.request_release = true;
}

// An interim probe that found nothing tries again at the next slot; the final one gives
// the burst up.
void CaptureRoutes::fail_probe_75(bool final_attempt, RouteReport& report) noexcept
{
    if (final_attempt)
    {
        finish_75_unrecovered(report);
    }
}

void CaptureRoutes::finish_75_unrecovered(RouteReport& report) noexcept
{
    mValidationPending = false;
    mValidationRequested = false;
    mSeventyFiveActive = false;
    report.actions.failed_validation = true;
    report.actions.hold = HoldAction::lift_after_drain;
    add_line(report, RouteLine::gap_75_inconclusive);
    report.actions.request_release = true;
}

// ----------------------------------------------------------------------------- the no-relock watch

// A gap the receiver could not relock after ends the burst at the gap, seconds
// before the transmission does. Measure the line over up to a second before the
// preamble (at least a quarter second of it, else it is unknown) and the burst over up
// to two seconds before the gap, then watch the capture from the receiver's release for
// the transmission's end. The two measurements are immediate requests: the host copies
// them before its next event, as the worker copied them inside the end.
void CaptureRoutes::start_end_watch(const RouteContext& context) noexcept
{
    mAwaitingTransmissionEnd = true;
    mWatchPhase = WatchPhase::line;
    mLineEnergy = std::nullopt;
    mBurstEnergy = 0.0F;
    mEndWatchStart = context.end.capture_sample;
    mEndWatchSample = context.end.capture_sample;
    const auto preamble_start = window_start(context);
    const auto line_first = preamble_start > end_line_samples ? preamble_start - end_line_samples : 0U;
    raise(AudioRequestKind::end_watch_line, line_first, preamble_start, std::nullopt, false, true);
}

void CaptureRoutes::complete_end_watch_line(const RouteContext& context, std::span<const float> audio, const CaptureWindow& window) noexcept
{
    mLineEnergy = measured_energy(audio, window);
    raise_burst_measurement(context);
}

void CaptureRoutes::raise_burst_measurement(const RouteContext& context) noexcept
{
    mWatchPhase = WatchPhase::burst;
    const auto preamble_start = window_start(context);
    const auto gap_sample = mGaps.front().sample;
    const auto burst_first = gap_sample > preamble_start + end_burst_samples ? gap_sample - end_burst_samples : preamble_start;
    raise(AudioRequestKind::end_watch_burst, burst_first, gap_sample, std::nullopt, false, true);
}

void CaptureRoutes::complete_end_watch_burst(std::span<const float> audio, const CaptureWindow& window, RouteReport& report) noexcept
{
    mBurstEnergy = measured_energy(audio, window).value_or(0.0F);
    begin_watch_windows(report);
}

void CaptureRoutes::begin_watch_windows(RouteReport& report) noexcept
{
    mTransmissionEnd.emplace(mLineEnergy, mBurstEnergy, end_quiet_windows);
    mWatchPhase = WatchPhase::windows;
    auto& outcome = report.watch;
    outcome.line_known = mLineEnergy.has_value();
    outcome.line_energy = mLineEnergy.value_or(0.0F);
    outcome.burst_energy = mBurstEnergy;
    outcome.threshold = mTransmissionEnd->threshold();
    outcome.usable = mTransmissionEnd->usable();
    add_line(report, RouteLine::watch_started);
    raise(AudioRequestKind::end_watch_window, mEndWatchSample, mEndWatchSample + end_window_samples, std::nullopt, false, false);
}

// One quarter-second window of the watch, read once captured. A window the ring lost
// reads as quiet.
void CaptureRoutes::complete_end_watch_window(const RouteContext& context, std::span<const float> audio, const CaptureWindow& window, RouteReport& report) noexcept
{
    const auto energy = window.truncated ? 0.0F : band_energy(audio);
    const bool ended = mTransmissionEnd && mTransmissionEnd->usable() && mTransmissionEnd->observe(energy);
    mEndWatchSample += end_window_samples;
    if (ended)
    {
        // The quiet run's first window is where the band energy fell, and a fade at the
        // burst's end can bring that a second or more before the signal stopped
        // (measured: up to 1.8 s early on 600L at 7 dB over 1 ms / 0.5 Hz). The run's end
        // is already captured, two seconds on, so the repair takes the capture to it and
        // half a second beyond: the burst's EOM is inside either way, and the decoder
        // stops at it.
        begin_gap_repair(context, mEndWatchSample - end_quiet_windows * end_window_samples, mEndWatchSample + end_repair_margin_samples, report);
    }
    else if (mEndWatchSample - mEndWatchStart >= end_watch_limit_samples)
    {
        report.watch.limit_samples = end_watch_limit_samples;
        add_line(report, RouteLine::watch_limit);
        begin_gap_repair(context, mEndWatchSample, mEndWatchSample, report);
    }
    else
    {
        raise(AudioRequestKind::end_watch_window, mEndWatchSample, mEndWatchSample + end_window_samples, std::nullopt, false, false);
    }
}

// The watch is over: the transmission ended at ended_at (or the bound was reached).
// Hand the burst to the gap repair, its capture running to repair_to and the tail.
void CaptureRoutes::begin_gap_repair(const RouteContext& context, std::uint64_t ended_at, std::uint64_t repair_to, RouteReport& report) noexcept
{
    report.watch.ended_after_samples = samples_after(ended_at, mEndWatchStart);
    report.watch.repair_to_samples = samples_after(repair_to, mEndWatchStart);
    add_line(report, RouteLine::repair_begins);
    mAwaitingTransmissionEnd = false;
    mWatchPhase = WatchPhase::none;
    mTransmissionEnd.reset();
    arm_validation(context, repair_to + SerialBurstAudioCapture::tail_samples());
}

// ----------------------------------------------------------------------------- what the schedule reads

std::span<const std::size_t> CaptureRoutes::keep_fills(std::span<const std::size_t> fills) noexcept
{
    mFillCount = std::min(fills.size(), mFills.size());
    std::ranges::copy(fills.first(mFillCount), mFills.begin());
    return std::span<const std::size_t>{mFills}.first(mFillCount);
}

bool CaptureRoutes::owes_more() const noexcept
{
    return mValidationRequested || mValidationPending || mAwaitingTransmissionEnd || mWholeBlockPending || (mWholeBlockActive && !mWholeBlockProbeEmitted);
}

bool CaptureRoutes::damaged() const noexcept
{
    return mValidationRequested || mValidationPending || !mGaps.empty();
}

void CaptureRoutes::reset() noexcept
{
    mPending.reset();
    mGaps.clear();
    mGapAwaitingRelock = false;
    mWholeBlockActive = false;
    mWholeBlockPending = false;
    mWholeBlockProbeEmitted = false;
    mWholeBlockEndSample = 0U;
    mWholeBlockProbeSample = 0U;
    mValidationRequested = false;
    mValidationPending = false;
    mValidationEndSample = 0U;
    mSeventyFiveActive = false;
    mSeventyFivePrefixOctets = 0U;
    mSeventyFivePrefixFingerprint = receive_prefix_fingerprint_seed;
    mSeventyFiveProbeSample = 0U;
    mAwaitingTransmissionEnd = false;
    mWatchPhase = WatchPhase::none;
    mLineEnergy = std::nullopt;
    mBurstEnergy = 0.0F;
    mEndWatchStart = 0U;
    mEndWatchSample = 0U;
    mTransmissionEnd.reset();
    mFillCount = 0U;
}

} // namespace modem::m110a

#endif // M110_BODY_RECEIVER_CIR_ENGINE
