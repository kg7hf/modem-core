// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

#include "modem/common/convert.hpp"
#include "modem/common/fec/convolutional_k7.hpp"
#include "modem/common/status.hpp"
#include "modem/common/types.hpp"
#include "modem/common/waveform/waveform.hpp"
#include "modem/m110a/body_audio_stream_frontend.hpp"
#include "modem/m110a/body_waveform.hpp"
#include "modem/m110a/probe_health_window.hpp"
#include "modem/m110a/probe_relock.hpp"
#include "modem/m110a/receiver.hpp"
#include "modem/m110a/scrambler.hpp"
#include "modem/m110a/synchronization.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

// =============================================================================
// body_receive_stream.hpp - BodyReceiveStream: the streaming receiver (app API)
// =============================================================================
// The live receiver the application integrates: feed it 48 kHz audio blocks, it
// emits decoded payload as events BLOCK BY BLOCK through a sink. State machine
// search->acquire->preamble->body->tail; chunk-invariant; allocation-free. This is
// the RX-to-GUI surface.
// Teaching walkthrough: modem/m110a/receiver-orchestration-explainer.md
// PC host side (the decode behind the burst tap):
//   modem/m110a/streaming-decoder-and-completion-explainer.md
// =============================================================================

namespace modem::m110a
{

using ::modem::common::BitSpan;
using ::modem::common::InterleaverSpec;
using ::modem::common::IQSample;
using ::modem::common::MutableBitSpan;
using ::modem::common::MutableIQSampleSpan;
using ::modem::common::SampleSpan;
using ::modem::common::Status;
using ::modem::common::StreamingViterbiK7;

enum class BodyReceiveState : std::uint8_t
{
    search,
    acquire,
    preamble,
    body,
    tail,
};

enum class BodyReceiveFault : std::uint8_t
{
    none,
    data_overflow,
    missing_eom,
    loss_of_lock,
    maximum_duration,
    stream_discontinuity,
    training_failure,
    internal_error,
    // Release-on-new-preamble: this burst was released to hand off to a newly detected preamble
    // (see BodyReceiveStreamConfig::release_on_new_preamble). Appended last so
    // the existing enumerator values are unchanged.
    new_preamble,
    // Configured character-equivalent DCD hold budget elapsed without EOM.
    dcd_hold_timeout,
};

enum class BodyReceiveEventType : std::uint8_t
{
    dcd_asserted,
    decoded_data,
    dcd_released,
    fault,
    diagnostic,
};

struct BodyReceiveEvent
{
    static constexpr std::size_t payload_capacity = 64U;

    BodyReceiveEventType type{};
    BodyMode mode{};
    BodyReceiveFault fault{BodyReceiveFault::none};
    std::size_t size{};
    std::array<std::uint8_t, payload_capacity> payload{};
};

// Synchronous, bounded event consumer. Copy each accepted event before
// returning success; do not block or call a transport here. Data rejection
// causes overflow. A rejected terminal dcd_released is retained in tail and
// retried, so successful processing/abort status alone does not prove release.
// Fault and diagnostic events can be best effort. See docs/m110a/receive-api.md.
class BodyReceiveEventSink
{
public:
    [[nodiscard]] virtual Status on_event(const BodyReceiveEvent& event) noexcept = 0;

protected:
    BodyReceiveEventSink() = default;
    BodyReceiveEventSink(const BodyReceiveEventSink&) = default;
    BodyReceiveEventSink& operator=(const BodyReceiveEventSink&) = default;
    BodyReceiveEventSink(BodyReceiveEventSink&&) = default;
    BodyReceiveEventSink& operator=(BodyReceiveEventSink&&) = default;
    ~BodyReceiveEventSink() = default;
};

// Burst tap for a host-side whole-burst engine (the PC profile). The sealed
// turbo engine (modem/m110a/turbo_equalizer.hpp) is
// transmission-scope: it needs the preamble channel seed, the trained
// geometry, the preamble tail, the block plan and a frozen linear T/2 copy
// of the WHOLE burst, and it costs seconds of host time - none of which can
// live inside this streaming receiver, whose object sits in the embedded
// engine union with a 4096-symbol ring and a 4 ms callback. The tap is the
// receiver's only concession to that engine: a typed interface, in the
// BodyReceiveEventSink idiom, called synchronously from the audio context
// at the four moments a host needs to (1) retain every T/2
// symbol as it is produced, (2) learn the burst's parameters and seed once
// the preamble training is final and before any body symbol is equalized,
// (3) schedule an incremental (memoized iteration-1) pass per completed
// block and (4) run the final passes once the stream stops processing the
// burst. The receiver keeps decoding through its adaptive walk exactly as
// before - the tap observes, it never steers - so the embedded decode and
// the vector-qualification goldens are unchanged whether or not a tap is
// installed, and an uninstalled tap costs one null test per symbol. It adds
// no buffers and no per-burst state to the stream: every artefact the
// engine needs (the T/2 retention buffer, the seed copy, the workspace) is
// owned by the host object that implements the tap.
// -----------------------------------------------------------------------------
// BodyReceiveTimingAlignment::half_index  (the T/2 seam an early-half acquisition leaves)
// -----------------------------------------------------------------------------
// 50K view: When a burst is acquired on the early half of the stored T/2 pairs, the front
//   end moves back half a symbol at commit (BodyReceiveStream::select_candidate_half), so
//   the pairs it produced before the move are one T/2 sample out of step with the pairs
//   after it. Raw tap pairs remain in output-tick order. half_index maps a logical half
//   index, the one a reader computes as if the whole burst had been sampled on the
//   winning phase, to the raw index where that sample is stored: an early-half
//   acquisition reads retained pairs one half sample earlier until the front end's
//   backward T/2 move.
// Detailed view: With early_before_seam set, an index before seam_symbol's pair
//   (index / 2 < seam_symbol) maps to index - 1, except index 0, which has no earlier
//   sample; every other index is unchanged. Before the seam the logical on-time sample
//   2k + 1 is thus the raw early sample 2k, and the logical early sample 2k the previous
//   symbol's raw on-time sample 2k - 1. After the move the front end's first early sample
//   falls at the instant of the last raw on-time sample before the seam, so that
//   duplicated raw point (2 * seam_symbol - 1) is skipped; subsequent pairs are
//   unchanged. The stream reads its own ring through it (half_symbol_at), and the burst
//   context carries it to a host, which applies it to its tapped history.
// 5th-grade view: The recorder was nudged half a beat earlier partway through. To play
//   the old part in step with the new, read each old snapshot one place earlier, and
//   skip the one snapshot that was recorded twice at the nudge.
// -----------------------------------------------------------------------------
struct BodyReceiveTimingAlignment
{
    std::uint64_t seam_symbol{};
    bool early_before_seam{};

    [[nodiscard]] std::uint64_t half_index(std::uint64_t logical_half_index) const noexcept
    {
        return early_before_seam && logical_half_index / 2U < seam_symbol && logical_half_index != 0U ? logical_half_index - 1U : logical_half_index;
    }
};

struct BodyReceiveBurstContext
{
    BodyMode mode{};
    BodyBlockPlan plan{};
    // Absolute index of the first body symbol in the on_symbol index space,
    // so a host that appended every tapped symbol to a linear buffer finds
    // body symbol k's cursor (on-time) sample at 2 * (first_body_symbol + k)
    // + 1 and its early sample one before it - TurboEqualizer::run's T/2
    // convention, and the receiver's own ring layout (ring[2k] = early,
    // ring[2k + 1] = on-time).
    std::uint64_t first_body_symbol{};
    // Apply to the absolute half indices above before reading retained on_symbol
    // pairs. Before the seam the offset is -1 for an early win, otherwise zero.
    BodyReceiveTimingAlignment timing_alignment{};
    // Body blocks the receiver will equalize at most for this burst (the
    // maximum_payload_octets cap); sizes a host workspace.
    std::size_t block_limit{};
    // Optional mode-derived DCD hold deadline in complete body blocks (0=off).
    std::size_t dcd_hold_block_limit{};
    // The trained equalizer geometry, after a long-delay retrain if one
    // happened: the engine's LMMSE window and CIR support follow it.
    std::size_t feedforward_taps{};
    std::size_t cursor{};
    // The training's own decisions, for a host that
    // prints the batch reference's diagnostics: the preamble-wide training
    // frequency the winner selected (Hz) and the delay-spread estimate that
    // chose the geometry (symbols; estimated is false when the estimator
    // returned no value and the default geometry stood).
    float training_frequency_hz{};
    std::size_t delay_spread_symbols{};
    bool delay_spread_estimated{};
    // The total input gain in force for this burst (input_normalization.hpp):
    // the seed below and the tapped symbols from the last on_input_gain's first
    // index on are in that scaled domain.
    float input_gain{1.0F};
    // How far the stream ran past the burst's begin before it reported it: the samples, and
    // the symbols it tapped in them, from the end of the stride a training with no budget
    // finishes in (the training's first stride, or its second after a long-delay retrain) to
    // the end of the stride this one finished in. Both are 0 with no cycle counter or no
    // preamble_callback_budget_cycles. With a budget the training yields and finishes as
    // many strides later as the processor's load makes it, with the same decode. The host
    // stamps the begin with its capture position as before; the streaming decoder takes the
    // lag off (snapshot_burst carries it), so the burst's begin, its windows and its preamble
    // anchor are those of a host with no budget, at any load.
    std::uint64_t begin_lag_samples{};
    std::uint64_t begin_lag_symbols{};
    // The last (at most 64) expected training tribits, newest last - the
    // transmitted symbols immediately before the body, which the engine's
    // first windows reach back into and cancel as known. A view into the
    // receiver's training workspace, valid only for the duration of the
    // on_burst_begin call: copy it.
    BitSpan preamble_tail{};
#if M110_BODY_RECEIVER_CIR_ENGINE
    // A copy of the receiver's preamble channel seed at this moment
    // (BodyAdaptiveReceiver::cir_channel_seed); seeded only when
    // BodyReceiveStreamConfig::seed_channel_estimate is set.
    BodyAdaptiveReceiver::CirChannelSeed seed{};
#endif
};

// How a burst ended, for a host engine that decodes the burst's blocks itself
//. Besides the reason and the blocks completed it says
// where the message ends as far as the receiver can tell: with the EOM found, the
// payload bits before it; without it, on a loss of lock, the blocks before the one in
// which the run of bad frames that lost the lock began. A host engine that reads the
// EOM itself keeps its own reading; one that does not delivers nothing past these.
struct BodyReceiveBurstEnd
{
    BodyReceiveFault reason{};
    bool eom_found{};
    std::size_t blocks_completed{};
    // With eom_found: the decoded payload bits before the EOM. 0 otherwise.
    std::size_t message_bits{};
    // The blocks the receiver held lock through: blocks_completed, except on a loss of
    // lock without the EOM, where it stops at the block the lost lock began in.
    std::size_t locked_blocks{};
};

// The hooks are optional observers: each defaults to doing nothing, so a
// host overrides only the moments it needs. A typed interface rather than
// function pointers plus a void* context, so the host engine is never
// recovered by a cast; void* belongs only at the C ABI (modem/api).
// Installing a tap (set_burst_tap) dispatches all hooks: a hook the host
// leaves at its empty default is still called, so on_symbol costs one
// virtual call per symbol on the audio thread. A host that has no use for that
// per-symbol call should not install a tap.
class BodyReceiveBurstTap
{
public:
    // Every symbol the front end produces, in stream order, from
    // append_symbol: symbol_index is the absolute stream position (the
    // receiver's own ring index), early/on_time its two T/2 samples.
    virtual void on_symbol(std::uint64_t /*symbol_index*/, IQSample /*early*/, IQSample /*on_time*/) noexcept {}
    // Once per burst, when training begins (input_normalization.hpp): the
    // receiver has multiplied its ring by factor from first_symbol_index on,
    // and every later on_symbol arrives with that factor applied on top of
    // whatever gain was already in force. A host that retained the tapped
    // stream multiplies its samples at indices >= first_symbol_index by factor,
    // in order with the symbols, so its copy stays in the same domain as the
    // seed in on_burst_begin. The factor is relative (cumulative across
    // bursts); the burst context carries the total input_gain.
    virtual void on_input_gain(std::uint64_t /*first_symbol_index*/, float /*factor*/) noexcept {}
    // Once per burst, when the preamble training has produced the final plan
    // and geometry and before any body symbol is equalized.
    virtual void on_burst_begin(const BodyReceiveBurstContext& /*burst*/) noexcept {}
    // Every interleaver block whose frames have all been equalized, in
    // order: block_index is zero-based, so block_index + 1 blocks are
    // complete.
    virtual void on_block_complete(std::size_t /*block_index*/) noexcept {}
    // A capture interruption begins at this received-symbol position. The
    // verified half-symbol shift is reported later, before resumed blocks.
    virtual void on_capture_gap(std::uint64_t /*symbol_index*/, std::uint32_t /*estimated_missing_frames*/) noexcept {}
    virtual void on_capture_relock(std::uint64_t /*symbol_index*/, int /*missing_half_symbols*/) noexcept {}
    // Once per burst, at the moment the receiver stops equalizing body
    // symbols: the release reason (none = the DFE found the EOM), whether
    // it had found the EOM by then, and how many blocks completed. Fires
    // from the one release path whatever ended the burst (EOM, loss of
    // lock, the duration/octet caps, an overflow, transmit arbitration, a
    // capture discontinuity, a rejected DCD event), before the receiver's
    // own decoded_data/dcd_released events for the burst are finished. A
    // loss-of-lock or duration release may still find the EOM in the bank
    // that drains afterwards; that upgrade reaches the dcd_released event,
    // not the tap - a host engine's own EOM search over the completed
    // blocks is authoritative.
    virtual void on_burst_end(BodyReceiveFault /*reason*/, bool /*eom_found*/, std::size_t /*blocks_completed*/) noexcept {}
    // The same moment with where the message ends (BodyReceiveBurstEnd). The
    // receiver calls this one; by default it passes on to on_burst_end, so a host that
    // overrides only on_burst_end still hears every end.
    virtual void on_burst_ended(const BodyReceiveBurstEnd& end) noexcept { on_burst_end(end.reason, end.eom_found, end.blocks_completed); }

protected:
    BodyReceiveBurstTap() = default;
    BodyReceiveBurstTap(const BodyReceiveBurstTap&) = default;
    BodyReceiveBurstTap& operator=(const BodyReceiveBurstTap&) = default;
    BodyReceiveBurstTap(BodyReceiveBurstTap&&) = default;
    BodyReceiveBurstTap& operator=(BodyReceiveBurstTap&&) = default;
    ~BodyReceiveBurstTap() = default;
};

struct BodyReceiveCounters
{
    std::uint32_t candidates_rejected{};
    std::uint32_t unsupported_designators{};
    std::uint32_t training_failures{};
    std::uint32_t bursts_completed{};
    std::uint32_t data_overflows{};
    std::uint32_t missing_eom{};
    std::uint32_t loss_of_lock{};
    std::uint32_t maximum_duration_exceeded{};
    std::uint32_t stream_discontinuities{};
    std::uint32_t capture_gaps{};
    std::uint32_t capture_relocks{};
    std::int32_t last_capture_relock_half_symbols{};
    std::uint32_t capture_relock_failures{};
    std::uint32_t capture_messages_completed{};
    std::uint32_t capture_messages_incomplete{};
    // Diagnostic: the longest run of consecutive above-threshold probe frames
    // seen in a burst (whether or not it reached loss_of_lock_frames). Used to
    // calibrate loss_of_lock_frames against real fade durations - it must sit
    // above the worst fade run so the receiver rides through fades.
    std::size_t maximum_consecutive_bad_frames{};
    // Diagnostic: bursts released by release-on-new-preamble to hand off to
    // a newly detected preamble (see BodyReceiveStreamConfig::release_on_new_preamble).
    std::uint32_t new_preamble_releases{};
    std::uint32_t dcd_hold_timeouts{};
    // Releases after sustained absence of expected probe structure, including
    // runs interrupted by isolated apparently-good frames.
    std::uint32_t probe_health_releases{};
    // calibration: the 75 bps groups observed, how many were judged bad, and the
    // distribution of the two group figures (BodyReceiveStreamConfig::loss_of_lock_group_*):
    // group_error in bins of 0.125 (the last bin holds 1.875 and above) and group_margin in
    // bins of 1/16 over [0, 1) (clamped). A tool reads them to set the thresholds.
    static constexpr std::size_t group_quality_bins = 16U;
    std::uint32_t groups_observed{};
    std::uint32_t bad_groups{};
    std::array<std::uint32_t, group_quality_bins> group_error_bins{};
    std::array<std::uint32_t, group_quality_bins> group_margin_bins{};
    // Body starts advanced by one preamble segment before the commit, because the
    // acquisition prefix still correlated at the claimed start: the countdown had been read
    // low (a single-segment commit at 75 bps).
    std::uint32_t body_start_advances{};
    // Diagnostic: the input normalisation gain of the most recent burst
    // (input_normalization.hpp); 1.0 before any burst.
    float last_input_gain{1.0F};
};

using BodyReceiveCycleCounter = std::uint32_t (*)() noexcept;

enum class BodyReceiveCycleStage : std::uint8_t
{
    frontend,
    acquisition,
    preamble,
    body,
    fec,
    release,
    count,
};

struct BodyReceiveCycleSample
{
    std::uint32_t total_cycles{};
    std::array<std::uint32_t, ::modem::common::enum_index(BodyReceiveCycleStage::count)> stage_cycles{};
};

struct BodyReceiveStreamConfig
{
    // Acquisition thresholds follow the host reference receiver's operating
    // point (tools/modem/rx_decode.cpp), not the conservative library defaults.
    float minimum_correlation{0.35F};
    float maximum_frequency_offset_hz{120.0F};
    std::size_t maximum_payload_octets{4096U};
    // Optional DCD hold budget expressed as eight-bit character equivalents.
    // The detected mode converts this to whole body blocks, including EOM and
    // flush allowance. Zero disables it; this is independent of the payload cap.
    std::size_t dcd_hold_equivalent_octets{};

    // Type-2 symbol-timing tracker (flag-gated, default OFF). Adds a rate integrator to
    // the Gardner loop so a constant sample-clock (ppm) offset is tracked with zero
    // steady-state timing error, extending clock tolerance from ~+/-500 ppm to >=+/-1000
    // ppm. OFF leaves the recovered symbol stream byte-for-byte unchanged. ON, the rate
    // integrator learns the clock at timing_track_integral_gain from the first preamble
    // candidate and is judged on the MEAN of its rate since timing_track_mean_from_symbols,
    // on a ramp from timing_track_early_judge_symbols to timing_track_learning_symbols
    // every timing_track_judge_interval_symbols: retired (held at zero, the OFF loop) when
    // |mean| is below a threshold rising from timing_track_early_retire_rate to
    // timing_track_retire_rate, otherwise kept to the end of the burst after the last
    // judgement (the judgements also wait for the body). In search
    // it is held at zero and the loop is the OFF loop, so idle line time cannot wind it up.
    // See BodyAudioStreamFrontend::configure_timing_tracker and TimingRateMode.
    bool timing_track_enabled{false};
    // Timing-error detector for the front end's timing loop (default early_late, the shipped
    // loop; gardner is the alternative). Same normalization, gain and step limit either way.
    // See BodyAudioStreamFrontend::configure_timing_detector.
    TimingDetector timing_detector{TimingDetector::early_late};
    // Receive matched-filter rolloff (default 0.35 = the shipped filter; 0.25 is the
    // alternative). The filter keeps its 161 taps. See BodyAudioStreamFrontend::initialize.
    float matched_filter_rolloff{BodyAudioStreamFrontend::matched_filter_rolloff};
    float timing_track_integral_gain{BodyAudioStreamFrontend::default_timing_integral_gain};
    // The integrator's bound, samples per symbol beyond 20 (100 ppm is 0.002): the loop's
    // step budget by default (0.20, 10,000 ppm), so the product is unchanged. The tools set
    // it to ask what a tighter cap costs a real clock and saves on a fading live burst (on
    // a recorded live burst over equal-power NVIS multipath the tracker walked to -0.025).
    float timing_track_rate_bound{BodyAudioStreamFrontend::default_maximum_timing_step};
    // The rate the integrator holds at and tracks from, with the bound around it: zero by
    // default (the product). An input's known clock (pass 2's estimate, a property of the
    // capture device) makes held follow that clock instead of drifting against it. A
    // tools option: the product leaves it at zero, and the two-lane receiver's second lane
    // runs with the tracker off instead (streaming_burst_decoder.hpp).
    float timing_track_rate_center{};
    // The judgements of the integrator's rate, in symbols after the first preamble
    // candidate (each also waits for the body boundary), and their thresholds in samples
    // per symbol beyond 20 (0.002 is 100 ppm). The rate is judged by its MEAN from
    // timing_track_mean_from_symbols on (5 s: the pull-in, which from the front-end bench
    // takes 2500-3300 symbols at 20 dB and 6100-14300 at 2 dB, is left out), because
    // through fading the momentary rate swings with the path walk: measured through pathsim
    // on 75L at 2 dB under Watterson 1 ms / 0.5 Hz (20 seeds per cell), the rate 5 s in
    // ranged 0.0005-0.0130 for a true 350 ppm clock and 0.0008-0.0113 for none, while the
    // mean over 5-20 s was at most 0.0030 with no clock and at least 0.0049 for 250-500 ppm
    // clocks, and over 5-40 s at most 0.0018 against at least 0.0052 (the lowest of 90
    // true-clock bursts that the running integrator decodes at all: 0.0037 over 5-20 s,
    // 0.0042 over 5-40 s). A walk's cost is cumulative (forced retires on zero-clock bursts
    // over that fade: 75L keeps 18-19 of 20 retired at 20-40 s, 12-14 at 60 s; 2400L at
    // 18 dB keeps 18 at 20 or 30 s, 12 at 40 s, 9 never: the running integrator's own
    // count), while a real clock's mean needs time to stand clear of the walk. Hence a
    // ramp: from timing_track_early_judge_symbols (20 s), every
    // timing_track_judge_interval_symbols (10 s), to timing_track_learning_symbols (40 s),
    // an integrator whose |mean| is below the threshold is retired, held at zero, the
    // type-1 loop, for the rest of the burst, the threshold rising linearly from
    // timing_track_early_retire_rate (0.0025 at 20 s: retires 18 of 20 clock-free bursts
    // and one of 90 true clocks, which no receiver decodes) to timing_track_retire_rate
    // (0.0035 at 40 s: the rest of the clock-free bursts and two of 90 true clocks, both
    // undecodable); any survivor of the last judgement is kept to the end of the burst.
    // The proportional loop alone carries +-250 ppm on the slowest mode at its Table 10.1
    // SNR and more on the faster ones. A burst that ends before the first judgement keeps
    // the integrator throughout, which on the 12 s Table 10.1 bursts decodes within 0-3%
    // of the type-1 loop; the judgements are for the long messages, where the running
    // integrator lost every 5-minute 75L burst on that fade (the 311 s pathsim dwell at 2 dB:
    // 0 of 20; the type-1 loop 19 of 20, and 20 of 20 on the test bench's own Watterson
    // channel) and half of the 60 s 2400L ones. 0 in a threshold never retires there.
    std::size_t timing_track_mean_from_symbols{12000U};
    std::size_t timing_track_early_judge_symbols{48000U};
    std::size_t timing_track_judge_interval_symbols{24000U};
    float timing_track_early_retire_rate{0.0025F};
    std::size_t timing_track_learning_symbols{96000U};
    float timing_track_retire_rate{0.0035F};
    // Loss-of-lock: the mean probe residual at or above
    // loss_of_lock_probe_error for loss_of_lock_frames CONSECUTIVE data frames
    // (a frame is the unknown+known probe span, 32+16 symbols ~= 20 ms on the
    // fading modes) releases the carrier and returns the receiver to search.
    //
    // STILL A PLACEHOLDER (kept at 8): 8 frames
    // (~160 ms) is too eager - it dropped a continuous 600L stream at the first
    // deep fade (~29 s). But raising it is NOT a clean threshold fix. Measured
    // worst deep-fade runs vary 18-30 frames (0.36-0.6 s) across seeds, while a
    // real gap between messages is ~0.5 s: the deepest fades are LONGER than an
    // inter-message gap, so no single duration separates "fade (ride through)"
    // from "new message (release)". A robust ride-through value (~100/2 s) also
    // makes the receiver emit garbage decode while riding through a TRUE outage
    // and cannot recover a message that follows a truncated one within the
    // window. The new-message case is now carried by release-on-NEW-PREAMBLE
    // (release_on_new_preamble below, on by default: the next message's
    // preamble is detected during body decode and the burst hands off), with
    // unproductive_release_frames as the dead-lock net, so loss-of-lock can
    // ride through fades. Re-measure via
    // BodyReceiveCounters::maximum_consecutive_bad_frames.
    float loss_of_lock_probe_error{0.85F};
    std::size_t loss_of_lock_frames{8U};
    // The 75 bps body has no probe frames. Without spread-group quality, nothing
    // above could count at that rate and a failing 75 bps burst ran to the end of the
    // capture, swallowing every later preamble. Its
    // 32-chip spread group has a quality of its own: the decided pattern's mean residual
    // per chip (group_error, the decision-directed twin of the probe error) and the
    // normalised margin of the decision over the other three patterns (group_margin,
    // about 0 on noise, positive on a weak real signal). A group is a bad frame when
    // group_error >= loss_of_lock_group_error (0 switches that test off) or
    // group_margin <= loss_of_lock_group_margin (a negative value switches it off); bad
    // groups then run through the SAME consecutive count, probe-health window and
    // release-on-new-preamble gate as bad probe frames, with the probed modes unchanged
    // byte for byte. Groups come 75 a second, so the counts read as time: 24 groups
    // (the S4 gate) is 0.32 s, 250 (the backstop) 3.3 s, the health window 4 s at 75S
    // and two interleaver blocks (9.6 s) at 75L.
    //
    // Development comparisons of 100 75L moderate-noise captures and 20 75S
    // captures at the decode threshold against cut, stuck bursts found that the residual
    // overlaps (clean p95 1.0 per chip against garbage p50 1.0), so its test is off; the
    // margin separates (garbage 96 % of groups at or below 0.1875, clean 5-9 %), and no
    // clean decode of the 120 is cut short at this value, including the 75L burst that
    // decodes through three seconds of near-garbage groups (seed 60084).
    float loss_of_lock_group_error{0.0F};
    float loss_of_lock_group_margin{0.1875F};
    // Independently of the consecutive limit, known-probe modes release when
    // at least 90% of the last four seconds of probe frames exceed the same
    // error threshold. A single apparently-good frame cannot hide a dead lock.
    // The 75-bps spread mode joins through its group quality (above), over
    // two interleaver blocks when they are longer than four seconds (75L).
    // Independent HARD BACKSTOP on the consecutive bad-frame run (set 0 to
    // disable -> byte-identical; SHIPPED DEFAULT 250, rationale below). Release the
    // burst (loss_of_lock) and re-arm once this many CONSECUTIVE probe frames sit
    // at/above loss_of_lock_probe_error, REGARDLESS of loss_of_lock_frames. This
    // splits the single overloaded ride-through knob into two: loss_of_lock_frames
    // stays the fade ride-through tolerance (may be set large), while this is the
    // "you are dead, give up" cap so a large ride-through can never hold DCD on a
    // garbage burst forever (the host's 1,000,000 setting made the UI wait for a
    // manual Reset). Measured live: weak/garbage bursts run 700-1000 consecutive
    // bad frames, real deep fades only ~18-30, and a clean decode reaches EOM with
    // no bad run - so a value around 100 (~1-2 s) abandons garbage promptly while
    // riding through every real fade and never touching a decode.
    //
    // SHIPPED DEFAULT 250: the validated non-preempting value - above the ~139
    // bad frames at which release-on-new-preamble fires, so it always wins the
    // new-preamble catch, and above the ~95 decodable-message bad-run ceiling so
    // it never aborts a real message. With release-on-new-preamble owning the
    // new-preamble catches this is a pure
    // dead-lock net; a wall-clock hold cap for a CONTINUOUS stuck carrier (which
    // a bad-frame count cannot net, since the stuck run caps at ~49) is tracked
    // separately as kg7hf/modem-core.
    std::size_t unproductive_release_frames{250U};
    // Release-on-NEW-PREAMBLE (multi-burst). SHIPPED DEFAULT ON
    // (validated byte-exact: the scan runs only after a burst goes unproductive
    // and releases only on a confident NEW preamble, so a clean decode is
    // untouched and the golden vectors are unchanged; set false to disable).
    // When enabled, a burst that
    // has gone unproductive (a run of bad probe frames) scans the retained
    // ~1.7 s ring for the NEXT message's preamble and, on a confident consensus
    // detection clearly ahead of this burst's body, releases and re-acquires it
    // aligned - instead of holding DCD on the dead burst until the ring scrolls
    // past the new preamble. Unlike unproductive_release_frames (a bad-frame
    // COUNT backstop), this releases on POSITIVE new-preamble evidence, so it is
    // immune to the run-length overlap that stops a single count threshold from
    // serving the low rates: a decodable 150/long can run ~95 bad frames, inside
    // the dead-lock band (59-100), so no count separates it from a dead lock -
    // the low modes need this, while unproductive_release_frames stays the
    // dead-lock net (set high, above every mode's decodable ceiling). The two
    // compose. See maybe_release_on_new_preamble.
    bool release_on_new_preamble{true};
    // Run the FEC (the streaming Viterbi), the EOM search and the decoded_data events.
    // Off, the stream still acquires, trains and equalizes, and still reports every
    // symbol, block and burst boundary to its burst tap, but retires each deinterleaved
    // block undecoded as it completes: a tap-only receiver for a host engine that decodes
    // the tapped symbols itself (the terminal's second receiver, beside a primary that
    // already runs this FEC). With no EOM of its own, its burst ends on a release
    // request, a loss of lock or a cap.
    bool decode_payload{true};
    // A streaming detector must accept the FIRST window meeting the
    // criterion; it cannot wait for a later better match the way the host's
    // whole-capture minimum-error scan does. At two tolerated errors a
    // minutes-long payload has a material chance of containing a false
    // match, so the streaming default is an exact match - the EOM bits are
    // already FEC-protected - until a measurement settles the tolerance.
    std::size_t eom_maximum_bit_errors{0U};
    // The tolerance for the UNCODED 4800 bps mode only. Its EOM bits carry no FEC,
    // so an exact match on the adaptive walk's raw decisions fails on a fading
    // burst (measured: 9 of 40 bursts never released at either conformance SNR)
    // and the burst then runs to the octet cap. A host whole-block route that
    // owns the 4800 payload sets 2 (the reference decoders' contract); the
    // release then only ends the burst, the payload comes from the whole-block
    // decode. 0 (default) = exact, byte-identical.
    std::size_t eom_maximum_bit_errors_uncoded{0U};
    // Optional low-overhead, wrapping 32-bit cycle source. Individual timed
    // spans must remain shorter than one complete counter wrap; totals across
    // callbacks are accumulated by the application in 64-bit storage.
    BodyReceiveCycleCounter cycle_counter{};
    // Per-callback preamble-training real-time budget in cycles of the
    // cycle_counter above. process_preamble drains resumable training steps within
    // one callback until this budget is consumed, so the sliced acquisition +
    // escalation completes in as few audio strides (hence as little half-symbol
    // ring buffering) as the deadline allows. 0 (or no cycle_counter) means drain
    // to completion each callback - the correct, ring-safe default for host replay
    // and any uncalibrated caller; on-target the application sets it from the DWT
    // clock so each callback stays under the audio callback's deadline.
    std::uint32_t preamble_callback_budget_cycles{0U};
    // The earliest-path anchor rule of the batch acquisition
    // (BodyAcquisitionConfig::anchor_earliest_path, the default since 3ecbce9)
    // in streaming form. On a multipath channel every propagation path forms
    // its own consensus group, offset by the path delay; the earlier rule
    // committed the group with the most supporting segments, which on two
    // equal-power paths is the ECHO in roughly a third of realizations
    // (measured: 34 % at 300L). The direct path then sits at a negative lag
    // neither the delay-spread estimator nor the equalizer's precursor span can
    // reach. With this flag the commit anchors on the EARLIEST same-mode group
    // whose body boundary precedes the winner's by [minimum, maximum] symbols
    // and keeps such groups alive until the winner is decided. That consensus
    // over every scanned segment start covers the batch acquisition's
    // precursor-peak walk for any path one segment of which clears the gates
    // (each shifted start the walk would re-characterize was already evaluated
    // by the same gates and, when it passed, recorded as a group at that
    // boundary). A weaker earlier path forms no group, so when the anchor stays
    // on the winner the commit also measures the precursor profile
    // (precursor_path_lag). `false` commits the group with the most
    // supporting segments, the rule from before earliest-path anchoring (the
    // report below is then bookkeeping only).
    bool anchor_earliest_path{true};
    // Re-anchor only beyond the short geometry's precursor reach (7 symbols)
    // for the adaptive DFE; a host that decodes the burst with a block engine
    // (cir_mmse / lmmse_siso, precursor support <= 8 half-symbols) sets 3, the
    // main-lobe exclusion, as tools/rx_decode does.
    std::size_t anchor_minimum_path_delay_symbols{7U};
    // At most 15, the batch search's lag span (0..15).
    std::size_t anchor_maximum_path_delay_symbols{15U};
    // Produce the preamble channel seed for a host-side
    // whole-burst engine (BodyAdaptiveReceiver::set_seed_channel_estimate)
    // without changing the adaptive decode by one bit: the seed search runs
    // once at the end of each preamble training (the long-geometry retrain
    // inherits the setting) and is reported through
    // BodyReceiveBurstContext::seed. Needs the CIR engine compiled in
    // (M110_BODY_RECEIVER_CIR_ENGINE); initialize fails with unavailable
    // otherwise. Off by default - the embedded profile never sets it.
    bool seed_channel_estimate{false};
};

// Caller-provided storage; nothing here is allocated by the receiver. The
// half-symbol ring capacity must be a power of two. Reference sizes:
//   half_symbol_ring        8192 IQSamples (4096 symbols, ~1.7 s)
//   training_half_symbols   2880 IQSamples (3 preamble segments at T/2)
//   symbol_scratch          1456 IQSamples (candidate window / delay spread)
//   expected_tribits        1440 bytes    (training-tail reference)
//   frame_window             160 IQSamples
//   equalized_scratch         64 IQSamples
//   metric_bank            46080 int8     (two 2400L rate-1/2 banks)
//   viterbi_window            96 std::uint64_t
// The traceback window accepts 32 through 145 entries. Its delay is one less
// than its size and must fit the 144 flush bits. A larger backing array may be
// supplied as a shorter span; it is not silently truncated by initialize().
struct BodyReceiveWorkspace
{
    MutableIQSampleSpan half_symbol_ring{};
    MutableIQSampleSpan training_half_symbols{};
    MutableIQSampleSpan symbol_scratch{};
    MutableBitSpan expected_tribits{};
    MutableIQSampleSpan frame_window{};
    MutableIQSampleSpan equalized_scratch{};
    std::span<std::int8_t> metric_bank{};
    std::span<std::uint64_t> viterbi_window{};
};

// What the streaming acquisition committed: the
// anchored consensus group's absolute stream positions, the winner it
// displaced (if any), and the batch-layout anchor diagnostics filled from
// the consensus decision, so a host can print the same anchor_* lines
// tools/rx_decode prints. Filled at every commit (also with
// anchor_earliest_path=false, where only the group fields are meaningful)
// and kept until the next commit or initialize().
struct BodyReceiveAnchorReport
{
    bool valid{};
    // The earliest-consensus-group rule moved the anchor off the winner.
    bool consensus_reanchored{};
    BodyMode mode{};
    // Anchored group: body boundary, back-extrapolated preamble start, the
    // representative's segment start (all absolute stream symbol indices,
    // symbol 0 = the first symbol the front end produced).
    std::uint64_t first_body_symbol{};
    std::uint64_t first_preamble_symbol{};
    std::uint64_t representative_segment{};
    std::size_t supporting_segments{};
    float frequency_offset_hz{};
    float normalized_correlation{};
    // The T/2 half the anchored group was read on (true: the early half, so the front
    // end moved back half a symbol at commit), and the front end's phase-search move
    // count when the representative was recorded and at the commit.
    bool early_half{};
    std::uint32_t phase_search_moves_at_detection{};
    std::uint32_t phase_search_moves_at_commit{};
    // The representative's preamble countdown at its segment (the batch
    // acquisition's countdown field, for the host's burst line).
    std::uint8_t preamble_countdown{};
    // The consensus winner (most supporting segments): equal to the anchored
    // group unless the anchor moved.
    std::uint64_t winner_first_body_symbol{};
    std::size_t winner_supporting_segments{};
    // How many segments the look-ahead moved this commit's body start on: 0 when
    // the claimed start was not still preamble.
    std::size_t body_start_advances{};
    // The batch anchor diagnostics (BodyAcquisition::anchor's layout, so a
    // host prints both alike), filled from the consensus decision: the
    // streaming path anchors by consensus over every scanned segment start,
    // which covers the batch walk for any path that forms a group.
    // reanchored is consensus_reanchored; reanchored_lag is the shift in
    // symbols (winner boundary - anchored boundary); precursor_lag is that
    // same shift when re-anchored, else 0; precursor_candidates counts the
    // same-mode groups whose boundary fell inside the path-delay window behind
    // the winner; precursor_segments is the anchored group's supporting
    // segments. When no earlier group formed, the precursor profile
    // (precursor_path_lag) overwrites the precursor fields with its own
    // measurement (the normalized powers, the chosen lag and its fraction, the
    // segments summed), and a move to its peak sets reanchored and
    // reanchored_lag without consensus_reanchored. The walk_* counters have no
    // streaming measurement and stay zero.
    BodyAnchorDiagnostics anchor{};
};

// Streaming MIL-STD-188-110B body receiver: consumes 48-kHz capture
// blocks of arbitrary size, preserves every synchronization state across
// block boundaries, and produces typed receiver events through the sink. The
// DSP path performs no allocation, no blocking wait, and no transport call;
// per-call work is bounded by fixed evaluation, frame, and FEC budgets.
//
// Preamble training and the delay-spread geometry decision are resumable:
// process_preamble advances them a bounded quota per callback within
// preamble_callback_budget_cycles, and the sample ring absorbs the body that
// arrives meanwhile. With no cycle counter or a zero budget they drain in one
// callback (the host-replay default), the one bounded exception to the
// per-call budget.
class BodyReceiveStream
{
public:
    static constexpr std::size_t maximum_training_segments = 3U;
    static constexpr std::size_t maximum_training_symbols = maximum_training_segments * body_preamble_segment_symbols;

    // Returns invalid_argument for an invalid configuration or workspace,
    // including a traceback window outside [32, body_flush_bits + 1].
    [[nodiscard]] Status initialize(const BodyReceiveStreamConfig& config, const BodyReceiveWorkspace& workspace) noexcept;

    // Install (or, with nullptr, remove) the host burst tap.
    // Not owned: the tap must outlive its installation. A receiver-definition
    // setting like the seed flag: initialize() keeps it, so a host installs it
    // once and re-initializes freely; it is the only storage the tap adds (one
    // pointer).
    void set_burst_tap(BodyReceiveBurstTap* tap) noexcept { mBurstTap = tap; }

    [[nodiscard]] BodyReceiveBurstTap* burst_tap() const noexcept { return mBurstTap; }

    [[nodiscard]] Status process_audio_block(SampleSpan captured, BodyReceiveEventSink& sink) noexcept;

    // Ends any active burst in producer order (final data, then release) and
    // returns the receiver to search. Used for transmit arbitration.
    [[nodiscard]] Status abort_burst(BodyReceiveEventSink& sink, BodyReceiveFault reason) noexcept;

    // A capture completion-sequence gap or overrun was detected upstream. The
    // current synchronization is invalid; the active burst fails explicitly
    // on the next process call and acquisition restarts.
    void notify_discontinuity() noexcept;

    // A capture client observed missing elapsed time. Keep the active burst
    // while the known body probes search for the new frame position. The
    // estimate and the independent device-position lower bound are in 48 kHz
    // frames. A zero bound means the notice came from timing or a flag only.
    void notify_capture_gap(std::uint32_t estimated_missing_frames, std::uint32_t position_lower_bound_frames = 0U) noexcept;

    [[nodiscard]] BodyReceiveState state() const noexcept { return mState; }

    [[nodiscard]] bool data_carrier_detected() const noexcept { return mState == BodyReceiveState::body || mState == BodyReceiveState::tail; }

    [[nodiscard]] const BodyReceiveCounters& counters() const noexcept { return mCounters; }

    [[nodiscard]] std::uint32_t frontend_clipped_samples() const noexcept { return mFrontend.clipped_samples(); }

    // Diagnostic: the front end's type-2 timing-rate integrator, in samples per symbol
    // (0 in search and with the tracker off), and what it is doing (held in search,
    // tracking from the first candidate; held again if a judgement retired it).
    [[nodiscard]] float frontend_timing_rate() const noexcept { return mFrontend.timing_rate(); }

    [[nodiscard]] TimingRateMode frontend_timing_rate_mode() const noexcept { return mFrontend.timing_rate_mode(); }

    [[nodiscard]] const BodyReceiveCycleSample& last_cycle_sample() const noexcept { return mLastCycleSample; }

    [[nodiscard]] const BodyReceiveAnchorReport& last_anchor_report() const noexcept { return mLastAnchorReport; }

private:
    static constexpr std::size_t consensus_capacity = 16U;
    static constexpr std::size_t candidate_window_symbols = body_preamble_segment_symbols + 15U;
    // Every candidate start is evaluated with the batch scanner's own gates
    // and thresholds - a cheaper amplitude pre-gate would silently raise the
    // acquisition floor above the reference operating point. Twelve symbols
    // arrive per stride; sixteen evaluations keep the scan ahead of arrival
    // with deterministic per-stride work.
    static constexpr std::size_t scan_evaluations_per_stride = 16U;
    static constexpr std::size_t frame_budget_per_call = 4U;
    // Preamble symbol-updates advanced per audio callback while the
    // resumable training runs; sized so the callback stays under the <4 ms /
    // 1,920,000-cycle deadline on the H750 (on-target DWT calibrated).
    static constexpr std::size_t preamble_training_quota = 64U;
    static constexpr std::size_t fec_pair_budget_per_call = 256U;
    static constexpr std::size_t boundary_decision_margin_symbols = 16U;
    // The look-ahead reads the acquisition prefix at the claimed body start, so a group is
    // decided only once that prefix has arrived: one commit latency of 288 symbols (120 ms
    // at the channel rate, every data rate) over the margin.
    static constexpr std::size_t boundary_decision_symbols = body_preamble_acquisition_prefix_symbols + boundary_decision_margin_symbols;
    static constexpr float metric_quantization_scale = 8.0F;
    // The earliest-path window reaches back at most the batch
    // search's lag span (0..15 symbols).
    static constexpr std::size_t anchor_maximum_path_delay_limit = 15U;

    struct ConsensusGroup
    {
        BodyAcquisition representative{};
        // The T/2 half the representative was read on (every read of the group's
        // symbols uses it), and the front end's phase-search moves at that moment.
        bool early_half{};
        std::uint32_t phase_search_moves{};
        std::uint64_t representative_segment{};
        std::uint64_t earliest_segment{};
        std::uint64_t first_body_symbol{};
        std::size_t supporting_segments{};
        float correlation_sum{};
        float best_correlation{};
    };

    // Acquisition, training, body, and FEC work runs once per stride of
    // consumed input, at absolute stream positions. The interior schedule is
    // therefore identical for every exterior chunking of the same samples,
    // which is what makes the produced event sequence chunk-invariant.
    static constexpr std::size_t pipeline_stride_samples = 240U;

    [[nodiscard]] IQSample symbol_at(std::uint64_t symbol_index) const noexcept;
    // A candidate's symbol on one T/2 half, read raw (no timing alignment).
    [[nodiscard]] IQSample candidate_symbol_at(std::uint64_t symbol_index, bool early_half) const noexcept;
    [[nodiscard]] IQSample half_symbol_at(std::uint64_t half_index) const noexcept;
    // At commit: moves the front end onto an early-half win and sets the seam;
    // returns the oldest symbol the training may read at the aligned phase.
    [[nodiscard]] std::uint64_t select_candidate_half(bool early_half) noexcept;
    [[nodiscard]] Status run_pipeline(BodyReceiveEventSink& sink) noexcept;

    void append_symbol(const BodyFrontendSymbol& symbol) noexcept;
    void update_timing_rate_mode() noexcept;
    void scan_for_candidates() noexcept;
    void evaluate_candidate(std::uint64_t start_symbol) noexcept;
    // The frequency and correlation gates of one start on one T/2 half (correlation 0
    // when the frequency is out of range).
    [[nodiscard]] BodyAcquisition correlate_candidate_prefix(std::uint64_t start_symbol, bool early_half) noexcept;
    void record_candidate(const BodyAcquisition& candidate, std::uint64_t start_symbol, bool early_half) noexcept;
    [[nodiscard]] Status maybe_commit_candidate(BodyReceiveEventSink& sink) noexcept;
    [[nodiscard]] std::size_t best_group_index() const noexcept;
    [[nodiscard]] bool group_ready(const ConsensusGroup& group) const noexcept;
    // The decision point the stream had before the look-ahead: the body boundary
    // passed by the margin and every segment start scanned. From here the front end is run as
    // if the commit had been made (the phase search off, the timing rate judged), so that the
    // symbols the receiver trains on are the same whether the look-ahead waits or not; only
    // the commit itself waits for the prefix at the start.
    [[nodiscard]] bool group_decided(const ConsensusGroup& group) const noexcept;
    // The look-ahead: whether the acquisition prefix still correlates, at the
    // group's own frequency, at its claimed first body symbol. True means the countdown
    // was read low and the body starts at least one segment later.
    [[nodiscard]] bool body_start_is_preamble(const ConsensusGroup& group) noexcept;
    // The earliest-path anchor (see BodyReceiveStreamConfig::anchor_earliest_path).
    [[nodiscard]] std::size_t earliest_path_group_index(std::size_t winner) const noexcept;
    [[nodiscard]] bool earlier_path_of_pending_group(std::size_t index) const noexcept;
    [[nodiscard]] std::size_t resolve_committed_anchor(std::size_t winner) noexcept;
    // A winner the consensus left on its own may still have an earlier path too
    // weak for any one segment to clear the correlation floor: the lag of
    // the strongest significant precursor peak over every retained preamble
    // segment, 0 for none. Fills the report's precursor diagnostics.
    [[nodiscard]] std::size_t precursor_path_lag(const ConsensusGroup& group) noexcept;
    [[nodiscard]] Status commit_candidate(const ConsensusGroup& group, BodyReceiveEventSink& sink) noexcept;
    // Resumable preamble training. commit_candidate arms it and returns
    // in the preamble state; process_preamble advances it a quota per callback and,
    // on completion, calls finalize_preamble_training (delay-spread estimate,
    // possible geometry reconfigure+retrain, body-plan setup, DCD).
    void mark_training_stride() noexcept;
    [[nodiscard]] Status process_preamble(BodyReceiveEventSink& sink) noexcept;
    [[nodiscard]] Status finalize_preamble_training(BodyReceiveEventSink& sink) noexcept;
    [[nodiscard]] Status fail_training() noexcept;
    void clear_candidates() noexcept;

    [[nodiscard]] Status process_body() noexcept;
    void process_probe_frame() noexcept;
    // One data frame's (or 75 bps group's) quality verdict into the consecutive bad-frame
    // run, the backstop, the probe-health window and the S4 gate. True when the burst was
    // released (the caller stops).
    [[nodiscard]] bool observe_frame_quality(bool bad) noexcept;
    void attempt_capture_relock() noexcept;
    void attempt_capture_relock_75() noexcept;
    void process_75_group() noexcept;
    void place_75_soft_bits(const std::array<float, 4U>& candidate_costs) noexcept;
    [[nodiscard]] bool record_group_quality(const std::array<float, 4U>& candidate_costs) noexcept;
    void finish_block() noexcept;
    void place_soft_bit(float soft) noexcept;
    [[nodiscard]] Status drain_ready_bank(BodyReceiveEventSink& sink) noexcept;
    [[nodiscard]] Status push_decoded_bit(std::uint8_t bit, BodyReceiveEventSink& sink) noexcept;
    [[nodiscard]] Status append_payload_byte(std::uint8_t byte, BodyReceiveEventSink& sink) noexcept;
    [[nodiscard]] Status flush_staging(BodyReceiveEventSink& sink) noexcept;
    void begin_release(BodyReceiveFault reason) noexcept;
    [[nodiscard]] BodyReceiveBurstEnd burst_end(BodyReceiveFault reason) const noexcept;
    [[nodiscard]] Status finalize_burst(BodyReceiveEventSink& sink) noexcept;
    [[nodiscard]] Status rearm_search() noexcept;
    // Release-on-new-preamble: during a stuck body decode, scan the
    // retained ring and, on a confident new-preamble detection clearly ahead,
    // release this burst and hand off so search re-acquires it aligned.
    void maybe_release_on_new_preamble() noexcept;
    void emit_best_effort(BodyReceiveEventSink& sink, const BodyReceiveEvent& event) noexcept;
    [[nodiscard]] std::uint32_t begin_cycle_span() const noexcept;
    void end_cycle_span(BodyReceiveCycleStage stage, std::uint32_t started_at) noexcept;

    BodyReceiveStreamConfig mConfig{};
    BodyReceiveWorkspace mWorkspace{};
    BodyReceiveBurstTap* mBurstTap{};
    std::size_t mRingSymbolCapacity{};
    std::size_t mRingHalfMask{};

    BodyAudioStreamFrontend mFrontend{};
    BodyAdaptiveReceiver mReceiver{};
    StreamingViterbiK7 mViterbi{};
    std::array<IQSample, body_preamble_acquisition_prefix_symbols> mPrefixReference{};
    // The committed burst's early-half seam (select_candidate_half); cleared at rearm.
    BodyReceiveTimingAlignment mTimingAlignment{};
    // The precursor profile's lags, as many as BodyAnchorDiagnostics::precursor_powers reports.
    static constexpr std::size_t precursor_profile_lags = std::tuple_size_v<decltype(BodyAnchorDiagnostics::precursor_powers)>;
    std::array<float, precursor_profile_lags> mPrecursorSidelobePowers{}; // body_precursor_sidelobe_powers of mPrefixReference
    // body_precursor_far_sidelobe_powers of mPrefixReference: a later path's sidelobes in the profile.
    std::array<float, body_precursor_far_sidelobe_lags> mPrecursorFarSidelobePowers{};

    BodyReceiveState mState{BodyReceiveState::search};
    BodyReceiveCounters mCounters{};
    std::uint64_t mWrittenSymbols{};
    // The first symbol (ring numbering) of the front end's current epoch, set at
    // initialize, a discontinuity and an abort: the designator retry reads nothing older.
    std::uint64_t mFrontendEpochFirstSymbol{};
    // The symbol (ring numbering) at which the timing-rate integrator last began tracking;
    // whether the front end has been told where its mean starts; the symbol of the next
    // judgement on the ramp; and whether the rate has been judged for good (retired, or
    // kept past the last judgement) for this candidate (update_timing_rate_mode).
    std::uint64_t mTimingTrackFrom{};
    bool mTimingRateMeanMarked{};
    std::uint64_t mTimingRateNextJudge{};
    bool mTimingRateJudged{};
    std::uint64_t mConsumedSamples{};
    // Where the preamble training's first two strides after a commit ended, in samples
    // consumed and symbols written: with no budget the training finishes in the first, or in
    // the second after a long-delay retrain, and the begin's lag counts from there.
    std::array<std::uint64_t, 2U> mTrainingStrideEnds{};
    std::array<std::uint64_t, 2U> mTrainingStrideSymbols{};
    std::size_t mTrainingStridesMarked{};
    std::uint64_t mNextScanSymbol{};
    bool mDiscontinuityPending{};
    bool mCaptureRelockPending{};
    bool mCaptureGapDuringBurst{};
    std::uint32_t mCaptureGapEstimateFrames{};
    std::uint32_t mCaptureGapLowerBoundFrames{};
    std::size_t mCaptureRelockTargetBlock{};
    std::size_t mCaptureRelockTargetFrame{};
    int mBodyHalfSymbolShift{};
    std::uint64_t mCaptureGapFirstSymbol{};
    int mCaptureGapPreviousShift{};
    // Total input normalisation gain in force (input_normalization.hpp): re-
    // measured at every commit through the gain already applied, applied by
    // append_symbol to every sample; reset only by initialize.
    float mInputGain{1.0F};

    std::array<ConsensusGroup, consensus_capacity> mGroups{};
    std::size_t mGroupCount{};
    std::size_t mBodyStartAdvances{}; // the look-ahead's moves on the pending commit
    bool mCommitPending{};            // the best group passed its decision point; the commit waits for the look-ahead

    // Release-on-new-preamble hand-off: set when a new preamble is detected
    // during a stuck body decode; consumed by rearm_search to resume the scan at
    // the detected preamble's start. Inert unless mConfig.release_on_new_preamble.
    bool mNewPreambleHandoffPending{};
    std::uint64_t mNewPreambleHandoffSymbol{};

    // A credible new preamble is developing ahead of a stuck burst. The
    // unproductive_release_frames backstop defers while this is set, so its
    // frame-count trigger cannot preempt the preamble-aligned release (an
    // unaligned backstop rearm overshoots a preamble already in the ring). Set by
    // the body-scan, cleared at rearm. Always false when release_on_new_preamble
    // is off (the scan never runs), so the backstop is then unaffected.
    bool mNewPreamblePending{};

    // What the last commit decided (~230 bytes).
    BodyReceiveAnchorReport mLastAnchorReport{};

    // Resumable preamble-training state: the context saved across the
    // audio callbacks that advance one training. The training half-symbols and
    // expected tribits stay in mWorkspace; mPreambleSpan re-derives those spans.
    BodyMode mPreambleMode{};
    BodyAcquisition mPreambleLocal{};
    BodyReceiverGeometry mPreambleGeometry{};
    std::size_t mPreambleSpan{};
    // The delay-spread estimator integrates the full retained
    // preamble (frozen at commit into symbol_scratch), decoupled from the
    // equalizer training tail (mPreambleSpan). Matches the batch reference so a
    // slow-fading (1 Hz) long-delay echo is not missed on ~5% of realizations.
    std::size_t mPreambleEstimatorSpan{};
    std::uint64_t mPreambleFirstBodySymbol{};
    float mPreambleSymbolRateHz{};
    bool mPreambleReconfigured{};
    // The first training pass's delay-spread
    // estimate, kept across a long-geometry retrain for the burst context.
    std::size_t mPreambleDelaySpread{};
    bool mPreambleDelaySpreadEstimated{};

    // Committed-burst state.
    BodyBlockPlan mPlan{};
    InterleaverSpec mInterleaverSpec{};
    std::size_t mInverseLoadIncrement{};
    std::uint64_t mFirstBodySymbol{};
    std::size_t mBlockLimit{};
    std::size_t mDcdHoldBlockLimit{};
    bool mDcdHoldPending{};
    std::size_t mBlockIndex{};
    std::size_t mFramesPerBlock{};
    std::size_t mGroupInBlock{};
    BodyFrameState mFrameState{};
    BodyDataRandomizer mDemapRandomizer{};
    std::size_t mDemapBitIndex{};
    std::size_t mConsecutiveBadFrames{};
    std::size_t mBadRunStartBlock{}; // the block holding the first frame of the current bad-frame run
    ProbeHealthWindow mProbeHealthWindow{};
    std::size_t mBodyFramesObserved{};
    std::size_t mProbeHealthDeadlineFrame{};
    bool mProbeHealthPending{};

    // Metric banks and the continuous FEC/byte producer.
    std::size_t mBankEntries{};
    std::size_t mActiveBank{};
    bool mBankReady{};
    std::size_t mReadyBank{};
    std::size_t mDrainIndex{};
    std::uint64_t mEomWindow{};
    std::uint64_t mDecodedBits{};
    std::uint8_t mPendingByte{};
    std::size_t mPendingByteBits{};
    std::size_t mPayloadOctets{};
    std::array<std::uint8_t, BodyReceiveEvent::payload_capacity> mStaging{};
    std::size_t mStagingSize{};
    BodyReceiveFault mReleaseReason{BodyReceiveFault::none};
    bool mReleaseFaultReported{};
    bool mEomFound{};
    BodyReceiveCycleSample mLastCycleSample{};
    bool mInitialized{};
};

} // namespace modem::m110a
