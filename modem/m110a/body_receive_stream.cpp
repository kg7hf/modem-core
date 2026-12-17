// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

/*
================================================================================
body_receive_stream.cpp - BodyReceiveStream: the streaming state machine
================================================================================
The live, app-facing receiver. It consumes 48 kHz audio blocks of ANY size, drives
the front end -> acquisition -> BodyAdaptiveReceiver -> FEC -> EOM, and emits decoded
payload as typed EVENTS, block by block (not at end-of-message). It allocates nothing,
never blocks, and never calls a transport from the audio path.

STATE MACHINE: search -> acquire -> preamble -> body -> tail
EVENTS: dcd_asserted / decoded_data / dcd_released / fault / diagnostic

  INPUT  : SampleSpan audio blocks + a BodyReceiveEventSink (synchronous, non-blocking).
  OUTPUT : events (decoded_data carries payload octets); counters; anchor report.
  DEPENDS: every other core module (this is the integrator).

CHUNK INVARIANCE: all work runs on a fixed 240-sample stride at absolute stream
positions, so the produced event sequence is identical however the caller chunks the
audio - the property the stream's split-invariance tests check.

KEY PATH
--------
  process_audio_block -> run_pipeline (per stride)
    scan/evaluate/record_candidate -> maybe_commit_candidate -> commit_candidate
    process_preamble -> finalize_preamble_training (delay spread -> geometry -> DCD)
    process_body -> process_probe_frame/process_75_group -> finish_block
    drain_ready_bank -> StreamingViterbiK7 -> push_decoded_bit -> EOM -> decoded_data
    begin_release -> finalize_burst -> rearm_search

Teaching walkthrough: modem/m110a/receiver-orchestration-explainer.md
PC host side (the decode behind the burst tap):
  modem/m110a/streaming-decoder-and-completion-explainer.md
================================================================================
*/

#include "modem/m110a/body_receive_stream.hpp"

#include "modem/common/bits.hpp"
#include "modem/common/constants.hpp"
#include "modem/common/convert.hpp"
#include "modem/m110a/demapper.hpp"
#include "modem/m110a/input_normalization.hpp"
#include "modem/m110a/interleaver.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>

#include "modem/common/status.hpp"
namespace modem::m110a
{

using ::modem::common::approx_real;
using ::modem::common::as_real;
using ::modem::common::bit_at;
using ::modem::common::BitSpan;
using ::modem::common::ChannelSidebandPolicy;
using ::modem::common::clamp_to_size;
using ::modem::common::DataRate;
using ::modem::common::enum_index;
using ::modem::common::hertz_from_radians_per_symbol;
using ::modem::common::interleaver_for;
using ::modem::common::IQSample;
using ::modem::common::IQSampleSpan;
using ::modem::common::low_bits;
using ::modem::common::narrow;
using ::modem::common::pi;
using ::modem::common::popcount_as;
using ::modem::common::ring_slot;
using ::modem::common::round_to;
using ::modem::common::SampleSpan;
using ::modem::common::Status;
using ::modem::common::StatusCode;
using ::modem::common::StreamingViterbiK7;

namespace
{

// The 75 bps spread group: 32 chips, the frame the quality rules count at that rate.
constexpr std::size_t body_75_spread_symbols = 32U;
constexpr float group_error_bin_width = 0.125F;

// The frame the probe-health window counts in: a data frame where the mode has probes, a
// spread group at 75 bps, nothing for a mode with neither.
[[nodiscard]] constexpr std::size_t quality_frame_symbols(const BodyBlockPlan& plan) noexcept
{
    if (plan.known_symbols_per_probe != 0U)
    {
        return plan.frame_symbols();
    }
    return plan.mode.data_rate == DataRate::bps75 ? body_75_spread_symbols : 0U;
}

// The health window's span: four seconds, or two interleaver blocks at 75 bps when they are
// longer (a 75L burst at the knee decodes through three seconds of near-garbage groups).
[[nodiscard]] constexpr std::size_t quality_window_symbols(const BodyBlockPlan& plan) noexcept
{
    if (plan.mode.data_rate != DataRate::bps75)
    {
        return ProbeHealthWindow::symbol_span;
    }
    return std::max<std::size_t>(ProbeHealthWindow::symbol_span, 2U * plan.transmitted_symbols);
}

// A non-negative figure into one of the calibration bins; the last bin holds everything
// beyond the range.
[[nodiscard]] std::size_t quality_bin(float scaled) noexcept
{
    constexpr auto last = BodyReceiveCounters::group_quality_bins - 1U;
    if (!(scaled > 0.0F))
    {
        return 0U;
    }
    const auto whole = std::floor(scaled);
    return whole >= static_cast<float>(last) ? last : static_cast<std::size_t>(whole);
}

// A 75 bps group's own quality, the twin of the probe error for a mode without probe
// frames: the decided pattern's mean residual per chip (error) and the normalised margin of
// the decision over the other three patterns (margin, about 0 on noise, positive on a weak
// real signal). bad says whether the configured thresholds call the group a bad frame.
struct GroupQuality
{
    float error{};
    float margin{};
    bool bad{};
};

[[nodiscard]] GroupQuality judge_group(const std::array<float, 4U>& candidate_costs, const BodyReceiveStreamConfig& config) noexcept
{
    GroupQuality quality{};
    const auto best_cost = std::ranges::min(candidate_costs);
    const auto others_mean = (candidate_costs[0] + candidate_costs[1] + candidate_costs[2] + candidate_costs[3] - best_cost) / 3.0F;
    quality.error = best_cost / static_cast<float>(body_75_spread_symbols);
    quality.margin = others_mean > 0.0F ? (others_mean - best_cost) / others_mean : 0.0F;
    const bool bad_error = config.loss_of_lock_group_error > 0.0F && quality.error >= config.loss_of_lock_group_error;
    const bool bad_margin = config.loss_of_lock_group_margin >= 0.0F && quality.margin <= config.loss_of_lock_group_margin;
    quality.bad = bad_error || bad_margin;
    return quality;
}

} // namespace
using ::modem::common::two_pi;
using ::modem::common::WaveformConfig;
using ::modem::common::WaveformFamily;
using ::modem::common::with_bit;

static float wrap_stream_phase(float phase) noexcept
{
    while (phase > pi)
    {
        phase -= two_pi;
    }

    while (phase < -pi)
    {
        phase += two_pi;
    }

    return phase;
}

static std::int8_t saturating_metric_add(std::int8_t accumulated, int quantized) noexcept
{
    const auto sum = accumulated + quantized;
    return narrow<std::int8_t>(std::clamp(sum, -127, 127));
}

// -----------------------------------------------------------------------------
// BodyReceiveStream::update_timing_rate_mode  (what the front end's rate integrator does next)
// -----------------------------------------------------------------------------
// 50K view: Hold the integrator in search, let it learn the clock from the first
//   preamble candidate, then keep it only if what it learned is a clock offset the
//   proportional loop cannot carry alone. A clock offset is constant over a burst;
//   through fading the timing error carries a bias that follows the path gains, so the
//   integrator's rate swings with the fade and, over minutes, any rate it carries that is
//   not a clock offset costs the decodes the type-1 loop keeps.
// Detailed view: Called at stride boundaries, where the state and the symbol counts
//   are the same however the caller chunks the audio. search -> held (zero), so an idle
//   line cannot wind it up. acquire: the first boundary with the integrator not tracking
//   from this candidate (held, from search; or still tracking from a burst whose release
//   and the next candidate fell inside one stride) starts it from zero and notes the
//   symbol count. Once a candidate is committed (preamble, body, tail) the integrator
//   keeps tracking, and the receiver judges not its momentary value but its MEAN since
//   timing_track_mean_from_symbols after the first candidate (the pull-in excluded): the
//   fade walk averages out over tens of seconds while a clock offset does not. Measured
//   through pathsim (75L at its Table 10.1 SNR, Watterson 1 ms / 0.5 Hz, 20 seeds each):
//   with no clock offset the mean over 5-20 s is at most 0.0030 and over 5-40 s at most
//   0.0018 samples per symbol, while a 250-500 ppm clock under the same fade keeps its mean
//   above 0.0049 (5-20 s) and 0.0052 (5-40 s); the rate at 5 s, by contrast, ranged
//   0.0005-0.0130 for a 350 ppm clock and 0.0008-0.0113 for none. The judgements form a
//   ramp, each once the symbols have passed AND the body has begun: the first at
//   timing_track_early_judge_symbols, then every timing_track_judge_interval_symbols up
//   to timing_track_learning_symbols, retiring an integrator whose |mean| is below a
//   threshold that rises linearly from timing_track_early_retire_rate to
//   timing_track_retire_rate; the last judgement keeps any survivor to the end of the
//   burst. Retired means held at zero, the type-1 loop. The ramp is the measured trade
//   between a walk's cost, which is cumulative (forced retires on zero-clock 2400L at
//   18 dB over that fade kept 18 of 20 at 20 or 30 s but 12 at 40 s), and a real clock's
//   mean, which needs time to stand clear of the walk. A burst over before the first
//   judgement keeps tracking throughout, as the receiver always did; the judgements matter
//   for the long messages where a walked rate has time to cost. Keyed to symbol counts,
//   not to the body STATE: training's end can
//   depend on the callback cycle budget, and the front end must stay a pure function of
//   the audio. A held integrator after commit (retired, or the front end reset while a
//   burst was being released) stays held until search re-arms it.
// 5th-grade view: Listen to the sender's clock for a good while, long enough that the
//   wobble from the fading averages out; if on average it runs true, stop correcting;
//   if it really runs fast or slow, keep correcting until the message ends.
// -----------------------------------------------------------------------------
void BodyReceiveStream::update_timing_rate_mode() noexcept
{
    const auto current = mFrontend.timing_rate_mode();
    // While the look-ahead holds a decided commit back, the front end is controlled as
    // if the commit had been made, so the wait changes no symbol the receiver trains on.
    const bool acquiring = mState == BodyReceiveState::acquire && !mCommitPending;

    // The phase search runs while a burst may be starting anywhere in the symbol: in
    // search, and in acquire until the commit decision (from mCommitPending on, the front end
    // runs as if committed), so it never moves a committed preamble or body. Through acquire
    // its fast gain damps the integrator's early wander on a fading channel. A fast gain of
    // 0.40 there jittered the long preamble on a clock's standing offset, which kept the gain
    // engaged (through pathsim, 75L at 2 dB under Watterson 1 ms / 0.5 Hz with a 250-500 ppm
    // clock: 14 of 40 exact against 19 with no phase search), so the fast gain is 0.24,
    // engaged by the 0.92 energy ratio (BodyAudioStreamFrontend::phase_search_loop_gain and
    // phase_search_fast_gain_ratio). Exact decodes under the same fade, with no phase search
    // against this form: 600L and 300L at +-1000 ppm 34 and 44 of 48 bursts; 75L with a
    // 250-500 ppm clock 98 and 90 of 160. A loop hung half a symbol off is moved within the
    // first few hundred symbols.
    mFrontend.set_phase_search(mState == BodyReceiveState::search || acquiring);

    if (mState == BodyReceiveState::search)
    {
        mFrontend.set_timing_rate_mode(TimingRateMode::held);
        mTimingRateMeanMarked = false;
        mTimingRateNextJudge = 0U;
        mTimingRateJudged = false;
    }
    else if (acquiring)
    {
        if (current != TimingRateMode::tracking || mTimingRateJudged)
        {
            mFrontend.set_timing_rate_mode(TimingRateMode::held);
            mTimingTrackFrom = mWrittenSymbols;
            mTimingRateMeanMarked = false;
            mTimingRateNextJudge = 0U;
            mTimingRateJudged = false;
            mFrontend.set_timing_rate_mode(TimingRateMode::tracking);
        }
    }
    else if (current == TimingRateMode::tracking && !mTimingRateJudged)
    {
        if (!mTimingRateMeanMarked && mWrittenSymbols >= mTimingTrackFrom + mConfig.timing_track_mean_from_symbols)
        {
            mFrontend.mark_timing_rate_mean();
            mTimingRateMeanMarked = true;
            mTimingRateNextJudge = std::max(mTimingTrackFrom + mConfig.timing_track_early_judge_symbols, mPreambleFirstBodySymbol);
        }

        if (mTimingRateMeanMarked && mWrittenSymbols >= mTimingRateNextJudge)
        {
            // The threshold rises linearly over the ramp from the early rate at
            // timing_track_early_judge_symbols to the retire rate at
            // timing_track_learning_symbols (the body boundary can delay the first
            // judgement past the early point; the threshold follows the symbol count).
            const auto since_track = mWrittenSymbols - mTimingTrackFrom;
            const auto ramp =
                mConfig.timing_track_learning_symbols > mConfig.timing_track_early_judge_symbols ? mConfig.timing_track_learning_symbols - mConfig.timing_track_early_judge_symbols : std::size_t{1};
            const auto along = since_track > mConfig.timing_track_early_judge_symbols ? std::min<std::uint64_t>(since_track - mConfig.timing_track_early_judge_symbols, ramp) : 0U;
            const float threshold = mConfig.timing_track_early_retire_rate + (mConfig.timing_track_retire_rate - mConfig.timing_track_early_retire_rate) * approx_real(along) / as_real(ramp);
            const bool last = since_track >= mConfig.timing_track_learning_symbols;
            const bool retire = std::fabs(mFrontend.timing_rate_mean()) < threshold;
            mTimingRateJudged = last || retire;
            mTimingRateNextJudge = mWrittenSymbols + std::max<std::size_t>(mConfig.timing_track_judge_interval_symbols, 1U);

            if (retire)
            {
                mFrontend.set_timing_rate_mode(TimingRateMode::held);
            }
        }
    }
}

// -----------------------------------------------------------------------------
// BodyReceiveStream::initialize  (validate the configuration and workspace, reset to search)
// -----------------------------------------------------------------------------
// 50K view: Check the configuration and the caller's buffers, set up the front end, the
//   Viterbi window and the prefix references, and reset the stream to search. Nothing is
//   allocated; every buffer is the caller's.
// Detailed view: A configuration outside its ranges is rejected (minimum_correlation in
//   (0, 1], a positive frequency gate and probe-error threshold, nonzero payload and
//   loss-of-lock counts, EOM tolerances below the 32-bit EOM, an anchor window of at most
//   15 symbols, a DCD hold that cannot overflow), and so is a workspace below its minimum
//   sizes (a power-of-two half-symbol ring of at least 4096 samples, training, scratch and
//   expected tribits for maximum_training_symbols, the frame window, the equalized
//   scratch, two metric banks of the largest mode, and the Viterbi traceback). The
//   traceback delay (window size minus one) must also fit the transmitted flush;
//   a longer window would leave the EOM and payload tail undecided. The
//   seed-only channel estimate is set on the adaptive receiver before anything else (see
//   the note there). The front end gets the stream's timing tracker, detector and
//   rolloff; the prefix reference and its near and far sidelobe profiles are computed
//   once. The stream state is reset: the symbol, sample and scan counters at 0, the
//   front-end epoch's first symbol at 0 (refine_body_designator reads no T/2 sample
//   before it), the input gain at 1, the timing alignment cleared (no early-half seam),
//   no consensus groups and an empty anchor report. A burst tap installed with
//   set_burst_tap stays installed.
// 5th-grade view: Before the show, check that the equipment is all there and big
//   enough, then set every dial back to the start.
// -----------------------------------------------------------------------------
Status BodyReceiveStream::initialize(const BodyReceiveStreamConfig& config, const BodyReceiveWorkspace& workspace) noexcept
{
    if (config.minimum_correlation <= 0.0F || config.minimum_correlation > 1.0F || config.maximum_frequency_offset_hz <= 0.0F || config.maximum_payload_octets == 0U ||
        config.loss_of_lock_probe_error <= 0.0F || config.loss_of_lock_frames == 0U || config.eom_maximum_bit_errors >= body_eom_bits || config.eom_maximum_bit_errors_uncoded >= body_eom_bits ||
        config.anchor_maximum_path_delay_symbols > anchor_maximum_path_delay_limit ||
        config.dcd_hold_equivalent_octets > (std::numeric_limits<std::size_t>::max() - body_eom_bits - body_flush_bits) / 8U)
    {
        return {StatusCode::invalid_argument, "streaming receiver configuration is invalid"};
    }

    const auto ring_half = workspace.half_symbol_ring.size();

    if (ring_half < 4096U || (ring_half & (ring_half - 1U)) != 0U || workspace.training_half_symbols.size() < 2U * maximum_training_symbols ||
        workspace.symbol_scratch.size() < maximum_training_symbols + 16U || workspace.expected_tribits.size() < maximum_training_symbols || workspace.frame_window.size() < 160U ||
        workspace.equalized_scratch.size() < 64U || workspace.metric_bank.size() < 2U * body_scratch_max.coded_bits || workspace.viterbi_window.size() < StreamingViterbiK7::minimum_traceback_depth)
    {
        return {StatusCode::invalid_argument, "streaming receiver workspace is too small"};
    }

    if (workspace.viterbi_window.size() > body_flush_bits + 1U)
    {
        return {StatusCode::invalid_argument, "streaming traceback exceeds the transmitted flush"};
    }

    // The seed-only channel estimate is a receiver-definition
    // setting of the adaptive receiver (reset()/configure() leave it alone,
    // so the long-geometry retrain in finalize_preamble_training inherits
    // it); applied once here. It is unavailable where the CIR engine is
    // compiled out, and a caller asking for it there must learn so here
    // rather than silently receive unseeded burst contexts.
    const auto seed_status = mReceiver.set_seed_channel_estimate(config.seed_channel_estimate);

    if (!seed_status.is_ok())
    {
        return seed_status;
    }

    mConfig = config;
    mWorkspace = workspace;
    mRingSymbolCapacity = ring_half / 2U;
    mRingHalfMask = ring_half - 1U;

    auto status = mFrontend.initialize(BodyAudioStreamFrontend::default_timing_loop_gain, BodyAudioStreamFrontend::default_maximum_timing_step, mConfig.matched_filter_rolloff);

    if (status.is_ok())
    {
        mFrontend.configure_timing_tracker(mConfig.timing_track_enabled, mConfig.timing_track_integral_gain, mConfig.timing_track_rate_bound, mConfig.timing_track_rate_center);
        mFrontend.configure_timing_detector(mConfig.timing_detector);
        status = mViterbi.initialize(workspace.viterbi_window);
    }

    if (!status.is_ok())
    {
        return status;
    }

    make_body_prefix_reference(mPrefixReference);
    mPrecursorSidelobePowers = body_precursor_sidelobe_powers(mPrefixReference, mPrecursorSidelobePowers.size() - 1U);
    mPrecursorFarSidelobePowers = body_precursor_far_sidelobe_powers(mPrefixReference);

    mReceiver.reset();
    mState = BodyReceiveState::search;
    mCounters = BodyReceiveCounters{};
    mWrittenSymbols = 0U;
    mFrontendEpochFirstSymbol = 0U;
    mTimingTrackFrom = 0U;
    mConsumedSamples = 0U;
    mNextScanSymbol = 0U;
    mDiscontinuityPending = false;
    mCaptureRelockPending = false;
    mCaptureGapDuringBurst = false;
    mBodyHalfSymbolShift = 0;
    mCaptureGapFirstSymbol = 0U;
    mCaptureGapPreviousShift = 0;
    mCaptureGapLowerBoundFrames = 0U;
    mInputGain = 1.0F;
    mTimingAlignment = {};
    mProbeHealthWindow.reset(0U);
    mBodyFramesObserved = 0U;
    mProbeHealthPending = false;
    mGroupCount = 0U;
    mLastAnchorReport = BodyReceiveAnchorReport{};
    mBankReady = false;
    mInitialized = true;
    return Status::success();
}

// The ring slot of an absolute half-symbol index. initialize() requires a power-of-two
// ring, so the mask bounds the slot below the ring size and the narrow never fails.
static std::size_t half_symbol_slot(std::uint64_t half_index, std::size_t ring_half_mask) noexcept
{
    return narrow<std::size_t>(half_index & ring_half_mask);
}

// The on-time sample of an absolute symbol index, read through the timing alignment.
IQSample BodyReceiveStream::symbol_at(std::uint64_t symbol_index) const noexcept
{
    return half_symbol_at(2U * symbol_index + 1U);
}

// A candidate's symbol on the T/2 half it is evaluated on (early: ring[2k], else the
// on-time ring[2k + 1]), read raw: the scan compares both halves of the stored pairs.
IQSample BodyReceiveStream::candidate_symbol_at(std::uint64_t symbol_index, bool early_half) const noexcept
{
    return mWorkspace.half_symbol_ring[half_symbol_slot(2U * symbol_index + (early_half ? 0U : 1U), mRingHalfMask)];
}

// A T/2 sample by logical half index: before an early-half seam it is the raw sample one
// half earlier (BodyReceiveTimingAlignment), otherwise the raw sample itself.
IQSample BodyReceiveStream::half_symbol_at(std::uint64_t half_index) const noexcept
{
    return mWorkspace.half_symbol_ring[half_symbol_slot(mTimingAlignment.half_index(half_index), mRingHalfMask)];
}

void BodyReceiveStream::append_symbol(const BodyFrontendSymbol& symbol) noexcept
{
    // Per-burst input normalisation (input_normalization.hpp): the gain set at
    // commit scales every sample from here to the ring and to the host tap, so
    // both see the level the receive constants were designed for. It stays in
    // force through search, so a preamble found in the retained ring and the
    // samples that follow it carry one gain until the next commit re-measures.
    const IQSample early = mInputGain * symbol.early;
    const IQSample on_time = mInputGain * symbol.on_time;
    mWorkspace.half_symbol_ring[half_symbol_slot(2U * mWrittenSymbols, mRingHalfMask)] = early;
    mWorkspace.half_symbol_ring[half_symbol_slot(2U * mWrittenSymbols + 1U, mRingHalfMask)] = on_time;

    // The host burst tap retains the T/2 stream from this
    // single write point, in the ring's own index space (BodyReceiveBurstTap).
    if (mBurstTap != nullptr)
    {
        mBurstTap->on_symbol(mWrittenSymbols, early, on_time);
    }

    ++mWrittenSymbols;
}

void BodyReceiveStream::emit_best_effort(BodyReceiveEventSink& sink, const BodyReceiveEvent& event) noexcept
{
    if (!sink.on_event(event).is_ok())
    {
        ++mCounters.data_overflows;
    }
}

std::uint32_t BodyReceiveStream::begin_cycle_span() const noexcept
{
    return mConfig.cycle_counter != nullptr ? mConfig.cycle_counter() : 0U;
}

void BodyReceiveStream::end_cycle_span(BodyReceiveCycleStage stage, std::uint32_t started_at) noexcept
{
    if (mConfig.cycle_counter == nullptr)
    {
        return;
    }

    const auto elapsed = mConfig.cycle_counter() - started_at;
    mLastCycleSample.stage_cycles[enum_index(stage)] += elapsed;
}

// -----------------------------------------------------------------------------
// BodyReceiveStream::process_audio_block  (the app entry point: one call per captured audio block)
// -----------------------------------------------------------------------------
// 50K view: Consume one 48 kHz audio block and advance the state machine, emitting
//   events to the sink.
// Detailed view: Feed captured to the front end, append produced symbols to the
//   half-symbol ring, and run run_pipeline() once per 240-sample STRIDE so the event
//   sequence is identical however the caller chunks the audio (chunk invariance); the
//   timing-rate mode is updated at each stride boundary. Bounded per call. A pending
//   discontinuity is handled first: a burst in body or tail is released
//   (stream_discontinuity) and finalized, otherwise the candidates are cleared; then the
//   front end is reset, its new epoch begins at the next symbol written (the designator
//   retry reads no T/2 sample older than that) and the scan resumes there.
// 5th-grade view: "Here's the next scoop of sound" - process it and read out whatever
//   became clear.
// -----------------------------------------------------------------------------
Status BodyReceiveStream::process_audio_block(SampleSpan captured, BodyReceiveEventSink& sink) noexcept
{
    if (!mInitialized)
    {
        return {StatusCode::unavailable, "streaming receiver is not initialized"};
    }

    mLastCycleSample = BodyReceiveCycleSample{};
    const auto total_started_at = begin_cycle_span();
    const auto finish = [this, total_started_at](Status status) noexcept
    {
        if (mConfig.cycle_counter != nullptr)
        {
            mLastCycleSample.total_cycles = mConfig.cycle_counter() - total_started_at;
        }

        return status;
    };

    if (mDiscontinuityPending)
    {
        mDiscontinuityPending = false;
        ++mCounters.stream_discontinuities;
        auto release_status = Status::success();

        if (mState == BodyReceiveState::body || mState == BodyReceiveState::tail)
        {
            begin_release(BodyReceiveFault::stream_discontinuity);
            const auto release_started_at = begin_cycle_span();
            release_status = finalize_burst(sink);
            end_cycle_span(BodyReceiveCycleStage::release, release_started_at);
        }
        else
        {
            clear_candidates();
            mState = BodyReceiveState::search;
        }

        mFrontend.reset();
        mFrontendEpochFirstSymbol = mWrittenSymbols;
        mNextScanSymbol = mWrittenSymbols;

        // The discontinuity is fully handled either way (as abort_burst does);
        // a release that failed is then reported instead of processing on.
        if (!release_status.is_ok())
        {
            return finish(release_status);
        }
    }

    std::array<BodyFrontendSymbol, BodyAudioStreamFrontend::maximum_block_symbols> symbols{};
    std::size_t offset = 0U;

    while (offset < captured.size())
    {
        // Consume input up to the next absolute stride boundary, then run one
        // bounded pipeline step. Work is thereby keyed to stream position,
        // never to how the caller happened to split the stream.
        const auto to_boundary = pipeline_stride_samples - ring_slot(mConsumedSamples, pipeline_stride_samples);
        const auto chunk = std::min(captured.size() - offset, to_boundary);
        std::size_t produced{};
        // The type-2 timing-rate integrator learns the clock while a preamble candidate is
        // in front of the receiver and keeps what it learned for the body
        // (update_timing_rate_mode). In search it is held at zero (the loop is then the
        // default type-1 loop), so an idle line cannot wind it up, and every return to
        // search (release, failed training, stale candidates, discontinuity, abort) re-arms
        // it for the next burst. The choice is made at stride boundaries only, where the
        // state and the symbol counts are the same however the caller chunks the audio,
        // so the gate is chunk-invariant too.
        if (ring_slot(mConsumedSamples, pipeline_stride_samples) == 0U)
        {
            update_timing_rate_mode();
        }

        const auto frontend_started_at = begin_cycle_span();
        const auto status = mFrontend.process(captured.subspan(offset, chunk), symbols, produced);
        end_cycle_span(BodyReceiveCycleStage::frontend, frontend_started_at);

        if (!status.is_ok())
        {
            return finish(status);
        }

        for (std::size_t index = 0U; index < produced; ++index)
        {
            append_symbol(symbols[index]);
        }

        offset += chunk;
        mConsumedSamples += chunk;

        if (mConsumedSamples % pipeline_stride_samples == 0U)
        {
            const auto pipeline_status = run_pipeline(sink);

            if (!pipeline_status.is_ok())
            {
                return finish(pipeline_status);
            }
        }
    }

    return finish(Status::success());
}

// -----------------------------------------------------------------------------
// BodyReceiveStream::run_pipeline  (per-stride state-machine dispatcher)
// -----------------------------------------------------------------------------
// 50K view: One 240-sample stride of work: route to scan (search), commit (acquire),
//   train (preamble), or equalize+decode (body); drain the FEC bank.
// Detailed view: search and acquire scan candidate starts (scan_for_candidates) and try
//   to commit (maybe_commit_candidate); a commit's training starts on the next stride, so
//   the scan and a preamble budget never share a callback. preamble runs
//   process_preamble and returns, so the expensive finalize and the first body frames
//   fall in different strides too. body equalizes up to frame_budget_per_call frames
//   (process_body) unless a DCD-hold release is waiting, and then, with
//   release_on_new_preamble, looks for the next message's preamble while the burst is
//   unproductive (maybe_release_on_new_preamble). body and tail drain the ready metric
//   bank through the Viterbi. A probe-health failure releases the burst as a loss of lock
//   at once, or once its deadline passes while a new preamble is developing; an expired
//   DCD hold releases once its bank has drained; a tail with nothing left to drain is
//   finalized.
// 5th-grade view: One heartbeat of the DJ's routine, whatever step they're on.
// -----------------------------------------------------------------------------
Status BodyReceiveStream::run_pipeline(BodyReceiveEventSink& sink) noexcept
{
    if (mState == BodyReceiveState::search || mState == BodyReceiveState::acquire)
    {
        const auto acquisition_started_at = begin_cycle_span();
        scan_for_candidates();
        end_cycle_span(BodyReceiveCycleStage::acquisition, acquisition_started_at);
        const auto preamble_started_at = begin_cycle_span();
        const auto status = maybe_commit_candidate(sink);
        end_cycle_span(BodyReceiveCycleStage::preamble, preamble_started_at);

        if (!status.is_ok())
        {
            return status;
        }

        // If the commit just armed a resumable training (state is now
        // preamble), defer the first training step to the next stride rather than
        // stacking the candidate scan and a full preamble budget in one callback.
        // Mirrors the preamble->body handoff defer below; keeps the acquire->preamble
        // transition callback under the deadline. Decode-neutral (yield placement).
        return Status::success();
    }

    if (mState == BodyReceiveState::preamble)
    {
        mark_training_stride();
        const auto preamble_started_at = begin_cycle_span();
        const auto status = process_preamble(sink);
        end_cycle_span(BodyReceiveCycleStage::preamble, preamble_started_at);
        // Return whether the training is still running or just finalized: the
        // finalize step (delay-spread estimate + body plan + DCD) is the most
        // expensive preamble callback, so the first body block is deferred to
        // the next stride rather than stacked on top of it in one callback.
        return status;
    }

    if (mState == BodyReceiveState::body && !mDcdHoldPending)
    {
        const auto body_started_at = begin_cycle_span();
        const auto status = process_body();
        end_cycle_span(BodyReceiveCycleStage::body, body_started_at);

        if (!status.is_ok())
        {
            return status;
        }

        // Release-on-new-preamble (release_on_new_preamble, on by default): if this
        // burst has gone unproductive, scan the retained ring for the NEXT message's
        // preamble and, on a confident detection clearly ahead, release this
        // (stuck) burst so search re-acquires the new transmission aligned.
        // process_body may already have released the burst (loss-of-lock or the
        // unproductive_release_frames backstop), so re-check the state. Inert
        // (byte-identical) when the flag is off - the scan never runs.
        if (mConfig.release_on_new_preamble && mState == BodyReceiveState::body && !mDcdHoldPending)
        {
            const auto handoff_started_at = begin_cycle_span();
            maybe_release_on_new_preamble();
            end_cycle_span(BodyReceiveCycleStage::acquisition, handoff_started_at);
        }
    }

    if (mState == BodyReceiveState::body || mState == BodyReceiveState::tail)
    {
        const auto fec_started_at = begin_cycle_span();
        const auto status = drain_ready_bank(sink);
        end_cycle_span(BodyReceiveCycleStage::fec, fec_started_at);

        if (!status.is_ok())
        {
            return status;
        }
    }

    if (mState == BodyReceiveState::body && mProbeHealthPending && (!mConfig.release_on_new_preamble || !mNewPreamblePending || mBodyFramesObserved >= mProbeHealthDeadlineFrame))
    {
        ++mCounters.probe_health_releases;
        ++mCounters.loss_of_lock;
        begin_release(BodyReceiveFault::loss_of_lock);
    }

    if (mState == BodyReceiveState::body && mDcdHoldPending && !mBankReady)
    {
        ++mCounters.dcd_hold_timeouts;
        begin_release(BodyReceiveFault::dcd_hold_timeout);
    }

    if (mState == BodyReceiveState::tail && !mBankReady)
    {
        const auto release_started_at = begin_cycle_span();
        const auto status = finalize_burst(sink);
        end_cycle_span(BodyReceiveCycleStage::release, release_started_at);
        return status;
    }

    return Status::success();
}

// -----------------------------------------------------------------------------
// BodyReceiveStream::scan_for_candidates  (evaluate the next candidate starts, a fixed budget per stride)
// -----------------------------------------------------------------------------
// 50K view: Move the scan forward over the symbols that have arrived, testing every start
//   position with the batch scanner's gates, and enter acquire once a consensus group
//   exists.
// Detailed view: Nothing happens until a whole candidate window (a segment plus the
//   15-symbol echo lookahead) has arrived. The scan resumes at mNextScanSymbol, pulled up
//   to the ring's oldest symbol if it fell behind, and evaluates at most
//   scan_evaluations_per_stride (16) starts per stride, each once its whole window is in:
//   twelve symbols arrive per stride, so the scan keeps ahead of arrival with fixed work.
//   Every start gets the batch gates and thresholds; a cheaper amplitude pre-gate would
//   raise the acquisition floor above the reference operating point.
// 5th-grade view: Each heartbeat, listen for the jingle at the next few spots of the
//   recording, and once any spot sounds like a real message, start paying attention.
// -----------------------------------------------------------------------------
void BodyReceiveStream::scan_for_candidates() noexcept
{
    const auto head = mWrittenSymbols;

    if (head < candidate_window_symbols)
    {
        return;
    }

    const auto oldest_valid = head > mRingSymbolCapacity ? head - mRingSymbolCapacity : 0U;

    if (mNextScanSymbol < oldest_valid)
    {
        mNextScanSymbol = oldest_valid;
    }

    for (std::size_t budget = 0U; budget < scan_evaluations_per_stride && mNextScanSymbol + candidate_window_symbols <= head; ++budget)
    {
        evaluate_candidate(mNextScanSymbol++);
    }

    if (mGroupCount != 0U && mState == BodyReceiveState::search)
    {
        mState = BodyReceiveState::acquire;
    }
}

// -----------------------------------------------------------------------------
// BodyReceiveStream::correlate_candidate_prefix  (the prefix gates at one start, on one T/2 half)
// -----------------------------------------------------------------------------
// 50K view: Score one candidate start on one half of the stored T/2 pairs: the prefix's
//   carrier offset and its normalized correlation, the batch scanner's first two gates.
//   evaluate_candidate calls it for both halves and keeps the better.
// Detailed view: The 288 prefix symbols from start_symbol on the chosen half go into the
//   scan scratch; the differential frequency estimate there is checked against
//   maximum_frequency_offset_hz, and an offset outside it returns an empty candidate
//   (correlation 0). Otherwise the result carries the frequency, the noncoherent prefix
//   correlation and the coherent phase. The correlation floor is applied by the caller,
//   after the two halves are compared.
// 5th-grade view: Listen for the jingle at this spot, on one of the two snapshots of each
//   beat, and say how well it matched.
// -----------------------------------------------------------------------------
BodyAcquisition BodyReceiveStream::correlate_candidate_prefix(std::uint64_t start_symbol, bool early_half) noexcept
{
    auto scratch = mWorkspace.symbol_scratch.first(body_preamble_acquisition_prefix_symbols);

    for (std::size_t index = 0U; index < body_preamble_acquisition_prefix_symbols; ++index)
    {
        scratch[index] = candidate_symbol_at(start_symbol + index, early_half);
    }

    const auto prefix = IQSampleSpan{scratch}.first(body_preamble_acquisition_prefix_symbols);
    const auto frequency_radians = estimate_body_prefix_frequency_radians(prefix, 0U, mPrefixReference);
    const auto frequency_hz = hertz_from_radians_per_symbol(frequency_radians, body_symbol_rate);

    if (std::fabs(frequency_hz) > mConfig.maximum_frequency_offset_hz)
    {
        return {};
    }

    float phase{};
    BodyAcquisition candidate{};
    candidate.frequency_offset_hz = frequency_hz;
    candidate.normalized_correlation = body_prefix_correlation(prefix, 0U, mPrefixReference, frequency_radians, phase);
    candidate.carrier_phase_radians = phase;
    return candidate;
}

// -----------------------------------------------------------------------------
// BodyReceiveStream::evaluate_candidate  (one candidate start through the acquisition gates)
// -----------------------------------------------------------------------------
// 50K view: Test one segment start the way the batch scanner tests one, on the better of
//   the two T/2 halves the front end stores per symbol, and record a valid candidate in
//   its consensus group. At the floor a preamble may clear minimum_correlation on a single
//   segment, and whether that segment's prefix reads above the floor depended on the
//   phase the free-running timing loop held when it arrived: on an on-air burst at about
//   -1 dB S/N the prefix read 0.44 or under 0.35 by that phase alone. Scoring both
//   halves bounds the worst case at a quarter symbol instead of a half. A prefix that
//   detects but whose designators read invalid is read once more at the prefix peak
//   (refine_body_designator).
// Detailed view: correlate_candidate_prefix scores the on-time half, then the early half;
//   the early half wins only with a strictly higher correlation, so a tie keeps the
//   on-time path the receiver always used. Below minimum_correlation the start is
//   dropped. Only the better half pays for characterization: the 495-symbol window (a
//   segment plus the echo lookahead) is copied on that half and characterized, then
//   refine_body_designator retries an invalid read over the raw T/2 ring, bounded by the
//   ring's retention and the front-end epoch (mFrontendEpochFirstSymbol), so it never
//   reads a sample from before the last reset. A recognized but unsupported mode counts
//   as unsupported_designators and any other invalid result as candidates_rejected; a
//   valid candidate goes to record_candidate with the half it was read on.
// 5th-grade view: Listen at this spot on both snapshots of each beat, keep the clearer
//   one, read the countdown (twice if the first try came out garbled), and if it all
//   makes sense, add a vote for that message.
// -----------------------------------------------------------------------------
void BodyReceiveStream::evaluate_candidate(std::uint64_t start_symbol) noexcept
{
    // Both halves use the same scratch. Ties retain the original on-time path;
    // only the better prefix pays for designator characterization.
    auto candidate = correlate_candidate_prefix(start_symbol, false);
    const auto early = correlate_candidate_prefix(start_symbol, true);
    const auto early_half = early.normalized_correlation > candidate.normalized_correlation;
    if (early_half)
    {
        candidate = early;
    }
    if (candidate.normalized_correlation < mConfig.minimum_correlation)
    {
        return;
    }

    auto scratch = mWorkspace.symbol_scratch.first(candidate_window_symbols);
    for (std::size_t index = 0U; index < scratch.size(); ++index)
    {
        scratch[index] = candidate_symbol_at(start_symbol + index, early_half);
    }

    candidate.first_preamble_symbol = 0U;
    const BodyAcquisitionConfig acquisition_config{body_symbol_rate.per_second_real(), mConfig.minimum_correlation, mConfig.maximum_frequency_offset_hz, 0U};
    candidate = characterize_body_candidate(scratch, candidate, acquisition_config);
    const auto oldest = mWrittenSymbols > mRingSymbolCapacity ? mWrittenSymbols - mRingSymbolCapacity : 0U;
    const BodyCandidateHalfWindow window{mWorkspace.half_symbol_ring.first(2U * mRingSymbolCapacity), 2U * start_symbol + (early_half ? 0U : 1U), 2U * std::max(oldest, mFrontendEpochFirstSymbol),
                                         2U * mWrittenSymbols};
    candidate = refine_body_designator(window, candidate, acquisition_config, mPrefixReference, scratch);

    if (candidate.recognition.state == BodyDesignatorState::recognized_unsupported)
    {
        ++mCounters.unsupported_designators;
        return;
    }

    if (!body_candidate_is_valid(candidate))
    {
        ++mCounters.candidates_rejected;
        return;
    }

    record_candidate(candidate, start_symbol, early_half);
}

// -----------------------------------------------------------------------------
// BodyReceiveStream::record_candidate  (add a valid candidate to its consensus group)
// -----------------------------------------------------------------------------
// 50K view: File a valid candidate under the transmission it describes, so every clean
//   segment of a preamble adds a supporter to one group: the streaming form of the batch
//   scanner's consensus grouping.
// Detailed view: The candidate's body boundary is made absolute (start_symbol plus the
//   window-relative first_body_symbol). The group with the same boundary and mode takes
//   it; otherwise a new group starts at this segment, and a full table
//   (consensus_capacity, 16 groups) rejects it as candidates_rejected. Each group keeps its
//   earliest segment, its supporter count, the correlation sum and the best correlation.
//   The representative is the highest-correlation member, and with it the group keeps
//   the T/2 half that member was read on (early_half: every later read of the group's
//   symbols uses that half) and the front end's phase-search move count at that moment,
//   for the anchor report.
// 5th-grade view: Put the vote on the pile for the message it names, and remember which
//   vote was the clearest and which snapshot it was heard on.
// -----------------------------------------------------------------------------
void BodyReceiveStream::record_candidate(const BodyAcquisition& candidate, std::uint64_t start_symbol, bool early_half) noexcept
{
    const auto first_body_symbol = start_symbol + candidate.first_body_symbol;
    std::size_t group_index = 0U;

    while (group_index < mGroupCount)
    {
        const auto& group = mGroups[group_index];

        if (group.first_body_symbol == first_body_symbol && group.representative.recognition.mode.data_rate == candidate.recognition.mode.data_rate &&
            group.representative.recognition.mode.interleave == candidate.recognition.mode.interleave)
        {
            break;
        }

        ++group_index;
    }

    if (group_index == mGroupCount)
    {
        if (mGroupCount == mGroups.size())
        {
            ++mCounters.candidates_rejected;
            return;
        }

        mGroups[group_index] = ConsensusGroup{};
        mGroups[group_index].first_body_symbol = first_body_symbol;
        mGroups[group_index].earliest_segment = start_symbol;
        ++mGroupCount;
    }

    auto& group = mGroups[group_index];
    group.earliest_segment = std::min(group.earliest_segment, start_symbol);

    // Quality, not earliness, picks the representative whose frequency and
    // phase seed training - same rule and rationale as the batch scanner.
    if (group.supporting_segments == 0U || candidate.normalized_correlation > group.representative.normalized_correlation)
    {
        group.representative = candidate;
        group.early_half = early_half;
        group.phase_search_moves = mFrontend.phase_search_moves();
        group.representative_segment = start_symbol;
    }

    ++group.supporting_segments;
    group.correlation_sum += candidate.normalized_correlation;
    group.best_correlation = std::max(group.best_correlation, candidate.normalized_correlation);
}

std::size_t BodyReceiveStream::best_group_index() const noexcept
{
    std::size_t best = 0U;

    for (std::size_t index = 1U; index < mGroupCount; ++index)
    {
        const auto& candidate = mGroups[index];
        const auto& current = mGroups[best];

        if (candidate.supporting_segments > current.supporting_segments || (candidate.supporting_segments == current.supporting_segments && candidate.correlation_sum > current.correlation_sum) ||
            (candidate.supporting_segments == current.supporting_segments && candidate.correlation_sum == current.correlation_sum && candidate.best_correlation > current.best_correlation))
        {
            best = index;
        }
    }

    return best;
}

void BodyReceiveStream::clear_candidates() noexcept
{
    mGroupCount = 0U;
    mBodyStartAdvances = 0U;
    mCommitPending = false;
}

bool BodyReceiveStream::group_ready(const ConsensusGroup& group) const noexcept
{
    // A group is decided only after its body boundary has passed by the acquisition prefix
    // and the margin (the look-ahead reads that prefix) AND scanning has evaluated every
    // possible segment start of its preamble, so the decision does not depend on how the
    // input was chunked.
    return mWrittenSymbols >= group.first_body_symbol + boundary_decision_symbols && mNextScanSymbol > group.first_body_symbol - body_preamble_segment_symbols;
}

bool BodyReceiveStream::group_decided(const ConsensusGroup& group) const noexcept
{
    return mWrittenSymbols >= group.first_body_symbol + boundary_decision_margin_symbols && mNextScanSymbol > group.first_body_symbol - body_preamble_segment_symbols;
}

// -----------------------------------------------------------------------------
// BodyReceiveStream::body_start_is_preamble  (the look-ahead: is the claimed body start still preamble?)
// -----------------------------------------------------------------------------
// 50K view: The 75 bps rows commit on one supporting segment now and then, with a
//   countdown read low, and put the body a segment or two early: 9 bursts of 1,000 bit
//   errors each in the traces. At the claimed start the acquisition prefix (the 288
//   symbols every preamble segment opens with) then still correlates, at 0.47 to 0.83 on
//   those nine, where a true body start reads at most 0.24 over 777 exact bursts and a
//   held-out set. The stream's minimum_correlation sits in that gap, so a claimed start
//   that still correlates is preamble.
// Detailed view: The 288 symbols from the group's first_body_symbol, on the group's own
//   T/2 half, are scored with the detector's own body_prefix_correlation at the
//   representative's frequency; true when the score reaches minimum_correlation.
//   maybe_commit_candidate calls it once group_ready says that prefix has arrived, and on
//   true moves the claimed start on by one segment.
// 5th-grade view: Before writing down the message, listen at the spot where it should
//   begin: if the jingle is still playing there, the countdown was misheard.
// -----------------------------------------------------------------------------
bool BodyReceiveStream::body_start_is_preamble(const ConsensusGroup& group) noexcept
{
    auto prefix = mWorkspace.symbol_scratch.first(body_preamble_acquisition_prefix_symbols);

    for (std::size_t index = 0U; index < prefix.size(); ++index)
    {
        prefix[index] = candidate_symbol_at(group.first_body_symbol + index, group.early_half);
    }

    const auto frequency_radians = group.representative.frequency_offset_hz * two_pi / group.representative.symbol_rate_hz;
    float phase{};
    const auto correlation = body_prefix_correlation(prefix, 0U, mPrefixReference, frequency_radians, phase);
    return correlation >= mConfig.minimum_correlation;
}

std::size_t BodyReceiveStream::earliest_path_group_index(std::size_t winner) const noexcept
{
    // The batch rule verbatim: a second consensus group of the
    // same mode whose body boundary precedes the winner's by at most one path
    // delay (and at least the configured minimum) is the same transmission
    // seen through an earlier path - a false-position candidate cannot clear
    // minimum_correlation on the 288-chip prefix, so any such group is a
    // genuine path. Anchoring on the earliest keeps every other path as
    // postcursor energy the feedback taps and the delay-spread estimator can
    // see. The streaming scan evaluates EVERY segment start of the preamble
    // (the batch scan covers the first 1200), so here the rule also plays the
    // part of the batch's negative-lag walk: every shifted start that walk
    // would re-characterize was already evaluated by the same gates
    // (differential frequency estimate, correlation floor,
    // characterize_body_candidate, validity) and, when it passed, recorded
    // in the group at exactly this boundary. A path too weak for any single
    // segment to pass forms no group; precursor_path_lag looks for it.
    const auto& chosen = mGroups[winner];
    auto earliest = winner;

    for (std::size_t index = 0U; index < mGroupCount; ++index)
    {
        const auto& candidate = mGroups[index];
        const auto& current = mGroups[earliest];

        if (candidate.representative.recognition.mode.data_rate == chosen.representative.recognition.mode.data_rate &&
            candidate.representative.recognition.mode.interleave == chosen.representative.recognition.mode.interleave && candidate.first_body_symbol < current.first_body_symbol &&
            chosen.first_body_symbol - candidate.first_body_symbol <= mConfig.anchor_maximum_path_delay_symbols &&
            chosen.first_body_symbol - candidate.first_body_symbol >= mConfig.anchor_minimum_path_delay_symbols)
        {
            earliest = index;
        }
    }

    return earliest;
}

bool BodyReceiveStream::earlier_path_of_pending_group(std::size_t index) const noexcept
{
    // An earlier path's boundary passes (and its last segment is scanned) up
    // to one path delay - one or two strides - before the winner's, so the
    // stale-group rule from before earliest-path anchoring discarded exactly
    // the group the earliest-path rule needs, in the stride before the winner
    // became decidable. Keep a
    // decided group while a same-mode group within the path-delay window
    // behind it is still pending.
    const auto& group = mGroups[index];

    for (std::size_t other = 0U; other < mGroupCount; ++other)
    {
        if (other == index)
        {
            continue;
        }

        const auto& later = mGroups[other];

        if (later.representative.recognition.mode.data_rate == group.representative.recognition.mode.data_rate &&
            later.representative.recognition.mode.interleave == group.representative.recognition.mode.interleave && later.first_body_symbol > group.first_body_symbol &&
            later.first_body_symbol - group.first_body_symbol <= mConfig.anchor_maximum_path_delay_symbols &&
            later.first_body_symbol - group.first_body_symbol >= mConfig.anchor_minimum_path_delay_symbols && !group_ready(later))
        {
            return true;
        }
    }

    return false;
}

std::size_t BodyReceiveStream::resolve_committed_anchor(std::size_t winner) noexcept
{
    // The commit-time consensus anchor decision and its report. The streaming
    // scan evaluated every segment start of the preamble with the batch gates,
    // so the consensus groups already hold every shifted start the batch
    // acquisition's precursor-peak walk would re-characterize and pass: over
    // the same groups and the same lag window a walk could only find what
    // earliest_path_group_index already chose. The report's batch-layout
    // diagnostics are filled here from the consensus decision (see
    // BodyReceiveAnchorReport::anchor). A weak earlier path that formed no
    // group is the one thing consensus misses: when the anchor stays on
    // the winner, maybe_commit_candidate measures the precursor profile
    // (precursor_path_lag), which overwrites the precursor diagnostics. The
    // walk counters have no streaming measurement and stay zero.
    const auto anchored = earliest_path_group_index(winner);
    const auto& chosen = mGroups[winner];
    auto& report = mLastAnchorReport;
    report.consensus_reanchored = anchored != winner;
    report.anchor = BodyAnchorDiagnostics{};

    const auto shift = narrow<std::size_t>(chosen.first_body_symbol - mGroups[anchored].first_body_symbol);
    report.anchor.reanchored = report.consensus_reanchored;
    report.anchor.reanchored_lag = shift;
    report.anchor.precursor_lag = shift;
    report.anchor.precursor_segments = mGroups[anchored].supporting_segments;

    for (std::size_t index = 0U; index < mGroupCount; ++index)
    {
        const auto& candidate = mGroups[index];

        if (candidate.representative.recognition.mode.data_rate == chosen.representative.recognition.mode.data_rate &&
            candidate.representative.recognition.mode.interleave == chosen.representative.recognition.mode.interleave && candidate.first_body_symbol < chosen.first_body_symbol &&
            chosen.first_body_symbol - candidate.first_body_symbol <= mConfig.anchor_maximum_path_delay_symbols &&
            chosen.first_body_symbol - candidate.first_body_symbol >= mConfig.anchor_minimum_path_delay_symbols)
        {
            ++report.anchor.precursor_candidates;
        }
    }

    return anchored;
}

namespace
{

// The batch acquisition's significance for a path in a precursor profile.
constexpr float significant_path_fraction = 0.125F;

// Takes the sidelobes of every significant LATER path off a precursor profile
//. powers[lag] is the earlier side with the anchored path's own sidelobes
// already removed; later_powers[d] is the profile d symbols behind the anchor,
// summed over later_segments of the segments powers sums. A later path counts
// as an earlier one does, a local peak of at least 1/8 of the anchored path,
// and takes far_sidelobes[lag + d] / far_sidelobes[0] of its power off every
// earlier lag.
void remove_later_path_sidelobes(std::span<float> powers, std::span<const float> later_powers, std::span<const float> far_sidelobes, std::size_t segments, std::size_t later_segments,
                                 std::size_t minimum_lag) noexcept
{
    if (later_segments == 0U || powers.empty() || far_sidelobes.empty() || far_sidelobes.front() <= 0.0F)
    {
        return;
    }

    const auto scale = as_real(segments) / as_real(later_segments);
    const auto main_power = powers.front();

    for (auto delay = minimum_lag; delay < later_powers.size(); ++delay)
    {
        const auto power = later_powers[delay] * scale;
        const auto before = delay + 1U < later_powers.size() ? later_powers[delay + 1U] * scale : 0.0F;
        const auto after = delay > minimum_lag ? later_powers[delay - 1U] * scale : 0.0F;

        if (power < significant_path_fraction * main_power || power < before || power < after)
        {
            continue;
        }

        for (std::size_t lag = 1U; lag < powers.size() && lag + delay < far_sidelobes.size(); ++lag)
        {
            powers[lag] = std::max(0.0F, powers[lag] - (far_sidelobes[lag + delay] / far_sidelobes.front()) * power);
        }
    }
}

} // namespace

// -----------------------------------------------------------------------------
// BodyReceiveStream::precursor_path_lag  (a weak earlier path no consensus group formed for)
// -----------------------------------------------------------------------------
// 50K view: A winner the consensus left on its own may still have an earlier path too
//   weak, at this sampling phase, for any single segment to clear the correlation floor
//. This measures the batch acquisition's step 5 precursor profile over the
//   preamble the ring holds and returns the lag of its strongest significant peak, so
//   maybe_commit_candidate can move the anchor there; 0 means none.
// Detailed view: The batch acquisition's Step 5 profile (anchor_to_precursor_path),
//   over the segments the ring still holds: each lag scored as the noncoherent sum of
//   the nine 32-chip block correlations of the frequency-corrected prefix, read on the
//   group's own T/2 half and summed over the segments from the group's earliest
//   detection to its body boundary, with the reference's own sidelobes removed. A
//   segment closer than maximum_lag to the ring's oldest symbol is skipped. Unlike the
//   batch, no single segment has to clear the correlation floor at the shifted start
//   (the walk): that floor is what a weak path fails at an unlucky sampling phase.
//   Instead a peak must stand clear of the profile's own noise floor (four times the
//   median of lags 2 and up) as well as of the batch's 1/8 significance, and the
//   strongest such local peak from max(3, anchor_minimum_path_delay_symbols) to
//   anchor_maximum_path_delay_symbols is chosen.
//   A LATER path's sidelobes are removed too. Anchored on the first of two paths
//   d symbols apart, the second path's structural sidelobe at offset 23 reads as a path
//   23 - d symbols ahead, where nothing was sent: 0.15 of the anchored path eleven
//   symbols ahead on a 5 ms row (d = 12). Moving the anchor onto it trains on no signal:
//   on a 2400V burst (phantom 0.136) the training's frequency race took a 4.15 Hz alias
//   against the acquisition's 1.09, the turbo seed's noise variance rose from 0.0017 to
//   1.19 and the turbo never converged; 150S and 300S bursts failed the same way. A
//   power floor cannot tell it from a real weak earlier path: on the same rows real ones
//   twelve symbols ahead stand at 0.16 to 0.35 and decode only when the anchor moves to
//   them. So the profile is also measured on the later side (from segments whose later
//   window has been written), and each significant later path's sidelobes,
//   far[lag + d] / far[0] of its power, come off every earlier lag before a peak is
//   chosen. The later side still holds the anchored path's own forward sidelobes,
//   unmodelled; a later path is taken only as a local peak of at least 1/8, and the
//   real weak paths above, at five and twelve symbols, still move the anchor. The
//   profile, normalized to lag 0, and the chosen peak go to the anchor report.
// 5th-grade view: Even when no single jingle from the first voice was loud enough, add
//   up all the faint jingles a little ahead of the loud one; if together they stand
//   out, the first voice is there. An echo's own echo is taken off first, so it is not
//   mistaken for that voice.
// -----------------------------------------------------------------------------
std::size_t BodyReceiveStream::precursor_path_lag(const ConsensusGroup& group) noexcept
{
    constexpr std::size_t block_chips = 32U;
    constexpr std::size_t blocks = body_preamble_acquisition_prefix_symbols / block_chips;
    constexpr float noise_floor_multiple = 4.0F;
    const std::span<const float> sidelobes{mPrecursorSidelobePowers};
    const auto maximum_lag = std::min<std::size_t>(mConfig.anchor_maximum_path_delay_symbols, sidelobes.size() - 1U);
    const auto minimum_lag = std::max<std::size_t>(3U, mConfig.anchor_minimum_path_delay_symbols);
    auto& diagnostics = mLastAnchorReport.anchor;

    if (minimum_lag > maximum_lag || sidelobes.front() <= 0.0F)
    {
        return 0U;
    }

    // The frequency-corrected reference, conjugated, in the scan scratch (unused once
    // a group is ready to commit).
    const auto frequency_radians = group.representative.frequency_offset_hz * two_pi / group.representative.symbol_rate_hz;
    const std::span<const IQSample> reference{mPrefixReference};
    const auto rotated = mWorkspace.symbol_scratch.first(reference.size());

    for (std::size_t index = 0U; index < rotated.size(); ++index)
    {
        rotated[index] = std::conj(reference[index] * std::polar(1.0F, frequency_radians * as_real(index)));
    }

    const auto oldest_valid = mWrittenSymbols > mRingSymbolCapacity ? mWrittenSymbols - mRingSymbolCapacity : 0U;
    // The profile: lag 0 (the anchored path) to maximum_lag, ahead of the anchor
    // (earlier paths) and behind it (later paths).
    std::array<float, precursor_profile_lags> profile{};
    std::array<float, precursor_profile_lags> later_profile{};
    const auto powers = std::span{profile}.first(maximum_lag + 1U);
    const auto later_powers = std::span{later_profile}.first(maximum_lag + 1U);
    std::size_t segments = 0U;
    std::size_t later_segments = 0U;

    // Adds the nine block correlation powers of the prefix starting at first_symbol.
    const auto add_block_powers = [&](std::size_t first_symbol, float& power) noexcept
    {
        for (std::size_t block = 0U; block < blocks; ++block)
        {
            IQSample correlation{};

            for (std::size_t chip = 0U; chip < block_chips; ++chip)
            {
                const auto index = block * block_chips + chip;
                correlation += candidate_symbol_at(first_symbol + index, group.early_half) * rotated[index];
            }

            power += std::norm(correlation);
        }
    };

    for (auto start = group.earliest_segment; start + body_preamble_acquisition_prefix_symbols <= group.first_body_symbol; start += body_preamble_segment_symbols)
    {
        if (start < oldest_valid + maximum_lag)
        {
            continue;
        }

        ++segments;

        for (std::size_t lag = 0U; lag < powers.size(); ++lag)
        {
            add_block_powers(start - lag, powers[lag]);
        }

        if (start + maximum_lag + body_preamble_acquisition_prefix_symbols <= mWrittenSymbols)
        {
            ++later_segments;

            for (std::size_t lag = minimum_lag; lag < later_powers.size(); ++lag)
            {
                add_block_powers(start + lag, later_powers[lag]);
            }
        }
    }

    diagnostics.precursor_segments = segments;

    if (segments == 0U || powers.front() <= 0.0F)
    {
        return 0U;
    }

    for (std::size_t lag = 1U; lag < powers.size(); ++lag)
    {
        powers[lag] = std::max(0.0F, powers[lag] - (sidelobes[lag] / sidelobes.front()) * powers.front());
    }

    remove_later_path_sidelobes(powers, later_powers, std::span<const float>{mPrecursorFarSidelobePowers}, segments, later_segments, minimum_lag);

    const auto main_power = powers.front();
    std::ranges::transform(powers, powers.begin(), [main_power](float power) noexcept { return power / main_power; });
    std::ranges::copy(powers, diagnostics.precursor_powers.begin());

    // The noise floor: the median of the profile past the main path's first sidelobe.
    std::array<float, precursor_profile_lags> floor_storage{};
    const auto floor = std::span{floor_storage}.first(powers.size() - 2U);
    std::ranges::copy(powers.subspan(2U), floor.begin());
    const auto middle = floor.begin() + static_cast<std::ptrdiff_t>(floor.size() / 2U);
    std::ranges::nth_element(floor, middle);
    const auto threshold = std::max(significant_path_fraction, noise_floor_multiple * *middle);

    // The strongest qualifying peak: on a channel of at most two paths (every Table
    // 10.1 row) it is the other path; a marginal spurious peak further out does not
    // displace it.
    std::size_t chosen = 0U;

    for (auto lag = minimum_lag; lag < powers.size(); ++lag)
    {
        const auto before = lag + 1U < powers.size() ? powers[lag + 1U] : 0.0F;
        const auto after = powers[lag - 1U];

        if (powers[lag] >= threshold && powers[lag] >= before && powers[lag] >= after && (chosen == 0U || powers[lag] > powers[chosen]))
        {
            chosen = lag;
        }
    }

    diagnostics.precursor_candidates = chosen != 0U ? 1U : 0U;
    diagnostics.precursor_lag = chosen;
    diagnostics.precursor_fraction = chosen != 0U ? powers[chosen] : 0.0F;
    return chosen;
}

// -----------------------------------------------------------------------------
// BodyReceiveStream::maybe_commit_candidate  (the commit decision: look-ahead, anchor, report, commit)
// -----------------------------------------------------------------------------
// 50K view: Once the strongest consensus group's preamble has been scanned in full,
//   confirm its body start, anchor it on the earliest path of the transmission, fill the
//   anchor report and commit it. Groups whose boundary passed without winning are dropped.
// Detailed view: Runs in acquire with at least one group. The best group has the most
//   supporters (then the larger correlation sum, then the larger best correlation). At
//   its decision point (group_decided: the boundary passed by the margin and every
//   segment start scanned) mCommitPending is set, and from then on the front end runs as
//   if the commit had been made (update_timing_rate_mode), so the look-ahead's wait
//   changes no symbol the receiver trains on. The commit itself waits for
//   group_ready (the prefix at the claimed body start has arrived); while that prefix
//   still correlates (body_start_is_preamble) the countdown was read low, so the start
//   moves on one segment and the decision waits again. With anchor_earliest_path a ready
//   group is anchored: resolve_committed_anchor moves to an earlier same-mode group
//   inside the path-delay window, and when none formed, precursor_path_lag can still move
//   the boundary, the earliest segment and the representative segment back to a weak
//   earlier path. After a consensus re-anchor the training span may reach back to
//   the winner's earliest detection, shifted to the anchored alignment. The report
//   records the anchored group, its T/2 half, the front end's phase-search moves at
//   detection and at commit, the winner it displaced and the look-ahead's advances; then
//   the groups are cleared and commit_candidate runs. While the best group is not ready,
//   every group whose boundary passed is stale and dropped (candidates_rejected), except
//   one that may be the earlier path of a group still pending; with no group left the
//   stream returns to search.
// 5th-grade view: When the countdown says the message should be starting, check that the
//   jingle has really stopped there, make sure you follow the first voice and not an
//   echo, write down what you decided, and start tuning in.
// -----------------------------------------------------------------------------
Status BodyReceiveStream::maybe_commit_candidate(BodyReceiveEventSink& sink) noexcept
{
    if (mState != BodyReceiveState::acquire || mGroupCount == 0U)
    {
        return Status::success();
    }

    const auto best = best_group_index();

    if (!mCommitPending && group_decided(mGroups[best]))
    {
        // The decision the stream used to make here; the commit itself waits for the prefix at
        // the start (group_ready), and the front end runs as committed from now on.
        mCommitPending = true;
    }

    if (group_ready(mGroups[best]) && body_start_is_preamble(mGroups[best]))
    {
        // The countdown was read low: the body starts at least one segment later. Move the
        // claimed start on and make the decision again once the prefix there has arrived.
        mGroups[best].first_body_symbol += body_preamble_segment_symbols;
        ++mBodyStartAdvances;
        ++mCounters.body_start_advances;
        return Status::success();
    }

    if (group_ready(mGroups[best]))
    {
        std::size_t anchored = best;
        mLastAnchorReport = BodyReceiveAnchorReport{};

        if (mConfig.anchor_earliest_path)
        {
            anchored = resolve_committed_anchor(best);
        }

        auto group = mGroups[anchored];

        if (mConfig.anchor_earliest_path && anchored == best)
        {
            // No earlier group formed, but an earlier path can still be there: one
            // too weak, at this sampling phase, for any single segment to clear the
            // correlation floor (2-path Table rows, a path at 0.57 of the
            // anchored one and every segment of it near 0.2). Anchoring on the later
            // path leaves the earlier one outside the seed's precursor support. The
            // noncoherent precursor profile over every preamble segment sees it at
            // every phase; move the anchor to it, as a consensus group there would.
            const auto lag = precursor_path_lag(group);

            if (lag != 0U && group.earliest_segment >= lag && group.representative_segment >= lag)
            {
                group.first_body_symbol -= lag;
                group.earliest_segment -= lag;
                group.representative_segment -= lag;
                mLastAnchorReport.anchor.reanchored = true;
                mLastAnchorReport.anchor.reanchored_lag = lag;
            }
        }

        if (anchored != best)
        {
            // The winner's earliest detection, shifted to the anchored
            // alignment, is a preamble segment of the same transmission seen
            // through the earlier path: let the training span reach back to
            // it, not only to the earlier path's own first clean segment.
            const auto& winner = mGroups[best];
            const auto delta = winner.first_body_symbol - group.first_body_symbol;

            if (winner.earliest_segment >= delta)
            {
                group.earliest_segment = std::min(group.earliest_segment, winner.earliest_segment - delta);
            }
        }

        auto& report = mLastAnchorReport;
        report.valid = true;
        report.mode = group.representative.recognition.mode;
        report.first_body_symbol = group.first_body_symbol;
        const auto preamble_symbols = body_preamble_segments(report.mode.interleave) * body_preamble_segment_symbols;
        report.first_preamble_symbol = group.first_body_symbol >= preamble_symbols ? group.first_body_symbol - preamble_symbols : 0U;
        report.representative_segment = group.representative_segment;
        report.supporting_segments = group.supporting_segments;
        report.frequency_offset_hz = group.representative.frequency_offset_hz;
        report.normalized_correlation = group.representative.normalized_correlation;
        report.early_half = group.early_half;
        report.phase_search_moves_at_detection = group.phase_search_moves;
        report.phase_search_moves_at_commit = mFrontend.phase_search_moves();
        report.preamble_countdown = group.representative.preamble_countdown;
        report.winner_first_body_symbol = mGroups[best].first_body_symbol;
        report.winner_supporting_segments = mGroups[best].supporting_segments;
        report.body_start_advances = mBodyStartAdvances;
        clear_candidates();
        return commit_candidate(group, sink);
    }

    // Non-winning groups whose boundary passed are stale; drop them so a
    // false early group cannot linger past a later real preamble - except,
    // under the earliest-path rule, a decided group that may be the earlier
    // path of a group still pending (its boundary passes first).
    std::array<bool, consensus_capacity> keep{};

    for (std::size_t index = 0U; index < mGroupCount; ++index)
    {
        keep[index] = !group_ready(mGroups[index]) || (mConfig.anchor_earliest_path && earlier_path_of_pending_group(index));
    }

    std::size_t kept = 0U;

    for (std::size_t index = 0U; index < mGroupCount; ++index)
    {
        if (keep[index])
        {
            mGroups[kept++] = mGroups[index];
        }
        else
        {
            ++mCounters.candidates_rejected;
        }
    }

    mGroupCount = kept;

    if (mGroupCount == 0U)
    {
        mCommitPending = false;
        mState = BodyReceiveState::search;
    }

    return Status::success();
}

Status BodyReceiveStream::fail_training() noexcept
{
    ++mCounters.training_failures;
    mState = BodyReceiveState::search;
    return Status::success();
}

// -----------------------------------------------------------------------------
// BodyReceiveStream::select_candidate_half  (put the front end on the committed group's T/2 half)
// -----------------------------------------------------------------------------
// 50K view: At commit, make the rest of the burst read at the phase its preamble was
//   detected on, so the later segments and the training read at one phase. An on-time
//   win moves nothing. On an early-half win the front end's next decision point moves
//   back half a symbol, so every symbol it produces from now on is on the winning phase,
//   and the samples already in the ring are read one half sample earlier up to that
//   point. Returns the oldest symbol the training may read.
// Detailed view: The alignment is cleared first. For an early win the front end moves
//   (select_early_half) and the seam is mWrittenSymbols: the pipeline commits only after
//   every produced symbol has been appended, so that is the absolute index of the first
//   symbol on the new phase. The front end's own return value is not used: its symbol
//   counter restarts at zero on a discontinuity or an abort, while the ring and tap
//   indices stay absolute. Before the seam BodyReceiveTimingAlignment maps logical half
//   h to raw h - 1, one half sample before its symbol's raw pair, so the oldest symbol
//   the ring still serves is one after the ring's oldest for an early win.
// 5th-grade view: If the clearer snapshot was the earlier one of each pair, nudge the
//   recorder half a beat earlier from now on, and read the older snapshots shifted to
//   match.
// -----------------------------------------------------------------------------
std::uint64_t BodyReceiveStream::select_candidate_half(bool early_half) noexcept
{
    mTimingAlignment = {};
    if (early_half)
    {
        (void)mFrontend.select_early_half();
        // All produced symbols have been appended before the pipeline commits.
        // Ring and tap indices stay absolute when the frontend counter resets.
        mTimingAlignment = {mWrittenSymbols, true};
    }
    // An early pair reaches one half sample before its symbol's raw pair.
    const auto oldest = mWrittenSymbols > mRingSymbolCapacity ? mWrittenSymbols - mRingSymbolCapacity : 0U;
    return oldest + (early_half ? 1U : 0U);
}

// -----------------------------------------------------------------------------
// BodyReceiveStream::commit_candidate  (lock the anchored acquisition group + arm training)
// -----------------------------------------------------------------------------
// 50K view: Commit to the group maybe_commit_candidate anchored and start preamble
//   training: put the front end on the group's T/2 half, copy the training span and the
//   delay-spread estimator's span out of the ring, set the burst's input gain, and arm
//   the resumable training on the default (short) geometry.
// Detailed view: select_candidate_half moves the front end onto an early-half win and
//   returns the oldest symbol the ring can still serve at the aligned phase. The training
//   span is the known preamble before the boundary (back to the group's earliest
//   segment), bounded by the ring and by maximum_training_symbols, in whole segments;
//   with no whole segment the training fails. The span is copied at T/2 through the
//   alignment, and one input gain measured on it brings the burst to the reference power.
//   The estimator copy is the full retained preamble (on-time symbols, bounded by
//   symbol_scratch, at least the training span). The gain factor is applied to the ring
//   from the earlier of the two windows (an aligned half index) to the present, and the
//   host tap hears from which symbol its copy follows. The representative's carrier
//   phase is re-referenced to the start of the training span, and the context
//   finalize_preamble_training needs is saved.
// 5th-grade view: Say "this is the station", turn to the clearer snapshot, keep a copy of
//   the jingles heard so far, set the volume, and start dialing in.
// -----------------------------------------------------------------------------
Status BodyReceiveStream::commit_candidate(const ConsensusGroup& group, [[maybe_unused]] BodyReceiveEventSink& sink) noexcept
{
    mState = BodyReceiveState::preamble;
    mTrainingStridesMarked = 0U; // the training's first stride is the next one (run_pipeline)
    const auto oldest_valid = select_candidate_half(group.early_half);
    const auto mode = group.representative.recognition.mode;

    const auto elapsed_known = group.first_body_symbol - group.earliest_segment;
    const auto ring_available = group.first_body_symbol > oldest_valid ? group.first_body_symbol - oldest_valid : 0U;
    auto span = clamp_to_size(std::min(elapsed_known, ring_available), maximum_training_symbols);
    span -= span % body_preamble_segment_symbols;

    if (span == 0U)
    {
        return fail_training();
    }

    const auto train_first = group.first_body_symbol - span;
    auto training = mWorkspace.training_half_symbols.first(2U * span);

    for (std::size_t index = 0U; index < training.size(); ++index)
    {
        training[index] = half_symbol_at(2U * train_first + index);
    }

    // Per-burst input normalisation (input_normalization.hpp):
    // one total gain, measured on the training span, brings the burst to the
    // reference power. The retained samples may still carry the previous
    // burst's gain (a new preamble found inside the ring by the new-preamble hand-off, or
    // a failed training), so the raw power is recovered through the gain in
    // force and only the factor from the old total to the new one is applied:
    // here to the training copy; below (once the estimator window is known) to
    // the ring from the earlier of the two windows to the present, so the
    // estimator copy and the body reads see one level; and by append_symbol to
    // every later sample. The gain is never reset between bursts, so consecutive
    // parts of a burst can never sit at different levels.
    const auto previous_gain = mInputGain;
    mInputGain = input_normalization_gain(training, previous_gain);
    const auto gain_factor = mInputGain / previous_gain;
    mCounters.last_input_gain = mInputGain;

    for (auto& sample : training)
    {
        sample *= gain_factor;
    }

    // Freeze the FULL retained preamble (on-time symbols) for
    // the delay-spread geometry decision, not just the equalizer training tail.
    // The batch reference integrates the whole preamble; a 1 Hz-faded 5 ms echo
    // (2400V) sits below the significance fraction across any single ~0.6 s
    // training window on ~5% of realizations and collapses to the short
    // geometry. Frozen here, timing-stable like the training copy above, and
    // bounded by the estimator scratch so an embedded profile with the reference
    // symbol_scratch degrades to the training window with no behaviour change.
    auto estimator_symbols = clamp_to_size(std::min(elapsed_known, ring_available), mWorkspace.symbol_scratch.size());
    estimator_symbols -= estimator_symbols % body_preamble_segment_symbols;

    if (estimator_symbols < span)
    {
        estimator_symbols = span;
    }

    mPreambleEstimatorSpan = estimator_symbols;
    const auto estimator_first = group.first_body_symbol - estimator_symbols;

    // Input normalisation, part two: apply the factor to the ring from the
    // earlier of the training and estimator windows to the present (bounded by
    // the ring), and tell the host tap from which symbol its retained copy must
    // follow with the same factor.
    {
        const auto scale_first = mTimingAlignment.half_index(2U * std::min(train_first, estimator_first)) / 2U;
        const auto ring_half_size = static_cast<std::uint64_t>(mRingHalfMask) + 1U;
        const auto written_half = 2U * mWrittenSymbols;
        const auto oldest_half = written_half > ring_half_size ? written_half - ring_half_size : 0U;

        for (auto half = std::max<std::uint64_t>(2U * scale_first, oldest_half); half < written_half; ++half)
        {
            mWorkspace.half_symbol_ring[half_symbol_slot(half, mRingHalfMask)] *= gain_factor;
        }

        if (mBurstTap != nullptr)
        {
            mBurstTap->on_input_gain(scale_first, gain_factor);
        }
    }

    for (std::size_t index = 0U; index < mPreambleEstimatorSpan; ++index)
    {
        mWorkspace.symbol_scratch[index] = half_symbol_at(2U * (estimator_first + index) + 1U);
    }

    auto expected = mWorkspace.expected_tribits.first(span);

    if (!generate_body_preamble_tail(mode, span / body_preamble_segment_symbols, expected).is_ok())
    {
        return fail_training();
    }

    // The representative's carrier phase is referenced at its own segment
    // start; re-reference it to the start of the training span.
    const auto frequency_radians = group.representative.frequency_offset_hz * two_pi / group.representative.symbol_rate_hz;
    const auto segment_delta = as_real(narrow<std::int64_t>(train_first) - narrow<std::int64_t>(group.representative_segment));
    BodyAcquisition local = group.representative;
    local.first_preamble_symbol = 0U;
    local.detected_segment_symbol = 0U;
    local.first_body_symbol = span;
    local.preamble_start_in_buffer = true;
    local.carrier_phase_radians = wrap_stream_phase(group.representative.carrier_phase_radians + frequency_radians * segment_delta);

    // Save the context finalize_preamble_training needs, then configure
    // the default geometry and ARM the resumable training. process_preamble
    // advances it a bounded quota of symbol-updates per audio callback so no
    // single callback blocks on the 100-290 ms training work.
    mPreambleMode = mode;
    mPreambleLocal = local;
    mPreambleSpan = span;
    mPreambleFirstBodySymbol = group.first_body_symbol;
    mPreambleSymbolRateHz = group.representative.symbol_rate_hz;
    mPreambleGeometry = select_body_receiver_geometry(0U);
    mPreambleReconfigured = false;
    mPreambleDelaySpread = 0U;
    mPreambleDelaySpreadEstimated = false;

    const auto feedback_taps = mode.data_rate == DataRate::bps75 ? 0U : mPreambleGeometry.feedback_taps;
    const auto configure_status = mReceiver.configure_fractionally_spaced(mPreambleGeometry.feedforward_taps, feedback_taps, body_receiver_equalizer_step_for(mode.data_rate),
                                                                          body_receiver_carrier_proportional_gain, body_receiver_carrier_integral_gain, mPreambleGeometry.cursor);

    if (!configure_status.is_ok() || !mReceiver.begin_preamble_training(training, 2U, expected, local).is_ok())
    {
        return fail_training();
    }

    return Status::success();
}

// The preamble training's first two strides after a commit: with no budget the training
// finishes in the first, or in the second after a long-delay retrain, and the begin's lag
// counts from there.
void BodyReceiveStream::mark_training_stride() noexcept
{
    if (mTrainingStridesMarked == mTrainingStrideEnds.size())
    {
        return;
    }
    ::modem::common::at(mTrainingStrideEnds, ::modem::common::to_offset(mTrainingStridesMarked)) = mConsumedSamples;
    ::modem::common::at(mTrainingStrideSymbols, ::modem::common::to_offset(mTrainingStridesMarked)) = mWrittenSymbols;
    ++mTrainingStridesMarked;
}

// -----------------------------------------------------------------------------
// BodyReceiveStream::process_preamble  (advance the resumable training within the callback budget)
// -----------------------------------------------------------------------------
// 50K view: Pump the preamble training a bounded quota at a time, so no single audio
//   callback blocks on the 100-290 ms of training work, and finalize it when it completes.
// Detailed view: Each step_preamble_training call advances preamble_training_quota (64)
//   symbol-updates of the sliced training and its frequency-race escalation. With a cycle
//   counter and a nonzero preamble_callback_budget_cycles the loop yields once the budget
//   is spent and resumes on the next stride. Draining several bounded steps per callback,
//   rather than exactly one, completes the escalation in far fewer strides, so far less
//   body backs up in the half-symbol ring during the training. With no cycle counter or a
//   zero budget the loop drains to completion in one callback (byte-identical decode and
//   ring-safe), the host-replay default. A failed training returns to search; a complete
//   one goes to finalize_preamble_training.
// 5th-grade view: Turn the tuning dial a little each heartbeat until it is set, without
//   ever holding up the show.
// -----------------------------------------------------------------------------
Status BodyReceiveStream::process_preamble(BodyReceiveEventSink& sink) noexcept
{
    const auto budget = mConfig.preamble_callback_budget_cycles;
    const auto bounded = budget != 0U && mConfig.cycle_counter != nullptr;
    const auto started_at = bounded ? mConfig.cycle_counter() : 0U;

    for (;;)
    {
        const auto outcome = mReceiver.step_preamble_training(preamble_training_quota);

        if (outcome == BodyAdaptiveReceiver::PreambleStepOutcome::failed)
        {
            return fail_training();
        }

        if (outcome == BodyAdaptiveReceiver::PreambleStepOutcome::complete)
        {
            return finalize_preamble_training(sink);
        }

        // Still running. Keep pumping within this callback until the budget is
        // spent, then yield and resume on the next stride.
        if (bounded && (mConfig.cycle_counter() - started_at) >= budget)
        {
            return Status::success();
        }
    }
}

// -----------------------------------------------------------------------------
// BodyReceiveStream::finalize_preamble_training  (geometry decision + DCD)
// -----------------------------------------------------------------------------
// 50K view: When training completes, choose the equalizer geometry and assert DCD.
// Detailed view: Estimate the delay spread over the FULL retained preamble (frozen at
//   commit) with the training-selected frequency; if the geometry it selects differs,
//   reconfigure and arm a second resumable training, staying in preamble. Then set up the
//   block plan, the interleaver's inverse load step, the payload and DCD-hold block limits
//   and the probe-health window. An installed burst tap hears on_burst_begin with the
//   burst context: the plan, the trained geometry, the training frequency, the delay
//   spread, the input gain, the begin's lag, the preamble tail, the CIR seed where the
//   engine is compiled in, and the timing alignment, which the host applies to its
//   tapped T/2 history before reading it. Then dcd_asserted (with the mode) and
//   state = body; a sink that rejects dcd_asserted ends the burst at once (the tap still
//   hears its end) and re-arms search.
// 5th-grade view: Once tuned, pick the right cleanup tool for how echoey it is and
//   announce "locked on."
// -----------------------------------------------------------------------------
Status BodyReceiveStream::finalize_preamble_training(BodyReceiveEventSink& sink) noexcept
{
    const auto mode = mPreambleMode;
    const auto span = mPreambleSpan;
    auto training = mWorkspace.training_half_symbols.first(2U * span);
    auto expected = mWorkspace.expected_tribits.first(span);

    if (!mPreambleReconfigured)
    {
        // Delay-spread geometry selection uses the training-selected frequency;
        // neither the acquisition nor cheap differential refinement is reliable
        // on every governed fading realization. Source the estimator from the
        // frozen preamble copy: the live capture ring advances between resumable
        // steps and cannot be a timing-independent source for this decision.
        // The full retained preamble was frozen into symbol_scratch at commit
        // (on-time symbols); estimate the delay spread over all of it with the
        // training-refined frequency. Integrating every preamble segment - as
        // the batch reference does - is what makes a slow-fading long-delay echo
        // register reliably rather than on ~95% of realizations.
        auto estimator_scratch = mWorkspace.symbol_scratch.first(mPreambleEstimatorSpan);

        auto estimator_acquisition = mPreambleLocal;
        estimator_acquisition.detected_segment_symbol = 0U;
        estimator_acquisition.first_body_symbol = mPreambleEstimatorSpan;
        estimator_acquisition.frequency_offset_hz = mReceiver.selected_training_frequency_radians() * mPreambleSymbolRateHz / two_pi;
        const auto delay_spread = estimate_body_preamble_delay_spread(estimator_scratch, estimator_acquisition);

        if (delay_spread)
        {
            mPreambleDelaySpread = delay_spread.value();
            mPreambleDelaySpreadEstimated = true;
            const auto selected_geometry = select_body_receiver_geometry(delay_spread.value());

            if (selected_geometry.feedforward_taps != mPreambleGeometry.feedforward_taps || selected_geometry.cursor != mPreambleGeometry.cursor)
            {
                // Long-delay geometry: reconfigure and arm a second resumable
                // training; stay in the preamble state to advance it per callback.
                mPreambleGeometry = selected_geometry;
                mPreambleReconfigured = true;
                const auto feedback_taps = mode.data_rate == DataRate::bps75 ? 0U : mPreambleGeometry.feedback_taps;
                const auto configure_status = mReceiver.configure_fractionally_spaced(mPreambleGeometry.feedforward_taps, feedback_taps, body_receiver_equalizer_step_for(mode.data_rate),
                                                                                      body_receiver_carrier_proportional_gain, body_receiver_carrier_integral_gain, mPreambleGeometry.cursor);

                if (!configure_status.is_ok() || !mReceiver.begin_preamble_training(training, 2U, expected, mPreambleLocal).is_ok())
                {
                    return fail_training();
                }

                return Status::success();
            }
        }
    }

    const auto plan = body_block_plan(mode);

    if (!plan)
    {
        return fail_training();
    }

    mPlan = plan.value();

    if (mPlan.mode.data_rate != DataRate::bps4800)
    {
        const WaveformConfig waveform_config{WaveformFamily::serial_tone, mPlan.mode.data_rate, mPlan.mode.interleave, ChannelSidebandPolicy::detect};
        const auto interleaver = interleaver_for(waveform_config);

        if (!interleaver)
        {
            return fail_training();
        }

        mInterleaverSpec = interleaver.value();
        mInverseLoadIncrement = 0U;

        for (std::size_t inverse = 1U; inverse < mInterleaverSpec.rows; ++inverse)
        {
            if ((inverse * mInterleaverSpec.load_row_increment) % mInterleaverSpec.rows == 1U)
            {
                mInverseLoadIncrement = inverse;
                break;
            }
        }

        if (mInverseLoadIncrement == 0U)
        {
            return fail_training();
        }
    }

    mFirstBodySymbol = mPreambleFirstBodySymbol;
    mBodyHalfSymbolShift = 0;
    mCaptureRelockPending = false;
    mCaptureGapDuringBurst = false;
    mCaptureGapFirstSymbol = 0U;
    mCaptureGapPreviousShift = 0;
    mCaptureGapLowerBoundFrames = 0U;
    mBlockLimit = (mConfig.maximum_payload_octets * 8U + body_eom_bits + body_flush_bits + mPlan.information_bits - 1U) / mPlan.information_bits;
    mDcdHoldBlockLimit = 0U;
    mDcdHoldPending = false;

    if (mConfig.dcd_hold_equivalent_octets != 0U)
    {
        const auto hold_bits = mConfig.dcd_hold_equivalent_octets * 8U + body_eom_bits + body_flush_bits;
        const auto budget_blocks = hold_bits / mPlan.information_bits + (hold_bits % mPlan.information_bits != 0U ? 1U : 0U);
        // Let at least one complete bank drain before enforcing the deadline.
        // At high rates the character-equivalent interval can be shorter than
        // the first interleaver block, which can contain a valid EOM.
        mDcdHoldBlockLimit = std::max<std::size_t>(2U, budget_blocks);
    }
    mBlockIndex = 0U;
    mFramesPerBlock = mPlan.unknown_symbols_per_probe != 0U ? mPlan.data_channel_symbols / mPlan.unknown_symbols_per_probe : 0U;
    mProbeHealthWindow.reset(quality_frame_symbols(mPlan), quality_window_symbols(mPlan));
    mBodyFramesObserved = 0U;
    mProbeHealthDeadlineFrame = 0U;
    mProbeHealthPending = false;
    mGroupInBlock = 0U;

    // The host burst tap learns the burst here: the plan and
    // the geometry are final (a long-delay retrain has already happened), the
    // preamble seed is the winner's, and no body symbol has been equalized,
    // so the seed copy is the training epoch's rather than a mid-walk state.
    if (mBurstTap != nullptr)
    {
        BodyReceiveBurstContext burst{};
        burst.mode = mode;
        burst.plan = mPlan;
        burst.first_body_symbol = mFirstBodySymbol;
        burst.timing_alignment = mTimingAlignment;
        burst.block_limit = mBlockLimit;
        burst.dcd_hold_block_limit = mDcdHoldBlockLimit;
        burst.feedforward_taps = mReceiver.equalizer().feedforward_taps();
        burst.cursor = mReceiver.equalizer().cursor();
        burst.training_frequency_hz = mReceiver.selected_training_frequency_radians() * mPreambleSymbolRateHz / two_pi;
        burst.delay_spread_symbols = mPreambleDelaySpread;
        burst.delay_spread_estimated = mPreambleDelaySpreadEstimated;
        burst.input_gain = mInputGain;
        // A training with no budget finishes here in its first stride, or its second after a
        // long-delay retrain: the lag is how far past that stride this one finished.
        const std::size_t unbudgeted = mPreambleReconfigured ? 1U : 0U;
        if (mTrainingStridesMarked > unbudgeted)
        {
            burst.begin_lag_samples = mConsumedSamples - ::modem::common::at(mTrainingStrideEnds, ::modem::common::to_offset(unbudgeted));
            burst.begin_lag_symbols = mWrittenSymbols - ::modem::common::at(mTrainingStrideSymbols, ::modem::common::to_offset(unbudgeted));
        }
        const auto tail = expected.last(std::min<std::size_t>(span, 64U));
        burst.preamble_tail = BitSpan(tail);
#if M110_BODY_RECEIVER_CIR_ENGINE
        burst.seed = mReceiver.cir_channel_seed();
#endif
        mBurstTap->on_burst_begin(burst);
    }

    mReceiver.begin_block_frames(mFrameState);
    mDemapRandomizer.reset();
    mDemapBitIndex = 0U;
    mConsecutiveBadFrames = 0U;
    mBankEntries = mPlan.mode.data_rate == DataRate::bps4800 ? mPlan.information_bits : mPlan.information_bits * 2U;
    mActiveBank = 0U;
    mBankReady = false;
    mDrainIndex = 0U;
    std::fill_n(mWorkspace.metric_bank.begin(), mBankEntries, std::int8_t{});
    mViterbi.restart(0U);
    mEomWindow = 0U;
    mDecodedBits = 0U;
    mPendingByte = 0U;
    mPendingByteBits = 0U;
    mPayloadOctets = 0U;
    mStagingSize = 0U;
    mReleaseReason = BodyReceiveFault::none;
    mReleaseFaultReported = false;
    mEomFound = false;

    BodyReceiveEvent event{};
    event.type = BodyReceiveEventType::dcd_asserted;
    event.mode = mode;

    if (!sink.on_event(event).is_ok())
    {
        ++mCounters.data_overflows;

        // A burst the tap was told about but that never reaches the body
        // still ends, so the tap's begin/end pairing holds on this path too.
        if (mBurstTap != nullptr)
        {
            mBurstTap->on_burst_ended(BodyReceiveBurstEnd{BodyReceiveFault::data_overflow, false, 0U, 0U, 0U});
        }

        return rearm_search();
    }

    mState = BodyReceiveState::body;
    return Status::success();
}

// -----------------------------------------------------------------------------
// BodyReceiveStream::process_body  (equalize the body frame by frame -> soft bits)
// -----------------------------------------------------------------------------
// 50K view: Equalize each data frame and turn it into soft bits in the metric bank.
// Detailed view: process_probe_frame (or process_75_group for 75 bps) calls
//   BodyAdaptiveReceiver::equalize_frame (train on the trailing probe, collapse
//   retrain if lost); dewhiten + soft-demap the unknown symbols; place_soft_bit
//   quantizes them into the bank; finish_block closes an interleaver block and fires
//   on_block_complete. Bounded by frame_budget_per_call.
// 5th-grade view: Transcribe the show a sentence at a time, re-tuning on each
//   checkpoint phrase.
// -----------------------------------------------------------------------------
Status BodyReceiveStream::process_body() noexcept
{
    if (mCaptureRelockPending)
    {
        attempt_capture_relock();
        return Status::success();
    }

    for (std::size_t budget = 0U; budget < frame_budget_per_call && mState == BodyReceiveState::body; ++budget)
    {
        const auto before = mPlan.mode.data_rate == DataRate::bps75 ? mGroupInBlock + mBlockIndex * mPlan.data_channel_symbols : mFrameState.frame_index + mBlockIndex * mFramesPerBlock;

        if (mPlan.mode.data_rate == DataRate::bps75)
        {
            process_75_group();
        }
        else
        {
            process_probe_frame();
        }

        const auto after = mPlan.mode.data_rate == DataRate::bps75 ? mGroupInBlock + mBlockIndex * mPlan.data_channel_symbols : mFrameState.frame_index + mBlockIndex * mFramesPerBlock;

        if (after == before)
        {
            break;
        }
    }

    return Status::success();
}

void BodyReceiveStream::attempt_capture_relock() noexcept
{
    if (mPlan.mode.data_rate == DataRate::bps75)
    {
        attempt_capture_relock_75();
        return;
    }
    const auto erase_frame = [this]() noexcept
    {
        for (std::size_t symbol = 0U; symbol < mPlan.unknown_symbols_per_probe; ++symbol)
        {
            for (std::size_t bit = 0U; bit < mPlan.information_bits_per_channel_symbol; ++bit)
            {
                place_soft_bit(0.0F); // no information from the missing span
            }
        }
        for (std::size_t symbol = 0U; symbol < mPlan.frame_symbols(); ++symbol)
        {
            mFrameState.randomizer.advance();
            mDemapRandomizer.advance();
        }
        ++mFrameState.frame_index;
    };
    if (mBlockIndex < mCaptureRelockTargetBlock)
    {
        if (mBankReady)
        {
            return;
        }
        while (mFrameState.frame_index < mFramesPerBlock)
        {
            erase_frame();
        }
        mReceiver.end_block_frames(mFrameState);
        finish_block();
        return;
    }
    if (mBlockIndex != mCaptureRelockTargetBlock)
    {
        ++mCounters.capture_relock_failures;
        mCaptureRelockPending = false;
        begin_release(BodyReceiveFault::stream_discontinuity);
        return;
    }
    const auto frame_symbols = mPlan.frame_symbols();
    const auto block_first = mFirstBodySymbol + mBlockIndex * mPlan.transmitted_symbols;
    const auto target_first = block_first + mCaptureRelockTargetFrame * frame_symbols;
    const auto preferred_shift = mBodyHalfSymbolShift - static_cast<int>((mCaptureGapEstimateFrames + 5U) / 10U);
    constexpr int search_radius_half_symbols = 160; // +/- 80 channel symbols
    constexpr int maximum_gap_half_symbols = 480;   // 100 ms at 48 kHz
    // Keep the reported step as the first hypothesis. A periodic probe alias
    // can tie it when the whole zero-to-estimate interval is searched at once.
    const auto reported_shift = mBodyHalfSymbolShift - static_cast<int>(mCaptureGapEstimateFrames / 10U);
    const auto latest_allowed_shift = mBodyHalfSymbolShift - static_cast<int>(mCaptureGapLowerBoundFrames / 10U);
    const auto minimum_shift = preferred_shift - search_radius_half_symbols;
    const auto maximum_shift = std::min(reported_shift, preferred_shift + search_radius_half_symbols);
    const auto required_half = 2U * (target_first + 2U * frame_symbols) + 480U;
    if (2U * mWrittenSymbols < required_half)
    {
        return;
    }

    const auto written_half = 2U * mWrittenSymbols;
    const auto oldest_half = written_half > mWorkspace.half_symbol_ring.size() ? written_half - mWorkspace.half_symbol_ring.size() : 0U;
    auto lock = search_body_probes({mWorkspace.half_symbol_ring, oldest_half, written_half, true}, block_first, mPlan, mCaptureRelockTargetFrame, minimum_shift, maximum_shift,
                                   mReceiver.carrier_tracker().frequency_radians_per_symbol(), preferred_shift);
    // A short low-rate burst can give a two-row average just below 0.6 even
    // when the reported-gap neighborhood has one clear peak. Preserve that
    // local evidence before expanding to distant periodic aliases.
    const bool primary_confident = lock.found && !lock.ambiguous && (lock.score >= 0.6F || (lock.score >= 0.55F && lock.runner_up_score < 0.5F * lock.score));
    bool selected_confident = primary_confident;
    if (!primary_confident)
    {
        // The engine can undercount a long interruption. Search the remaining
        // physically possible negative span without its zero-shift aliases.
        lock = search_body_probes({mWorkspace.half_symbol_ring, oldest_half, written_half, true}, block_first, mPlan, mCaptureRelockTargetFrame, mBodyHalfSymbolShift - maximum_gap_half_symbols,
                                  reported_shift, mReceiver.carrier_tracker().frequency_radians_per_symbol(), preferred_shift);
        selected_confident = lock.found && lock.score >= 0.6F && !lock.ambiguous;
    }
    // A notice can overstate the net loss, including a zero-step notice. Score
    // those phases independently, stopping at the device-position bound.
    // A timing-only notice can have a zero-step hypothesis; a firm position
    // jump cannot. Preserve the larger-loss hypothesis on long, near-tied
    // aliases: probes alone cannot settle a whole-frame timing ambiguity.
    if (reported_shift < latest_allowed_shift)
    {
        const auto shorter = search_body_probes({mWorkspace.half_symbol_ring, oldest_half, written_half, true}, block_first, mPlan, mCaptureRelockTargetFrame, reported_shift + 1, latest_allowed_shift,
                                                mReceiver.carrier_tracker().frequency_radians_per_symbol(), preferred_shift);
        const bool shorter_confident = shorter.found && shorter.score >= 0.6F && !shorter.ambiguous;
        const auto shorter_distance = std::abs(shorter.shift_half_symbols - preferred_shift);
        const auto locked_distance = std::abs(lock.shift_half_symbols - preferred_shift);
        const auto frame_period = static_cast<int>(2U * mPlan.frame_symbols());
        const bool whole_frame_alias = lock.found && shorter.found && (shorter.shift_half_symbols - lock.shift_half_symbols) % frame_period == 0;
        const bool bounded_short_notice = mCaptureGapLowerBoundFrames != 0U || mCaptureGapEstimateFrames < mPlan.frame_symbols() * body_audio_samples_per_symbol;
        // A whole-frame alias has the same probe content. Its minute score
        // difference is numerical noise. For a long timing-only notice the
        // estimate may undercount whole frames, so retain the larger-loss
        // candidate until independent decoder evidence is available.
        const bool shorter_preferred = whole_frame_alias ? (bounded_short_notice && shorter_distance < locked_distance)
                                                         : (shorter.score > lock.score + 0.01F || (bounded_short_notice && shorter.score > lock.score - 0.01F && shorter_distance < locked_distance));
        if (shorter_confident && (!selected_confident || shorter_preferred))
        {
            lock = shorter;
            selected_confident = true;
        }
    }
    if (!selected_confident && mCaptureGapLowerBoundFrames == 0U)
    {
        // An audio engine may also insert silence. Then the captured timeline
        // is longer than the transmitted one; the known probes move later.
        lock = search_body_probes({mWorkspace.half_symbol_ring, oldest_half, written_half, true}, block_first, mPlan, mCaptureRelockTargetFrame, mBodyHalfSymbolShift + 1,
                                  mBodyHalfSymbolShift + maximum_gap_half_symbols, mReceiver.carrier_tracker().frequency_radians_per_symbol(), preferred_shift);
        selected_confident = lock.found && lock.score >= 0.6F && !lock.ambiguous;
    }
    if (!selected_confident)
    {
        ++mCounters.capture_relock_failures;
        mCaptureRelockPending = false;
        begin_release(BodyReceiveFault::stream_discontinuity);
        return;
    }

    const auto missing_half_symbols = mCaptureGapPreviousShift - lock.shift_half_symbols;
    mBodyHalfSymbolShift = lock.shift_half_symbols;
    if (mBurstTap != nullptr)
    {
        mBurstTap->on_capture_relock(mCaptureGapFirstSymbol, missing_half_symbols);
    }
    while (mFrameState.frame_index < mCaptureRelockTargetFrame)
    {
        erase_frame();
    }
    mConsecutiveBadFrames = 0U;
    // A verified capture relock starts a new probe-quality observation period.
    // Do not carry pre-gap failures into an otherwise recovered message.
    mProbeHealthWindow.reset(quality_frame_symbols(mPlan), quality_window_symbols(mPlan));
    mBodyFramesObserved = 0U;
    mProbeHealthPending = false;
    mCaptureRelockPending = false;
    ++mCounters.capture_relocks;
    mCounters.last_capture_relock_half_symbols = missing_half_symbols;
}

void BodyReceiveStream::attempt_capture_relock_75() noexcept
{
    constexpr std::size_t spread_symbols = 32U;
    const auto erase_group = [this]() noexcept
    {
        place_soft_bit(0.0F);
        place_soft_bit(0.0F);
        for (std::size_t spread = 0U; spread < spread_symbols; ++spread)
        {
            mFrameState.randomizer.advance();
            mDemapRandomizer.advance();
        }
        ++mGroupInBlock;
    };
    if (mBlockIndex < mCaptureRelockTargetBlock)
    {
        if (mBankReady)
        {
            return;
        }
        while (mGroupInBlock < mPlan.data_channel_symbols)
        {
            erase_group();
        }
        mGroupInBlock = 0U;
        finish_block();
        return;
    }
    if (mBlockIndex != mCaptureRelockTargetBlock)
    {
        ++mCounters.capture_relock_failures;
        mCaptureRelockPending = false;
        begin_release(BodyReceiveFault::stream_discontinuity);
        return;
    }
    const auto block_first = mFirstBodySymbol + mBlockIndex * mPlan.transmitted_symbols;
    const auto target_first = block_first + mCaptureRelockTargetFrame * spread_symbols;
    const auto preferred_shift = mBodyHalfSymbolShift - static_cast<int>((mCaptureGapEstimateFrames + 5U) / 10U);
    constexpr int radius = 160;
    constexpr int maximum_gap_half_symbols = 480;
    const auto required_half = 2U * (target_first + 3U * spread_symbols) + 480U;
    if (2U * mWrittenSymbols < required_half)
    {
        return;
    }
    const auto written_half = 2U * mWrittenSymbols;
    const auto oldest_half = written_half > mWorkspace.half_symbol_ring.size() ? written_half - mWorkspace.half_symbol_ring.size() : 0U;
    const auto reported_shift = mBodyHalfSymbolShift - static_cast<int>(mCaptureGapEstimateFrames / 10U);
    const auto latest_allowed_shift = mBodyHalfSymbolShift - static_cast<int>(mCaptureGapLowerBoundFrames / 10U);
    auto lock = search_75_groups({mWorkspace.half_symbol_ring, oldest_half, written_half, true}, block_first, mPlan, mCaptureRelockTargetFrame, preferred_shift - radius,
                                 std::min(reported_shift, preferred_shift + radius), mReceiver.carrier_tracker().frequency_radians_per_symbol(), preferred_shift);
    // The short 75-bps group can retain only moderate raw correlation after
    // a cut. If its phase agrees with the independent capture-time estimate,
    // keep that candidate instead of selecting a stronger Walsh-period alias.
    const bool near_report_candidate = mPlan.mode.interleave == BodyInterleave::short_block && lock.found && lock.score >= 0.55F && std::abs(lock.shift_half_symbols - preferred_shift) <= 2;
    bool selected_confident = near_report_candidate || (lock.found && lock.score >= 0.6F && (!lock.ambiguous || std::abs(lock.shift_half_symbols - preferred_shift) <= 2));
    if (!selected_confident)
    {
        lock = search_75_groups({mWorkspace.half_symbol_ring, oldest_half, written_half, true}, block_first, mPlan, mCaptureRelockTargetFrame, mBodyHalfSymbolShift - maximum_gap_half_symbols,
                                reported_shift, mReceiver.carrier_tracker().frequency_radians_per_symbol(), preferred_shift);
        selected_confident = lock.found && lock.score >= 0.6F && (!lock.ambiguous || std::abs(lock.shift_half_symbols - preferred_shift) <= 2);
    }
    if (reported_shift < latest_allowed_shift)
    {
        const auto shorter = search_75_groups({mWorkspace.half_symbol_ring, oldest_half, written_half, true}, block_first, mPlan, mCaptureRelockTargetFrame, reported_shift + 1, latest_allowed_shift,
                                              mReceiver.carrier_tracker().frequency_radians_per_symbol(), preferred_shift);
        const bool shorter_confident = shorter.found && shorter.score >= 0.6F && !shorter.ambiguous;
        const bool shorter_preferred =
            shorter.score > lock.score + 0.01F || ((mCaptureGapLowerBoundFrames != 0U || mCaptureGapEstimateFrames < 32U * body_audio_samples_per_symbol) && shorter.score > lock.score - 0.01F &&
                                                   std::abs(shorter.shift_half_symbols - preferred_shift) < std::abs(lock.shift_half_symbols - preferred_shift));
        if (shorter_confident && (!selected_confident || shorter_preferred))
        {
            lock = shorter;
            selected_confident = true;
        }
    }
    if (!selected_confident && mCaptureGapLowerBoundFrames == 0U)
    {
        lock = search_75_groups({mWorkspace.half_symbol_ring, oldest_half, written_half, true}, block_first, mPlan, mCaptureRelockTargetFrame, mBodyHalfSymbolShift + 1,
                                mBodyHalfSymbolShift + maximum_gap_half_symbols, mReceiver.carrier_tracker().frequency_radians_per_symbol(), preferred_shift);
        selected_confident = lock.found && lock.score >= 0.6F && (!lock.ambiguous || std::abs(lock.shift_half_symbols - preferred_shift) <= 2);
    }
    if (!selected_confident)
    {
        ++mCounters.capture_relock_failures;
        mCaptureRelockPending = false;
        begin_release(BodyReceiveFault::stream_discontinuity);
        return;
    }
    const auto missing_half_symbols = mCaptureGapPreviousShift - lock.shift_half_symbols;
    mBodyHalfSymbolShift = lock.shift_half_symbols;
    if (mBurstTap != nullptr)
    {
        mBurstTap->on_capture_relock(mCaptureGapFirstSymbol, missing_half_symbols);
    }
    while (mGroupInBlock < mCaptureRelockTargetFrame)
    {
        erase_group();
    }
    mCaptureRelockPending = false;
    ++mCounters.capture_relocks;
    mCounters.last_capture_relock_half_symbols = missing_half_symbols;
}

// -----------------------------------------------------------------------------
// BodyReceiveStream::process_probe_frame  (equalize one data frame and watch the lock)
// -----------------------------------------------------------------------------
// 50K view: Equalize one frame (its unknown symbols and the known probe after them), turn
//   the unknown symbols into soft bits for the metric bank, and judge from the probe
//   whether the receiver still holds the channel.
// Detailed view: The frame's T/2 window runs from the equalizer's precursor reach before
//   the frame to its postcursor reach after it, shifted by any capture-relock offset
//   (mBodyHalfSymbolShift). The frame waits while that window has not fully arrived, and
//   a window older than the ring releases the burst (internal_error). The window is read
//   through the timing alignment and equalized by equalize_frame_fractional (training on
//   the probe, with collapse retrain). Each unknown symbol is derotated by the data
//   scrambler, soft-demapped and placed in the bank; the scrambler steps over the probe.
//   A frame whose probe residual reaches loss_of_lock_probe_error is bad: a run of
//   loss_of_lock_frames bad frames releases the burst as a loss of lock, and so does a
//   run of unproductive_release_frames (the dead-lock backstop), deferred by up to 128
//   frames while a credible new preamble develops ahead, so the preamble-aligned release
//   can take it. The block holding a run's first bad frame is kept for the burst end
//. Every frame also enters the probe-health window (four seconds, or two
//   interleaver blocks at 75 bps when they are longer: quality_window_symbols); once 90 % of it
//   is bad a loss-of-lock release is scheduled, taken at once unless a new preamble is
//   developing, which gets one more second of frames to hand off. The block's last frame
//   closes it (finish_block).
// 5th-grade view: Clean up one sentence, write down its letters, and check the
//   checkpoint phrase after it: if those keep coming out wrong, the signal is gone.
// -----------------------------------------------------------------------------
void BodyReceiveStream::process_probe_frame() noexcept
{
    const auto frame_symbols = mPlan.frame_symbols();
    const auto frame_first = mFirstBodySymbol + mBlockIndex * mPlan.transmitted_symbols + mFrameState.frame_index * frame_symbols;
    const auto cursor = mReceiver.equalizer().cursor();
    const auto feedforward = mReceiver.equalizer().feedforward_taps();
    const auto pre_symbols = (cursor + 1U) / 2U;
    const auto post_symbols = (feedforward - cursor + 1U) / 2U;

    const auto frame_half_first = static_cast<std::int64_t>(2U * frame_first) + mBodyHalfSymbolShift;
    const auto frame_half_end = frame_half_first + static_cast<std::int64_t>(2U * (frame_symbols + post_symbols));
    if (frame_half_first < static_cast<std::int64_t>(2U * pre_symbols) || frame_half_end > static_cast<std::int64_t>(2U * mWrittenSymbols))
    {
        return;
    }

    const auto window_half_first = static_cast<std::uint64_t>(frame_half_first - static_cast<std::int64_t>(2U * pre_symbols));
    const auto oldest_valid = mWrittenSymbols > mRingSymbolCapacity ? 2U * (mWrittenSymbols - mRingSymbolCapacity) : 0U;

    if (window_half_first < oldest_valid)
    {
        begin_release(BodyReceiveFault::internal_error);
        return;
    }

    const auto window_symbols = pre_symbols + frame_symbols + post_symbols;
    auto window = mWorkspace.frame_window.first(2U * window_symbols);

    for (std::size_t index = 0U; index < window.size(); ++index)
    {
        window[index] = half_symbol_at(window_half_first + index);
    }

    auto equalized = mWorkspace.equalized_scratch.first(pre_symbols + frame_symbols);
    const auto status = mReceiver.equalize_frame_fractional(window, pre_symbols, mPlan, mFrameState, equalized);

    if (!status.is_ok())
    {
        begin_release(BodyReceiveFault::internal_error);
        return;
    }

    std::array<float, 3U> soft{};

    for (std::size_t symbol = 0U; symbol < mPlan.unknown_symbols_per_probe; ++symbol)
    {
        const auto derotated = equalized[pre_symbols + symbol] * std::conj(psk8_symbol(mDemapRandomizer.next_tribit()));

        if (!psk8_soft_demapper(derotated, mPlan.information_bits_per_channel_symbol, std::span<float>{soft}.first(mPlan.information_bits_per_channel_symbol)).is_ok())
        {
            begin_release(BodyReceiveFault::internal_error);
            return;
        }

        for (std::size_t bit = 0U; bit < mPlan.information_bits_per_channel_symbol; ++bit)
        {
            place_soft_bit(soft[bit]);
        }
    }

    for (std::size_t symbol = 0U; symbol < mPlan.known_symbols_per_probe; ++symbol)
    {
        mDemapRandomizer.advance();
    }

    if (observe_frame_quality(mFrameState.previous_probe_error >= mConfig.loss_of_lock_probe_error))
    {
        return;
    }

    if (mFrameState.frame_index == mFramesPerBlock)
    {
        mReceiver.end_block_frames(mFrameState);
        finish_block();
    }

    return;
}

// -----------------------------------------------------------------------------
// observe_frame_quality  (one frame's verdict into the release machinery)
// -----------------------------------------------------------------------------
// 50K view: Count a bad frame into the consecutive run and the health window;
//   release on loss of lock, the backstop or the window's structural failure.
// Detailed view: The probed modes call it with the probe error's verdict, the 75 bps
//   mode with its group quality's, so one set of rules ends a failing burst at
//   every rate. True when the burst was released.
// 5th-grade view: One referee for every kind of player.
// -----------------------------------------------------------------------------
bool BodyReceiveStream::observe_frame_quality(bool bad) noexcept
{
    if (bad)
    {
        if (mConsecutiveBadFrames == 0U)
        {
            mBadRunStartBlock = mBlockIndex;
        }
        ++mConsecutiveBadFrames;

        if (mConsecutiveBadFrames > mCounters.maximum_consecutive_bad_frames)
        {
            mCounters.maximum_consecutive_bad_frames = mConsecutiveBadFrames;
        }

        // The fade ride-through knob stays a probe-frame rule: at its default of 8 it cut 74
        // of 101 75L and 20 of 20 75S threshold decodes when the groups fed it, so the
        // 75 bps groups count only toward the backstop, the health window and the S4 gate.
        if (mConsecutiveBadFrames >= mConfig.loss_of_lock_frames && mPlan.mode.data_rate != DataRate::bps75)
        {
            ++mCounters.loss_of_lock;
            begin_release(BodyReceiveFault::loss_of_lock);
            return true;
        }

        // Independent hard backstop (see
        // BodyReceiveStreamConfig::unproductive_release_frames). Fires regardless
        // of loss_of_lock_frames, so a large ride-through cannot hold DCD on a
        // dead burst forever. Disabled (byte-identical) when the value is 0.
        //
        // Release-on-new-preamble precedence (bounded): while a credible new
        // preamble is developing ahead (mNewPreamblePending, set only when
        // release_on_new_preamble is on), defer to its preamble-ALIGNED release
        // rather than preempt it with
        // this unaligned frame-count release - the backstop's generic rearm
        // overshoots a preamble already in the ring and misses it. The deferral is
        // capped at new_preamble_defer_grace frames beyond the threshold, so a
        // spurious persistent detection can never hold DCD on a truly dead burst
        // forever; the backstop's core job (an endless dead lock with NO new
        // preamble, flag clear) is untouched. (Always clear when
        // release_on_new_preamble is off, so a configuration with it off and the
        // backstop on is byte-for-byte unchanged.)
        constexpr std::size_t new_preamble_defer_grace = 128U;
        if (mConfig.unproductive_release_frames > 0U && mConsecutiveBadFrames >= mConfig.unproductive_release_frames &&
            (!mNewPreamblePending || mConsecutiveBadFrames >= mConfig.unproductive_release_frames + new_preamble_defer_grace))
        {
            ++mCounters.loss_of_lock;
            begin_release(BodyReceiveFault::loss_of_lock);
            return true;
        }
    }
    else
    {
        mConsecutiveBadFrames = 0U;
    }

    ++mBodyFramesObserved;
    if (mProbeHealthWindow.observe(bad) && !mProbeHealthPending)
    {
        // Give release-on-new-preamble one second of probe frames to finish a
        // credible hand-off. Otherwise release after the four-second structural failure.
        mProbeHealthPending = true;
        mProbeHealthDeadlineFrame = mBodyFramesObserved + mProbeHealthWindow.window_frames() / 4U;
    }

    return false;
}

// Soft dibit metrics over the four spread-pattern costs, exactly as the whole-block extractor
// computes them: each bit's metric is the best cost among the patterns carrying a one less the
// best among those carrying a zero.
void BodyReceiveStream::place_75_soft_bits(const std::array<float, 4U>& candidate_costs) noexcept
{
    for (std::uint8_t bit = 0U; bit < 2U; ++bit)
    {
        float zero_cost = candidate_costs[0];
        float one_cost = candidate_costs[0];
        bool zero_set = false;
        bool one_set = false;

        for (std::uint8_t candidate = 0U; candidate < 4U; ++candidate)
        {
            const bool value = ((candidate >> (1U - bit)) & 1U) != 0U;
            auto& target = value ? one_cost : zero_cost;
            auto& set = value ? one_set : zero_set;

            if (!set || candidate_costs[candidate] < target)
            {
                target = candidate_costs[candidate];
                set = true;
            }
        }

        place_soft_bit(one_cost - zero_cost);
    }
}

// The group's quality into the calibration counters and the release machinery: true when
// the verdict released the burst.
bool BodyReceiveStream::record_group_quality(const std::array<float, 4U>& candidate_costs) noexcept
{
    const auto quality = judge_group(candidate_costs, mConfig);
    ++mCounters.group_error_bins[quality_bin(quality.error / group_error_bin_width)];
    ++mCounters.group_margin_bins[quality_bin(quality.margin * static_cast<float>(BodyReceiveCounters::group_quality_bins))];
    ++mCounters.groups_observed;

    if (quality.bad)
    {
        ++mCounters.bad_groups;
    }

    return observe_frame_quality(quality.bad);
}

// -----------------------------------------------------------------------------
// BodyReceiveStream::process_75_group  (equalize one 75 bps spread group into two soft bits)
// -----------------------------------------------------------------------------
// 50K view: The 75 bps body has no known probes: each 32-symbol group spreads one dibit.
//   Equalize the group and score the four dibits against it, giving two soft bits for the
//   metric bank.
// Detailed view: The group's T/2 window spans the equalizer's precursor and postcursor
//   reach around its 32 symbols, shifted by any capture-relock offset; the group waits
//   for its last sample, and a window older than the ring releases the burst
//   (internal_error). equalize_75_group_fractional equalizes it, the block's last group
//   with the exceptional spreading set. A candidate dibit's cost is the squared distance
//   from the equalized group to its scrambled spread pattern, exactly as the whole-block
//   extractor computes it; each bit's soft value is the best cost with the bit at one
//   minus the best cost with it at zero. The block's last group closes it (finish_block).
// 5th-grade view: At the slowest speed each letter is said 32 times over; compare what
//   was heard with the four possible letters and note how sure each half of the letter is.
// -----------------------------------------------------------------------------
void BodyReceiveStream::process_75_group() noexcept
{
    constexpr std::size_t spread_symbols = body_75_spread_symbols;
    const auto group_first = mFirstBodySymbol + mBlockIndex * mPlan.transmitted_symbols + mGroupInBlock * spread_symbols;
    const auto cursor = mReceiver.equalizer().cursor();
    const auto feedforward = mReceiver.equalizer().feedforward_taps();
    const auto pre_symbols = (cursor + 1U) / 2U;
    const auto post_symbols = (feedforward - cursor + 1U) / 2U;

    const auto group_half_first = static_cast<std::int64_t>(2U * group_first) + mBodyHalfSymbolShift;
    const auto window_half_first = group_half_first - static_cast<std::int64_t>(2U * pre_symbols);
    if (window_half_first < 0 || group_half_first + static_cast<std::int64_t>(2U * (spread_symbols + post_symbols)) > static_cast<std::int64_t>(2U * mWrittenSymbols))
    {
        return;
    }

    const auto oldest_valid = mWrittenSymbols > mRingSymbolCapacity ? 2U * (mWrittenSymbols - mRingSymbolCapacity) : 0U;

    if (static_cast<std::uint64_t>(window_half_first) < oldest_valid)
    {
        begin_release(BodyReceiveFault::internal_error);
        return;
    }

    const auto window_symbols = pre_symbols + spread_symbols + post_symbols;
    auto window = mWorkspace.frame_window.first(2U * window_symbols);

    for (std::size_t index = 0U; index < window.size(); ++index)
    {
        window[index] = half_symbol_at(static_cast<std::uint64_t>(window_half_first) + index);
    }

    const bool exceptional_set = mGroupInBlock + 1U == mPlan.data_channel_symbols;
    auto equalized = mWorkspace.equalized_scratch.first(pre_symbols + spread_symbols);
    const auto status = mReceiver.equalize_75_group_fractional(window, pre_symbols, exceptional_set, mFrameState, equalized);

    if (!status.is_ok())
    {
        begin_release(BodyReceiveFault::internal_error);
        return;
    }

    // Soft dibit metrics over the equalized spread group, exactly as the
    // whole-block extractor computes them.
    std::array<float, 4U> candidate_costs{};

    for (std::uint8_t candidate = 0U; candidate < 4U; ++candidate)
    {
        auto candidate_randomizer = mDemapRandomizer;
        float cost{};

        for (std::size_t spread = 0U; spread < spread_symbols; ++spread)
        {
            const auto expected = tribit_add(body_75_spread_tribit(candidate, exceptional_set, spread), candidate_randomizer.next_tribit());
            cost += std::norm(equalized[pre_symbols + spread] - psk8_symbol(expected));
        }

        candidate_costs[candidate] = cost;
    }

    place_75_soft_bits(candidate_costs);

    for (std::size_t spread = 0U; spread < spread_symbols; ++spread)
    {
        mDemapRandomizer.advance();
    }

    // The group's own quality: binned, counted and judged; a bad group goes through the
    // same referee as a bad probe frame, and a release ends the group here.
    if (record_group_quality(candidate_costs))
    {
        return;
    }

    ++mGroupInBlock;

    if (mGroupInBlock == mPlan.data_channel_symbols)
    {
        mGroupInBlock = 0U;
        finish_block();
    }

    return;
}

// -----------------------------------------------------------------------------
// BodyReceiveStream::finish_block  (close an interleaver block: hand its bank to the FEC, check the caps)
// -----------------------------------------------------------------------------
// 50K view: When a block's last soft bit is placed, hand its metric bank to the decoder,
//   start the next block on the other bank, tell the host tap, and end the burst at the
//   payload cap.
// Detailed view: A block whose demap count is off, or whose previous bank has not been
//   retired (a decode-deadline failure), releases the burst (internal_error). Otherwise
//   the active bank becomes the ready one, the other is cleared for the next block, the
//   block count advances, and the tap hears on_block_complete before any cap can end the
//   burst, so a completion always precedes the burst end. The demap scrambler, the bit
//   count and the receiver's per-block frame state restart. At mBlockLimit (the payload
//   cap in blocks) the burst is released as maximum_duration; at the DCD-hold limit the
//   release waits until this bank has drained, since the block may hold the EOM.
// 5th-grade view: A page is full: pass it to the reader, start a fresh page, and stop
//   once the notebook is full.
// -----------------------------------------------------------------------------
void BodyReceiveStream::finish_block() noexcept
{
    if (mDemapBitIndex != mPlan.coded_bits || mBankReady)
    {
        // Either the demap accounting broke or the previous bank was not
        // retired before its storage is needed again (a decode-deadline
        // failure). Never continue as though the stream were consistent.
        begin_release(BodyReceiveFault::internal_error);
        return;
    }

    mReadyBank = mActiveBank;
    mBankReady = true;
    mDrainIndex = 0U;
    mActiveBank ^= 1U;
    const auto stride = mWorkspace.metric_bank.size() / 2U;
    std::ranges::fill(mWorkspace.metric_bank.subspan(mActiveBank * stride, mBankEntries), std::int8_t{});
    ++mBlockIndex;

    // A host engine may now run its incremental pass over the
    // completed blocks; reported before the duration cap below can end the
    // burst, so a completion always precedes the burst end.
    if (mBurstTap != nullptr)
    {
        mBurstTap->on_block_complete(mBlockIndex - 1U);
    }

    mDemapRandomizer.reset();
    mDemapBitIndex = 0U;
    mReceiver.begin_block_frames(mFrameState);

    if (mBlockIndex >= mBlockLimit && mState == BodyReceiveState::body)
    {
        ++mCounters.maximum_duration_exceeded;
        begin_release(BodyReceiveFault::maximum_duration);
    }
    else if (mDcdHoldBlockLimit != 0U && mBlockIndex >= mDcdHoldBlockLimit && mState == BodyReceiveState::body)
    {
        // The block may contain EOM. Let its soft bank drain first so a
        // valid completion wins and the burst tap sees the final reason.
        mDcdHoldPending = true;
    }
}

// -----------------------------------------------------------------------------
// BodyReceiveStream::place_soft_bit  (quantize one soft bit into the bank, deinterleaved and combined)
// -----------------------------------------------------------------------------
// 50K view: Put a demapped soft bit straight where the decoder reads it, so the
//   deinterleaver and the repetition combining need no buffer of their own.
// Detailed view: The soft value is scaled by metric_quantization_scale (8), clamped to
//   +-127 and rounded. At 4800 bps (uncoded, no interleaver) the slot is the bit's own
//   index. Every other rate maps the channel bit through the interleaver's fetch address
//   to its coded index (the inverse load increment undoes the row stepping); the
//   repetitions of one coded pair share an information slot, so the slot is the
//   information index * 2 plus the bit's position in the pair, and repeated bits add up,
//   saturating at +-127. Bits past the block's coded count are ignored.
// 5th-grade view: Each letter goes straight into its own box on the answer sheet; when
//   the same letter was sent twice, both votes go in the same box.
// -----------------------------------------------------------------------------
void BodyReceiveStream::place_soft_bit(float soft) noexcept
{
    const auto bit_index = mDemapBitIndex++;

    if (bit_index >= mPlan.coded_bits)
    {
        return;
    }

    const auto scaled = std::clamp(soft * metric_quantization_scale, -127.0F, 127.0F);
    const auto quantized = round_to<int>(scaled);
    std::size_t slot{};

    if (mPlan.mode.data_rate == DataRate::bps4800)
    {
        slot = bit_index;
    }
    else
    {
        const auto address = body_fetch_address(bit_index, mInterleaverSpec);

        if (!address)
        {
            return;
        }

        const auto row = address.value() / mInterleaverSpec.columns;
        const auto column = address.value() % mInterleaverSpec.columns;
        const auto within_column = (row * mInverseLoadIncrement) % mInterleaverSpec.rows;
        const auto coded_index = column * mInterleaverSpec.rows + within_column;
        const auto information_index = coded_index / (2U * mPlan.fec_pair_repetitions);
        slot = information_index * 2U + (coded_index & 1U);
    }

    const auto stride = mWorkspace.metric_bank.size() / 2U;
    auto& entry = mWorkspace.metric_bank[mActiveBank * stride + slot];
    entry = saturating_metric_add(entry, quantized);
}

// -----------------------------------------------------------------------------
// BodyReceiveStream::drain_ready_bank  (continuous Viterbi -> payload, per block)
// -----------------------------------------------------------------------------
// 50K view: Run the continuous StreamingViterbi over completed blocks and emit
//   payload block by block.
// Detailed view: Feed the bank's combined rate-1/2 metrics into StreamingViterbiK7;
//   each stable bit goes to push_decoded_bit, which slides the EOM window (exact
//   match - a streaming detector accepts the first match) and packs bytes; every
//   filled staging chunk becomes a decoded_data event (the on-the-fly stream).
// 5th-grade view: Turn the confirmed sounds into letters and read them out as soon
//   as each word is sure.
// -----------------------------------------------------------------------------
Status BodyReceiveStream::drain_ready_bank(BodyReceiveEventSink& sink) noexcept
{
    if (!mBankReady)
    {
        return Status::success();
    }

    if (!mConfig.decode_payload)
    {
        mBankReady = false; // a tap-only stream retires each block undecoded (decode_payload)
        return Status::success();
    }

    const auto stride = mWorkspace.metric_bank.size() / 2U;
    const auto bank = mWorkspace.metric_bank.subspan(mReadyBank * stride, mBankEntries);
    const bool uncoded = mPlan.mode.data_rate == DataRate::bps4800;
    const auto total = uncoded ? mBankEntries : mBankEntries / 2U;
    std::array<std::uint8_t, 1U> stable{};

    for (std::size_t budget = 0U; budget < fec_pair_budget_per_call && mDrainIndex < total && mBankReady; ++budget)
    {
        Status status = Status::success();

        if (uncoded)
        {
            status = push_decoded_bit(bank[mDrainIndex] < 0 ? 1U : 0U, sink);
        }
        else if (mViterbi.update(bank[2U * mDrainIndex], bank[2U * mDrainIndex + 1U], stable) != 0U)
        {
            status = push_decoded_bit(stable[0], sink);
        }

        if (!status.is_ok())
        {
            ++mCounters.data_overflows;
            begin_release(BodyReceiveFault::data_overflow);
            return Status::success();
        }

        ++mDrainIndex;
    }

    if (mDrainIndex == total)
    {
        mBankReady = false;
    }

    return Status::success();
}

// -----------------------------------------------------------------------------
// BodyReceiveStream::push_decoded_bit  (one decoded bit: EOM window, payload byte, EOM test)
// -----------------------------------------------------------------------------
// 50K view: Slide a decoded bit through the 32-bit EOM window: a bit that leaves the
//   window is payload and goes into the byte being packed, and a window that matches the
//   EOM completes the burst.
// Detailed view: Bits pack LSB first; each full byte goes to append_payload_byte. The EOM
//   test runs once 32 bits are in, until the EOM is found: the window may differ from the
//   EOM word in at most eom_maximum_bit_errors bits (eom_maximum_bit_errors_uncoded at
//   4800 bps), 0 by default because a streaming detector must take the first match. A
//   match counts the burst completed, retires the bank and releases with no fault. The
//   test runs in body, and in tail after a loss-of-lock, duration-limit or DCD-hold
//   release (an EOM in the last bank still draining upgrades the burst to a clean
//   completion), never after a release that discarded payload (the octet cap, an
//   overflow).
// 5th-grade view: Keep the last 32 letters on a sticky note; anything older belongs to
//   the message. When the sticky note spells "THE END", stop.
// -----------------------------------------------------------------------------
Status BodyReceiveStream::push_decoded_bit(std::uint8_t bit, BodyReceiveEventSink& sink) noexcept
{
    mEomWindow = (mEomWindow << 1U) | bit;
    ++mDecodedBits;

    if (mDecodedBits > body_eom_bits)
    {
        // The bit leaving the 32-bit holdback window can no longer be part of
        // the EOM and is stable payload.
        // The byte fills LSB-first from zero, so setting the bit is the old OR.
        mPendingByte = with_bit(mPendingByte, mPendingByteBits, bit_at(mEomWindow, body_eom_bits) != 0U);

        if (++mPendingByteBits == 8U)
        {
            const auto byte = mPendingByte;
            mPendingByte = 0U;
            mPendingByteBits = 0U;
            const auto status = append_payload_byte(byte, sink);

            if (!status.is_ok())
            {
                return status;
            }
        }
    }

    // An EOM found while the last complete bank still drains after a
    // loss-of-lock or duration-limit release upgrades the burst to a clean
    // completion; a release that already discarded payload (the octet cap,
    // an overflow) must never be re-labeled complete.
    const bool eom_upgradable = mState == BodyReceiveState::body ||
                                (mState == BodyReceiveState::tail &&
                                 (mReleaseReason == BodyReceiveFault::loss_of_lock || mReleaseReason == BodyReceiveFault::maximum_duration || mReleaseReason == BodyReceiveFault::dcd_hold_timeout));

    if (mDecodedBits >= body_eom_bits && !mEomFound && eom_upgradable)
    {
        const auto errors = popcount_as<std::size_t>(low_bits<32, std::uint32_t>(mEomWindow) ^ body_eom_word);

        const auto tolerance = mPlan.mode.data_rate == DataRate::bps4800 ? mConfig.eom_maximum_bit_errors_uncoded : mConfig.eom_maximum_bit_errors;

        if (errors <= tolerance)
        {
            mEomFound = true;
            ++mCounters.bursts_completed;
            mBankReady = false;
            begin_release(BodyReceiveFault::none);
        }
    }

    return Status::success();
}

// -----------------------------------------------------------------------------
// BodyReceiveStream::append_payload_byte  (stage one payload byte; a full chunk becomes decoded_data)
// -----------------------------------------------------------------------------
// 50K view: Add a decoded byte to the staging chunk the next decoded_data event carries.
// Detailed view: At maximum_payload_octets the burst is released as missing_eom (the
//   message ran past the cap without its EOM) and the byte is dropped. A full chunk
//   (BodyReceiveEvent::payload_capacity, 64 bytes) goes out through flush_staging; a sink
//   that rejects it fails the drain, which releases the burst as data_overflow.
// 5th-grade view: Put each finished word on the tray, and carry the tray out when it is
//   full.
// -----------------------------------------------------------------------------
Status BodyReceiveStream::append_payload_byte(std::uint8_t byte, BodyReceiveEventSink& sink) noexcept
{
    if (mPayloadOctets == mConfig.maximum_payload_octets)
    {
        ++mCounters.missing_eom;
        begin_release(BodyReceiveFault::missing_eom);
        return Status::success();
    }

    mStaging[mStagingSize++] = byte;
    ++mPayloadOctets;

    if (mStagingSize == mStaging.size())
    {
        return flush_staging(sink);
    }

    return Status::success();
}

Status BodyReceiveStream::flush_staging(BodyReceiveEventSink& sink) noexcept
{
    if (mStagingSize == 0U)
    {
        return Status::success();
    }

    BodyReceiveEvent event{};
    event.type = BodyReceiveEventType::decoded_data;
    event.mode = mPlan.mode;
    event.size = mStagingSize;
    std::copy_n(mStaging.begin(), mStagingSize, event.payload.begin());
    const auto status = sink.on_event(event);

    if (status.is_ok())
    {
        mStagingSize = 0U;
    }

    return status;
}

// Where the message ends, for the tap: the payload bits before the EOM once it is
// found; on a loss of lock without it, the blocks before the one the run of bad frames
// that lost the lock began in, since what decoded from there on is the line, not the
// message.
BodyReceiveBurstEnd BodyReceiveStream::burst_end(BodyReceiveFault reason) const noexcept
{
    BodyReceiveBurstEnd end{reason, mEomFound, mBlockIndex, 0U, mBlockIndex};
    if (mEomFound)
    {
        end.message_bits = mDecodedBits >= body_eom_bits ? narrow<std::size_t>(mDecodedBits - body_eom_bits) : 0U;
    }
    else if (reason == BodyReceiveFault::loss_of_lock && mConsecutiveBadFrames != 0U)
    {
        end.locked_blocks = std::min(mBadRunStartBlock, mBlockIndex);
    }
    return end;
}

// -----------------------------------------------------------------------------
// BodyReceiveStream::begin_release  (body -> tail: record why the burst ends, tell the tap once)
// -----------------------------------------------------------------------------
// 50K view: Every path that ends a burst comes through here (the EOM, loss of lock, the
//   caps, an overflow, abort_burst, a capture discontinuity, a new preamble): the stream
//   moves to tail, and finalize_burst ends the burst once the last bank is drained.
// Detailed view: The body-to-tail transition is the one moment the receiver stops
//   equalizing body symbols, whichever path released the burst, so the host tap hears
//   on_burst_ended exactly once, with burst_end's account of where the message ends. A
//   later begin_release on the same burst (an EOM found in the draining bank, a cap hit
//   during the drain) only revises the release reason the dcd_released event carries and
//   is not repeated to the tap. A data overflow, a missing EOM, an internal error or a
//   stream discontinuity has already failed the burst, so the undecoded rest is
//   quarantined (the ready bank is dropped); every other reason keeps draining the last
//   complete bank, so its stable bytes still precede the release.
// 5th-grade view: Say why the show is ending, tell the helper once, and finish reading
//   out what is already clear unless it is known to be garbage.
// -----------------------------------------------------------------------------
void BodyReceiveStream::begin_release(BodyReceiveFault reason) noexcept
{
    if (mState == BodyReceiveState::body && mBurstTap != nullptr)
    {
        mBurstTap->on_burst_ended(burst_end(reason));
    }

    mState = BodyReceiveState::tail;
    mReleaseReason = reason;

    if (reason == BodyReceiveFault::data_overflow || reason == BodyReceiveFault::missing_eom || reason == BodyReceiveFault::internal_error || reason == BodyReceiveFault::stream_discontinuity)
    {
        // The burst already failed; whatever remains undecoded is the
        // quarantined tail. Loss-of-lock and the duration limit keep
        // draining the last complete bank so its stable bytes still precede
        // the release.
        mBankReady = false;
    }
}

// -----------------------------------------------------------------------------
// BodyReceiveStream::finalize_burst  (end the burst cleanly, return to search)
// -----------------------------------------------------------------------------
// 50K view: Emit the burst's last decoded_data, its fault (if any) and dcd_released, and
//   rearm search.
// Detailed view: Reached once the tail's last bank has drained (run_pipeline; the drain
//   is where an EOM found late upgrades the burst), or at once on a discontinuity or an
//   abort_burst, whatever ended the burst. The staging chunk is flushed first; a sink
//   that rejects it counts an overflow and turns a clean end into data_overflow. A fault
//   event follows, once per burst, for any reason but none. dcd_released is emitted
//   exactly once and never dropped: while the sink is saturated the stream stays in tail
//   and retries on every later stride. A burst that saw a capture gap counts as a
//   completed or an incomplete capture message; then rearm_search returns to search.
// 5th-grade view: Wrap up, say "signal's gone," and go back to listening for the
//   next jingle.
// -----------------------------------------------------------------------------
Status BodyReceiveStream::finalize_burst(BodyReceiveEventSink& sink) noexcept
{
    if (!flush_staging(sink).is_ok())
    {
        ++mCounters.data_overflows;
        mStagingSize = 0U;

        if (mReleaseReason == BodyReceiveFault::none)
        {
            mReleaseReason = BodyReceiveFault::data_overflow;
        }
    }

    if (mReleaseReason != BodyReceiveFault::none && !mReleaseFaultReported)
    {
        BodyReceiveEvent fault_event{};
        fault_event.type = BodyReceiveEventType::fault;
        fault_event.mode = mPlan.mode;
        fault_event.fault = mReleaseReason;
        emit_best_effort(sink, fault_event);
        mReleaseFaultReported = true;
    }

    // The terminal release is emitted exactly once and never dropped: while
    // the sink is saturated the receiver stays in tail and retries on every
    // later stride, so a transport stall delays - never loses - the
    // active-to-idle record.
    BodyReceiveEvent released{};
    released.type = BodyReceiveEventType::dcd_released;
    released.mode = mPlan.mode;
    released.fault = mReleaseReason;

    if (!sink.on_event(released).is_ok())
    {
        return Status::success();
    }

    if (mCaptureGapDuringBurst)
    {
        if (mReleaseReason == BodyReceiveFault::none && mEomFound)
        {
            ++mCounters.capture_messages_completed;
        }
        else
        {
            ++mCounters.capture_messages_incomplete;
        }
    }

    return rearm_search();
}

// -----------------------------------------------------------------------------
// BodyReceiveStream::rearm_search  (back to search for the next message)
// -----------------------------------------------------------------------------
// 50K view: Clear the burst's state and resume the candidate scan. The stream state
//   returns to search whatever the receiver reports; a rearm failure (an unconfigured
//   receiver, which every state that reaches here rules out) is then returned to the
//   caller rather than dropped.
// Detailed view: The timing alignment is cleared, so the next scan and the next burst
//   read raw T/2 pairs (the front end keeps the phase it was moved to; the samples it
//   produced since are on that phase). The candidates, the ready bank, the EOM, the
//   release reason and the new-preamble, probe-health, DCD-hold and capture-relock state
//   are cleared; the input gain stays in force. After a new-preamble hand-off the scan
//   resumes at the detected preamble's start (bounded by the ring), since the scan only
//   moves forward and the usual resume would already be past it; otherwise it resumes 64
//   symbols before the newest one, or where it already was if that is later.
// 5th-grade view: Clear the desk and start listening for the next jingle, a moment back
//   so its start is not missed.
// -----------------------------------------------------------------------------
Status BodyReceiveStream::rearm_search() noexcept
{
    mTimingAlignment = {};
    const auto rearm_status = mReceiver.rearm();
    mState = BodyReceiveState::search;
    clear_candidates();
    mBankReady = false;
    mEomFound = false;
    mReleaseReason = BodyReceiveFault::none;
    mReleaseFaultReported = false;
    mNewPreamblePending = false;
    mProbeHealthPending = false;
    mProbeHealthWindow.reset(0U);
    mDcdHoldPending = false;
    mCaptureRelockPending = false;
    mBodyHalfSymbolShift = 0;

    if (mNewPreambleHandoffPending)
    {
        // New-preamble hand-off: resume the scan at the detected preamble's start so
        // the retained ring is re-acquired aligned. The default head-64 resume
        // would already be past the preamble (the scan found it strides ago),
        // and the scan only moves forward, so it would miss the preamble start.
        mNewPreambleHandoffPending = false;
        const auto oldest_valid = mWrittenSymbols > mRingSymbolCapacity ? mWrittenSymbols - mRingSymbolCapacity : 0U;
        mNextScanSymbol = std::max<std::uint64_t>(mNewPreambleHandoffSymbol, oldest_valid);
        return rearm_status;
    }

    const auto resume = mWrittenSymbols > 64U ? mWrittenSymbols - 64U : 0U;
    mNextScanSymbol = std::max(mNextScanSymbol, resume);
    return rearm_status;
}

// -----------------------------------------------------------------------------
// BodyReceiveStream::maybe_release_on_new_preamble  (release-on-new-preamble, flag-gated)
// -----------------------------------------------------------------------------
// 50K view: While a burst is stuck, watch for the next message's preamble in the
//   retained ring; when one is confidently detected ahead, drop the dead burst
//   and hand off so search re-acquires the new message aligned.
// Detailed view: Runs only when release_on_new_preamble is set. Gated on an
//   unproductive run so it never scans a healthy decode and its cost stays bound
//   to a stuck burst. It builds consensus groups with the SAME scan the search
//   state uses, then releases on the SAME confidence the normal acquisition
//   commits on (best group + group_ready) plus an "ahead of this burst" guard -
//   a noise lock cannot clear the correlation floor at enough aligned starts to
//   become the decided best group, so it cannot false-trigger. On a hit it
//   records the hand-off symbol (consumed by rearm_search) and releases via the
//   standard path (the last bank still drains, as for loss-of-lock).
// 5th-grade view: If the DJ is stuck on a dead record and hears the next song
//   starting, stop, and cue up the new song from its beginning.
// -----------------------------------------------------------------------------
void BodyReceiveStream::maybe_release_on_new_preamble() noexcept
{
    // Enable gate: only scan once this burst is clearly unproductive. This is an
    // ENABLE gate, not a release threshold - the release below fires only on
    // POSITIVE new-preamble evidence, so its exact value is not decode-critical:
    // a decodable message riding a deep fade (no new preamble in its ring) is
    // never released, whatever bad-frame run it reaches. Bounds the scan cost to
    // a stuck burst.
    constexpr std::size_t scan_after_bad_frames = 24U;
    // Supporting-segment count that makes an ahead-group credible enough to defer
    // the unproductive_release_frames backstop (below). A noise lock does not
    // sustain aligned preamble correlations at one boundary, so it will not defer
    // the backstop off a true dead lock.
    constexpr std::size_t credible_segments = 2U;
    // Upper bound on catch-up scans in one call (the ring holds
    // mRingSymbolCapacity symbols, each scan advances scan_evaluations_per_stride)
    // - bounds the one-time cost when the first scan of a stuck burst runs.
    constexpr std::size_t max_catchup_scans = 320U;

    // Recomputed every scan; the backstop defers only while it is set.
    mNewPreamblePending = false;

    if (mConsecutiveBadFrames < scan_after_bad_frames && !mProbeHealthPending)
    {
        return;
    }

    // Build consensus groups over the retained ring - the same scan the search
    // state runs, here observing the incoming preamble while this burst is still
    // nominally in body. Does not commit or emit. mGroups was cleared at this
    // burst's commit, so any group formed here is a genuinely new detection.
    //
    // Keep the scan caught up to the ring head so a NEW preamble is detected
    // PROMPTLY: left to its per-stride budget the scan grinds forward from the far
    // end of the retained ring and reaches a just-arrived preamble late - after
    // the backstop's frame count would already have fired and rearmed unaligned.
    // Catching up in one call (a one-time burst of work when the scan of a stuck
    // burst starts; a single pass per stride once caught up) makes both the detection and
    // the backstop deferral below timely.
    for (std::size_t guard = 0U; guard < max_catchup_scans; ++guard)
    {
        scan_for_candidates();

        if (mNextScanSymbol + candidate_window_symbols > mWrittenSymbols)
        {
            break;
        }
    }

    if (mGroupCount == 0U)
    {
        return;
    }

    // Release on exactly the confidence the normal acquisition commits on: the
    // best consensus group, once decided (group_ready). A noise lock cannot
    // clear the 288-chip correlation floor at enough aligned segment starts to
    // become the decided best group, so it cannot trigger a false release (the
    // same gate as a normal commit).
    const auto best = best_group_index();
    const auto& group = mGroups[best];

    // Only a group clearly ahead of this burst's body start is a new
    // transmission (this burst's own preamble is a ring behind, out of the
    // retained window; its body data does not form a preamble consensus group).
    if (group.first_body_symbol <= mFirstBodySymbol + body_preamble_segment_symbols)
    {
        return;
    }

    // A credible new preamble is developing: defer the backstop so its
    // frame-count trigger cannot preempt this preamble-ALIGNED release. The
    // backstop's generic rearm overshoots a preamble already in the ring; this
    // aligned rearm does not. Deferral holds only while the group persists, so a
    // true dead lock (no developing preamble) still releases via the backstop.
    if (group.supporting_segments >= credible_segments)
    {
        mNewPreamblePending = true;
    }

    // Release on exactly the confidence the normal acquisition commits on (the
    // best group, once group_ready), the same gate as a normal commit. A noise lock cannot
    // clear the 288-chip correlation floor at enough aligned segment starts to
    // become the decided best group, so it cannot trigger a false release.
    if (!group_ready(group))
    {
        return;
    }

    // Hand off: end this (stuck) burst cleanly - its stable bytes still drain and
    // precede the release, as for loss-of-lock - then re-acquire from the new
    // preamble's start (rearm_search consumes the hand-off).
    mNewPreambleHandoffSymbol = group.earliest_segment;
    mNewPreambleHandoffPending = true;
    ++mCounters.new_preamble_releases;
    begin_release(BodyReceiveFault::new_preamble);
}

// -----------------------------------------------------------------------------
// BodyReceiveStream::abort_burst  (end any burst now and return to search, for transmit arbitration)
// -----------------------------------------------------------------------------
// 50K view: End an active burst in producer order (its final data, then the release),
//   return to search and start a new front-end epoch, so the next acquisition begins on
//   fresh timing.
// Detailed view: In body or tail the burst is released with the caller's reason, its
//   undrained bank discarded, and finalized at once; in search or acquire the candidates
//   are cleared. Either way the front end is reset, the epoch's first symbol becomes the
//   next one written (mFrontendEpochFirstSymbol: the designator retry never reads a T/2
//   sample from before the reset) and the scan resumes there. A finalize that failed is
//   returned after the reset.
// 5th-grade view: The radio has to transmit: wrap up what was heard, then start
//   listening fresh.
// -----------------------------------------------------------------------------
Status BodyReceiveStream::abort_burst(BodyReceiveEventSink& sink, BodyReceiveFault reason) noexcept
{
    if (!mInitialized)
    {
        return {StatusCode::unavailable, "streaming receiver is not initialized"};
    }

    if (mState == BodyReceiveState::body || mState == BodyReceiveState::tail)
    {
        begin_release(reason);
        mBankReady = false;
        const auto status = finalize_burst(sink);
        mFrontend.reset();
        mFrontendEpochFirstSymbol = mWrittenSymbols;
        mNextScanSymbol = mWrittenSymbols;
        return status;
    }

    clear_candidates();
    mState = BodyReceiveState::search;
    mFrontend.reset();
    mFrontendEpochFirstSymbol = mWrittenSymbols;
    mNextScanSymbol = mWrittenSymbols;
    return Status::success();
}

void BodyReceiveStream::notify_discontinuity() noexcept
{
    mDiscontinuityPending = true;
}

void BodyReceiveStream::notify_capture_gap(std::uint32_t estimated_missing_frames, std::uint32_t position_lower_bound_frames) noexcept
{
    estimated_missing_frames = std::max(estimated_missing_frames, position_lower_bound_frames);
    ++mCounters.capture_gaps;
    mCaptureGapDuringBurst = mCaptureGapDuringBurst || mState == BodyReceiveState::body;
    if (!mInitialized || mState != BodyReceiveState::body || (mPlan.known_symbols_per_probe == 0U && mPlan.mode.data_rate != DataRate::bps75) || estimated_missing_frames == 0U ||
        estimated_missing_frames > 4800U || (mCaptureRelockPending && estimated_missing_frames > 4800U - mCaptureGapEstimateFrames))
    {
        // A cut during acquisition disrupts the preamble, but there is no
        // committed body frame counter to relock yet. The scan may still find
        // the rest of this preamble or a later transmission.
        if (mState == BodyReceiveState::body)
        {
            ++mCounters.capture_relock_failures;
        }
        notify_discontinuity();
        return;
    }

    if (!mCaptureRelockPending)
    {
        mCaptureGapFirstSymbol = mWrittenSymbols;
        mCaptureGapPreviousShift = mBodyHalfSymbolShift;
        if (mBurstTap != nullptr)
        {
            mBurstTap->on_capture_gap(mCaptureGapFirstSymbol, estimated_missing_frames);
        }
    }

    const bool spread_75 = mPlan.mode.data_rate == DataRate::bps75;
    const auto units_per_block = spread_75 ? mPlan.data_channel_symbols : mFramesPerBlock;
    const auto unit_samples = (spread_75 ? 32U : mPlan.frame_symbols()) * body_audio_samples_per_symbol;
    const auto missing_frames = (static_cast<std::size_t>(estimated_missing_frames) + unit_samples - 1U) / unit_samples;
    const auto target = mCaptureRelockPending ? mCaptureRelockTargetBlock * units_per_block + mCaptureRelockTargetFrame + missing_frames + 3U
                                              : mBlockIndex * units_per_block + (spread_75 ? mGroupInBlock : mFrameState.frame_index) + missing_frames + (spread_75 ? 4U : 6U);
    auto target_block = target / units_per_block;
    auto target_frame = target % units_per_block;
    // Reserve two verification frames and up to five more for a 100 ms
    // silence insertion; if they straddle a block, relock in the next block.
    if (target_frame + 7U >= units_per_block)
    {
        ++target_block;
        target_frame = 6U;
    }
    if (target_frame + 2U >= units_per_block)
    {
        ++mCounters.capture_relock_failures;
        notify_discontinuity();
        return;
    }

    mCaptureRelockTargetBlock = target_block;
    mCaptureRelockTargetFrame = target_frame;
    mCaptureGapEstimateFrames = mCaptureRelockPending ? mCaptureGapEstimateFrames + estimated_missing_frames : estimated_missing_frames;
    mCaptureGapLowerBoundFrames = mCaptureRelockPending ? mCaptureGapLowerBoundFrames + position_lower_bound_frames : position_lower_bound_frames;
    mCaptureRelockPending = true;
}

} // namespace modem::m110a
