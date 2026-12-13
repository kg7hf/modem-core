// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

#include "modem/common/cir_equalizer.hpp"
#include "modem/common/dsp/timing_recovery.hpp"
#include "modem/common/status.hpp"
#include "modem/common/types.hpp"
#include "modem/m110a/body_waveform.hpp"
#include "modem/m110a/equalizer.hpp"
#include "modem/m110a/scrambler.hpp"
#include "modem/m110a/synchronization.hpp"

#include <array>
#include <limits>

// =============================================================================
// receiver.hpp - BodyAdaptiveReceiver: adaptive DFE + carrier equalizer engine
// =============================================================================
// The adaptive equalizer engine that trains on the preamble (with the frequency
// race), runs under the geometry its caller selects from the measured delay
// spread (select_body_receiver_geometry below; the callers are serial_burst_decode
// and body_receive_stream), and equalizes the body frame by frame (collapse
// retrain). Runtime-selectable model-based engines (cir_mmse / lmmse_siso) are
// host-only (M110_BODY_RECEIVER_CIR_ENGINE). This header's constants cite the
// measured conformance evidence behind each value.
// Teaching walkthrough: modem/m110a/receiver-orchestration-explainer.md
// =============================================================================

namespace modem::m110a
{

using ::modem::common::BitSpan;
using ::modem::common::CarrierTracker;
using ::modem::common::cir_maximum_rows;
using ::modem::common::cir_maximum_taps;
using ::modem::common::cir_precursor_taps;
using ::modem::common::CirPolyphaseProblem;
using ::modem::common::CirSolveScratch;
using ::modem::common::DataRate;
using ::modem::common::IQSample;
using ::modem::common::IQSampleSpan;
using ::modem::common::MutableIQSampleSpan;
using ::modem::common::Status;

// Body-receiver candidate parameters selected by the measured
// comparisons (PathSim CCIR-good screen, saved MS-DMT captures, and the
// Table 10.1 campaign geometry race). Host tools and sweep drivers share
// these so evidence always describes one receiver definition. The 24-tap
// T/2 feedforward span exists because a 2 ms delayed path sits ~9.6 T/2
// taps past a centered cursor: the previous 17-tap window could not reach
// it, and realizations whose direct path faded were unequalizable (the
// measured bimodal 2400L failure). 24 taps at T/2 span 12 symbols, holding
// the 2 ms echo inside the window with margin; the 5 ms robust-mode echo
// falls outside it and takes the long-delay geometry that
// select_body_receiver_geometry picks from the measured delay spread.
inline constexpr std::size_t body_receiver_feedforward_taps = 24U;
inline constexpr std::size_t body_receiver_feedback_taps = 8U;
// Rate-dependent NLMS equalizer step. Only the robust LOW rates (75/150/300),
// whose Table 10.1 conformance points are the hard 5 ms/5 Hz corner, use the
// gentle step: there the aggressive step misadjusts (gradient noise drives the
// equalizer off the true channel). Every other rate keeps the aggressive step -
// 2400/4800 are convergence-limited (2400 breaks at 0.10: 3 -> 1041 errors), and
// 600/1200 (tested at 2 ms/1 Hz) also regress at 0.10 on fading-biased-frequency
// seeds (600L seed 150234: 0.10 -> 35 errors, 0.40 -> 0). Measured effect of the
// gentle step on the low rates: 300L 1.0e-2 -> ~1e-3..4e-4 (14-24x, still above
// 1e-5), 150L 1.7e-4 -> ~4e-5 (marginal), 75L improved (residual is the separate
// Walsh detector). No mode regresses. Full governed regression: docs + campaign.
inline constexpr float body_receiver_equalizer_step_fast = 0.40F;
inline constexpr float body_receiver_equalizer_step_robust = 0.10F;
inline constexpr float body_receiver_equalizer_step = body_receiver_equalizer_step_fast;

[[nodiscard]] constexpr float body_receiver_equalizer_step_for(DataRate rate) noexcept
{
    return (rate == DataRate::bps75 || rate == DataRate::bps150 || rate == DataRate::bps300) ? body_receiver_equalizer_step_robust : body_receiver_equalizer_step_fast;
}

static_assert(body_receiver_equalizer_step_for(DataRate::bps75) == body_receiver_equalizer_step_robust);
static_assert(body_receiver_equalizer_step_for(DataRate::bps150) == body_receiver_equalizer_step_robust);
static_assert(body_receiver_equalizer_step_for(DataRate::bps300) == body_receiver_equalizer_step_robust);
static_assert(body_receiver_equalizer_step_for(DataRate::bps600) == body_receiver_equalizer_step_fast);
static_assert(body_receiver_equalizer_step_for(DataRate::bps1200) == body_receiver_equalizer_step_fast);
static_assert(body_receiver_equalizer_step_for(DataRate::bps2400) == body_receiver_equalizer_step_fast);
static_assert(body_receiver_equalizer_step_for(DataRate::bps4800) == body_receiver_equalizer_step_fast);

inline constexpr float body_receiver_carrier_proportional_gain = 0.02F;
inline constexpr float body_receiver_carrier_integral_gain = 0.0002F;
// - absolute outage term of the adaptive collapse retrain (see
// BodyAdaptiveReceiver::set_collapse_absolute_threshold). A probe residual at
// or above 90 % of the constellation power is a lost frame regardless of the
// running baseline, which at 7 dB is itself noise-dominated (~0.3-0.5) and
// never lets the relative test fire. Applies to the batch and the streaming
// (embedded) frame walk alike; the embedded targets owe an on-target
// re-qualification against the regenerated golden decodes.
inline constexpr float body_receiver_collapse_absolute_threshold = 0.9F;
// Adaptation family for the probe-trained DFE (3A.4). RLS converges within
// roughly twice the tap count where NLMS needs many tens of symbols, which
// is what 16-20-symbol probes under fast fading require; the forgetting
// factor sets the tracking memory (~1/(1-lambda) symbols).
inline constexpr DfeAdaptation body_receiver_adaptation = DfeAdaptation::nlms;
inline constexpr float body_receiver_rls_forgetting = 0.99F;

// Data-symbol equalization architecture. The adaptive
// family filters data symbols with gradient-adapted taps; the measured 5 ms
// / 5 Hz failure (300L at 7 dB: ~70% raw symbol errors, unchanged with the
// true carrier frequency supplied) is structural - a 20-symbol probe cannot
// converge 46 equalizer taps between fades. The cir_mmse family estimates
// the short channel response from each probe instead, computes the MMSE-DFE
// taps from the estimate, and interpolates the solved taps across each data
// frame, so both bracketing probes inform every data symbol.
// adds lmmse_siso: the per-probe channel anchors of the
// cir_mmse family feeding a per-symbol LMMSE soft-interference-cancelling
// equalizer iterated with the SISO decoder (core/turbo_equalizer.hpp). That
// decoder runs max-log by default (the byte-exact shipped goldens), with an
// optional exact log-MAP (max*) path selected by
// siso_decode_rate_half(..., use_log_map) / TurboEqualizerOptions::log_map.
// Its turbo loop is transmission-scope, so the receiver only seeds it (the
// preamble CIR seed, exposed by cir_channel_seed()) and the host drives the
// engine; selecting it needs the CIR engine compiled in. The turbo loop's
// own runtime levers - iterations, seed_frequency arbitration, log_map, and
// the opt-in default-off/1.0 probe_noise_tracking / extrinsic_damping
// experimentation flags (defaults unchanged, none
// moves an operating point) - live in TurboEqualizerOptions, not here. See
// the turbo-equalizer reference and
// TurboEqualizerOptions for the available controls.
enum class BodyDataEqualizer : std::uint8_t
{
    adaptive,
    cir_mmse,
    lmmse_siso
};

// Compile-time AVAILABILITY of the channel-estimate MMSE-DFE engine.
// The engine is selected
// at RUNTIME with BodyAdaptiveReceiver::select_data_equalizer; the shipped
// default is always the adaptive gradient DFE. Host builds compile the engine
// in (cmake/PublicM110Release.cmake defines M110_BODY_RECEIVER_CIR_ENGINE=1 for the
// native target) so m110_rx_decode can A/B engines by command line; embedded
// profiles leave it out, so the shipped receiver does not hold ~14 KiB of
// never-executed CirEqualizerState on every instance.
//
// Measured race verdict on the mis-composed pre-rev-5 channel (300L, 25 grid
// realizations): adaptive 481 error bits and 19/25 exact versus cir_mmse
// 4345 and 18/25. That number is void as a channel-conformance measurement
// (the development channel model differed from the required model); further tests use a
// corrected channel model. The engine remains a candidate, not the default.
// The gate itself. This header DEFINES M110_BODY_RECEIVER_CIR_ENGINE to 0 by
// default, so any translation unit that includes receiver.hpp without the build
// setting it sees the adaptive-only receiver. The native build sets it to 1
// (cmake/PublicM110Release.cmake: option defaulting ON for this hosted package),
// which compiles in the whole turbo/CIR path - every `#if
// M110_BODY_RECEIVER_CIR_ENGINE` block in receiver.hpp/.cpp, and the seed field
// of BodyReceiveBurstContext. When 0 that entire engine is compiled out.
#ifndef M110_BODY_RECEIVER_CIR_ENGINE
#define M110_BODY_RECEIVER_CIR_ENGINE 0
#endif

// True when `engine` can be selected in this build.
[[nodiscard]] constexpr bool body_receiver_engine_available(BodyDataEqualizer engine) noexcept
{
    return engine == BodyDataEqualizer::adaptive || M110_BODY_RECEIVER_CIR_ENGINE != 0;
}

// Delay-adaptive equalizer geometry. The window must
// hold the delayed path: a 2 ms echo sits +9.6 T/2 taps past the cursor and
// the measured-winning default covers it centered, while long robust-mode
// echoes (5 ms = +24 T/2 taps) need the asymmetric long-delay geometry (short
// precursor, 12.5-symbol postcursor, feedback spanning the echo). Selection
// comes from the measured preamble delay spread, never from the mode label.
struct BodyReceiverGeometry
{
    std::size_t feedforward_taps{};
    std::size_t cursor{};
    std::size_t feedback_taps{};
};

// The longest delay spread, in symbols, the default geometry holds: a 2 ms row
// (5 symbols) stays on it, a 5 ms row (12 symbols) takes the long-delay one.
inline constexpr std::size_t body_receiver_default_delay_symbols = 6U;

[[nodiscard]] constexpr BodyReceiverGeometry select_body_receiver_geometry(std::size_t delay_spread_symbols) noexcept
{
    if (delay_spread_symbols > body_receiver_default_delay_symbols)
    {
        return {32U, 6U, 14U};
    }

    return {body_receiver_feedforward_taps, body_receiver_feedforward_taps / 2U, body_receiver_feedback_taps};
}

// Cross-frame state of the adaptive body equalizer within one interleaver
// block, externalized so a streaming receiver can equalize frame by frame as
// samples arrive. The block-scoped scrambler and channel-state seeds live
// here; the equalizer taps, decision history, and carrier loop remain inside
// the receiver. begin_block_frames seeds it at every block boundary and
// end_block_frames commits the block's residual back to the receiver, which
// reproduces equalize_block exactly.
struct BodyFrameState
{
    BodyDataRandomizer randomizer{};
    float previous_probe_error{};
    float baseline_probe_error{};
    float block_probe_error_energy{};
    std::size_t block_probe_symbols{};
    std::size_t frame_index{};
};

class BodyAdaptiveReceiver
{
public:
    void reset() noexcept;
    [[nodiscard]] Status rearm() noexcept;
    [[nodiscard]] Status configure(std::size_t equalizer_taps, float equalizer_step_size, float carrier_proportional_gain, float carrier_integral_gain, std::size_t feedback_taps = 8U) noexcept;
    [[nodiscard]] Status configure_fractionally_spaced(std::size_t feedforward_taps, std::size_t feedback_taps, float equalizer_step_size, float carrier_proportional_gain, float carrier_integral_gain,
                                                       std::size_t cursor = 0U) noexcept;
    [[nodiscard]] Status train_preamble(IQSampleSpan received_preamble, BitSpan expected_tribits, const BodyAcquisition& acquisition) noexcept;
    [[nodiscard]] Status train_preamble_fractional(IQSampleSpan received_half_symbols, BitSpan expected_tribits, const BodyAcquisition& acquisition) noexcept;

    // WP 5.6 resumable preamble training. The streaming driver arms one training
    // with begin_preamble_training, then advances it a bounded quota of preamble
    // symbol-updates per audio callback with step_preamble_training until it is no
    // longer running; on complete the receiver holds the same trained state the
    // batch train_preamble above would produce. The batch path drives this to
    // completion internally, so every host caller exercises the sliced code.
    enum class PreambleStepOutcome : std::uint8_t
    {
        running,
        complete,
        failed
    };
    [[nodiscard]] Status begin_preamble_training(IQSampleSpan received_samples, std::size_t samples_per_symbol, BitSpan expected_tribits, const BodyAcquisition& acquisition) noexcept;
    [[nodiscard]] PreambleStepOutcome step_preamble_training(std::size_t quota) noexcept;
    [[nodiscard]] bool preamble_training_running() const noexcept;

    [[nodiscard]] Status equalize_block(IQSampleSpan received_symbols, const BodyBlockPlan& plan, MutableIQSampleSpan equalized_symbols) noexcept;
    [[nodiscard]] Status equalize_block_fractional(IQSampleSpan received_half_symbols, const BodyBlockPlan& plan, MutableIQSampleSpan equalized_symbols) noexcept;
    // Supervised re-equalization for iterative decode feedback: every symbol
    // trains against the caller's reference (transmitted-domain tribits, e.g.
    // a re-encoded first-pass decode), so a block whose first pass carried a
    // handful of decision errors is re-run with near-perfect training. The
    // caller owns pass selection: copy the receiver before the first pass,
    // restore, and keep whichever pass re-encodes more consistently.
    [[nodiscard]] Status equalize_block_supervised(IQSampleSpan received_symbols, const BodyBlockPlan& plan, BitSpan reference_tribits, MutableIQSampleSpan equalized_symbols) noexcept;
    [[nodiscard]] Status equalize_block_supervised_fractional(IQSampleSpan received_half_symbols, const BodyBlockPlan& plan, BitSpan reference_tribits, MutableIQSampleSpan equalized_symbols) noexcept;

    // - route the supervised (genie-CIR) 4800-U block through the
    // reduced-state sequence detector (core/sequence_detector) instead of the
    // MMSE-DFE, to MEASURE the sequence-detector ceiling with a per-frame genie
    // CIR. Diagnostic-only (needs the reference); default off leaves every path
    // byte-identical. The shippable non-genie detector is the follow-on.
    void set_sequence_detector_enabled(bool enabled) noexcept { mSequenceDetectorEnabled = enabled; }

    // (4800-U fading): scale the CIR walk's ridge-to-prior weight
    // (cir_ridge_lambda) in the per-frame least-squares anchor solve. > 1 leans
    // the estimate harder on the previous frame's channel (stronger recursive
    // smoothing across frames; the 0.5 Hz conformance channel is coherent over
    // ~50 frames while each frame contributes only 16 probe rows). 1.0 = the
    // shipped weight exactly (the multiply by 1.0F is exact), so byte-identical.
    void set_cir_prior_scale(float scale) noexcept { mCirPriorScale = scale > 0.0F ? scale : 1.0F; }

    // Frame-resumable first-pass (adaptive-family) body equalization; the
    // whole-block entry points route through these. The sample span may be
    // any window that covers the frame plus the feedforward reach - cursor
    // taps before the frame's first cursor sample and feedforward_taps-1 -
    // cursor after its last - with frame_first_symbol indexing symbols
    // within that window; positions outside the span zero-fill. A caller
    // passing block-truncated spans reproduces equalize_block exactly; the
    // streaming receiver instead supplies real neighbor samples in the
    // margins, so at interleaver-block edges its windows see the preamble
    // tail and the adjacent block where the batch path sees zeros - a
    // recorded DD-009 8.1 difference from the whole-block reference, not an
    // equivalence. One equalize_frame call processes the frame's unknown
    // data symbols plus its trailing probe, including collapse retrain and
    // channel-state weighting of the data outputs.
    void begin_block_frames(BodyFrameState& state) noexcept;
    [[nodiscard]] Status equalize_frame(IQSampleSpan received_symbols, std::size_t frame_first_symbol, const BodyBlockPlan& plan, BodyFrameState& state,
                                        MutableIQSampleSpan equalized_symbols) noexcept;
    [[nodiscard]] Status equalize_frame_fractional(IQSampleSpan received_half_symbols, std::size_t frame_first_symbol, const BodyBlockPlan& plan, BodyFrameState& state,
                                                   MutableIQSampleSpan equalized_symbols) noexcept;
    // One 75-bps 32-chip spread group: open-loop candidate correlation, then
    // supervised re-training on the winning spread pattern. No probes, no
    // channel-state weighting, and no residual commit - callers skip
    // end_block_frames on this path, matching equalize_block.
    [[nodiscard]] Status equalize_75_group(IQSampleSpan received_symbols, std::size_t group_first_symbol, bool exceptional_set, BodyFrameState& state, MutableIQSampleSpan equalized_symbols) noexcept;
    [[nodiscard]] Status equalize_75_group_fractional(IQSampleSpan received_half_symbols, std::size_t group_first_symbol, bool exceptional_set, BodyFrameState& state,
                                                      MutableIQSampleSpan equalized_symbols) noexcept;
    void end_block_frames(const BodyFrameState& state) noexcept;

    [[nodiscard]] const ProbeDfe& equalizer() const noexcept { return mEqualizer; }

    [[nodiscard]] const CarrierTracker& carrier_tracker() const noexcept { return mCarrierTracker; }

    [[nodiscard]] bool is_configured() const noexcept { return mConfigured; }

    [[nodiscard]] bool is_trained() const noexcept { return mTrained; }

    // Mean probe-training residual power of the most recently equalized block
    // (unit-power constellation reference). In-lock blocks measure well below
    // one; a block equalized against noise or a lost carrier saturates toward
    // the constellation power. Streaming owners use this as the calibrated
    // loss-of-lock metric; it is not updated by the 75-bps spread path, which
    // carries no probes.
    [[nodiscard]] float last_block_probe_error() const noexcept { return mLastBlockProbeError; }

    // Initial carrier frequency (radians per symbol) of the hypothesis the
    // most recent preamble training selected by measured residual. Owners
    // that need a trustworthy derotation frequency after training (the
    // delay-spread estimator feeding geometry selection) read this instead
    // of re-deciding between the acquisition and refined estimates.
    [[nodiscard]] float selected_training_frequency_radians() const noexcept { return mSelectedTrainingFrequencyRadians; }

    // True when the most recent preamble training escalated past the cheap
    // acquisition hypothesis into the differential/grid frequency race.
    // Ideal-to-clean channels, whose acquisition residual reaches the
    // clamped noise floor, stay false and skip the expensive race; a fading
    // channel that biases the acquisition estimate escalates. Diagnostic only -
    // it never changes the selected receiver definition, and the escalated path
    // reproduces the ungated three-hypothesis result exactly.
    [[nodiscard]] bool last_preamble_race_escalated() const noexcept { return mLastPreambleRaceEscalated; }

    // diagnostic view of the most recent frequency race: every
    // hypothesis trained (acquisition first, then the whole-preamble
    // differential and the channel-fit grid when distinct), its supervised
    // tail residual, and which one won. Pure copies of the race state.
    struct PreambleRaceDiagnostics
    {
        std::array<float, 3U> frequency_radians{};
        std::array<float, 3U> residual{};
        std::size_t count{};
        std::size_t winner{};
        bool escalated{};
    };

    [[nodiscard]] PreambleRaceDiagnostics last_preamble_race() const noexcept
    {
        PreambleRaceDiagnostics diagnostics{};
        diagnostics.frequency_radians = mTrainState.candidate_frequencies;
        diagnostics.residual = mTrainState.candidate_residuals;
        diagnostics.count = mLastPreambleRaceEscalated ? mTrainState.candidate_count : 1U;
        diagnostics.winner = mLastPreambleRaceEscalated ? mTrainState.best_index : 0U;
        diagnostics.escalated = mLastPreambleRaceEscalated;

        if (!mLastPreambleRaceEscalated)
        {
            diagnostics.frequency_radians[0] = mSelectedTrainingFrequencyRadians;
            diagnostics.residual[0] = mLastProbeError;
        }

        return diagnostics;
    }

    // diagnostic knobs for the host instrument (m110_rx_decode).
    // Both default to the shipped behaviour and are byte-neutral there: the
    // race flag only adds an `|| !enabled` to the existing skip test, and the
    // absolute collapse threshold defaults to +infinity so its `>` comparison
    // can never fire. Neither is touched by reset()/configure() - they are
    // receiver-definition settings, not per-burst state. The streaming and
    // embedded owners never call them.
    //
    // set_preamble_race_enabled(false) pins preamble training to the caller's
    // acquisition frequency hypothesis (no differential/grid escalation), so a
    // known-frequency run can separate frequency-race loss from equalizer loss.
    void set_preamble_race_enabled(bool enabled) noexcept { mPreambleRaceEnabled = enabled; }

    // Absolute probe-residual term for the adaptive collapse retrain: the
    // relative test alone cannot declare a full outage at low SNR because the
    // baseline is itself noise-dominated (the CIR family carries this term as
    // absolute_outage_error = 0.9).: promoted to the default
    // (body_receiver_collapse_absolute_threshold); on the
    // corrected channel it took the direct-anchored 300L population from
    // 4.3e-3 to zero errors on 189 tuning seeds and, with the earliest-path
    // anchor, the held-out block from 3.84e-2 to 1.22e-5. Pass +infinity to
    // restore the pre-6.16 relative-only trigger exactly.
    void set_collapse_absolute_threshold(float threshold) noexcept { mCollapseAbsoluteThreshold = threshold; }

    // - runtime data-symbol equalizer engine selection. This is
    // where the adaptive / cir_mmse / lmmse_siso engine is chosen at runtime.
    // Select BEFORE configure/train: the CIR engine seeds its channel state at
    // the end of every preamble training hypothesis, and an engine selected
    // after training simply finds no seed and falls back to the adaptive block
    // walk for that burst. The selection is a receiver-definition setting (not
    // touched by reset()/configure()). Returns unavailable when the engine is
    // compiled out of this build (body_receiver_engine_available).
    // Host tools expose this selection on the command line (in tools/, not
    // edited here): m110_rx_decode --equalizer adaptive|cir|siso and
    // m110_app_decode --engine adaptive|siso, where siso == the lmmse_siso
    // turbo path. The defaults reproduce the shipped adaptive decode.
    [[nodiscard]] Status select_data_equalizer(BodyDataEqualizer engine) noexcept;

    [[nodiscard]] BodyDataEqualizer data_equalizer() const noexcept { return mDataEqualizer; }

    // - seed-only channel estimate. A host-side whole-burst
    // engine (core/turbo_equalizer.hpp; the DD-009 PC profile's turbo
    // decoder) consumes the preamble CIR seed that the cir_mmse/lmmse_siso
    // trainings produce, but the streaming receiver that feeds it must keep
    // decoding through its ADAPTIVE frame walk byte-identically: that walk is
    // what the embedded targets run and what the vector-qualification goldens
    // pin. Selecting a CIR-family engine on that receiver would break both -
    // seed_cir_state commits its search result into the live carrier tracker
    // and the shared support precursor, and the CIR engines give up winner
    // memoization (memoize_winner) for a literal re-run. With this flag set
    // and the adaptive engine selected, the same seed search runs exactly
    // once, on the winner's trained state at the end of preamble training,
    // and stores its result in mCirState only: the tracker, the precursor,
    // the equalizer and the memoization are untouched, so the adaptive decode
    // that follows is bit-for-bit the shipped one, and cir_channel_seed()
    // reports the values a lmmse_siso selection would have produced on the
    // same training (the seed epoch's own copies of the carrier ramp and the
    // precursor, which the adaptive walk never carries). A receiver-definition
    // setting like the engine selection - reset()/configure()/rearm() leave it
    // alone, so a long-geometry retrain inherits it. Unavailable where the CIR
    // engine is compiled out (false is always accepted there).
    [[nodiscard]] Status set_seed_channel_estimate(bool enabled) noexcept;

    [[nodiscard]] bool seed_channel_estimate() const noexcept { return mSeedChannelEstimate; }

#if M110_BODY_RECEIVER_CIR_ENGINE
    // - the preamble channel seed the CIR family trained (a pure
    // copy, no arithmetic), for a host-driven engine that continues the
    // channel track from where training left it: the T/2 CIR (indexed
    // q + precursor, make_cir_layout(feedforward_taps, precursor).support
    // entries), its noise-variance estimate, the anchor's symbol position
    // relative to the first body symbol, and the open-loop carrier ramp
    // (phase at the first body symbol's cursor sample, radians per symbol).
    // seeded is false until a cir_mmse/lmmse_siso preamble training - or an
    // adaptive one under set_seed_channel_estimate(true) -
    // succeeds. Under a CIR-family engine the ramp and precursor are the live
    // tracker's and mFitWorkspace's (the engine's own walk continues from
    // them); under the adaptive engine they are the seed epoch's stored
    // copies, because the live tracker and precursor belong to the adaptive
    // walk and the seed search never touched them.
    struct CirChannelSeed
    {
        std::array<IQSample, cir_maximum_taps> channel{};
        std::size_t precursor{cir_precursor_taps};
        float noise_variance{};
        float anchor_symbol{};
        float carrier_phase{};
        // The carrier tracker's frequency at the seed epoch (its last 48
        // preamble symbols) and the preamble-wide training frequency the
        // acquisition selected. The tracker value is a per-epoch quantity:
        // in a joint fade at the preamble tail it can sit at its clamp while
        // the whole-preamble estimate is still right. These two are exactly
        // the two seed-frequency hypotheses the host-side turbo path chooses
        // between: TurboEqualizerOptions::seed_frequency (default arbitrate)
        // scores tracker vs acquisition by decoder agreement and picks, while
        // tracker/acquisition force one. That arbitration lives in the turbo
        // path (core/turbo_equalizer.hpp), not in this receiver - the receiver
        // only hands both candidates forward in this seed.
        float carrier_frequency{};
        float acquisition_frequency{};
        bool seeded{};
    };

    [[nodiscard]] CirChannelSeed cir_channel_seed() const noexcept
    {
        CirChannelSeed seed{};
        seed.channel = mCirState.channel;
        seed.noise_variance = mCirState.noise_variance;
        seed.anchor_symbol = mCirState.anchor_symbol;
        seed.acquisition_frequency = mSelectedTrainingFrequencyRadians;
        seed.seeded = mCirState.seeded;

        if (mDataEqualizer == BodyDataEqualizer::adaptive)
        {
            // Seed-only mode: the live tracker and the shared
            // precursor are the adaptive walk's and were never written by the
            // seed search; report the seed epoch's own copies.
            seed.precursor = mCirState.seed_precursor;
            seed.carrier_phase = mCirState.seed_carrier_phase;
            seed.carrier_frequency = mCirState.seed_carrier_frequency;
        }
        else
        {
            seed.precursor = mFitWorkspace.support_precursor;
            seed.carrier_phase = mCarrierTracker.phase_radians();
            seed.carrier_frequency = mCarrierTracker.frequency_radians_per_symbol();
        }

        return seed;
    }
#endif

private:
    // WP 5.6 Phase A winner memoization is valid only for the adaptive engine
    // under NLMS (see receiver.cpp); the CIR engine re-runs the winner.
    [[nodiscard]] bool memoize_winner() const noexcept { return mDataEqualizer == BodyDataEqualizer::adaptive && body_receiver_adaptation == DfeAdaptation::nlms; }

    // Always-present preamble channel-fit frequency-search workspace.
    // The third training frequency hypothesis (the grid_build_rows/advance_search_grid
    // channel-fit grid) runs on every fractionally-spaced mode regardless of the
    // data-symbol equalizer family, so its polyphase solve buffers cannot live inside the
    // compile-time-gated CirEqualizerState. When the CIR family is compiled it
    // reuses these same buffers - every solve rebuilds each row it reads before
    // use, so the search and the CIR equalizer never alias in time.
    // support_precursor is the shared CIR precursor length: the search reads it
    // and, in cir_mmse builds, seed_cir_state writes it.
    struct PreambleFitWorkspace
    {
        CirPolyphaseProblem even_problem{};
        CirPolyphaseProblem odd_problem{};
        CirSolveScratch scratch{};
        std::size_t support_precursor{cir_precursor_taps};
        // - per-grid-point observation inputs, promoted from the former
        // search_preamble_frequency_radians stack locals so the sliced grid can
        // resume between points: each point rebuilds observations[] by rotating
        // these frozen raw samples through the trial derotation slope.
        std::array<IQSample, cir_maximum_rows> even_raw{};
        std::array<IQSample, cir_maximum_rows> odd_raw{};
        std::array<float, cir_maximum_rows> even_offset{};
        std::array<float, cir_maximum_rows> odd_offset{};
    };

    // WP 5.6 Phase A - memoized end-of-training state of the winning frequency
    // hypothesis so the race need not retrain the winner on identical data. It
    // covers exactly the NLMS-mutated equalizer state plus the carrier loop, and
    // is valid only for the NLMS adaptation family (see ProbeDfe::NlmsState); RLS
    // and CIR builds keep the literal retrain.
    struct PreambleWinnerSnapshot
    {
        ProbeDfe::NlmsState equalizer{};
        float carrier_phase{};
        float carrier_frequency{};
    };

    // WP 5.6 - resumable preamble training. The acquisition hypothesis's prefix
    // channel estimate and its multi-pass replay (the 100-290 ms cost the H750
    // profile flagged) are advanced a bounded quota of symbol-updates per step so
    // the streaming callback stays under its deadline; the trained state lives in
    // mEqualizer/mCarrierTracker (members) and the loop cursors/accumulators live
    // here, so a resumed continuation reproduces the monolith's exact op sequence.
    struct PreambleTrainState
    {
        // - the escalation (frequency race) is now resumable, so the
        // outer stage machine carries the refine/grid/candidate race across audio
        // callbacks. hypothesis drives the reusable inner trainer for whichever
        // Phase is active; refine/search_build/search_grid advance the frequency
        // race one quantum at a time; complete/failed are terminal.
        enum class Stage : std::uint8_t
        {
            idle,
            hypothesis,
            refine,
            search_build,
            search_grid,
            complete,
            failed
        };
        // What the inner trainer's finalize transition does next.
        enum class Phase : std::uint8_t
        {
            acquisition,
            candidate,
            winner
        };
        enum class InnerSub : std::uint8_t
        {
            prefix,
            replay
        };

        Stage stage{Stage::idle};
        Phase phase{Phase::acquisition};
        Status result{};

        // Frozen inputs (caller keeps the underlying buffers valid until done).
        IQSampleSpan samples{};
        BitSpan tribits{};
        std::size_t samples_per_symbol{1U};
        BodyAcquisition acquisition{};
        float acquisition_frequency_radians{};
        std::size_t pretraining_support_precursor{};
        float acquisition_residual{};

        // Inner-trainer cursor + accumulators (one hypothesis at current_frequency).
        bool inner_active{};
        InnerSub sub{InnerSub::prefix};
        float current_frequency{};
        IQSample channel_cross{};
        float reference_energy{};
        std::size_t prefix_index{};
        std::size_t estimate_symbols{};
        std::size_t pass{};
        std::size_t symbol{};
        std::size_t training_passes{};
        std::size_t residual_symbols{};
        std::size_t preamble_length{};
        float training_residual_energy{};

        // - resumable escalation cursors/accumulators. refine_accum sums
        // the whole-preamble lag-1 differential in index order (starting at 1),
        // bit-identical to the former refine_body_preamble_frequency. grid_offset is the
        // running float accumulator (advanced += 0.008F); it is never recomputed
        // from an integer index (load-bearing for byte-identity). best_snapshot
        // memoizes the winning hypothesis end-state (NLMS build) so the winner
        // need not be retrained, and must survive yields, hence its home here.
        std::size_t refine_index{};
        IQSample refine_accum{};
        std::array<float, 3U> candidate_frequencies{};
        // Diagnostic only: each candidate's supervised tail
        // residual as measured, so the race decision can be audited.
        std::array<float, 3U> candidate_residuals{};
        std::size_t candidate_count{};
        std::size_t candidate_index{};
        std::size_t best_index{};
        float best_residual{};
        float grid_offset{};
        float grid_best_frequency{};
        float grid_best_residual{};
        bool search_valid{};
        PreambleWinnerSnapshot best_snapshot{};
    };

#if M110_BODY_RECEIVER_CIR_ENGINE
    // Channel-estimate (CIR-MMSE) equalizer state, compiled only when that
    // family is selected: the previous CIR (the ridge prior and
    // frequency-nudge reference), the left anchor's solved taps, the
    // committed-symbol feedback seed, and the outage re-acquisition
    // accumulators. The polyphase solve buffers and the precursor length live
    // in PreambleFitWorkspace above, shared with the always-present search.
    struct CirEqualizerState
    {
        std::array<IQSample, cir_maximum_taps> channel{};
        std::array<IQSample, ProbeDfe::maximum_feedforward_taps> anchor_feedforward{};
        std::array<IQSample, ProbeDfe::maximum_feedback_taps> anchor_feedback{};
        std::array<IQSample, ProbeDfe::maximum_feedback_taps> committed_history{};
        // Re-acquisition accumulators: decision-free probe rows stacked
        // across consecutive outage frames until the channel is
        // overdetermined without any prior, because a single probe's clean
        // rows alone cannot re-identify the channel after a deep fade.
        CirPolyphaseProblem recovery_even_problem{};
        CirPolyphaseProblem recovery_odd_problem{};
        float anchor_residual{0.01F};
        float anchor_symbol{};
        float noise_variance{0.05F};
        // - the seed epoch's own copies of what seed_cir_state
        // commits to the live receiver under a CIR-family engine: the
        // precursor split it chose and the carrier ramp (theta_end,
        // best_frequency) after the tracker's own wrap/clamp. Under those
        // engines they equal the live tracker and mFitWorkspace.support_precursor
        // right after training; under the adaptive engine in seed-only mode
        // they are the ONLY record, because the live state is deliberately
        // left to the adaptive walk.
        std::size_t seed_precursor{cir_precursor_taps};
        float seed_carrier_phase{};
        float seed_carrier_frequency{};
        bool seeded{};
    };
#endif

    [[nodiscard]] Status train_preamble_impl(IQSampleSpan received_samples, std::size_t samples_per_symbol, BitSpan expected_tribits, const BodyAcquisition& acquisition) noexcept;
    // WP 5.6 resumable inner trainer. inner_trainer_begin arms one hypothesis at
    // frequency_radians; inner_trainer_step advances its prefix estimate + multi-
    // pass replay by up to `quota` symbol-updates, setting finished/status on
    // completion. Both the acquisition hypothesis and every escalation candidate
    // (and, in the RLS/CIR fallback, the winner re-run) drive this same trainer.
    void inner_trainer_begin(float frequency_radians) noexcept;
    [[nodiscard]] std::size_t inner_trainer_step(std::size_t quota, bool& finished, Status& status) noexcept;
    // - resumable escalation (the fading frequency race), driven by
    // step_preamble_training after the acquisition hypothesis trains with a
    // residual above the skip floor. finalize_hypothesis is the inner trainer's
    // finalize transition (branch on Phase); advance_refine walks the whole-
    // preamble differential one index/quantum; grid_build_rows builds the polyphase
    // rows once; advance_search_grid solves the 21-point channel-fit grid one
    // point/quantum; dispatch_race starts the candidate trainings (or completes on
    // a lone acquisition hypothesis); select_winner restores/re-runs the strict-
    // minimum-residual winner. Each drives mEqualizer/mCarrierTracker/mFitWorkspace
    // in place with the monolith's exact op sequence - no parallel decode path.
    void finalize_hypothesis() noexcept;
    [[nodiscard]] std::size_t advance_refine(std::size_t credits) noexcept;
    void grid_build_rows() noexcept;
    [[nodiscard]] std::size_t advance_search_grid(std::size_t credits) noexcept;
    void dispatch_race() noexcept;
    void select_winner() noexcept;
    // The single successful terminal transition of the training machine
    // (every path that leaves the winner's trained state live lands here);
    // runs the seed-only channel-estimate search from it.
    void complete_preamble_training() noexcept;
    [[nodiscard]] Status equalize_block_impl(IQSampleSpan received_samples, std::size_t samples_per_symbol, const BodyBlockPlan& plan, MutableIQSampleSpan equalized_symbols) noexcept;
    [[nodiscard]] Status equalize_frame_impl(IQSampleSpan received_samples, std::size_t samples_per_symbol, std::size_t frame_first_symbol, const BodyBlockPlan& plan, BodyFrameState& state,
                                             MutableIQSampleSpan equalized_symbols) noexcept;
    [[nodiscard]] Status equalize_75_group_impl(IQSampleSpan received_samples, std::size_t samples_per_symbol, std::size_t group_first_symbol, bool exceptional_set, BodyFrameState& state,
                                                MutableIQSampleSpan equalized_symbols) noexcept;
    [[nodiscard]] Status equalize_block_supervised_impl(IQSampleSpan received_samples, std::size_t samples_per_symbol, const BodyBlockPlan& plan, BitSpan reference_tribits,
                                                        MutableIQSampleSpan equalized_symbols) noexcept;
#if M110_BODY_RECEIVER_CIR_ENGINE
    // commit_live_state: adopt the searched carrier ramp into mCarrierTracker
    // and the chosen precursor into mFitWorkspace (the CIR engines' walk
    // continues from them); false is the seed-only search, which
    // records the same result in mCirState alone.
    void seed_cir_state(IQSampleSpan received_samples, std::size_t samples_per_symbol, BitSpan expected_tribits, bool commit_live_state) noexcept;
    [[nodiscard]] Status equalize_block_cir(IQSampleSpan received_half_symbols, const BodyBlockPlan& plan, MutableIQSampleSpan equalized_symbols) noexcept;
    [[nodiscard]] Status equalize_block_supervised_cir(IQSampleSpan received_half_symbols, const BodyBlockPlan& plan, BitSpan reference_tribits, MutableIQSampleSpan equalized_symbols) noexcept;
    // Reduced-state sequence-detector block equalize (Ungerboeck RSSE via
    // core/sequence_detector) using a per-frame genie CIR fit from reference_tribits.
    // The diversity-recovering detector for uncoded 4800 fading; measures the ceiling.
    void note_block_tail_history(const BodyBlockPlan& plan, BitSpan reference_tribits) noexcept;
    [[nodiscard]] Status equalize_block_mlse(IQSampleSpan received_half_symbols, const BodyBlockPlan& plan, BitSpan reference_tribits, MutableIQSampleSpan equalized_symbols) noexcept;
#endif

    ProbeDfe mEqualizer{};
    CarrierTracker mCarrierTracker{};
    PreambleFitWorkspace mFitWorkspace{};
#if M110_BODY_RECEIVER_CIR_ENGINE
    CirEqualizerState mCirState{};
#endif
    bool mSequenceDetectorEnabled{false};
    float mCirPriorScale{1.0F};
    // Whole-burst: the most recent KNOWN symbols (constellation indices, newest
    // last) preceding the next block/frame the in-walk sequence detector will
    // start on - the preamble tail after training, then each frame's probes.
    std::array<std::uint8_t, 16U> mSequenceHistory{};
    std::size_t mSequenceHistoryLength{};
    std::size_t mSamplesPerSymbol{1U};
    float mLastProbeError{};
    float mLastBlockProbeError{};
    float mSelectedTrainingFrequencyRadians{};
    bool mConfigured{};
    bool mTrained{};
    bool mLastPreambleRaceEscalated{};
    bool mPreambleRaceEnabled{true};
    float mCollapseAbsoluteThreshold{body_receiver_collapse_absolute_threshold};
    BodyDataEqualizer mDataEqualizer{BodyDataEqualizer::adaptive};
    bool mSeedChannelEstimate{false};
    PreambleTrainState mTrainState{};
};

} // namespace modem::m110a
