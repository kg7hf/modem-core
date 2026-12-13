// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

/*
================================================================================
receiver.cpp - BodyAdaptiveReceiver: the adaptive DFE + carrier equalizer engine
================================================================================
The "brain" that turns a located burst into equalized symbols. It trains on the
preamble (running a frequency RACE between three hypotheses to beat fade-biased
acquisition), runs under the equalizer geometry its caller selected from the
measured delay spread (serial_burst_decode and body_receive_stream choose it),
equalizes the body frame by frame (re-training on each probe, collapse-retraining a
frame the fading knocked it off), and optionally runs model-based engines (CIR-MMSE,
or seeds a host-side whole-burst turbo decoder). Its resumable training lets a
streaming caller stay under a per-callback deadline while remaining byte-identical to
the monolithic path.

  INPUT  : received (T/2) symbols + a BodyAcquisition; the expected preamble tribits.
  OUTPUT : equalized symbols (to the demapper/FEC); diagnostics; an optional CIR seed.
  DEPENDS: equalizer (ProbeDfe), cir_equalizer, synchronization (CarrierTracker),
           demapper, scrambler.

KEY GROUPS
----------
  configure / train_preamble / begin+step_preamble_training   setup + resumable training
  the frequency race: finalize_hypothesis, advance_refine, grid_build_rows,
      advance_search_grid, dispatch_race, select_winner, complete_preamble_training
  equalize_block / equalize_frame (+ _impl) / equalize_75_group   the data walk
  select_data_equalizer / set_seed_channel_estimate / seed_cir_state / *_cir   engines
The runtime engine (adaptive vs cir_mmse vs lmmse_siso) is chosen by
select_data_equalizer; the shipped default is always the adaptive gradient DFE.
The CIR/turbo engines are host-only (compile-gated by M110_BODY_RECEIVER_CIR_ENGINE,
0 by default in receiver.hpp; the native build sets 1). The lmmse_siso / whole-burst
turbo decoder runs in core/turbo_equalizer.hpp; this file only produces its CIR seed
(cir_channel_seed carries BOTH candidate seed frequencies). The turbo loop's runtime
levers - iterations, seed_frequency arbitration, log_map, and the opt-in default-off
probe_noise_tracking / extrinsic_damping flags - live in TurboEqualizerOptions there,
not here.
Teaching walkthrough: modem/m110a/receiver-orchestration-explainer.md
================================================================================
*/

#include "modem/m110a/receiver.hpp"

#include "modem/common/constants.hpp"
#include "modem/common/convert.hpp"
#include "modem/common/sequence_detector.hpp"
#include "modem/m110a/demapper.hpp"
#include "modem/m110a/scrambler.hpp"

#include <algorithm>
#include <array>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <memory>
#include <tuple>
#include <vector>

#include "modem/common/status.hpp"
namespace modem::m110a
{

using ::modem::common::as_real;
using ::modem::common::BitSpan;
using ::modem::common::BodyInterleave;
using ::modem::common::CarrierTracker;
using ::modem::common::cir_maximum_rows;
using ::modem::common::cir_maximum_taps;
using ::modem::common::cir_mmse_dfe_solve;
using ::modem::common::cir_noise_inflation;
using ::modem::common::cir_polyphase_solve;
using ::modem::common::cir_polyphase_taps;
using ::modem::common::cir_preamble_seed_symbols;
using ::modem::common::cir_precursor_taps;
using ::modem::common::cir_residual_dof;
using ::modem::common::cir_tap_index;
using ::modem::common::CirMmseGeometry;
using ::modem::common::CirPolyphaseProblem;
using ::modem::common::DataRate;
using ::modem::common::detect_sequence;
using ::modem::common::element_or;
using ::modem::common::FixedCirChannel;
using ::modem::common::index_in;
using ::modem::common::IQSample;
using ::modem::common::IQSampleSpan;
using ::modem::common::make_cir_layout;
using ::modem::common::MutableIQSampleSpan;
using ::modem::common::sequence_detector_no_symbol;
using ::modem::common::sequence_detector_scratch_sizes;
using ::modem::common::SequenceDetectorGeometry;
using ::modem::common::SequenceDetectorScratch;
using ::modem::common::Status;
using ::modem::common::StatusCode;
using ::modem::common::to_offset;
using ::modem::common::to_subscript;
using ::modem::common::two_pi;

// Lower bound on the per-frame probe residual power used for channel-state
// weighting, relative to the unit-power constellation. It caps the weight a
// single short probe run can claim and guards the reciprocal.
constexpr float probe_noise_floor = 0.01F;

// frequency-hypothesis gating threshold. When the acquisition-trained
// preamble residual is at or below this value the frequency race is skipped.
// It is pinned at the residual floor deliberately: inner_trainer_step clamps
// mLastProbeError at probe_noise_floor, so at the floor no differential
// or grid hypothesis can score strictly lower, and the race keeps the strict
// minimum, which ties to the first (acquisition) hypothesis. Skipping there is
// therefore outcome-identical to running the full race - the WCET is removed on
// ideal-to-clean channels with no change to the selected receiver definition on
// any channel. Raising it above the floor trades provable equivalence for an
// empirical no-regression measurement on the governed rare-tail seeds.
constexpr float body_preamble_race_skip_residual = probe_noise_floor;

// A collapse retrain fires only when the mean probe residual is both a large
// fraction of the constellation power and far above the block's running
// residual baseline: the absolute floor alone would false-fire continuously
// at low SNR (where the noise-dominated residual is legitimately large and a
// retrain only overfits the short probe), while the relative test isolates a
// genuine equalizer collapse against clean operation at high SNR. The pass
// count bounds the extra work per collapsed frame.
constexpr float collapse_retrain_threshold = 0.50F;
constexpr float collapse_retrain_baseline_ratio = 2.0F;
constexpr std::size_t collapse_retrain_passes = 4U;

// - resumable escalation grid geometry. The grid is a running-float
// accumulator (grid_offset advanced by preamble_grid_search_step) with the exact
// termination bound below; both are load-bearing for byte-identity with the
// former synchronous search_preamble_frequency_radians and must never be replaced
// by a recomputed integer index.
constexpr float preamble_grid_search_span = 0.08F;
constexpr float preamble_grid_search_step = 0.008F;
// Conservative credit weight of one grid quantum relative to one preamble
// symbol-update: a grid point runs two cir_polyphase_solve over <=48 rows / <=16
// taps plus ~96 std::polar. Over-charging only makes the real step finish under
// budget; it never changes the decode (quota is a pure yield-placement knob).
constexpr std::size_t preamble_grid_point_weight = 20U;

// WP 5.6 Phase A - winner memoization is complete only for the NLMS adaptation
// family (ProbeDfe::NlmsState captures exactly what train_nlms mutates). RLS's
// inverse-correlation matrix and the CIR engine's seeded mCirState are not
// captured, so those configurations fall back to the literal winner re-run.
//: the engine is a runtime selection, so the decision is the member
// predicate memoize_winner() (adaptive engine + NLMS), evaluated where the former
// compile-time constant was tested; the adaptive default takes the identical
// branch it always did.

static void make_equalizer_window(IQSampleSpan received_samples, std::size_t symbol_index, std::size_t samples_per_symbol, float carrier_phase, float frequency_radians_per_symbol,
                                  const ProbeDfe& equalizer, std::array<IQSample, ProbeDfe::maximum_feedforward_taps>& window) noexcept
{
    window.fill(IQSample{});
    const auto center_sample = symbol_index * samples_per_symbol + samples_per_symbol - 1U;

    // - the per-tap derotation phasor advances by a constant angle
    // (-frequency_radians_per_symbol / samples_per_symbol) as the tap index
    // increases, so seed it once and step it with one complex multiply per tap
    // instead of a std::polar (~24 transcendentals/symbol). Decode-preserving:
    // the ~1e-6 recurrence drift over the small feedforward span is far below
    // the soft-decision margin (host decode==golden and the sweep guards hold).
    const auto inverse_samples_per_symbol = 1.0F / as_real(samples_per_symbol);
    const auto phasor_step = std::polar(1.0F, -frequency_radians_per_symbol * inverse_samples_per_symbol);
    const auto initial_symbol_offset = -as_real(equalizer.cursor()) * inverse_samples_per_symbol;
    auto phasor = std::polar(1.0F, -(carrier_phase + frequency_radians_per_symbol * initial_symbol_offset));
    // Signed: the precursor taps reach before the first received sample.
    auto sample_index = to_offset(center_sample) - to_offset(equalizer.cursor());

    for (std::size_t tap = 0U; tap < equalizer.feedforward_taps(); ++tap, ++sample_index)
    {
        // The try-index form, not element_or: an out-of-range tap keeps the +0 fill
        // (fallback * phasor could produce -0).
        if (const auto sample = index_in(sample_index, received_samples.size()))
        {
            window[tap] = received_samples[*sample] * phasor;
        }

        phasor *= phasor_step;
    }
}

void BodyAdaptiveReceiver::reset() noexcept
{
    mEqualizer.reset();
    mCarrierTracker.reset(0.0F, 0.0F);
    // The preamble frequency-search workspace is stale-safe - every solve
    // rebuilds each row it reads before use - so only its shared precursor
    // length needs re-seeding here.
    mFitWorkspace.support_precursor = cir_precursor_taps;
#if M110_BODY_RECEIVER_CIR_ENGINE
    // Reconstruct directly in the member's storage. Assignment from
    // CirEqualizerState{} materializes a multi-KiB temporary that overflows
    // the embedded application task's bounded stack; the in-place reconstruct
    // avoids it. The default (adaptive) build carries no mCirState at all.
    std::destroy_at(std::addressof(mCirState));
    std::construct_at(std::addressof(mCirState));
#endif
    mSamplesPerSymbol = 1U;
    mLastProbeError = probe_noise_floor;
    mLastBlockProbeError = 0.0F;
    mSequenceHistoryLength = 0U;
    mConfigured = false;
    mTrained = false;
}

Status BodyAdaptiveReceiver::select_data_equalizer(BodyDataEqualizer engine) noexcept
{
    if (!body_receiver_engine_available(engine))
    {
        return {StatusCode::unavailable, "requested body equalizer engine is not compiled into this build"};
    }

    mDataEqualizer = engine;
    return Status::success();
}

Status BodyAdaptiveReceiver::set_seed_channel_estimate(bool enabled) noexcept
{
#if M110_BODY_RECEIVER_CIR_ENGINE
    mSeedChannelEstimate = enabled;
    return Status::success();
#else
    // The seed search is the CIR engine's own code and workspace; a build
    // without it cannot produce a seed, and must say so rather than hand
    // back unseeded values.
    if (enabled)
    {
        return {StatusCode::unavailable, "the preamble channel seed needs the CIR engine compiled into this build"};
    }

    return Status::success();
#endif
}

Status BodyAdaptiveReceiver::rearm() noexcept
{
    if (!mConfigured)
    {
        return {StatusCode::unavailable, "adaptive receiver is not configured"};
    }

    mEqualizer.reset();
    mCarrierTracker.reset(0.0F, 0.0F);
    mFitWorkspace.support_precursor = cir_precursor_taps;
#if M110_BODY_RECEIVER_CIR_ENGINE
    std::destroy_at(std::addressof(mCirState));
    std::construct_at(std::addressof(mCirState));
#endif
    mLastProbeError = probe_noise_floor;
    mLastBlockProbeError = 0.0F;
    mSequenceHistoryLength = 0U;
    mTrained = false;
    return Status::success();
}

Status BodyAdaptiveReceiver::configure(std::size_t equalizer_taps, float equalizer_step_size, float carrier_proportional_gain, float carrier_integral_gain, std::size_t feedback_taps) noexcept
{
    reset();
    const auto equalizer_status = mEqualizer.configure(equalizer_taps, feedback_taps, 1U, equalizer_taps / 2U, equalizer_step_size, 0.0F, body_receiver_adaptation, body_receiver_rls_forgetting);

    if (!equalizer_status.is_ok())
    {
        return equalizer_status;
    }

    const auto carrier_status = mCarrierTracker.configure(carrier_proportional_gain, carrier_integral_gain);

    if (!carrier_status.is_ok())
    {
        return carrier_status;
    }

    mConfigured = true;
    mTrained = false;
    mSamplesPerSymbol = 1U;
    return Status::success();
}

Status BodyAdaptiveReceiver::configure_fractionally_spaced(std::size_t feedforward_taps, std::size_t feedback_taps, float equalizer_step_size, float carrier_proportional_gain,
                                                           float carrier_integral_gain, std::size_t cursor) noexcept
{
    reset();
    const auto equalizer_status =
        mEqualizer.configure(feedforward_taps, feedback_taps, 2U, cursor == 0U ? feedforward_taps / 2U : cursor, equalizer_step_size, 0.0F, body_receiver_adaptation, body_receiver_rls_forgetting);

    if (!equalizer_status.is_ok())
    {
        return equalizer_status;
    }

    const auto carrier_status = mCarrierTracker.configure(carrier_proportional_gain, carrier_integral_gain);

    if (!carrier_status.is_ok())
    {
        return carrier_status;
    }

    mConfigured = true;
    mTrained = false;
    mSamplesPerSymbol = 2U;
    return Status::success();
}

Status BodyAdaptiveReceiver::train_preamble(IQSampleSpan received_preamble, BitSpan expected_tribits, const BodyAcquisition& acquisition) noexcept
{
    return train_preamble_impl(received_preamble, 1U, expected_tribits, acquisition);
}

Status BodyAdaptiveReceiver::train_preamble_fractional(IQSampleSpan received_half_symbols, BitSpan expected_tribits, const BodyAcquisition& acquisition) noexcept
{
    return train_preamble_impl(received_half_symbols, 2U, expected_tribits, acquisition);
}

namespace
{

// The known tribit of a probe symbol: the probe's designator (0 for an ordinary
// frame) spread over the symbol, except that a 20-symbol probe's last four are zero.
[[nodiscard]] std::uint8_t probe_symbol_tribit(const BodyBlockPlan& plan, std::uint8_t known_value, std::size_t symbol) noexcept
{
    return plan.known_symbols_per_probe == 20U && symbol >= 16U ? std::uint8_t{0U} : body_channel_symbol_tribit(known_value, symbol);
}

#if M110_BODY_RECEIVER_CIR_ENGINE
// Ridge-prior weight for the per-probe CIR solve: the Bayesian ratio of the
// measurement noise to the per-tap prior mismatch, where the mismatch is the
// channel's own innovation across one anchor interval plus the prior
// estimate's error. The anchor-interval correlation is a design constant for
// the qualification fading rates; the clamp keeps the solve inside the
// one-coherence-interval memory regime that the failed gradient adaptation
// proved necessary.
constexpr float cir_anchor_correlation = 0.87F;

[[nodiscard]] float cir_ridge_lambda(float noise_variance, std::size_t support_taps, float prior_power, float mean_row_weight) noexcept
{
    const auto support = as_real(support_taps);
    const auto innovation = 2.0F * (1.0F - cir_anchor_correlation) * std::max(prior_power, 0.1F);
    const auto prior_error = support * noise_variance / std::max(mean_row_weight, 1.0F);
    const auto lambda = noise_variance * support / (innovation + prior_error);
    return lambda < 1.0F ? 1.0F : lambda > 16.0F ? 16.0F : lambda;
}

[[nodiscard]] bool mlse_debug_enabled() noexcept
{
#if defined(_MSC_VER)
    std::size_t required_count{};
    // The count includes the terminator, so an empty value still means present.
    return ::getenv_s(&required_count, nullptr, 0U, "M110_MLSE_DEBUG") == 0 && required_count != 0U;
#else
    return std::getenv("M110_MLSE_DEBUG") != nullptr;
#endif
}
#endif

// - the polyphase lag layout (CirLayout / make_cir_layout /
// cir_tap_index) moved verbatim to core/cir_equalizer.hpp so the turbo
// engine indexes the same T/2 CIR the preamble search and the cir_mmse walk
// do. Integer arithmetic only, so the move is decode-neutral.

} // namespace

// - the two escalation frequency-estimate helpers were folded into the
// resumable machine and their standalone definitions removed:
//   * the whole-preamble lag-1 differential (former refine_body_preamble_frequency)
//     is now accumulated one index/quantum inside advance_refine();
//   * the least-squares channel-fit grid (former search_preamble_frequency_radians)
//     is now the sliced pair grid_build_rows() + advance_search_grid(), amortizing
//     one grid point per callback.
// Both keep the former arithmetic exactly; they had no caller outside the escalation.

Status BodyAdaptiveReceiver::train_preamble_impl(IQSampleSpan received_samples, std::size_t samples_per_symbol, BitSpan expected_tribits, const BodyAcquisition& acquisition) noexcept
{
    // Batch entry: arm the resumable machine and drive it to completion with an
    // unbounded quota. Every host caller (rx_decode, the sweep, the tests, the
    // dwell harness) reaches the sliced code this way, so the phase5 golden and
    // the dwells are a continuous byte-identity check on it.
    const auto status = begin_preamble_training(received_samples, samples_per_symbol, expected_tribits, acquisition);

    if (!status.is_ok())
    {
        return status;
    }

    auto outcome = step_preamble_training(std::numeric_limits<std::size_t>::max());

    while (outcome == PreambleStepOutcome::running)
    {
        outcome = step_preamble_training(std::numeric_limits<std::size_t>::max());
    }

    return mTrainState.result;
}

Status BodyAdaptiveReceiver::begin_preamble_training(IQSampleSpan received_samples, std::size_t samples_per_symbol, BitSpan expected_tribits, const BodyAcquisition& acquisition) noexcept
{
    // Whole-burst: the preamble's last symbols are the known history the in-walk
    // sequence detector starts block 0 on (pure bookkeeping, no arithmetic).
    mSequenceHistoryLength = std::min<std::size_t>(mSequenceHistory.size(), expected_tribits.size());

    for (std::size_t index = 0U; index < mSequenceHistoryLength; ++index)
    {
        mSequenceHistory[index] = expected_tribits[expected_tribits.size() - mSequenceHistoryLength + index];
    }

    if (!mConfigured || mSamplesPerSymbol != samples_per_symbol || received_samples.empty() || received_samples.size() != expected_tribits.size() * samples_per_symbol ||
        acquisition.symbol_rate_hz <= 0.0F)
    {
        mTrainState.stage = PreambleTrainState::Stage::idle;
        return {StatusCode::invalid_argument, "adaptive receiver preamble buffers are invalid"};
    }

    auto& state = mTrainState;
    state.samples = received_samples;
    state.tribits = expected_tribits;
    state.samples_per_symbol = samples_per_symbol;
    state.acquisition = acquisition;
    state.acquisition_frequency_radians = acquisition.frequency_offset_hz * two_pi / acquisition.symbol_rate_hz;
    state.result = Status::success();

    // - frequency-hypothesis gating. Train the cheap acquisition
    // hypothesis first (resumable, sliced across callbacks) and measure its
    // supervised residual; on clean channels that residual reaches the clamped
    // floor and the race is skipped outcome-identically in step_preamble_training.
    mLastPreambleRaceEscalated = false;
    // The optional CIR-MMSE training path updates the shared support precursor.
    // Candidate construction must use the value the ungated race would have seen
    // before any hypothesis training.
    state.pretraining_support_precursor = mFitWorkspace.support_precursor;

    state.phase = PreambleTrainState::Phase::acquisition;
    inner_trainer_begin(state.acquisition_frequency_radians);
    state.stage = PreambleTrainState::Stage::hypothesis;
    return Status::success();
}

// -----------------------------------------------------------------------------
// step_preamble_training  (resumable training + the frequency RACE)
// -----------------------------------------------------------------------------
// 50K view: Advance preamble training a bounded quantum; train the equalizer and
//   pick the best carrier frequency.
// Detailed view: First the acquisition-frequency hypothesis; if its residual is above
//   the skip floor, ESCALATE to a whole-preamble differential estimate (advance_refine)
//   and a 21-point channel-fit grid (grid_build_rows/advance_search_grid), train each
//   candidate (dispatch_race/inner_trainer_step), and select_winner keeps the strict-
//   minimum residual (memoizing the NLMS winner). Fully resumable so a streaming
//   callback stays under its deadline; byte-identical to the monolithic path.
// 5th-grade view: Try a few tuning-dial positions quickly and keep the clearest, a
//   little at a time so you never hog the airtime.
// -----------------------------------------------------------------------------
BodyAdaptiveReceiver::PreambleStepOutcome BodyAdaptiveReceiver::step_preamble_training(std::size_t quota) noexcept
{
    // - resumable outer sequencer. Spend up to `quota` credits across
    // whatever stages are active (one preamble symbol-update = 1 credit, one grid
    // point = preamble_grid_point_weight), yielding `running` when the budget is
    // exhausted and more work remains. The batch path (quota == max) drives the
    // whole acquisition + refine + grid + candidate race + winner select in one
    // call, so the credit model is a pure yield-placement knob and the decode is
    // invariant to it. Each stage handler runs at least one whole quantum before
    // checking the budget, so any quota >= 1 makes forward progress.
    auto& state = mTrainState;
    std::size_t spent = 0U;

    for (;;)
    {
        if (state.stage == PreambleTrainState::Stage::complete)
        {
            return PreambleStepOutcome::complete;
        }

        if (state.stage == PreambleTrainState::Stage::failed || state.stage == PreambleTrainState::Stage::idle)
        {
            return PreambleStepOutcome::failed;
        }

        if (spent >= quota)
        {
            return PreambleStepOutcome::running;
        }

        const auto remaining = quota - spent;

        switch (state.stage)
        {
        case PreambleTrainState::Stage::hypothesis:
        {
            bool finished = false;
            Status status = Status::success();
            spent += inner_trainer_step(remaining, finished, status);

            if (!finished)
            {
                return PreambleStepOutcome::running;
            }

            if (!status.is_ok())
            {
                state.result = status;
                state.stage = PreambleTrainState::Stage::failed;
                return PreambleStepOutcome::failed;
            }

            finalize_hypothesis();
            break;
        }
        case PreambleTrainState::Stage::refine:
            spent += advance_refine(remaining);
            break;
        case PreambleTrainState::Stage::search_build:
            if (state.tribits.size() < cir_preamble_seed_symbols + 16U)
            {
                // The preamble tail is too short for the channel-fit grid; the
                // race proceeds with whatever candidates refine produced.
                state.search_valid = false;
                dispatch_race();
            }
            else
            {
                grid_build_rows();
                state.grid_offset = -preamble_grid_search_span;
                state.grid_best_frequency = state.acquisition_frequency_radians;
                state.grid_best_residual = std::numeric_limits<float>::infinity();
                state.stage = PreambleTrainState::Stage::search_grid;
            }
            break;
        case PreambleTrainState::Stage::search_grid:
            spent += advance_search_grid(remaining);
            break;
        default:
            return PreambleStepOutcome::failed;
        }
    }
}

bool BodyAdaptiveReceiver::preamble_training_running() const noexcept
{
    const auto stage = mTrainState.stage;
    return stage != PreambleTrainState::Stage::idle && stage != PreambleTrainState::Stage::complete && stage != PreambleTrainState::Stage::failed;
}

void BodyAdaptiveReceiver::finalize_hypothesis() noexcept
{
    // The inner trainer's finalize transition. What happens next depends on which
    // hypothesis just finished (Phase); the frozen inputs and the frequency race
    // cursors persist in mTrainState so the machine resumes across callbacks.
    auto& state = mTrainState;

    switch (state.phase)
    {
    case PreambleTrainState::Phase::acquisition:
    {
        state.acquisition_residual = mLastProbeError;

        // skip gate: on clean channels the acquisition residual reaches the
        // clamped floor, so no differential/grid hypothesis can score strictly
        // lower and the race is outcome-identical to skipping it.
        //: a host diagnostic may pin training to the acquisition
        // hypothesis (known-frequency run); the default keeps the race.
        if (state.acquisition_residual <= body_preamble_race_skip_residual || !mPreambleRaceEnabled)
        {
            complete_preamble_training();
            return;
        }

        // Fading channel: escalate. Every frequency estimate is only a candidate
        // hypothesis, never a blind replacement: on fading realizations whose
        // acquisition estimate was already correct, the whole-preamble differential
        // can itself pick up a multi-hertz fading-Doppler bias (1200L seed 7271:
        // 0 -> 1991 bit errors from a "correction" at a true offset of -0.1 Hz),
        // and at 5 Hz spreads both estimators can be biased by tens of hertz at
        // once, which is why the channel-fit grid supplies a third candidate. The
        // decision is always by measurement: train under every distinct hypothesis
        // and keep whichever leaves the smallest supervised residual over the
        // preamble tail. The already-trained acquisition hypothesis is the first
        // entrant, so the training order is immaterial (each attempt fully resets
        // the trained state) and the strict minimum ties to it - reproducing the
        // ungated three-hypothesis race.
        mLastPreambleRaceEscalated = true;
        state.candidate_frequencies[0] = state.acquisition_frequency_radians;
        state.candidate_residuals[0] = state.acquisition_residual;
        state.candidate_count = 1U;
        state.best_index = 0U;
        state.best_residual = state.acquisition_residual;

        // WP 5.6 Phase A - winner memoization. Capture the acquisition end-state
        // now: refine/search_build/search_grid provably touch neither mEqualizer
        // nor mCarrierTracker, so this is byte-identical to capturing it just
        // before the candidate loop (as the monolith did), and it covers the common
        // best_index == 0 win without a retrain. NLMS only; RLS/CIR re-run instead.
        if (memoize_winner())
        {
            state.best_snapshot = PreambleWinnerSnapshot{mEqualizer.capture_nlms_state(), mCarrierTracker.phase_radians(), mCarrierTracker.frequency_radians_per_symbol()};
        }

        state.refine_index = 1U;
        state.refine_accum = IQSample{};
        state.stage = PreambleTrainState::Stage::refine;
        return;
    }
    case PreambleTrainState::Phase::candidate:
    {
        state.candidate_residuals[state.candidate_index] = mLastProbeError;

        // Keep the strict-minimum-residual winner; ties keep the earlier entrant
        // (acquisition first), reproducing the ungated race. Snapshot the new best
        // now, before the next candidate's initialize_cursor_gain wipes it.
        if (mLastProbeError < state.best_residual)
        {
            state.best_residual = mLastProbeError;
            state.best_index = state.candidate_index;

            if (memoize_winner())
            {
                state.best_snapshot = PreambleWinnerSnapshot{mEqualizer.capture_nlms_state(), mCarrierTracker.phase_radians(), mCarrierTracker.frequency_radians_per_symbol()};
            }
        }

        ++state.candidate_index;

        if (state.candidate_index < state.candidate_count)
        {
            state.phase = PreambleTrainState::Phase::candidate;
            inner_trainer_begin(state.candidate_frequencies[state.candidate_index]);
            state.stage = PreambleTrainState::Stage::hypothesis;
        }
        else
        {
            select_winner();
        }

        return;
    }
    case PreambleTrainState::Phase::winner:
        // RLS/CIR literal winner re-run finished; the live equalizer/carrier now
        // hold the winner (and its mLastProbeError/selected frequency).
        complete_preamble_training();
        return;
    }
}

std::size_t BodyAdaptiveReceiver::advance_refine(std::size_t credits) noexcept
{
    // Sliced form of the former refine_body_preamble_frequency: accumulate the whole-preamble
    // lag-1 differential one index/quantum, starting at index 1, in the exact
    // summation order, so std::arg(refine_accum) is bit-identical to the batch
    // function. On completion, append the refined candidate (if in the trust
    // window) and dispatch to the grid (fractional modes) or the race.
    auto& state = mTrainState;
    const auto samples_per_symbol = state.samples_per_symbol;
    std::size_t spent = 0U;

    for (;;)
    {
        if (state.refine_index >= state.tribits.size() || state.refine_index * samples_per_symbol + samples_per_symbol > state.samples.size())
        {
            const auto refined_frequency_radians = std::arg(state.refine_accum);
            const auto refinement_difference = std::fabs(refined_frequency_radians - state.acquisition_frequency_radians);

            if (refinement_difference > 0.004F && refinement_difference < 0.08F)
            {
                state.candidate_frequencies[state.candidate_count++] = refined_frequency_radians;
            }

            if (samples_per_symbol == 2U)
            {
                state.stage = PreambleTrainState::Stage::search_build;
            }
            else
            {
                dispatch_race();
            }

            return spent;
        }

        const auto index = state.refine_index;
        const auto current = state.samples[index * samples_per_symbol + samples_per_symbol - 1U] * std::conj(psk8_symbol(state.tribits[index]));
        const auto previous = state.samples[(index - 1U) * samples_per_symbol + samples_per_symbol - 1U] * std::conj(psk8_symbol(state.tribits[index - 1U]));
        state.refine_accum += current * std::conj(previous);
        ++state.refine_index;
        ++spent;

        if (spent >= credits)
        {
            return spent;
        }
    }
}

void BodyAdaptiveReceiver::grid_build_rows() noexcept
{
    // One-shot build of the two T-spaced polyphase problems for the channel-fit
    // grid, identical to the former search_preamble_frequency_radians prologue.
    // The frozen raw samples / offsets are promoted into mFitWorkspace so the
    // per-point solve can resume between grid points.
    auto& state = mTrainState;
    const auto received_samples = state.samples;
    const auto expected_tribits = state.tribits;
    const auto feedforward_taps = mEqualizer.feedforward_taps();
    const auto support_precursor = state.pretraining_support_precursor;
    auto& even = mFitWorkspace.even_problem;
    auto& odd = mFitWorkspace.odd_problem;

    const auto layout = make_cir_layout(feedforward_taps, support_precursor);
    const auto symbol_count = expected_tribits.size();
    const auto first_symbol = symbol_count - cir_preamble_seed_symbols;
    even.rows = 0U;
    even.taps = layout.even_taps;
    odd.rows = 0U;
    odd.taps = layout.odd_taps;
    const auto reference_symbol = [&](std::ptrdiff_t symbol) noexcept -> IQSample
    {
        const auto index = index_in(symbol, symbol_count);
        return index ? psk8_symbol(expected_tribits[*index]) : IQSample{};
    };

    const auto symbol_end = to_offset(symbol_count);

    for (std::size_t symbol = first_symbol; symbol < symbol_count; ++symbol)
    {
        const auto cursor_sample = symbol * 2U + 1U;
        const auto symbols_before_end = as_real(symbol_count - symbol);
        const auto position = to_offset(symbol);

        if (position - layout.even_first_lag < symbol_end && even.rows < cir_maximum_rows)
        {
            auto& row = even.regressors[even.rows];
            auto source = position - layout.even_first_lag;

            for (std::size_t index = 0U; index < layout.even_taps; ++index, --source)
            {
                row[index] = reference_symbol(source);
            }

            mFitWorkspace.even_raw[even.rows] = received_samples[cursor_sample];
            mFitWorkspace.even_offset[even.rows] = symbols_before_end;
            even.weights[even.rows] = 1.0F;
            ++even.rows;
        }

        if (position - layout.odd_first_lag < symbol_end && odd.rows < cir_maximum_rows)
        {
            auto& row = odd.regressors[odd.rows];
            auto source = position - layout.odd_first_lag;

            for (std::size_t index = 0U; index < layout.odd_taps; ++index, --source)
            {
                row[index] = reference_symbol(source);
            }

            mFitWorkspace.odd_raw[odd.rows] = received_samples[cursor_sample - 1U];
            mFitWorkspace.odd_offset[odd.rows] = symbols_before_end + 0.5F;
            odd.weights[odd.rows] = 1.0F;
            ++odd.rows;
        }
    }
}

std::size_t BodyAdaptiveReceiver::advance_search_grid(std::size_t credits) noexcept
{
    // Sliced form of the search_preamble_frequency_radians grid loop: one grid
    // point/quantum. grid_offset is the running float accumulator advanced by
    // preamble_grid_search_step with the exact original termination bound - never a
    // recomputed integer index - so the sequence of trial frequencies and the
    // strict-minimum are bit-identical to the monolith. On completion, adopt the
    // grid minimum (if any distinct point solved) and dispatch the race.
    auto& state = mTrainState;
    auto& even = mFitWorkspace.even_problem;
    auto& odd = mFitWorkspace.odd_problem;
    const auto center_frequency_radians = state.acquisition_frequency_radians;
    const auto epsilon = 1.0e-3F * as_real(even.rows);
    std::array<IQSample, cir_polyphase_taps> solution{};
    std::array<IQSample, cir_polyphase_taps> zero_prior{};
    std::size_t spent = 0U;

    for (;;)
    {
        if (!(state.grid_offset <= preamble_grid_search_span + 0.5F * preamble_grid_search_step))
        {
            state.search_valid = std::isfinite(state.grid_best_residual);

            if (state.search_valid)
            {
                const auto searched_frequency_radians = state.grid_best_frequency;
                auto distinct = true;

                for (std::size_t index = 0U; index < state.candidate_count; ++index)
                {
                    if (std::fabs(searched_frequency_radians - state.candidate_frequencies[index]) <= 0.004F)
                    {
                        distinct = false;
                    }
                }

                if (distinct)
                {
                    state.candidate_frequencies[state.candidate_count++] = searched_frequency_radians;
                }
            }

            dispatch_race();
            return spent;
        }

        const auto frequency = center_frequency_radians + state.grid_offset;

        for (std::size_t row = 0U; row < even.rows; ++row)
        {
            even.observations[row] = mFitWorkspace.even_raw[row] * std::polar(1.0F, frequency * mFitWorkspace.even_offset[row]);
        }

        for (std::size_t row = 0U; row < odd.rows; ++row)
        {
            odd.observations[row] = mFitWorkspace.odd_raw[row] * std::polar(1.0F, frequency * mFitWorkspace.odd_offset[row]);
        }

        float even_residual{};
        float odd_residual{};

        if (cir_polyphase_solve(even, 0.0F, epsilon, zero_prior, mFitWorkspace.scratch, solution, even_residual).is_ok())
        {
            auto total = even_residual;

            if (cir_polyphase_solve(odd, 0.0F, epsilon, zero_prior, mFitWorkspace.scratch, solution, odd_residual).is_ok())
            {
                total += odd_residual;

                // fix - a grid minimum at the ±span boundary is not a
                // validated interior optimum: the residual was still falling toward
                // the edge, the signature of a frequency alias overfitting a faded
                // preamble segment rather than a true carrier offset (75L 2 dB
                // seed 61045: the +0.08 rad edge point, +30.6 Hz, won and dragged
                // preamble training to a 44 Hz alias -> 36-bit scar; the batch
                // receiver, which runs no such grid, decoded it exact). Only interior
                // points are eligible as the estimate. A genuine large offset still
                // lands interior because acquisition centres the +-30 Hz search on it;
                // clean channels skip the whole race, so the golden sweeps are
                // untouched. The grid_offset accumulation and termination bound are
                // unchanged, so the resumable trial sequence stays byte-identical.
                const auto interior_point = std::fabs(state.grid_offset) < preamble_grid_search_span - 0.5F * preamble_grid_search_step;

                if (interior_point && total < state.grid_best_residual)
                {
                    state.grid_best_residual = total;
                    state.grid_best_frequency = frequency;
                }
            }
        }

        state.grid_offset += preamble_grid_search_step;
        spent += preamble_grid_point_weight;

        if (spent >= credits)
        {
            return spent;
        }
    }
}

void BodyAdaptiveReceiver::dispatch_race() noexcept
{
    auto& state = mTrainState;

    if (state.candidate_count == 1U)
    {
        // No distinct alternative hypothesis survived; the acquisition training
        // still held in mEqualizer/mCarrierTracker is the ungated result.
        complete_preamble_training();
        return;
    }

    state.candidate_index = 1U;
    state.phase = PreambleTrainState::Phase::candidate;
    inner_trainer_begin(state.candidate_frequencies[state.candidate_index]);
    state.stage = PreambleTrainState::Stage::hypothesis;
}

// -----------------------------------------------------------------------------
// select_winner  (keep the strict-minimum-residual frequency hypothesis)
// -----------------------------------------------------------------------------
// 50K view: End the frequency race by adopting the lowest-residual hypothesis.
// Detailed view: Restore the memoized NLMS winner state (or literally re-run it for
//   RLS/CIR), leaving mEqualizer/mCarrierTracker holding the winner's trained state.
//   The strict-minimum tie-break favors the first (acquisition) hypothesis.
// 5th-grade view: Settle on the dial position that sounded clearest.
// -----------------------------------------------------------------------------
void BodyAdaptiveReceiver::select_winner() noexcept
{
    auto& state = mTrainState;

    if (state.best_index + 1U != state.candidate_count)
    {
        // The winner was not the last hypothesis trained, so the live equalizer
        // belongs to a losing candidate and must be replaced by the winner's.
        // Restoring the memoized snapshot is bit-identical to retraining the winner
        // (each attempt is a pure function of the samples and the frequency, so the
        // cursor re-seed reproduces the same end state) at no training cost;
        // RLS/CIR builds cannot snapshot fully, so they re-run the winner.
        if (memoize_winner())
        {
            mEqualizer.restore_nlms_state(state.best_snapshot.equalizer);
            mCarrierTracker.restore(state.best_snapshot.carrier_phase, state.best_snapshot.carrier_frequency);
            mLastProbeError = state.best_residual;
            mSelectedTrainingFrequencyRadians = state.candidate_frequencies[state.best_index];
            complete_preamble_training();
        }
        else
        {
            state.phase = PreambleTrainState::Phase::winner;
            inner_trainer_begin(state.candidate_frequencies[state.best_index]);
            state.stage = PreambleTrainState::Stage::hypothesis;
        }
    }
    else
    {
        // The winner was trained last; the live equalizer already holds it.
        complete_preamble_training();
    }
}

void BodyAdaptiveReceiver::complete_preamble_training() noexcept
{
    // Every path that ends a preamble training successfully lands here with
    // the winner's trained state live in mEqualizer/mCarrierTracker: trained
    // last, restored from the memoized snapshot, or literally re-run.
    auto& state = mTrainState;

#if M110_BODY_RECEIVER_CIR_ENGINE
    // seed-only mode: run the preamble CIR seed search once, on
    // that winner state, committing nothing to the live receiver. The
    // CIR-family engines instead seed inside inner_trainer_step at the end
    // of every hypothesis (their walk needs the committed tracker and
    // precursor), and the last of those - the winner's, which they re-run -
    // is what this computes from identical inputs: the memoized restore hands
    // back the same tracker phase and frequency and the same tail residual the
    // re-run would leave, the geometry and the frozen training samples are the
    // same, and the search reads nothing else the race changed. Nothing the
    // adaptive walk consumes is touched, so its decode stays bit-identical.
    if (mSeedChannelEstimate && mDataEqualizer == BodyDataEqualizer::adaptive && state.samples_per_symbol == 2U)
    {
        seed_cir_state(state.samples, state.samples_per_symbol, state.tribits, false);
    }
#endif

    state.result = Status::success();
    state.stage = PreambleTrainState::Stage::complete;
}

void BodyAdaptiveReceiver::inner_trainer_begin(float frequency_radians) noexcept
{
    auto& state = mTrainState;
    state.current_frequency = frequency_radians;
    mCarrierTracker.reset(state.acquisition.carrier_phase_radians, frequency_radians);
    state.channel_cross = IQSample{};
    state.reference_energy = 0.0F;
    state.prefix_index = 0U;
    // A coarse acquisition-frequency estimate can retain a small residual error;
    // the fixed acquisition prefix keeps that phase rotation bounded for a stable
    // flat-channel estimate while the carrier loop tracks the remainder.
    state.estimate_symbols = std::min(state.tribits.size(), body_preamble_acquisition_prefix_symbols);
    state.preamble_length = state.tribits.size();
    // The 75-bps short preamble carries one eighth of the supervised symbols of
    // its long-preamble counterpart, so it replays eight times to give the
    // feed-forward equalizer the same adaptation budget; the other modes replay
    // three times to converge the equalizer past the flat cursor seed.
    state.training_passes = state.acquisition.recognition.mode.data_rate == DataRate::bps75 && state.acquisition.recognition.mode.interleave == BodyInterleave::short_block ? 8U : 3U;
    state.residual_symbols = std::min<std::size_t>(state.tribits.size(), 96U);
    state.training_residual_energy = 0.0F;
    state.sub = PreambleTrainState::InnerSub::prefix;
    state.inner_active = true;
}

std::size_t BodyAdaptiveReceiver::inner_trainer_step(std::size_t quota, bool& finished, Status& status) noexcept
{
    auto& state = mTrainState;
    finished = false;
    status = Status::success();
    std::size_t spent = 0U;
    std::array<IQSample, ProbeDfe::maximum_feedforward_taps> window{};

    while (spent < quota && state.inner_active)
    {
        if (state.sub == PreambleTrainState::InnerSub::prefix)
        {
            if (state.prefix_index < state.estimate_symbols)
            {
                const auto index = state.prefix_index;
                const auto desired = psk8_symbol(state.tribits[index]);
                const auto received = state.samples[index * state.samples_per_symbol + state.samples_per_symbol - 1U] *
                                      std::polar(1.0F, -(state.acquisition.carrier_phase_radians + state.current_frequency * as_real(index)));
                state.channel_cross += received * std::conj(desired);
                state.reference_energy += std::norm(desired);
                ++state.prefix_index;
                ++spent;
            }
            else
            {
                const auto channel_status = mEqualizer.initialize_cursor_gain(state.channel_cross / state.reference_energy);

                if (!channel_status.is_ok())
                {
                    status = channel_status;
                    finished = true;
                    state.inner_active = false;
                    return spent;
                }

                state.pass = 0U;
                state.symbol = 0U;
                state.training_residual_energy = 0.0F;
                state.sub = PreambleTrainState::InnerSub::replay;
            }
        }
        else if (state.pass < state.training_passes)
        {
            if (state.symbol == 0U)
            {
                // Each replay rewinds the feedforward window to the preamble start,
                // so the feedback register and carrier are reset per pass. This
                // reset is bundled with symbol 0 as one indivisible quantum.
                mEqualizer.clear_decision_history();
                mCarrierTracker.reset(state.acquisition.carrier_phase_radians, state.current_frequency);
            }

            if (state.symbol < state.preamble_length)
            {
                const auto index = state.symbol;
                const auto desired = psk8_symbol(state.tribits[index]);
                make_equalizer_window(state.samples, index, state.samples_per_symbol, mCarrierTracker.phase_radians(), mCarrierTracker.frequency_radians_per_symbol(), mEqualizer, window);
                const auto equalized = mEqualizer.train(std::span<const IQSample>{window}.first(mEqualizer.feedforward_taps()), desired);
                std::ignore = mCarrierTracker.update(equalized * std::polar(1.0F, mCarrierTracker.phase_radians()), desired);

                if (state.pass + 1U == state.training_passes && index + state.residual_symbols >= state.preamble_length)
                {
                    state.training_residual_energy += std::norm(desired - equalized);
                }

                ++state.symbol;
                ++spent;
            }
            else
            {
                ++state.pass;
                state.symbol = 0U;
            }
        }
        else
        {
            // The trained residual over the preamble tail seeds the first frame's
            // channel-state weight; record the selected frequency and finish.
            mLastProbeError = std::max(state.training_residual_energy / as_real(state.residual_symbols), probe_noise_floor);
            mSelectedTrainingFrequencyRadians = state.current_frequency;
            mTrained = true;

#if M110_BODY_RECEIVER_CIR_ENGINE
            // The lmmse_siso engine consumes the same preamble
            // CIR seed through cir_channel_seed().
            if ((mDataEqualizer == BodyDataEqualizer::cir_mmse || mDataEqualizer == BodyDataEqualizer::lmmse_siso) && state.samples_per_symbol == 2U)
            {
                seed_cir_state(state.samples, state.samples_per_symbol, state.tribits, true);
            }
#endif

            finished = true;
            state.inner_active = false;
        }
    }

    return spent;
}

Status BodyAdaptiveReceiver::equalize_block(IQSampleSpan received_symbols, const BodyBlockPlan& plan, MutableIQSampleSpan equalized_symbols) noexcept
{
    return equalize_block_impl(received_symbols, 1U, plan, equalized_symbols);
}

Status BodyAdaptiveReceiver::equalize_block_fractional(IQSampleSpan received_half_symbols, const BodyBlockPlan& plan, MutableIQSampleSpan equalized_symbols) noexcept
{
    return equalize_block_impl(received_half_symbols, 2U, plan, equalized_symbols);
}

Status BodyAdaptiveReceiver::equalize_block_supervised(IQSampleSpan received_symbols, const BodyBlockPlan& plan, BitSpan reference_tribits, MutableIQSampleSpan equalized_symbols) noexcept
{
    return equalize_block_supervised_impl(received_symbols, 1U, plan, reference_tribits, equalized_symbols);
}

Status BodyAdaptiveReceiver::equalize_block_supervised_fractional(IQSampleSpan received_half_symbols, const BodyBlockPlan& plan, BitSpan reference_tribits,
                                                                  MutableIQSampleSpan equalized_symbols) noexcept
{
    return equalize_block_supervised_impl(received_half_symbols, 2U, plan, reference_tribits, equalized_symbols);
}

Status BodyAdaptiveReceiver::equalize_block_supervised_impl(IQSampleSpan received_samples, std::size_t samples_per_symbol, const BodyBlockPlan& plan, BitSpan reference_tribits,
                                                            MutableIQSampleSpan equalized_symbols) noexcept
{
    if (!mConfigured || !mTrained || mSamplesPerSymbol != samples_per_symbol || received_samples.size() != plan.transmitted_symbols * samples_per_symbol ||
        reference_tribits.size() != plan.transmitted_symbols || equalized_symbols.size() < plan.transmitted_symbols)
    {
        return {StatusCode::invalid_argument, "adaptive receiver supervised buffers are invalid"};
    }

#if M110_BODY_RECEIVER_CIR_ENGINE
    // lmmse_siso has no supervised in-receiver walk of its own: its turbo loop
    // is a host-side transmission-scope processor (core/turbo_equalizer.hpp),
    // so inside the receiver it takes the CIR family's walk on the shared seed.
    if ((mDataEqualizer == BodyDataEqualizer::cir_mmse || mDataEqualizer == BodyDataEqualizer::lmmse_siso) && samples_per_symbol == 2U && plan.mode.data_rate != DataRate::bps75 && mCirState.seeded)
    {
        // measurement: route the uncoded 4800 supervised block through the
        // reduced-state sequence detector (genie CIR) when armed; else the MMSE-DFE.
        if (mSequenceDetectorEnabled && plan.mode.data_rate == DataRate::bps4800)
        {
            return equalize_block_mlse(received_samples, plan, reference_tribits, equalized_symbols);
        }

        return equalize_block_supervised_cir(received_samples, plan, reference_tribits, equalized_symbols);
    }
#endif

    std::array<IQSample, ProbeDfe::maximum_feedforward_taps> window{};
    std::size_t received_index{};
    const auto train_reference_symbol = [&]() noexcept -> float
    {
        const auto desired = psk8_symbol(reference_tribits[received_index]);
        make_equalizer_window(received_samples, received_index, samples_per_symbol, mCarrierTracker.phase_radians(), mCarrierTracker.frequency_radians_per_symbol(), mEqualizer, window);
        equalized_symbols[received_index] = mEqualizer.train(std::span<const IQSample>{window}.first(mEqualizer.feedforward_taps()), desired);
        std::ignore = mCarrierTracker.update(equalized_symbols[received_index] * std::polar(1.0F, mCarrierTracker.phase_radians()), desired);
        const auto residual = std::norm(equalized_symbols[received_index] - desired);
        ++received_index;
        return residual;
    };

    if (plan.mode.data_rate == DataRate::bps75)
    {
        if (mEqualizer.feedback_taps() != 0U)
        {
            return {StatusCode::invalid_argument, "75-bps spread-symbol equalization requires decision feedback to be disabled"};
        }

        // Matches the unsupervised 75-bps path: fully trained symbols, no
        // channel-state weighting (the spread correlator supplies diversity).
        while (received_index < plan.transmitted_symbols)
        {
            train_reference_symbol();
        }

        return Status::success();
    }

    const auto frames = plan.data_channel_symbols / plan.unknown_symbols_per_probe;
    auto previous_probe_error = mLastProbeError;
    float block_residual_energy{};

    for (std::size_t frame = 0U; frame < frames; ++frame)
    {
        const auto frame_first_symbol = received_index;
        float frame_residual_energy{};

        for (std::size_t symbol = 0U; symbol < plan.unknown_symbols_per_probe + plan.known_symbols_per_probe; ++symbol)
        {
            frame_residual_energy += train_reference_symbol();
        }

        // Every supervised symbol contributes to the local channel-state
        // estimate, so the weight resolution improves over the probe-only
        // estimate of the unsupervised pass; the demapper contract (scale by
        // the reciprocal local residual power) is unchanged.
        // Every supervised symbol contributes to the local channel-state
        // estimate, so the weight resolution improves over the probe-only
        // estimate of the unsupervised pass; the demapper contract (scale by
        // the reciprocal local residual power) is unchanged. Per-symbol
        // interpolation was tried here and measurably regressed the
        // iterative pass (150L 0 -> 4 errors, 300L 5.55e-3 -> 5.98e-3 on the
        // governed 5 ms/5 Hz seeds), because the re-encode self-consistency
        // gate depends on a stable per-frame confidence; kept uniform here.
        const auto frame_symbols = plan.frame_symbols();
        const auto frame_error = std::max(frame_residual_energy / as_real(frame_symbols), probe_noise_floor);
        const auto weight = 2.0F / (previous_probe_error + frame_error);
        previous_probe_error = frame_error;
        block_residual_energy += frame_residual_energy;

        for (std::size_t symbol = 0U; symbol < plan.unknown_symbols_per_probe; ++symbol)
        {
            equalized_symbols[frame_first_symbol + symbol] *= weight;
        }
    }

    mLastProbeError = previous_probe_error;
    mLastBlockProbeError = block_residual_energy / as_real(plan.transmitted_symbols);
    return received_index == plan.transmitted_symbols ? Status::success() : Status{StatusCode::internal_error, "adaptive receiver supervised count mismatch"};
}

Status BodyAdaptiveReceiver::equalize_block_impl(IQSampleSpan received_samples, std::size_t samples_per_symbol, const BodyBlockPlan& plan, MutableIQSampleSpan equalized_symbols) noexcept
{
    if (!mConfigured || !mTrained || mSamplesPerSymbol != samples_per_symbol || received_samples.size() != plan.transmitted_symbols * samples_per_symbol ||
        equalized_symbols.size() < plan.transmitted_symbols)
    {
        return {StatusCode::invalid_argument, "adaptive receiver body buffers are invalid"};
    }

#if M110_BODY_RECEIVER_CIR_ENGINE
    // lmmse_siso: the turbo loop needs every block of the burst
    // plus the transmission-scope SISO decoder, which this one-block contract
    // cannot express; the host drives core/turbo_equalizer.hpp from the seed
    // (cir_channel_seed()). A caller that still asks this entry point for a
    // block gets the CIR family's single-pass walk on the same seed.
    if ((mDataEqualizer == BodyDataEqualizer::cir_mmse || mDataEqualizer == BodyDataEqualizer::lmmse_siso) && samples_per_symbol == 2U && plan.mode.data_rate != DataRate::bps75 && mCirState.seeded)
    {
        return equalize_block_cir(received_samples, plan, equalized_symbols);
    }
#endif

    BodyFrameState frame_state;
    begin_block_frames(frame_state);

    if (plan.mode.data_rate == DataRate::bps75)
    {
        for (std::size_t dibit = 0U; dibit < plan.data_channel_symbols; ++dibit)
        {
            const auto status = equalize_75_group_impl(received_samples, samples_per_symbol, dibit * 32U, dibit + 1U == plan.data_channel_symbols, frame_state, equalized_symbols);

            if (!status.is_ok())
            {
                return status;
            }
        }

        return plan.data_channel_symbols * 32U == plan.transmitted_symbols ? Status::success() : Status{StatusCode::internal_error, "75-bps spread-symbol equalizer count mismatch"};
    }

    const auto frames = plan.data_channel_symbols / plan.unknown_symbols_per_probe;
    const auto frame_symbols = plan.frame_symbols();

    for (std::size_t frame = 0U; frame < frames; ++frame)
    {
        const auto status = equalize_frame_impl(received_samples, samples_per_symbol, frame * frame_symbols, plan, frame_state, equalized_symbols);

        if (!status.is_ok())
        {
            return status;
        }
    }

    end_block_frames(frame_state);
    return frames * frame_symbols == plan.transmitted_symbols ? Status::success() : Status{StatusCode::internal_error, "adaptive receiver body count mismatch"};
}

void BodyAdaptiveReceiver::begin_block_frames(BodyFrameState& state) noexcept
{
    // Seed the first frame's channel-state weight from the last measured
    // residual (preamble-tail training for block 0, the final probe of the
    // previous block afterwards) instead of the optimistic floor. The
    // baseline deliberately restarts from the same seed at every block.
    state = BodyFrameState{};
    state.previous_probe_error = mLastProbeError;
    state.baseline_probe_error = mLastProbeError;
}

void BodyAdaptiveReceiver::end_block_frames(const BodyFrameState& state) noexcept
{
    mLastProbeError = state.previous_probe_error;

    if (state.block_probe_symbols != 0U)
    {
        mLastBlockProbeError = state.block_probe_error_energy / as_real(state.block_probe_symbols);
    }
}

Status BodyAdaptiveReceiver::equalize_frame(IQSampleSpan received_symbols, std::size_t frame_first_symbol, const BodyBlockPlan& plan, BodyFrameState& state,
                                            MutableIQSampleSpan equalized_symbols) noexcept
{
    return equalize_frame_impl(received_symbols, 1U, frame_first_symbol, plan, state, equalized_symbols);
}

Status BodyAdaptiveReceiver::equalize_frame_fractional(IQSampleSpan received_half_symbols, std::size_t frame_first_symbol, const BodyBlockPlan& plan, BodyFrameState& state,
                                                       MutableIQSampleSpan equalized_symbols) noexcept
{
    return equalize_frame_impl(received_half_symbols, 2U, frame_first_symbol, plan, state, equalized_symbols);
}

Status BodyAdaptiveReceiver::equalize_75_group(IQSampleSpan received_symbols, std::size_t group_first_symbol, bool exceptional_set, BodyFrameState& state,
                                               MutableIQSampleSpan equalized_symbols) noexcept
{
    return equalize_75_group_impl(received_symbols, 1U, group_first_symbol, exceptional_set, state, equalized_symbols);
}

Status BodyAdaptiveReceiver::equalize_75_group_fractional(IQSampleSpan received_half_symbols, std::size_t group_first_symbol, bool exceptional_set, BodyFrameState& state,
                                                          MutableIQSampleSpan equalized_symbols) noexcept
{
    return equalize_75_group_impl(received_half_symbols, 2U, group_first_symbol, exceptional_set, state, equalized_symbols);
}

// -----------------------------------------------------------------------------
// equalize_frame_impl  (equalize one data frame + collapse retrain)
// -----------------------------------------------------------------------------
// 50K view: Equalize one frame's unknown data symbols, train on its trailing probe,
//   and re-train if the equalizer lost the channel.
// Detailed view: Run the ProbeDfe over the frame's unknown symbols (channel-state
//   weighting the outputs), train on the known probe, and if the mean probe residual
//   is a large fraction of constellation power AND far above the block baseline (or
//   above the absolute 0.9 outage floor), do a bounded COLLAPSE RETRAIN - the fix for
//   a frame a deep fade knocked the equalizer off.
// 5th-grade view: Clean each symbol; if the checkpoint phrase shows you've drifted
//   badly, quickly re-tune on it before moving on.
// -----------------------------------------------------------------------------
Status BodyAdaptiveReceiver::equalize_frame_impl(IQSampleSpan received_samples, std::size_t samples_per_symbol, std::size_t frame_first_symbol, const BodyBlockPlan& plan, BodyFrameState& state,
                                                 MutableIQSampleSpan equalized_symbols) noexcept
{
    const auto frame_symbols = plan.frame_symbols();

    if (!mConfigured || !mTrained || mSamplesPerSymbol != samples_per_symbol || plan.unknown_symbols_per_probe == 0U || plan.mode.data_rate == DataRate::bps75 ||
        state.frame_index >= plan.data_channel_symbols / plan.unknown_symbols_per_probe || (frame_first_symbol + frame_symbols) * samples_per_symbol > received_samples.size() ||
        equalized_symbols.size() < frame_first_symbol + frame_symbols)
    {
        return {StatusCode::invalid_argument, "adaptive receiver frame buffers are invalid"};
    }

    const auto frames = plan.data_channel_symbols / plan.unknown_symbols_per_probe;
    auto& randomizer = state.randomizer;
    std::size_t received_index = frame_first_symbol;
    std::array<IQSample, ProbeDfe::maximum_feedforward_taps> window{};
    const auto process_data_symbol = [&]() noexcept
    {
        make_equalizer_window(received_samples, received_index, samples_per_symbol, mCarrierTracker.phase_radians(), mCarrierTracker.frequency_radians_per_symbol(), mEqualizer, window);
        const auto output = mEqualizer.filter(std::span<const IQSample>{window}.first(mEqualizer.feedforward_taps()));
        const auto decision = psk8_symbol(psk8_hard_demapper(output));
        // Decision-directed adaptation between probes, gated on decision
        // reliability: the output must carry real energy and its residual must
        // stay inside the distance to the nearest wrong 8-PSK decision, so a
        // noise-only or likely-wrong decision can neither train the taps nor
        // steer the carrier loop. The rejected path still commits the decision
        // to the feedback register and advances the carrier phase open-loop.
        constexpr float squared_adjacent_decision_distance = 0.58578644F;
        const bool decision_reliable = std::norm(output) >= 0.25F && std::norm(decision - output) <= squared_adjacent_decision_distance;

        if (decision_reliable)
        {
            mEqualizer.adapt(std::span<const IQSample>{window}.first(mEqualizer.feedforward_taps()), decision);
            std::ignore = mCarrierTracker.update(output * std::polar(1.0F, mCarrierTracker.phase_radians()), decision);
        }
        else
        {
            mEqualizer.commit_decision(decision);
            mCarrierTracker.advance();
        }

        equalized_symbols[received_index++] = output;
    };

    for (std::size_t symbol = 0U; symbol < plan.unknown_symbols_per_probe; ++symbol)
    {
        process_data_symbol();
        randomizer.advance();
    }

    const std::uint8_t known_value = state.frame_index + 2U == frames ? plan.designators.d1 : state.frame_index + 1U == frames ? plan.designators.d2 : std::uint8_t{0U};
    const auto probe_first_symbol = received_index;
    const auto randomizer_at_probe = randomizer;
    const auto tracker_at_probe = mCarrierTracker;
    float probe_error_energy{};

    for (std::size_t symbol = 0U; symbol < plan.known_symbols_per_probe; ++symbol)
    {
        const auto probe_tribit = probe_symbol_tribit(plan, known_value, symbol);
        const auto tribit = tribit_add(probe_tribit, randomizer.next_tribit());
        const auto desired = psk8_symbol(tribit);
        make_equalizer_window(received_samples, received_index, samples_per_symbol, mCarrierTracker.phase_radians(), mCarrierTracker.frequency_radians_per_symbol(), mEqualizer, window);
        equalized_symbols[received_index] = mEqualizer.train(std::span<const IQSample>{window}.first(mEqualizer.feedforward_taps()), desired);
        std::ignore = mCarrierTracker.update(equalized_symbols[received_index] * std::polar(1.0F, mCarrierTracker.phase_radians()), desired);
        probe_error_energy += std::norm(equalized_symbols[received_index] - desired);
        ++received_index;
    }

    // A probe residual near the constellation power AND far above the
    // running baseline means the fade broke the equalizer: its feedback
    // window holds fade-era garbage and one training pass has not
    // restored lock. Clear the decision history and replay this probe's
    // training so the next data frame starts from a reconverged filter
    // instead of the collapsed equilibrium.
    const auto mean_probe_error = probe_error_energy / as_real(plan.known_symbols_per_probe);

    // The absolute term is a diagnostic (default +infinity, never
    // fires); see set_collapse_absolute_threshold.
    if ((mean_probe_error > collapse_retrain_threshold && mean_probe_error > collapse_retrain_baseline_ratio * state.baseline_probe_error) || mean_probe_error > mCollapseAbsoluteThreshold)
    {
        mEqualizer.clear_decision_history();

        for (std::size_t replay = 0U; replay < collapse_retrain_passes; ++replay)
        {
            auto replay_randomizer = randomizer_at_probe;
            auto replay_tracker = tracker_at_probe;

            for (std::size_t symbol = 0U; symbol < plan.known_symbols_per_probe; ++symbol)
            {
                const auto probe_tribit = probe_symbol_tribit(plan, known_value, symbol);
                const auto tribit = tribit_add(probe_tribit, replay_randomizer.next_tribit());
                const auto desired = psk8_symbol(tribit);
                make_equalizer_window(received_samples, probe_first_symbol + symbol, samples_per_symbol, replay_tracker.phase_radians(), replay_tracker.frequency_radians_per_symbol(), mEqualizer,
                                      window);
                const auto replayed = mEqualizer.train(std::span<const IQSample>{window}.first(mEqualizer.feedforward_taps()), desired);
                std::ignore = replay_tracker.update(replayed * std::polar(1.0F, replay_tracker.phase_radians()), desired);
            }
        }
    }

    // Max-log pairwise distance differences against a unit-modulus 8-PSK
    // constellation scale exactly linearly with the symbol magnitude, so
    // scaling one frame's data symbols by the reciprocal of the local
    // noise-plus-residual power turns the downstream soft demapper into a
    // channel-state-weighted demapper without an interface change. The
    // probes bracketing the frame supply that local power estimate; the
    // floor bounds the weight a short probe run can claim.
    const auto probe_error = std::max(mean_probe_error, probe_noise_floor);
    // - per-symbol channel-state weighting. The frame's unknown
    // symbols sit between the previous probe (frame start) and this frame's
    // probe (frame end); under fast (5 Hz) fading the reliability varies across
    // the frame, but a single frame-average weight demaps every symbol with the
    // same confidence. Interpolate the two bracketing probe residuals per symbol
    // so a symbol drifting into a fade is demapped with a smaller LLR magnitude
    // than one in a strong stretch, giving the Viterbi combine intra-frame CSI.
    // At the frame midpoint this reduces exactly to the previous 2/(prev+this).
    const auto frame_start_error = state.previous_probe_error;
    state.previous_probe_error = probe_error;

    // Slow EMA of the typical residual; a collapsed frame is excluded so
    // one deep fade cannot drag the baseline up to its own level.
    if (mean_probe_error < collapse_retrain_baseline_ratio * state.baseline_probe_error)
    {
        state.baseline_probe_error = 0.9F * state.baseline_probe_error + 0.1F * probe_error;
    }

    state.block_probe_error_energy += probe_error_energy;
    state.block_probe_symbols += plan.known_symbols_per_probe;

    const auto interpolation_span = as_real(plan.unknown_symbols_per_probe) + 1.0F;

    for (std::size_t symbol = 0U; symbol < plan.unknown_symbols_per_probe; ++symbol)
    {
        const auto alpha = (as_real(symbol) + 1.0F) / interpolation_span;
        const auto interpolated_error = (1.0F - alpha) * frame_start_error + alpha * probe_error;
        equalized_symbols[frame_first_symbol + symbol] *= 1.0F / interpolated_error;
    }

    ++state.frame_index;
    return Status::success();
}

Status BodyAdaptiveReceiver::equalize_75_group_impl(IQSampleSpan received_samples, std::size_t samples_per_symbol, std::size_t group_first_symbol, bool exceptional_set, BodyFrameState& state,
                                                    MutableIQSampleSpan equalized_symbols) noexcept
{
    constexpr std::size_t spread_symbols = 32U;

    if (!mConfigured || !mTrained || mSamplesPerSymbol != samples_per_symbol || (group_first_symbol + spread_symbols) * samples_per_symbol > received_samples.size() ||
        equalized_symbols.size() < group_first_symbol + spread_symbols)
    {
        return {StatusCode::invalid_argument, "adaptive receiver 75-bps group buffers are invalid"};
    }

    if (mEqualizer.feedback_taps() != 0U)
    {
        return {StatusCode::invalid_argument, "75-bps spread-symbol equalization requires decision feedback to be disabled"};
    }

    auto& randomizer = state.randomizer;
    std::array<IQSample, ProbeDfe::maximum_feedforward_taps> window{};
    std::array<IQSample, spread_symbols> candidate_symbols{};
    const auto tracker_at_group_start = mCarrierTracker;

    for (std::size_t spread = 0U; spread < spread_symbols; ++spread)
    {
        make_equalizer_window(received_samples, group_first_symbol + spread, samples_per_symbol, mCarrierTracker.phase_radians(), mCarrierTracker.frequency_radians_per_symbol(), mEqualizer, window);
        candidate_symbols[spread] = mEqualizer.filter(std::span<const IQSample>{window}.first(mEqualizer.feedforward_taps()));
        mCarrierTracker.advance();
    }

    std::uint8_t best_candidate{};
    float best_correlation_energy = -std::numeric_limits<float>::infinity();

    for (std::uint8_t candidate = 0U; candidate < 4U; ++candidate)
    {
        auto candidate_randomizer = randomizer;
        IQSample correlation{};

        for (std::size_t spread = 0U; spread < spread_symbols; ++spread)
        {
            const auto expected_tribit = tribit_add(body_75_spread_tribit(candidate, exceptional_set, spread), candidate_randomizer.next_tribit());
            correlation += candidate_symbols[spread] * std::conj(psk8_symbol(expected_tribit));
        }

        const auto correlation_energy = std::norm(correlation);

        if (correlation_energy > best_correlation_energy)
        {
            best_correlation_energy = correlation_energy;
            best_candidate = candidate;
        }
    }

    mCarrierTracker = tracker_at_group_start;
    auto received_index = group_first_symbol;

    for (std::size_t spread = 0U; spread < spread_symbols; ++spread)
    {
        const auto expected_tribit = tribit_add(body_75_spread_tribit(best_candidate, exceptional_set, spread), randomizer.next_tribit());
        const auto desired = psk8_symbol(expected_tribit);
        make_equalizer_window(received_samples, received_index, samples_per_symbol, mCarrierTracker.phase_radians(), mCarrierTracker.frequency_radians_per_symbol(), mEqualizer, window);
        equalized_symbols[received_index] = mEqualizer.train(std::span<const IQSample>{window}.first(mEqualizer.feedforward_taps()), desired);
        std::ignore = mCarrierTracker.update(equalized_symbols[received_index] * std::polar(1.0F, mCarrierTracker.phase_radians()), desired);
        ++received_index;
    }

    return Status::success();
}

#if M110_BODY_RECEIVER_CIR_ENGINE
// --- Channel-estimate (CIR-MMSE) data equalization -------------------------
//
// A T/2 CIR of length 2M is two interleaved T-spaced sub-channels, each
// observed at symbol rate through its own sample parity: the cursor-parity
// stream sees the even taps, the other stream the odd taps. Each polyphase
// least-squares problem is therefore small (<= 16 unknowns) and genuinely
// white-noise (the raised-cosine noise autocorrelation has Nyquist zeros at
// every nonzero even half-symbol lag), where the joint T/2 problem would be
// neither.

void BodyAdaptiveReceiver::seed_cir_state(IQSampleSpan received_samples, std::size_t samples_per_symbol, BitSpan expected_tribits, bool commit_live_state) noexcept
{
    mCirState.seeded = false;

    if (samples_per_symbol != 2U || expected_tribits.size() < cir_preamble_seed_symbols + 16U)
    {
        return;
    }

    const auto symbol_count = expected_tribits.size();
    const auto first_symbol = symbol_count - cir_preamble_seed_symbols;
    const auto theta_end = mCarrierTracker.phase_radians();
    const auto trained_frequency = mCarrierTracker.frequency_radians_per_symbol();
    const auto reference_symbol = [&](std::ptrdiff_t symbol) noexcept -> IQSample
    {
        const auto index = index_in(symbol, symbol_count);
        return index ? psk8_symbol(expected_tribits[*index]) : IQSample{};
    };

    // Joint seed search over the support alignment and the carrier
    // frequency, both decided by the measured least-squares residual over
    // the known preamble tail. The alignment axis exists because the
    // acquisition's timing lock can place the direct path outside a fixed
    // short precursor, silently unmodeling its energy as noise; the
    // frequency axis exists because the training-frequency selection can be
    // fading-biased by tens of hertz, and a static ramp error rotates
    // successive channel anchors by radians - fatal to tap interpolation
    // where the per-symbol-tracking incumbent merely limps. The regressors
    // are frequency-independent, so each alignment builds its rows once and
    // the frequency grid only re-derotates the observations. The seed
    // anchor phase is pinned at the body start, so the adopted slope keeps
    // the body entry phase-continuous.
    auto& even = mFitWorkspace.even_problem;
    auto& odd = mFitWorkspace.odd_problem;
    std::array<IQSample, cir_maximum_rows> even_raw{};
    std::array<IQSample, cir_maximum_rows> odd_raw{};
    std::array<float, cir_maximum_rows> even_offset{};
    std::array<float, cir_maximum_rows> odd_offset{};
    std::array<IQSample, cir_polyphase_taps> even_taps{};
    std::array<IQSample, cir_polyphase_taps> odd_taps{};
    std::array<IQSample, cir_polyphase_taps> trial_even{};
    std::array<IQSample, cir_polyphase_taps> trial_odd{};
    std::array<IQSample, cir_polyphase_taps> zero_prior{};
    constexpr std::array<std::size_t, 4U> precursor_candidates{2U, 4U, 6U, 8U};
    constexpr float search_span = 0.10F;
    constexpr float search_step = 0.01F;
    auto best_frequency = trained_frequency;
    auto best_precursor = cir_precursor_taps;
    auto best_normalized = std::numeric_limits<float>::infinity();
    float best_residual{};
    float best_rows_total{};

    for (const auto precursor : precursor_candidates)
    {
        const auto layout = make_cir_layout(mEqualizer.feedforward_taps(), precursor);
        even.rows = 0U;
        even.taps = layout.even_taps;
        odd.rows = 0U;
        odd.taps = layout.odd_taps;

        const auto symbol_end = to_offset(symbol_count);

        for (std::size_t symbol = first_symbol; symbol < symbol_count; ++symbol)
        {
            const auto cursor_sample = symbol * 2U + 1U;
            const auto symbols_before_body = as_real(symbol_count - symbol);
            const auto position = to_offset(symbol);

            if (position - layout.even_first_lag < symbol_end && even.rows < cir_maximum_rows)
            {
                auto& row = even.regressors[even.rows];
                auto source = position - layout.even_first_lag;

                for (std::size_t index = 0U; index < layout.even_taps; ++index, --source)
                {
                    row[index] = reference_symbol(source);
                }

                even_raw[even.rows] = received_samples[cursor_sample];
                even_offset[even.rows] = symbols_before_body;
                even.weights[even.rows] = 1.0F;
                ++even.rows;
            }

            if (position - layout.odd_first_lag < symbol_end && odd.rows < cir_maximum_rows)
            {
                auto& row = odd.regressors[odd.rows];
                auto source = position - layout.odd_first_lag;

                for (std::size_t index = 0U; index < layout.odd_taps; ++index, --source)
                {
                    row[index] = reference_symbol(source);
                }

                odd_raw[odd.rows] = received_samples[cursor_sample - 1U];
                odd_offset[odd.rows] = symbols_before_body + 0.5F;
                odd.weights[odd.rows] = 1.0F;
                ++odd.rows;
            }
        }

        const auto epsilon = 1.0e-3F * as_real(even.rows);
        const auto rows_total = as_real(even.rows + odd.rows);

        for (auto offset = -search_span; offset <= search_span + 0.5F * search_step; offset += search_step)
        {
            const auto frequency = trained_frequency + offset;

            for (std::size_t row = 0U; row < even.rows; ++row)
            {
                even.observations[row] = even_raw[row] * std::polar(1.0F, -(theta_end - frequency * even_offset[row]));
            }

            for (std::size_t row = 0U; row < odd.rows; ++row)
            {
                odd.observations[row] = odd_raw[row] * std::polar(1.0F, -(theta_end - frequency * odd_offset[row]));
            }

            float even_residual{};
            float odd_residual{};

            if (!cir_polyphase_solve(even, 0.0F, epsilon, zero_prior, mFitWorkspace.scratch, trial_even, even_residual).is_ok() ||
                !cir_polyphase_solve(odd, 0.0F, epsilon, zero_prior, mFitWorkspace.scratch, trial_odd, odd_residual).is_ok())
            {
                continue;
            }

            const auto normalized = (even_residual + odd_residual) / rows_total;

            if (normalized < best_normalized)
            {
                best_normalized = normalized;
                best_residual = even_residual + odd_residual;
                best_rows_total = rows_total;
                best_frequency = frequency;
                best_precursor = precursor;
                even_taps = trial_even;
                odd_taps = trial_odd;
            }
        }
    }

    if (!std::isfinite(best_normalized))
    {
        return;
    }

    const auto layout = make_cir_layout(mEqualizer.feedforward_taps(), best_precursor);
    // The seed epoch's carrier ramp as the tracker itself holds it (reset()
    // wraps the phase and clamps the frequency), computed on a scratch copy
    // so the seed-only mode records exactly the values a
    // committing seed leaves in the live tracker while the live tracker -
    // the adaptive walk's - stays untouched.
    CarrierTracker seed_tracker = mCarrierTracker;
    seed_tracker.reset(theta_end, best_frequency);

    if (commit_live_state)
    {
        mCarrierTracker.reset(theta_end, best_frequency);
        mFitWorkspace.support_precursor = best_precursor;
    }

    mCirState.seed_precursor = best_precursor;
    mCirState.seed_carrier_phase = seed_tracker.phase_radians();
    mCirState.seed_carrier_frequency = seed_tracker.frequency_radians_per_symbol();
    mCirState.channel.fill(IQSample{});

    for (std::size_t index = 0U; index < layout.even_taps; ++index)
    {
        mCirState.channel[cir_tap_index(layout, true, index)] = even_taps[index];
    }

    for (std::size_t index = 0U; index < layout.odd_taps; ++index)
    {
        mCirState.channel[cir_tap_index(layout, false, index)] = odd_taps[index];
    }

    const auto degrees = cir_residual_dof(best_rows_total, layout.support);
    const auto residual = best_residual / degrees;
    mCirState.noise_variance = residual < 1.0e-3F ? 1.0e-3F : residual > 2.0F ? 2.0F : residual;

    const auto mean_rows = 0.5F * best_rows_total;
    const auto sigma_effective = mCirState.noise_variance * cir_noise_inflation(layout.support, 2.0F * mean_rows);
    const CirMmseGeometry geometry{mEqualizer.feedforward_taps(), mEqualizer.cursor(), mEqualizer.feedback_taps(), layout.precursor, layout.postcursor};

    if (!cir_mmse_dfe_solve(std::span<const IQSample>{mCirState.channel.data(), layout.support}, geometry, sigma_effective, mFitWorkspace.scratch, mCirState.anchor_feedforward,
                            mCirState.anchor_feedback)
             .is_ok())
    {
        return;
    }

    for (std::size_t index = 0U; index < mEqualizer.feedback_taps(); ++index)
    {
        mCirState.committed_history[index] = psk8_symbol(expected_tribits[symbol_count - 1U - index]);
    }

    mCirState.anchor_residual = mLastProbeError;
    mCirState.anchor_symbol = -0.5F * as_real(cir_preamble_seed_symbols + 1U);
    mCirState.seeded = true;
}

Status BodyAdaptiveReceiver::equalize_block_cir(IQSampleSpan received_half_symbols, const BodyBlockPlan& plan, MutableIQSampleSpan equalized_symbols) noexcept
{
    // #lizard forgives: the host-only CIR-MMSE engine (M110_BODY_RECEIVER_CIR_ENGINE) is outside
    // the embedded complexity gate, as CONTRIBUTING says.
    const auto layout = make_cir_layout(mEqualizer.feedforward_taps(), mFitWorkspace.support_precursor);
    const auto feedforward_taps = mEqualizer.feedforward_taps();
    const auto feedback_taps = mEqualizer.feedback_taps();
    const auto unknown = plan.unknown_symbols_per_probe;
    const auto known = plan.known_symbols_per_probe;
    const auto frames = plan.data_channel_symbols / unknown;
    const CirMmseGeometry mmse_geometry{feedforward_taps, mEqualizer.cursor(), feedback_taps, layout.precursor, layout.postcursor};

    BodyDataRandomizer randomizer;
    std::array<IQSample, ProbeDfe::maximum_feedforward_taps> window{};
    std::array<IQSample, ProbeDfe::maximum_feedback_taps> history{};
    std::array<IQSample, 64U> data_decisions{};
    std::array<bool, 64U> data_reliable{};
    std::array<IQSample, 32U> probe_reference{};
    std::array<IQSample, ProbeDfe::maximum_feedforward_taps> frame_feedforward{};
    std::array<IQSample, ProbeDfe::maximum_feedback_taps> frame_feedback{};
    std::array<IQSample, cir_maximum_taps> candidate_channel{};
    std::array<IQSample, cir_polyphase_taps> even_taps{};
    std::array<IQSample, cir_polyphase_taps> odd_taps{};
    std::array<IQSample, cir_polyphase_taps> even_prior{};
    std::array<IQSample, cir_polyphase_taps> odd_prior{};

    if (unknown > data_decisions.size() || known > probe_reference.size())
    {
        return {StatusCode::invalid_argument, "CIR equalizer frame layout is unsupported"};
    }

    auto theta = mCarrierTracker.phase_radians();
    auto frequency = mCarrierTracker.frequency_radians_per_symbol();
    auto baseline = mLastProbeError;
    auto previous_weight_error = std::max(mCirState.anchor_residual, probe_noise_floor);
    float block_probe_error_energy{};
    std::size_t block_probe_symbols{};

    // Whole-burst (4800-U fading): the reduced-state sequence detector as the
    // walk's DATA detector. The MMSE-DFE detects on the first-arriving energy and
    // cancels the echo as ISI, so when the direct path fades it forfeits the
    // echo's diversity (measured: the DFE and the genie-trained DFE both collapse
    // on deep-direct-fade frames where the genie-CIR detector does not, seed-7
    // block 0: 170/77 -> 12 symbol errors). Here the detector runs per frame on
    // the walk's OWN tracked channel (the winning anchor's CIR, the tracked
    // carrier ramp) and replaces only the emitted data decisions; the CIR fit,
    // the probe rows, the anchor arbitration and the carrier update are the
    // walk's, untouched. Armed by set_sequence_detector_enabled for 4800 only;
    // off (the default) leaves the walk byte-identical.
    const bool sequence_armed = mSequenceDetectorEnabled && plan.mode.data_rate == DataRate::bps4800;
    std::array<IQSample, 8U> sequence_constellation{};
    SequenceDetectorGeometry sequence_geometry{};
    std::vector<float> sequence_metric;
    std::vector<std::uint8_t> sequence_survivors;
    std::vector<std::uint8_t> sequence_traceback;
    std::vector<IQSample> sequence_matched;
    std::vector<IQSample> sequence_autocorrelation;
    std::vector<std::uint8_t> sequence_known;
    std::vector<std::uint8_t> sequence_decisions;

    if (sequence_armed)
    {
        for (std::size_t index = 0U; index < sequence_constellation.size(); ++index)
        {
            sequence_constellation[index] = psk8_symbol(::modem::common::narrow<std::uint8_t>(index));
        }

        // Trellis geometry as equalize_block_mlse: the echo lag must sit inside the
        // state (per-survivor cancellation of a strong far tap collapses, measured).
        const std::size_t memory = std::min<std::size_t>((layout.support - 1U) / 2U, 6U);
        sequence_geometry.channel_memory = std::max<std::size_t>(memory, 1U);
        sequence_geometry.state_symbols = std::max<std::size_t>(std::min<std::size_t>(memory == 0U ? 1U : memory, 5U), 1U);
        sequence_geometry.constellation_size = 8U;
        sequence_geometry.soft_output = false;
        sequence_geometry.block_symbols = unknown + known;
        const auto sizes = sequence_detector_scratch_sizes(sequence_geometry);
        sequence_metric.resize(sizes.metric_floats);
        sequence_survivors.resize(sizes.survivor_bytes);
        sequence_traceback.resize(sizes.traceback_bytes);
        sequence_matched.resize(sequence_geometry.block_symbols);
        sequence_autocorrelation.resize(sequence_geometry.channel_memory + 1U);
        sequence_known.resize(sequence_geometry.block_symbols);
        sequence_decisions.resize(sequence_geometry.block_symbols);
    }

    const auto commit_history = [&](IQSample decision) noexcept
    {
        for (std::size_t tap = feedback_taps; tap > 1U; --tap)
        {
            history[tap - 1U] = history[tap - 2U];
        }

        if (feedback_taps != 0U)
        {
            history[0] = decision;
        }
    };

    for (std::size_t frame = 0U; frame < frames; ++frame)
    {
        const auto frame_first = frame * (unknown + known);
        const auto probe_first = frame_first + unknown;
        const auto frame_phase = [&](std::size_t symbol) noexcept { return theta + frequency * as_real(symbol - frame_first); };

        // Pass 1: provisional decisions from the left anchor's taps plus a
        // leaky decision-directed delta - the anchor rows' deepest data
        // entries are this frame's final decisions, made exactly where the
        // held taps are stalest under fast fading, so the delta's
        // intra-frame agility directly cleans the rows the next anchor
        // solves on.
        history = mCirState.committed_history;
        std::array<IQSample, ProbeDfe::maximum_feedforward_taps> pass1_delta_ff{};
        std::array<IQSample, ProbeDfe::maximum_feedback_taps> pass1_delta_fb{};
        constexpr float pass1_delta_step = 0.25F;
        constexpr float pass1_delta_leak = 0.95F;

        for (std::size_t symbol = 0U; symbol < unknown; ++symbol)
        {
            make_equalizer_window(received_half_symbols, frame_first + symbol, 2U, frame_phase(frame_first + symbol), frequency, mEqualizer, window);
            IQSample output{};

            for (std::size_t tap = 0U; tap < feedforward_taps; ++tap)
            {
                output += (mCirState.anchor_feedforward[tap] + pass1_delta_ff[tap]) * window[tap];
            }

            for (std::size_t tap = 0U; tap < feedback_taps; ++tap)
            {
                output -= (mCirState.anchor_feedback[tap] + pass1_delta_fb[tap]) * history[tap];
            }

            const auto decision = psk8_symbol(psk8_hard_demapper(output));
            constexpr float squared_adjacent_decision_distance = 0.58578644F;
            data_decisions[symbol] = decision;
            data_reliable[symbol] = std::norm(output) >= 0.25F && std::norm(decision - output) <= squared_adjacent_decision_distance;

            if (data_reliable[symbol])
            {
                float energy{};

                for (std::size_t tap = 0U; tap < feedforward_taps; ++tap)
                {
                    energy += std::norm(window[tap]);
                }

                for (std::size_t tap = 0U; tap < feedback_taps; ++tap)
                {
                    energy += std::norm(history[tap]);
                }

                const auto normalized_step = pass1_delta_step / std::max(energy, 1.0e-6F);
                const auto error = decision - output;

                for (std::size_t tap = 0U; tap < feedforward_taps; ++tap)
                {
                    pass1_delta_ff[tap] = pass1_delta_leak * pass1_delta_ff[tap] + normalized_step * error * std::conj(window[tap]);
                }

                for (std::size_t tap = 0U; tap < feedback_taps; ++tap)
                {
                    pass1_delta_fb[tap] = pass1_delta_leak * pass1_delta_fb[tap] - normalized_step * error * std::conj(history[tap]);
                }
            }
            else
            {
                for (std::size_t tap = 0U; tap < feedforward_taps; ++tap)
                {
                    pass1_delta_ff[tap] *= pass1_delta_leak;
                }

                for (std::size_t tap = 0U; tap < feedback_taps; ++tap)
                {
                    pass1_delta_fb[tap] *= pass1_delta_leak;
                }
            }

            commit_history(decision);
            randomizer.advance();
        }

        const std::uint8_t known_value = frame + 2U == frames ? plan.designators.d1 : frame + 1U == frames ? plan.designators.d2 : std::uint8_t{0U};

        for (std::size_t symbol = 0U; symbol < known; ++symbol)
        {
            const auto probe_tribit = known == 20U && symbol >= 16U ? 0U : body_channel_symbol_tribit(known_value, symbol);
            probe_reference[symbol] = psk8_symbol(tribit_add(probe_tribit, randomizer.next_tribit()));
        }

        // The scrambled-domain symbol stream around the probe: probe symbols
        // are known, earlier symbols are this frame's pass-1 decisions.
        const auto frame_position = to_offset(frame_first);
        const auto probe_position = to_offset(probe_first);
        const auto stream_symbol = [&](std::ptrdiff_t symbol) noexcept -> IQSample
        {
            if (symbol >= probe_position)
            {
                return probe_reference[to_subscript(symbol - probe_position)];
            }

            return data_decisions[to_subscript(symbol - frame_position)];
        };
        const auto stream_reliable = [&](std::ptrdiff_t symbol) noexcept { return symbol >= probe_position || data_reliable[to_subscript(symbol - frame_position)]; };
        const auto build_rows_into = [&](CirPolyphaseProblem& even, CirPolyphaseProblem& odd, bool clean_rows_only, bool append) noexcept
        {
            if (!append)
            {
                even.rows = 0U;
                odd.rows = 0U;
            }

            even.taps = layout.even_taps;
            odd.taps = layout.odd_taps;

            for (std::size_t phase = 0U; phase < 2U; ++phase)
            {
                const auto is_even = phase == 0U;
                auto& problem = is_even ? even : odd;
                const auto first_lag = is_even ? layout.even_first_lag : layout.odd_first_lag;
                const auto tap_count = is_even ? layout.even_taps : layout.odd_taps;
                const auto deepest_lag = first_lag + to_offset(tap_count) - 1;

                for (std::size_t symbol = probe_first; symbol < probe_first + known; ++symbol)
                {
                    const auto position = to_offset(symbol);

                    // Rows whose future regressors reach past the probe end
                    // touch the next frame's unknown data: dropped.
                    if (position - first_lag >= to_offset(probe_first + known))
                    {
                        continue;
                    }

                    if (clean_rows_only && position - deepest_lag < probe_position)
                    {
                        continue;
                    }

                    if (problem.rows >= cir_maximum_rows)
                    {
                        continue;
                    }

                    auto& row = problem.regressors[problem.rows];
                    std::size_t unreliable{};
                    auto source = position - first_lag;

                    for (std::size_t index = 0U; index < tap_count; ++index, --source)
                    {
                        row[index] = stream_symbol(source);

                        if (!stream_reliable(source))
                        {
                            ++unreliable;
                        }
                    }

                    const auto cursor_sample = symbol * 2U + 1U;
                    problem.observations[problem.rows] = is_even ? received_half_symbols[cursor_sample] * std::polar(1.0F, -frame_phase(symbol))
                                                                 : received_half_symbols[cursor_sample - 1U] * std::polar(1.0F, -(frame_phase(symbol) - 0.5F * frequency));
                    auto weight = 1.0F;

                    for (std::size_t count = 0U; count < unreliable; ++count)
                    {
                        weight *= 0.5F;
                    }

                    problem.weights[problem.rows] = weight < 0.25F ? 0.25F : weight;
                    ++problem.rows;
                }
            }
        };

        for (std::size_t index = 0U; index < layout.even_taps; ++index)
        {
            even_prior[index] = mCirState.channel[cir_tap_index(layout, true, index)];
        }

        for (std::size_t index = 0U; index < layout.odd_taps; ++index)
        {
            odd_prior[index] = mCirState.channel[cir_tap_index(layout, false, index)];
        }

        float prior_power{};

        for (std::size_t index = 0U; index < layout.support; ++index)
        {
            prior_power += std::norm(mCirState.channel[index]);
        }

        // Solve the trailing anchor: LS -> candidate CIR -> MMSE taps. The
        // lambdas are shared with the collapse recovery, which re-solves on
        // clean rows with a strong prior.
        auto sigma_candidate = mCirState.noise_variance;
        bool degraded = false;
        bool reacquired = false;
        const auto solve_anchor = [&](bool clean_rows_only, float lambda_scale) noexcept
        {
            build_rows_into(mFitWorkspace.even_problem, mFitWorkspace.odd_problem, clean_rows_only, false);
            auto& even = mFitWorkspace.even_problem;
            auto& odd = mFitWorkspace.odd_problem;
            float weight_sum{};

            for (std::size_t row = 0U; row < even.rows; ++row)
            {
                weight_sum += even.weights[row];
            }

            for (std::size_t row = 0U; row < odd.rows; ++row)
            {
                weight_sum += odd.weights[row];
            }

            const auto mean_row_weight = 0.5F * weight_sum;
            const auto lambda = lambda_scale * mCirPriorScale * cir_ridge_lambda(mCirState.noise_variance, layout.support, prior_power, mean_row_weight);
            const auto epsilon = 1.0e-3F * std::max(mean_row_weight, 1.0F);
            float even_residual{};
            float odd_residual{};

            if (!cir_polyphase_solve(even, lambda, epsilon, even_prior, mFitWorkspace.scratch, even_taps, even_residual).is_ok() ||
                !cir_polyphase_solve(odd, lambda, epsilon, odd_prior, mFitWorkspace.scratch, odd_taps, odd_residual).is_ok())
            {
                return false;
            }

            candidate_channel.fill(IQSample{});
            const auto retention = mean_row_weight / (mean_row_weight + lambda);
            const auto prune_threshold = 2.0F * mCirState.noise_variance / (mean_row_weight + lambda);
            float channel_power{};

            for (std::size_t index = 0U; index < layout.even_taps; ++index)
            {
                const auto value = std::norm(even_taps[index]) < prune_threshold ? IQSample{} : even_taps[index];
                candidate_channel[cir_tap_index(layout, true, index)] = value;
                channel_power += std::norm(value);
            }

            for (std::size_t index = 0U; index < layout.odd_taps; ++index)
            {
                const auto value = std::norm(odd_taps[index]) < prune_threshold ? IQSample{} : odd_taps[index];
                candidate_channel[cir_tap_index(layout, false, index)] = value;
                channel_power += std::norm(value);
            }

            if (channel_power < 0.05F)
            {
                return false;
            }

            const auto degrees = cir_residual_dof(weight_sum, layout.support, retention);
            const auto residual = (even_residual + odd_residual) / degrees;
            const auto clamped = residual < 1.0e-3F ? 1.0e-3F : residual > 2.0F ? 2.0F : residual;
            sigma_candidate = 0.5F * mCirState.noise_variance + 0.5F * clamped;
            const auto sigma_effective = sigma_candidate * cir_noise_inflation(layout.support, 2.0F * (mean_row_weight + lambda));

            if (!cir_mmse_dfe_solve(std::span<const IQSample>{candidate_channel.data(), layout.support}, mmse_geometry, sigma_effective, mFitWorkspace.scratch, frame_feedforward, frame_feedback)
                     .is_ok())
            {
                frame_feedforward = mCirState.anchor_feedforward;
                frame_feedback = mCirState.anchor_feedback;
            }

            return true;
        };

        // Pass 2 plus the probe emission, shared with the anchor selection.
        const auto anchor_symbol_b = as_real(probe_first) + 0.5F * as_real(known - 1U);
        const auto interpolation_span = anchor_symbol_b - mCirState.anchor_symbol;
        float probe_error_energy{};
        const auto run_outputs = [&]() noexcept
        {
            history = mCirState.committed_history;
            std::array<IQSample, ProbeDfe::maximum_feedforward_taps> taps{};
            std::array<IQSample, ProbeDfe::maximum_feedback_taps> taps_feedback{};
            // Leaky decision-directed delta on top of the interpolated
            // anchors: linear tap interpolation cannot follow a fade-notch
            // phase jump inside one frame (measured: fast-fading
            // realizations fail even noiseless while per-symbol adaptation
            // rides through), and per-symbol adaptation alone spirals. The
            // delta gives the intra-frame agility, its leak drains any bad
            // update within ~20 symbols, and the solved anchors re-pin the
            // base every probe, so neither failure mode survives.
            constexpr float delta_leak = 0.95F;
            std::array<IQSample, ProbeDfe::maximum_feedforward_taps> delta_feedforward{};
            std::array<IQSample, ProbeDfe::maximum_feedback_taps> delta_feedback{};
            const auto adapt_delta = [&](const std::array<IQSample, ProbeDfe::maximum_feedforward_taps>& window_view, IQSample error) noexcept
            {
                constexpr float delta_step = 0.25F;
                float energy{};

                for (std::size_t tap = 0U; tap < feedforward_taps; ++tap)
                {
                    energy += std::norm(window_view[tap]);
                }

                for (std::size_t tap = 0U; tap < feedback_taps; ++tap)
                {
                    energy += std::norm(history[tap]);
                }

                const auto normalized_step = delta_step / std::max(energy, 1.0e-6F);

                for (std::size_t tap = 0U; tap < feedforward_taps; ++tap)
                {
                    delta_feedforward[tap] = delta_leak * delta_feedforward[tap] + normalized_step * error * std::conj(window_view[tap]);
                }

                for (std::size_t tap = 0U; tap < feedback_taps; ++tap)
                {
                    delta_feedback[tap] = delta_leak * delta_feedback[tap] - normalized_step * error * std::conj(history[tap]);
                }
            };
            const auto filter_with_delta = [&](std::size_t symbol_index, std::span<const IQSample> base_ff, std::span<const IQSample> base_fb, IQSample& output) noexcept
            {
                make_equalizer_window(received_half_symbols, symbol_index, 2U, frame_phase(symbol_index), frequency, mEqualizer, window);
                output = IQSample{};

                for (std::size_t tap = 0U; tap < feedforward_taps; ++tap)
                {
                    output += (base_ff[tap] + delta_feedforward[tap]) * window[tap];
                }

                for (std::size_t tap = 0U; tap < feedback_taps; ++tap)
                {
                    output -= (base_fb[tap] + delta_feedback[tap]) * history[tap];
                }
            };

            for (std::size_t symbol = 0U; symbol < unknown; ++symbol)
            {
                const auto symbol_index = frame_first + symbol;
                const auto alpha_raw = (as_real(symbol_index) - mCirState.anchor_symbol) / interpolation_span;
                const auto alpha = alpha_raw < 0.0F ? 0.0F : alpha_raw > 1.0F ? 1.0F : alpha_raw;

                for (std::size_t tap = 0U; tap < feedforward_taps; ++tap)
                {
                    taps[tap] = (1.0F - alpha) * mCirState.anchor_feedforward[tap] + alpha * frame_feedforward[tap];
                }

                for (std::size_t tap = 0U; tap < feedback_taps; ++tap)
                {
                    taps_feedback[tap] = (1.0F - alpha) * mCirState.anchor_feedback[tap] + alpha * frame_feedback[tap];
                }

                IQSample output{};
                filter_with_delta(symbol_index, taps, taps_feedback, output);
                equalized_symbols[symbol_index] = output;
                const auto decision = psk8_symbol(psk8_hard_demapper(output));
                constexpr float squared_adjacent_decision_distance = 0.58578644F;

                if (std::norm(output) >= 0.25F && std::norm(decision - output) <= squared_adjacent_decision_distance)
                {
                    adapt_delta(window, decision - output);
                }
                else
                {
                    for (std::size_t tap = 0U; tap < feedforward_taps; ++tap)
                    {
                        delta_feedforward[tap] *= delta_leak;
                    }

                    for (std::size_t tap = 0U; tap < feedback_taps; ++tap)
                    {
                        delta_feedback[tap] *= delta_leak;
                    }
                }

                commit_history(decision);
            }

            probe_error_energy = 0.0F;

            for (std::size_t symbol = 0U; symbol < known; ++symbol)
            {
                const auto symbol_index = probe_first + symbol;
                IQSample output{};
                filter_with_delta(symbol_index, frame_feedforward, frame_feedback, output);
                equalized_symbols[symbol_index] = output;
                probe_error_energy += std::norm(output - probe_reference[symbol]);
                adapt_delta(window, probe_reference[symbol] - output);
                commit_history(probe_reference[symbol]);
            }
        };

        // Dual-candidate anchor, decided by measurement: the decision-row
        // anchor tracks best while pass-1 decisions hold, but once they rot
        // the least squares fits the wrong decisions self-consistently and
        // the estimate spirals - the measured 300L 5 ms/5 Hz whole-block
        // outages. The decision-free anchor (clean probe rows plus the
        // previous-channel prior) cannot spiral, only lag. The probe
        // residual over known symbols is a measured comparison between them,
        // exactly the measured-selection principle the training-frequency
        // fix established.
        struct AnchorCandidate
        {
            std::array<IQSample, cir_maximum_taps> channel{};
            std::array<IQSample, ProbeDfe::maximum_feedforward_taps> feedforward{};
            std::array<IQSample, ProbeDfe::maximum_feedback_taps> feedback{};
            float sigma{};
            float error{};
            bool valid{};
        };
        AnchorCandidate decision_anchor{};
        AnchorCandidate clean_anchor{};

        for (auto* candidate : {&decision_anchor, &clean_anchor})
        {
            candidate->valid = solve_anchor(candidate == &clean_anchor, 1.0F);

            if (candidate->valid)
            {
                run_outputs();
                candidate->channel = candidate_channel;
                candidate->feedforward = frame_feedforward;
                candidate->feedback = frame_feedback;
                candidate->sigma = sigma_candidate;
                candidate->error = probe_error_energy / as_real(known);
            }
        }

        const auto* winner = &clean_anchor;

        if (decision_anchor.valid && (!clean_anchor.valid || decision_anchor.error <= clean_anchor.error))
        {
            winner = &decision_anchor;
        }

        if (winner->valid)
        {
            candidate_channel = winner->channel;
            frame_feedforward = winner->feedforward;
            frame_feedback = winner->feedback;
            sigma_candidate = winner->sigma;

            if (winner == &decision_anchor && clean_anchor.valid)
            {
                // The clean candidate ran last; restore the winner's outputs.
                run_outputs();
            }
        }
        else
        {
            degraded = true;
            frame_feedforward = mCirState.anchor_feedforward;
            frame_feedback = mCirState.anchor_feedback;
            run_outputs();
        }

        auto mean_probe_error = probe_error_energy / as_real(known);
        // Outage detection cannot rely on the relative baseline alone: at
        // low SNR the baseline is itself noise-dominated (~0.3-0.5), and a
        // full outage (~1.0, the constellation power) never clears twice the
        // baseline, so the death spiral runs undeclared. A probe residual
        // near the constellation power is lost regardless of the noise
        // level.
        constexpr float absolute_outage_error = 0.9F;
        const auto probe_collapse = [&](float error) noexcept { return (error > collapse_retrain_threshold && error > collapse_retrain_baseline_ratio * baseline) || error > absolute_outage_error; };

        if (!degraded && probe_collapse(mean_probe_error))
        {
            // Both anchor candidates failed the probes: the fade is real.
            degraded = true;
        }

        if (degraded)
        {
            // Outage re-acquisition: one probe's decision-free rows cannot
            // re-identify the channel (five clean rows per polyphase against
            // sixteen unknowns), so stack clean rows across consecutive
            // outage frames - the frequency ramp is frozen during outage, so
            // the observations share one derotation frame - and re-solve
            // without any prior once the stack is overdetermined. Adopting
            // the re-acquired anchor ends the outage exactly like a healthy
            // frame; a still-faded channel simply fails the power guard and
            // keeps stacking.
            build_rows_into(mCirState.recovery_even_problem, mCirState.recovery_odd_problem, true, true);

            if (mCirState.recovery_even_problem.rows >= layout.even_taps + 4U && mCirState.recovery_odd_problem.rows >= layout.odd_taps + 4U)
            {
                std::array<IQSample, cir_polyphase_taps> zero_prior{};
                float even_residual{};
                float odd_residual{};
                const auto epsilon = 1.0e-3F * as_real(mCirState.recovery_even_problem.rows);

                if (cir_polyphase_solve(mCirState.recovery_even_problem, 0.0F, epsilon, zero_prior, mFitWorkspace.scratch, even_taps, even_residual).is_ok() &&
                    cir_polyphase_solve(mCirState.recovery_odd_problem, 0.0F, epsilon, zero_prior, mFitWorkspace.scratch, odd_taps, odd_residual).is_ok())
                {
                    candidate_channel.fill(IQSample{});
                    float channel_power{};

                    for (std::size_t index = 0U; index < layout.even_taps; ++index)
                    {
                        candidate_channel[cir_tap_index(layout, true, index)] = even_taps[index];
                        channel_power += std::norm(even_taps[index]);
                    }

                    for (std::size_t index = 0U; index < layout.odd_taps; ++index)
                    {
                        candidate_channel[cir_tap_index(layout, false, index)] = odd_taps[index];
                        channel_power += std::norm(odd_taps[index]);
                    }

                    if (channel_power >= 0.05F)
                    {
                        const auto rows_total = as_real(mCirState.recovery_even_problem.rows + mCirState.recovery_odd_problem.rows);
                        const auto degrees = cir_residual_dof(rows_total, layout.support);
                        const auto residual = (even_residual + odd_residual) / degrees;
                        sigma_candidate = residual < 1.0e-3F ? 1.0e-3F : residual > 2.0F ? 2.0F : residual;
                        const auto sigma_effective = sigma_candidate * cir_noise_inflation(layout.support, rows_total);

                        if (cir_mmse_dfe_solve(std::span<const IQSample>{candidate_channel.data(), layout.support}, mmse_geometry, sigma_effective, mFitWorkspace.scratch, frame_feedforward,
                                               frame_feedback)
                                .is_ok())
                        {
                            degraded = false;
                            reacquired = true;
                            mCirState.recovery_even_problem.rows = 0U;
                            mCirState.recovery_odd_problem.rows = 0U;
                            // The outage left the stale left anchor useless,
                            // so this frame filters entirely on the
                            // re-acquired taps; the rerun also restores an
                            // measured probe residual for the CSI weight.
                            mCirState.anchor_feedforward = frame_feedforward;
                            mCirState.anchor_feedback = frame_feedback;
                            run_outputs();
                            mean_probe_error = probe_error_energy / as_real(known);
                        }
                    }
                }
            }
        }
        else
        {
            mCirState.recovery_even_problem.rows = 0U;
            mCirState.recovery_odd_problem.rows = 0U;
        }

        const auto probe_error = std::max(mean_probe_error, probe_noise_floor);
        const auto weight = 2.0F / (previous_weight_error + probe_error);
        previous_weight_error = probe_error;

        for (std::size_t symbol = 0U; symbol < unknown; ++symbol)
        {
            equalized_symbols[frame_first + symbol] *= weight;
        }

        if (sequence_armed)
        {
            // Whole-burst: detect this frame's data on the walk's tracked channel.
            // A degraded frame (both anchors failed) detects on the last good CIR.
            const auto& sequence_channel = degraded ? mCirState.channel : candidate_channel;
            const auto support = layout.support;
            const auto precursor = layout.precursor;
            const auto cursor = mEqualizer.cursor();
            const auto channel_column0 = [&](std::size_t tap) noexcept -> IQSample
            {
                const auto position = to_offset(tap) - to_offset(cursor) + to_offset(precursor);
                return element_or(std::span<const IQSample>{sequence_channel.data(), support}, position);
            };

            for (std::size_t lag = 0U; lag <= sequence_geometry.channel_memory; ++lag)
            {
                IQSample accumulator{};

                for (std::size_t q = 0U; q + 2U * lag < support; ++q)
                {
                    accumulator += std::conj(sequence_channel[q]) * sequence_channel[q + 2U * lag];
                }

                sequence_autocorrelation[lag] = accumulator;
            }

            // The segment is exactly this frame (data + probes); the trellis starts
            // in the state defined by the known symbols before it (the previous
            // frame's probes, or the preamble tail for the first frame of block 0,
            // carried in mSequenceHistory), so the first data symbols see the true
            // pre-frame ISI instead of none.
            const std::size_t segment_first = frame_first;
            const std::size_t segment_length = unknown + known;
            const auto sequence_phase = [&](std::size_t symbol) noexcept { return theta + frequency * (as_real(symbol) - as_real(frame_first)); };

            for (std::size_t position = 0U; position < segment_length; ++position)
            {
                const auto symbol_index = segment_first + position;
                make_equalizer_window(received_half_symbols, symbol_index, 2U, sequence_phase(symbol_index), frequency, mEqualizer, window);
                IQSample value{};

                for (std::size_t tap = 0U; tap < feedforward_taps; ++tap)
                {
                    value += window[tap] * std::conj(channel_column0(tap));
                }

                sequence_matched[position] = value;
                sequence_known[position] = symbol_index >= probe_first ? psk8_hard_demapper(probe_reference[symbol_index - probe_first]) : sequence_detector_no_symbol;
            }

            std::array<std::uint8_t, 16U> initial_history{};
            const auto history_count = std::min<std::size_t>(mSequenceHistoryLength, sequence_geometry.channel_memory);

            for (std::size_t index = 0U; index < history_count; ++index)
            {
                // mSequenceHistory is newest-LAST; the detector requires newest-FIRST.
                initial_history[index] = mSequenceHistory[mSequenceHistoryLength - 1U - index];
            }

            FixedCirChannel channel{};
            channel.matched_filter_outputs = std::span<const IQSample>{sequence_matched.data(), segment_length};
            channel.autocorrelation_taps = std::span<const IQSample>{sequence_autocorrelation};
            channel.constellation = std::span<const IQSample>{sequence_constellation};
            channel.known_index = std::span<const std::uint8_t>{sequence_known.data(), segment_length};
            channel.initial_history = std::span<const std::uint8_t>{initial_history.data(), history_count};
            SequenceDetectorGeometry frame_geometry = sequence_geometry;
            frame_geometry.block_symbols = segment_length;
            SequenceDetectorScratch scratch{std::span<float>{sequence_metric}, std::span<std::uint8_t>{sequence_survivors}, std::span<std::uint8_t>{sequence_traceback}};

            if (detect_sequence(channel, frame_geometry, scratch, std::span<std::uint8_t>{sequence_decisions.data(), segment_length}).is_ok())
            {
                for (std::size_t symbol = 0U; symbol < unknown; ++symbol)
                {
                    equalized_symbols[frame_first + symbol] = psk8_symbol(sequence_decisions[symbol]);
                }
            }

            // This frame's probes become the known history of the next frame/block.
            mSequenceHistoryLength = std::min<std::size_t>(known, mSequenceHistory.size());

            for (std::size_t symbol = 0U; symbol < mSequenceHistoryLength; ++symbol)
            {
                mSequenceHistory[symbol] = psk8_hard_demapper(probe_reference[known - mSequenceHistoryLength + symbol]);
            }
        }

        if (mean_probe_error < collapse_retrain_baseline_ratio * baseline)
        {
            baseline = 0.9F * baseline + 0.1F * probe_error;
        }

        block_probe_error_energy += probe_error_energy;
        block_probe_symbols += known;
        const auto theta_end = theta + frequency * as_real(unknown + known);

        if (!degraded)
        {
            // Integral-only frequency correction from the anchor-to-anchor
            // rotation of the channel estimate, applied phase-continuously so
            // the next frame's windows stay on one linear derotation ramp.
            IQSample rotation{};

            for (std::size_t index = 0U; index < layout.support; ++index)
            {
                rotation += candidate_channel[index] * std::conj(mCirState.channel[index]);
            }

            // A re-acquired anchor has no valid rotation reference: the
            // frozen pre-outage channel is many coherence intervals old, so
            // its cross-rotation is meaningless and the frequency holds.
            if (!reacquired)
            {
                const auto rotation_angle = std::arg(rotation);
                auto frequency_step = 0.25F * rotation_angle / interpolation_span;
                frequency_step = frequency_step > 5.0e-3F ? 5.0e-3F : frequency_step < -5.0e-3F ? -5.0e-3F : frequency_step;
                const auto maximum = mCarrierTracker.maximum_frequency_radians_per_symbol();
                auto next_frequency = frequency + frequency_step;
                next_frequency = next_frequency > maximum ? maximum : next_frequency < -maximum ? -maximum : next_frequency;
                frequency = next_frequency;
            }

            mCirState.channel = candidate_channel;
            mCirState.anchor_feedforward = frame_feedforward;
            mCirState.anchor_feedback = frame_feedback;
            mCirState.noise_variance = sigma_candidate;
        }

        mCirState.anchor_residual = probe_error;
        mCirState.anchor_symbol = anchor_symbol_b;
        mCirState.committed_history = history;
        mCarrierTracker.reset(theta_end, frequency);
        theta = theta_end;
    }

    mCirState.anchor_symbol -= as_real(plan.transmitted_symbols);
    mLastProbeError = previous_weight_error;

    if (block_probe_symbols != 0U)
    {
        mLastBlockProbeError = block_probe_error_energy / as_real(block_probe_symbols);
    }

    return Status::success();
}

Status BodyAdaptiveReceiver::equalize_block_supervised_cir(IQSampleSpan received_half_symbols, const BodyBlockPlan& plan, BitSpan reference_tribits, MutableIQSampleSpan equalized_symbols) noexcept
{
    // #lizard forgives: the host-only CIR-MMSE engine (M110_BODY_RECEIVER_CIR_ENGINE) is outside
    // the embedded complexity gate, as CONTRIBUTING says.
    const auto layout = make_cir_layout(mEqualizer.feedforward_taps(), mFitWorkspace.support_precursor);
    const auto feedforward_taps = mEqualizer.feedforward_taps();
    const auto feedback_taps = mEqualizer.feedback_taps();
    const auto unknown = plan.unknown_symbols_per_probe;
    const auto known = plan.known_symbols_per_probe;
    const auto frames = plan.data_channel_symbols / unknown;
    const CirMmseGeometry mmse_geometry{feedforward_taps, mEqualizer.cursor(), feedback_taps, layout.precursor, layout.postcursor};

    std::array<IQSample, ProbeDfe::maximum_feedforward_taps> window{};
    std::array<IQSample, ProbeDfe::maximum_feedback_taps> history{};
    std::array<IQSample, ProbeDfe::maximum_feedforward_taps> frame_feedforward{};
    std::array<IQSample, ProbeDfe::maximum_feedback_taps> frame_feedback{};
    std::array<IQSample, cir_maximum_taps> candidate_channel{};
    std::array<IQSample, cir_polyphase_taps> even_taps{};
    std::array<IQSample, cir_polyphase_taps> odd_taps{};
    std::array<IQSample, cir_polyphase_taps> even_prior{};
    std::array<IQSample, cir_polyphase_taps> odd_prior{};

    auto theta = mCarrierTracker.phase_radians();
    auto frequency = mCarrierTracker.frequency_radians_per_symbol();
    auto previous_weight_error = std::max(mCirState.anchor_residual, probe_noise_floor);
    float block_residual_energy{};

    const auto reference_symbol = [&](std::ptrdiff_t symbol) noexcept -> IQSample
    {
        const auto index = index_in(symbol, plan.transmitted_symbols);
        return index ? psk8_symbol(reference_tribits[*index]) : IQSample{};
    };
    const auto filter_symbol = [&](std::size_t symbol_index, float phase, std::span<const IQSample> feedforward, std::span<const IQSample> feedback) noexcept
    {
        make_equalizer_window(received_half_symbols, symbol_index, 2U, phase, frequency, mEqualizer, window);
        IQSample value{};

        for (std::size_t tap = 0U; tap < feedforward_taps; ++tap)
        {
            value += feedforward[tap] * window[tap];
        }

        for (std::size_t tap = 0U; tap < feedback_taps; ++tap)
        {
            value -= feedback[tap] * history[tap];
        }

        return value;
    };
    const auto commit_history = [&](IQSample decision) noexcept
    {
        for (std::size_t tap = feedback_taps; tap > 1U; --tap)
        {
            history[tap - 1U] = history[tap - 2U];
        }

        if (feedback_taps != 0U)
        {
            history[0] = decision;
        }
    };

    for (std::size_t frame = 0U; frame < frames; ++frame)
    {
        const auto frame_first = frame * (unknown + known);
        const auto probe_first = frame_first + unknown;
        const auto frame_phase = [&](std::size_t symbol) noexcept { return theta + frequency * as_real(symbol - frame_first); };

        // Every design-matrix entry is exact under supervision, so no rows
        // are dropped for decision contamination and the block interior
        // keeps the rows whose regressors reach the following data frame.
        auto& even = mFitWorkspace.even_problem;
        auto& odd = mFitWorkspace.odd_problem;
        even.rows = 0U;
        even.taps = layout.even_taps;
        odd.rows = 0U;
        odd.taps = layout.odd_taps;

        for (std::size_t phase = 0U; phase < 2U; ++phase)
        {
            const auto is_even = phase == 0U;
            auto& problem = is_even ? even : odd;
            const auto first_lag = is_even ? layout.even_first_lag : layout.odd_first_lag;
            const auto tap_count = is_even ? layout.even_taps : layout.odd_taps;

            for (std::size_t symbol = probe_first; symbol < probe_first + known; ++symbol)
            {
                const auto position = to_offset(symbol);

                if (position - first_lag >= to_offset(plan.transmitted_symbols))
                {
                    continue;
                }

                auto& row = problem.regressors[problem.rows];
                auto source = position - first_lag;

                for (std::size_t index = 0U; index < tap_count; ++index, --source)
                {
                    row[index] = reference_symbol(source);
                }

                const auto cursor_sample = symbol * 2U + 1U;
                problem.observations[problem.rows] = is_even ? received_half_symbols[cursor_sample] * std::polar(1.0F, -frame_phase(symbol))
                                                             : received_half_symbols[cursor_sample - 1U] * std::polar(1.0F, -(frame_phase(symbol) - 0.5F * frequency));
                problem.weights[problem.rows] = 1.0F;
                ++problem.rows;
            }
        }

        for (std::size_t index = 0U; index < layout.even_taps; ++index)
        {
            even_prior[index] = mCirState.channel[cir_tap_index(layout, true, index)];
        }

        for (std::size_t index = 0U; index < layout.odd_taps; ++index)
        {
            odd_prior[index] = mCirState.channel[cir_tap_index(layout, false, index)];
        }

        float prior_power{};

        for (std::size_t index = 0U; index < layout.support; ++index)
        {
            prior_power += std::norm(mCirState.channel[index]);
        }

        float weight_sum{};

        for (std::size_t row = 0U; row < even.rows; ++row)
        {
            weight_sum += even.weights[row];
        }

        for (std::size_t row = 0U; row < odd.rows; ++row)
        {
            weight_sum += odd.weights[row];
        }

        const auto mean_row_weight = 0.5F * weight_sum;
        const auto lambda = cir_ridge_lambda(mCirState.noise_variance, layout.support, prior_power, mean_row_weight);
        const auto epsilon = 1.0e-3F * std::max(mean_row_weight, 1.0F);
        float even_residual{};
        float odd_residual{};
        bool degraded = false;

        if (cir_polyphase_solve(even, lambda, epsilon, even_prior, mFitWorkspace.scratch, even_taps, even_residual).is_ok() &&
            cir_polyphase_solve(odd, lambda, epsilon, odd_prior, mFitWorkspace.scratch, odd_taps, odd_residual).is_ok())
        {
            candidate_channel.fill(IQSample{});
            const auto retention = mean_row_weight / (mean_row_weight + lambda);
            const auto prune_threshold = 2.0F * mCirState.noise_variance / (mean_row_weight + lambda);
            float channel_power{};

            for (std::size_t index = 0U; index < layout.even_taps; ++index)
            {
                const auto value = std::norm(even_taps[index]) < prune_threshold ? IQSample{} : even_taps[index];
                candidate_channel[cir_tap_index(layout, true, index)] = value;
                channel_power += std::norm(value);
            }

            for (std::size_t index = 0U; index < layout.odd_taps; ++index)
            {
                const auto value = std::norm(odd_taps[index]) < prune_threshold ? IQSample{} : odd_taps[index];
                candidate_channel[cir_tap_index(layout, false, index)] = value;
                channel_power += std::norm(value);
            }

            if (channel_power < 0.05F)
            {
                degraded = true;
            }
            else
            {
                const auto degrees = cir_residual_dof(weight_sum, layout.support, retention);
                const auto residual = (even_residual + odd_residual) / degrees;
                const auto clamped = residual < 1.0e-3F ? 1.0e-3F : residual > 2.0F ? 2.0F : residual;
                mCirState.noise_variance = 0.5F * mCirState.noise_variance + 0.5F * clamped;
                const auto sigma_effective = mCirState.noise_variance * cir_noise_inflation(layout.support, 2.0F * (mean_row_weight + lambda));

                if (!cir_mmse_dfe_solve(std::span<const IQSample>{candidate_channel.data(), layout.support}, mmse_geometry, sigma_effective, mFitWorkspace.scratch, frame_feedforward, frame_feedback)
                         .is_ok())
                {
                    frame_feedforward = mCirState.anchor_feedforward;
                    frame_feedback = mCirState.anchor_feedback;
                }
            }
        }
        else
        {
            degraded = true;
        }

        if (degraded)
        {
            frame_feedforward = mCirState.anchor_feedforward;
            frame_feedback = mCirState.anchor_feedback;
        }

        const auto anchor_symbol_b = as_real(probe_first) + 0.5F * as_real(known - 1U);
        const auto interpolation_span = anchor_symbol_b - mCirState.anchor_symbol;
        history = mCirState.committed_history;
        float frame_residual_energy{};
        std::array<IQSample, ProbeDfe::maximum_feedforward_taps> taps{};
        std::array<IQSample, ProbeDfe::maximum_feedback_taps> taps_feedback{};

        for (std::size_t symbol = 0U; symbol < unknown + known; ++symbol)
        {
            const auto symbol_index = frame_first + symbol;
            const auto alpha_raw = (as_real(symbol_index) - mCirState.anchor_symbol) / interpolation_span;
            const auto alpha = alpha_raw < 0.0F ? 0.0F : alpha_raw > 1.0F ? 1.0F : alpha_raw;

            for (std::size_t tap = 0U; tap < feedforward_taps; ++tap)
            {
                taps[tap] = (1.0F - alpha) * mCirState.anchor_feedforward[tap] + alpha * frame_feedforward[tap];
            }

            for (std::size_t tap = 0U; tap < feedback_taps; ++tap)
            {
                taps_feedback[tap] = (1.0F - alpha) * mCirState.anchor_feedback[tap] + alpha * frame_feedback[tap];
            }

            const auto output = filter_symbol(symbol_index, frame_phase(symbol_index), taps, taps_feedback);
            equalized_symbols[symbol_index] = output;
            const auto reference = reference_symbol(to_offset(symbol_index));
            frame_residual_energy += std::norm(output - reference);
            commit_history(reference);
        }

        const auto frame_symbols = as_real(unknown + known);
        const auto frame_error = std::max(frame_residual_energy / frame_symbols, probe_noise_floor);
        const auto weight = 2.0F / (previous_weight_error + frame_error);
        previous_weight_error = frame_error;
        block_residual_energy += frame_residual_energy;

        for (std::size_t symbol = 0U; symbol < unknown; ++symbol)
        {
            equalized_symbols[frame_first + symbol] *= weight;
        }

        const auto theta_end = theta + frequency * as_real(unknown + known);

        if (!degraded)
        {
            IQSample rotation{};

            for (std::size_t index = 0U; index < layout.support; ++index)
            {
                rotation += candidate_channel[index] * std::conj(mCirState.channel[index]);
            }

            const auto rotation_angle = std::arg(rotation);
            auto frequency_step = 0.25F * rotation_angle / interpolation_span;
            frequency_step = frequency_step > 5.0e-3F ? 5.0e-3F : frequency_step < -5.0e-3F ? -5.0e-3F : frequency_step;
            const auto maximum = mCarrierTracker.maximum_frequency_radians_per_symbol();
            auto next_frequency = frequency + frequency_step;
            next_frequency = next_frequency > maximum ? maximum : next_frequency < -maximum ? -maximum : next_frequency;
            mCirState.channel = candidate_channel;
            mCirState.anchor_feedforward = frame_feedforward;
            mCirState.anchor_feedback = frame_feedback;
            frequency = next_frequency;
        }

        mCirState.anchor_residual = frame_error;
        mCirState.anchor_symbol = anchor_symbol_b;
        mCirState.committed_history = history;
        mCarrierTracker.reset(theta_end, frequency);
        theta = theta_end;
    }

    mCirState.anchor_symbol -= as_real(plan.transmitted_symbols);
    mLastProbeError = previous_weight_error;
    mLastBlockProbeError = block_residual_energy / as_real(plan.transmitted_symbols);
    note_block_tail_history(plan, reference_tribits);
    return Status::success();
}

// - reduced-state sequence detector for the uncoded 4800-U diversity
// gap. Per frame: fit a genie CIR from the probes (true references, same rows as
// equalize_block_supervised_cir), then instead of the diversity-losing MMSE-DFE,
// run the Ungerboeck RSSE (core/sequence_detector) over the frame's data symbols -
// its matched filter combines BOTH paths (order-2 diversity) and the trellis
// resolves the echo ISI. Measurement path (genie CIR isolates the detector).
Status BodyAdaptiveReceiver::equalize_block_mlse(IQSampleSpan received_half_symbols, const BodyBlockPlan& plan, BitSpan reference_tribits, MutableIQSampleSpan equalized_symbols) noexcept
{
    const auto layout = make_cir_layout(mEqualizer.feedforward_taps(), mFitWorkspace.support_precursor);
    const auto feedforward_taps = mEqualizer.feedforward_taps();
    const auto cursor = mEqualizer.cursor();
    const auto support = layout.support;
    const auto precursor = layout.precursor;
    const auto unknown = plan.unknown_symbols_per_probe;
    const auto known = plan.known_symbols_per_probe;
    const auto frames = plan.data_channel_symbols / unknown;

    if (unknown == 0U || frames == 0U || support == 0U)
    {
        return {StatusCode::invalid_argument, "MLSE block layout is unsupported"};
    }

    std::array<IQSample, 8U> constellation{};

    for (std::uint8_t index = 0U; index < 8U; ++index)
    {
        constellation[index] = psk8_symbol(index);
    }

    auto theta = mCarrierTracker.phase_radians();
    auto frequency = mCarrierTracker.frequency_radians_per_symbol();

    std::array<IQSample, ProbeDfe::maximum_feedforward_taps> window{};
    std::array<IQSample, cir_maximum_taps> candidate_channel{};
    std::array<IQSample, cir_polyphase_taps> even_taps{};
    std::array<IQSample, cir_polyphase_taps> odd_taps{};
    std::array<IQSample, cir_polyphase_taps> even_prior{};
    std::array<IQSample, cir_polyphase_taps> odd_prior{};

    const auto reference_symbol = [&](std::ptrdiff_t symbol) noexcept -> IQSample
    {
        const auto index = index_in(symbol, plan.transmitted_symbols);
        return index ? psk8_symbol(reference_tribits[*index]) : IQSample{};
    };

    // Trellis geometry: channel memory (max autocorrelation lag) and state depth.
    // The echo tap MUST sit inside the state (a strong far tap cancelled per-survivor
    // collapses - measured), so state spans the significant lags; the weak RRC tail
    // beyond it is cancelled per-survivor.
    const std::size_t memory = std::min<std::size_t>((support - 1U) / 2U, 6U);
    const std::size_t state_symbols = std::min<std::size_t>(memory == 0U ? 1U : memory, 5U);
    const std::size_t lead = memory;

    SequenceDetectorGeometry geometry{};
    geometry.channel_memory = std::max<std::size_t>(memory, 1U);
    geometry.state_symbols = std::max<std::size_t>(state_symbols, 1U);
    geometry.constellation_size = 8U;
    geometry.soft_output = false;
    geometry.block_symbols = lead + unknown + known;
    const auto sizes = sequence_detector_scratch_sizes(geometry);

    std::vector<float> metric(sizes.metric_floats);
    std::vector<std::uint8_t> survivors(sizes.survivor_bytes);
    std::vector<std::uint8_t> traceback(sizes.traceback_bytes);
    std::vector<IQSample> matched(geometry.block_symbols);
    std::vector<IQSample> autocorrelation(geometry.channel_memory + 1U);
    std::vector<std::uint8_t> known_index(geometry.block_symbols);
    std::vector<std::uint8_t> decisions(geometry.block_symbols);
    // Block-mean CIR-fit residual per row (observation domain), published as
    // mLastBlockProbeError so the whole-burst policies read a live value on
    // this path too (review finding; diagnostics only).
    float block_fit_residual{};
    float block_fit_rows{};

    for (std::size_t frame = 0U; frame < frames; ++frame)
    {
        const auto frame_first = frame * (unknown + known);
        const auto probe_first = frame_first + unknown;
        const auto frame_phase = [&](std::size_t symbol) noexcept { return theta + frequency * (as_real(symbol) - as_real(frame_first)); };

        // --- per-frame genie CIR from the probes (true references) ---
        auto& even = mFitWorkspace.even_problem;
        auto& odd = mFitWorkspace.odd_problem;
        even.rows = 0U;
        even.taps = layout.even_taps;
        odd.rows = 0U;
        odd.taps = layout.odd_taps;

        for (std::size_t phase = 0U; phase < 2U; ++phase)
        {
            const auto is_even = phase == 0U;
            auto& problem = is_even ? even : odd;
            const auto first_lag = is_even ? layout.even_first_lag : layout.odd_first_lag;
            const auto tap_count = is_even ? layout.even_taps : layout.odd_taps;

            for (std::size_t symbol = probe_first; symbol < probe_first + known; ++symbol)
            {
                const auto position = to_offset(symbol);

                if (position - first_lag >= to_offset(plan.transmitted_symbols))
                {
                    continue;
                }

                auto& row = problem.regressors[problem.rows];
                auto source = position - first_lag;

                for (std::size_t index = 0U; index < tap_count; ++index, --source)
                {
                    row[index] = reference_symbol(source);
                }

                const auto cursor_sample = symbol * 2U + 1U;
                problem.observations[problem.rows] = is_even ? received_half_symbols[cursor_sample] * std::polar(1.0F, -frame_phase(symbol))
                                                             : received_half_symbols[cursor_sample - 1U] * std::polar(1.0F, -(frame_phase(symbol) - 0.5F * frequency));
                problem.weights[problem.rows] = 1.0F;
                ++problem.rows;
            }
        }

        for (std::size_t index = 0U; index < layout.even_taps; ++index)
        {
            even_prior[index] = mCirState.channel[cir_tap_index(layout, true, index)];
        }

        for (std::size_t index = 0U; index < layout.odd_taps; ++index)
        {
            odd_prior[index] = mCirState.channel[cir_tap_index(layout, false, index)];
        }

        float prior_power{};

        for (std::size_t index = 0U; index < layout.support; ++index)
        {
            prior_power += std::norm(mCirState.channel[index]);
        }

        float weight_sum{};

        for (std::size_t row = 0U; row < even.rows; ++row)
        {
            weight_sum += even.weights[row];
        }

        for (std::size_t row = 0U; row < odd.rows; ++row)
        {
            weight_sum += odd.weights[row];
        }

        const auto mean_row_weight = 0.5F * weight_sum;
        const auto lambda = cir_ridge_lambda(mCirState.noise_variance, layout.support, prior_power, mean_row_weight);
        const auto epsilon = 1.0e-3F * std::max(mean_row_weight, 1.0F);
        float even_residual{};
        float odd_residual{};
        candidate_channel.fill(IQSample{});

        if (cir_polyphase_solve(even, lambda, epsilon, even_prior, mFitWorkspace.scratch, even_taps, even_residual).is_ok() &&
            cir_polyphase_solve(odd, lambda, epsilon, odd_prior, mFitWorkspace.scratch, odd_taps, odd_residual).is_ok())
        {
            const auto prune_threshold = 2.0F * mCirState.noise_variance / (mean_row_weight + lambda);

            for (std::size_t index = 0U; index < layout.even_taps; ++index)
            {
                candidate_channel[cir_tap_index(layout, true, index)] = std::norm(even_taps[index]) < prune_threshold ? IQSample{} : even_taps[index];
            }

            for (std::size_t index = 0U; index < layout.odd_taps; ++index)
            {
                candidate_channel[cir_tap_index(layout, false, index)] = std::norm(odd_taps[index]) < prune_threshold ? IQSample{} : odd_taps[index];
            }

            block_fit_residual += even_residual + odd_residual;
            block_fit_rows += as_real(even.rows + odd.rows);
        }
        else
        {
            candidate_channel = mCirState.channel;
        }

        // channel-column(0, tap) = c[tap - cursor + precursor]; matched filter reference.
        const auto channel_column0 = [&](std::size_t tap) noexcept -> IQSample
        {
            const auto position = to_offset(tap) - to_offset(cursor) + to_offset(precursor);
            return element_or(std::span<const IQSample>{candidate_channel.data(), support}, position);
        };

        // autocorrelation R[l] = sum_q conj(c[q]) c[q + 2l]
        for (std::size_t lag = 0U; lag <= geometry.channel_memory; ++lag)
        {
            IQSample acc{};

            for (std::size_t q = 0U; q + 2U * lag < support; ++q)
            {
                acc += std::conj(candidate_channel[q]) * candidate_channel[q + 2U * lag];
            }

            autocorrelation[lag] = acc;
        }

        // --- build the frame segment (leading previous-frame probes + data + probes) ---
        const auto segment_first = frame_first >= lead ? frame_first - lead : 0U;
        const auto segment_length = probe_first + known - segment_first;

        for (std::size_t position = 0U; position < segment_length; ++position)
        {
            const auto symbol_index = segment_first + position;
            make_equalizer_window(received_half_symbols, symbol_index, 2U, frame_phase(symbol_index), frequency, mEqualizer, window);
            IQSample value{};

            for (std::size_t tap = 0U; tap < feedforward_taps; ++tap)
            {
                value += window[tap] * std::conj(channel_column0(tap));
            }

            matched[position] = value;
            // Known where the symbol is a probe (this frame's, or a previous frame's in the lead).
            const bool is_probe = symbol_index >= probe_first || (symbol_index < frame_first);
            known_index[position] = is_probe ? reference_tribits[symbol_index] : sequence_detector_no_symbol;
        }

        FixedCirChannel channel{};
        channel.matched_filter_outputs = std::span<const IQSample>{matched.data(), segment_length};
        channel.autocorrelation_taps = std::span<const IQSample>{autocorrelation};
        channel.constellation = std::span<const IQSample>{constellation};
        channel.known_index = std::span<const std::uint8_t>{known_index.data(), segment_length};

        SequenceDetectorGeometry frame_geometry = geometry;
        frame_geometry.block_symbols = segment_length;
        SequenceDetectorScratch scratch{std::span<float>{metric}, std::span<std::uint8_t>{survivors}, std::span<std::uint8_t>{traceback}};
        const auto status = detect_sequence(channel, frame_geometry, scratch, std::span<std::uint8_t>{decisions.data(), segment_length});

        if (!status.is_ok())
        {
            return status;
        }

        // Diagnostic (env M110_MLSE_DEBUG): per-frame data-symbol errors vs reference, split
        // early (first `memory` symbols, edge-sensitive) vs rest, plus |R[0]| and echo |R[echo]|,
        // to localize a diversity failure (edge effect vs systematic z/R vs CIR quality).
        if (mlse_debug_enabled())
        {
            std::size_t early_err = 0U;
            std::size_t rest_err = 0U;

            for (std::size_t symbol = 0U; symbol < unknown; ++symbol)
            {
                const auto position = frame_first + symbol - segment_first;

                if (decisions[position] != reference_tribits[frame_first + symbol])
                {
                    (symbol < geometry.channel_memory ? early_err : rest_err) += 1U;
                }
            }

            float echo_mag = 0.0F;

            for (std::size_t lag = 1U; lag <= geometry.channel_memory; ++lag)
            {
                echo_mag = std::max(echo_mag, std::sqrt(std::norm(autocorrelation[lag])));
            }

            // NOLINTNEXTLINE(cppcoreguidelines-pro-type-vararg,modernize-use-std-print): a debug dump in code the firmware also builds; std::print would pull the formatting library into it.
            std::fprintf(stderr, "[mlse] frame=%zu K=%zu L=%zu seg=%zu early_err=%zu/%zu rest_err=%zu/%zu R0=%.3f Rmax_echo=%.3f\n", frame, geometry.state_symbols, geometry.channel_memory,
                         segment_length, early_err, geometry.channel_memory, rest_err, unknown - geometry.channel_memory, static_cast<double>(std::sqrt(std::norm(autocorrelation[0]))),
                         static_cast<double>(echo_mag));
        }

        // Emit the frame's data-symbol decisions as their constellation points.
        for (std::size_t symbol = 0U; symbol < unknown; ++symbol)
        {
            const auto symbol_index = frame_first + symbol;
            const auto position = symbol_index - segment_first;
            equalized_symbols[symbol_index] = psk8_symbol(decisions[position]);
        }

        for (std::size_t symbol = 0U; symbol < known; ++symbol)
        {
            equalized_symbols[probe_first + symbol] = reference_symbol(to_offset(probe_first + symbol));
        }

        // --- carry the carrier + CIR to the next frame (mirrors the supervised path) ---
        const auto anchor_symbol_b = as_real(probe_first) + 0.5F * as_real(known - 1U);
        const auto interpolation_span = anchor_symbol_b - mCirState.anchor_symbol;
        const auto theta_end = theta + frequency * as_real(unknown + known);
        IQSample rotation{};

        for (std::size_t index = 0U; index < support; ++index)
        {
            rotation += candidate_channel[index] * std::conj(mCirState.channel[index]);
        }

        if (std::norm(rotation) > 0.0F && interpolation_span > 0.0F)
        {
            const auto rotation_angle = std::arg(rotation);
            auto frequency_step = 0.25F * rotation_angle / interpolation_span;
            frequency_step = std::clamp(frequency_step, -5.0e-3F, 5.0e-3F);
            const auto maximum = mCarrierTracker.maximum_frequency_radians_per_symbol();
            frequency = std::clamp(frequency + frequency_step, -maximum, maximum);
        }

        mCirState.channel = candidate_channel;
        mCirState.anchor_symbol = anchor_symbol_b;
        mCarrierTracker.reset(theta_end, frequency);
        theta = theta_end;
    }

    if (mlse_debug_enabled())
    {
        // What decode_body_block actually sees: hard-demap the emitted equalized symbols vs the
        // true transmitted tribits. If this is ~0 but the payload is garbage, the fault is
        // downstream (decode/descramble/block structure), not the detector.
        std::size_t demap_err = 0U;

        for (std::size_t k = 0U; k < plan.transmitted_symbols; ++k)
        {
            if (psk8_hard_demapper(equalized_symbols[k]) != reference_tribits[k])
            {
                ++demap_err;
            }
        }

        // NOLINTNEXTLINE(cppcoreguidelines-pro-type-vararg,modernize-use-std-print): as above.
        std::fprintf(stderr, "[mlse] POST: hard-demap(equalized) vs transmitted mismatches = %zu / %zu\n", demap_err, plan.transmitted_symbols);
    }

    mCirState.anchor_symbol -= as_real(plan.transmitted_symbols);
    mLastBlockProbeError = block_fit_rows > 0.0F ? block_fit_residual / block_fit_rows : mLastBlockProbeError;
    note_block_tail_history(plan, reference_tribits);
    return Status::success();
}

// Whole-burst bookkeeping shared by every 4800 block path: the block's last
// frame ends in known probe symbols, which are the known history the in-walk
// sequence detector starts the next block on. Pure copies, no arithmetic.
void BodyAdaptiveReceiver::note_block_tail_history(const BodyBlockPlan& plan, BitSpan reference_tribits) noexcept
{
    const std::size_t known = plan.known_symbols_per_probe;

    if (known == 0U || reference_tribits.size() < known)
    {
        return;
    }

    mSequenceHistoryLength = std::min<std::size_t>(known, mSequenceHistory.size());
    const auto first = reference_tribits.size() - mSequenceHistoryLength;

    for (std::size_t index = 0U; index < mSequenceHistoryLength; ++index)
    {
        mSequenceHistory[index] = reference_tribits[first + index];
    }
}
#endif // M110_BODY_RECEIVER_CIR_ENGINE

} // namespace modem::m110a
