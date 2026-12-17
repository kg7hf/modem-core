// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

/*
================================================================================
M110A serial-tone receiver notes
File: turbo_equalizer.hpp
================================================================================

50,000 foot view
----------------
This file declares the public interface for the turbo equalizer used by the
body receiver.  In human terms, this object is the "try again with better
hints" part of the receiver.

A normal receiver usually does this once:

    noisy radio samples -> equalizer -> demapper -> FEC decoder -> bits

The problem is that HF fading and multipath smear one transmitted symbol into
its neighbours.  The equalizer has to guess what each symbol was before the FEC
decoder has told it which guesses make sense.  A turbo equalizer closes that
loop:

    1. equalize the waveform and produce soft bit evidence,
    2. decode with the FEC decoder,
    3. feed the decoder's soft opinions back into the equalizer,
    4. cancel symbols that are now believed to be known,
    5. equalize again,
    6. repeat until the decoded bits stop changing or the iteration limit is hit.

5th-grade version
-----------------
Imagine a teacher gave you a sentence written in pencil, but rain smeared the
letters.  First you guess the letters.  Then someone tells you, "This sentence
has to obey spelling rules."  You use that hint to clean up the smeared letters.
Then the spelling checker gets a better sentence, gives better hints, and you
clean it again.  That repeated cleanup is the turbo equalizer.

Why this file exists
--------------------
The existing BodyAdaptiveReceiver equalizes one interleaver block at a time.
That is too small for the turbo loop, because the FEC decoder works over the
whole transmission stream and the useful decoder feedback is not available
until after more than one block has been processed.  Therefore this class is a
host-driven, transmission-scope engine:

    - the normal receiver trains on the preamble and creates a seed channel,
    - the host captures/freeze the body samples,
    - this TurboEqualizer walks the entire burst for N iterations,
    - the final hard bits and final equalized symbols are returned to the host.

Important design choices
------------------------
1. Allocation-free core.
   The engine allocates no heap memory.  The host asks turbo_equalizer_layout()
   how much storage is required and supplies spans in TurboEqualizerWorkspace.

2. Soft information everywhere.
   Bits are represented internally as reliability values, not just 0 or 1.
   Positive/negative sign represents the likely bit value.  Magnitude
   represents confidence.

3. Channel anchors.
   The channel is not assumed constant.  The engine solves channel estimates
   at probe locations, stores them as TurboAnchor records, and linearly
   interpolates between anchors for each symbol.

4. Probe-aware operation.
   Known probe symbols are trusted exactly.  Unknown data symbols start as
   "unknown" on iteration 1, then become soft means/variances on later
   iterations after the decoder has produced feedback.

5. Limited scope.
   This equalizer is only for coded, probe-framed serial-tone body modes.  In
   this implementation that excludes 75 bps and 4800 bps because they do not
   fit the same probe/FEC contract.
================================================================================
*/

#include "modem/common/cir_equalizer.hpp"
#include "modem/common/status.hpp"
#include "modem/common/types.hpp"
#include "modem/common/waveform/waveform.hpp"
#include "modem/m110a/body_waveform.hpp"
#include "modem/m110a/receiver.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace modem::m110a
{

using ::modem::common::BitSpan;
using ::modem::common::cir_maximum_taps;
using ::modem::common::cir_polyphase_taps;
using ::modem::common::CirLayout;
using ::modem::common::CirPolyphaseProblem;
using ::modem::common::CirSolveScratch;
using ::modem::common::InterleaverSpec;
using ::modem::common::IQSample;
using ::modem::common::IQSampleSpan;
using ::modem::common::MutableBitSpan;
using ::modem::common::MutableIQSampleSpan;
using ::modem::common::Result;
using ::modem::common::Status;

#if M110_BODY_RECEIVER_CIR_ENGINE

// - LMMSE soft-interference-cancelling turbo equalizer
// (BodyDataEqualizer::lmmse_siso), a host-driven transmission-scope engine.
//
// Why it lives outside BodyAdaptiveReceiver::equalize_block: the receiver's
// block contract is one interleaver block in, one block of equalized symbols
// out, with the carrier tracker and channel state committed as it goes. A
// turbo loop re-equalizes EVERY block of the burst N times with a-priori
// information that only exists after the whole-transmission SISO decode
// (the transmit FEC is one continuous stream across blocks), so the loop
// cannot sit inside a per-block call without either hiding a multi-block
// buffer in the receiver or forcing a rewind protocol onto the tracker. The
// receiver therefore only trains and seeds (BodyAdaptiveReceiver::
// cir_channel_seed) and the host (m110_rx_decode) owns the loop, the
// workspace, and the block count; this is the choice the S4 handoff allows
// for exactly this contract conflict.
//
// Per block b, per frame: a polyphase weighted least-squares channel anchor
// at the probe (clean probe rows on iteration 1, the frame's data symbols
// as soft-mean rows on later iterations when re-estimation is on) with the
// previous anchor as ridge prior; the per-symbol T/2 CIR is the linear
// interpolation between the bracketing anchors; each symbol is equalized by
// an LMMSE filter solved against the soft residual covariance (every
// neighbour's a-priori variance, the centre at variance 1, band-limited
// noise, and the anchors' channel-estimation error as a white term) after
// cancelling the neighbours' soft means; the output feeds the
// a-priori-aware max-log demapper on the scrambler-derotated symbol. The
// demapper extrinsics are deinterleaved, repetition-combined and decoded by
// siso_decode_rate_half over the whole transmission (initial state 0, free
// end, mirroring the shipped continuous Viterbi); the decoder extrinsic plus
// the OTHER copies' channel information form each copy's a-priori for the
// next pass, re-interleaved per block and turned into soft symbol means and
// variances in the scrambled domain. Iterations stop early when the decoder's
// hard decisions no longer change.

// One channel anchor: the T/2 CIR (in TurboEqualizerWorkspace::anchor_channel,
// cir_maximum_taps entries per anchor) plus its symbol position (the weighted
// centroid of the rows that produced it, relative to the first body symbol of
// block 0), the noise variance it measured, and the open-loop carrier ramp of
// the frame it closes (phase at that frame's first symbol, radians per
// symbol, and the nudged frequency handed to the next frame). Anchor 0 is the
// preamble seed.

// -----------------------------------------------------------------------------
// TurboAnchor
// -----------------------------------------------------------------------------
// A channel checkpoint.  The equalizer does not assume the HF channel is fixed
// across the whole burst.  Instead, it solves/records channel estimates at known
// positions, then interpolates between them.  Each anchor contains the position,
// noise estimate, carrier ramp, and diagnostics for one such checkpoint.
// -----------------------------------------------------------------------------

struct TurboAnchor
{
    float position{};
    float noise_variance{};
    float noise_effective{};
    float theta_start{};
    float frequency{};
    float next_frequency{};
    // Diagnostics of the solve that produced this anchor (host trace only):
    // rows the two polyphase problems used, the ridge weight, the solved
    // channel power, and whether the anchor held the previous estimate.
    float lambda{};
    float channel_power{};
    std::size_t rows{};
    bool held{};
    // Decision-free probe-residual accumulators for optional per-frame noise
    // tracking (TurboEqualizerOptions::probe_noise_tracking). During one
    // iteration's equalize pass over this frame's known probes they sum the
    // post-equalization residual energy |z - gain * d_probe|^2 and the model's
    // predicted residual sum(gain * (1 - gain)); the next iteration's
    // solve_anchor consumes their ratio to correct the held seed-noise scalar
    // where a fade has made it too small. Zero when the feature is off.
    float probe_residual{};
    float probe_model{};
};

// Sizes the host must provide for a burst of `blocks` interleaver blocks.

// Reports how much storage is required for a planned turbo-equalizer run.  This
// is separate from the workspace so the caller can allocate once and then pass
// spans into configure().

struct TurboEqualizerLayout
{
    std::size_t blocks{};
    std::size_t frames_per_block{};
    std::size_t symbols_total{};
    std::size_t coded_total{};
    std::size_t information_total{};
    std::size_t anchors_total{};
    std::size_t alpha_floats{};
};

[[nodiscard]] Result<TurboEqualizerLayout> turbo_equalizer_layout(const BodyBlockPlan& plan, std::size_t blocks) noexcept;

// Caller-supplied storage (the engine allocates nothing). Sizes are minimums
// from turbo_equalizer_layout; larger spans are fine.

// Caller-owned memory used by the engine.  These spans are intentionally grouped
// by role: bit priors/extrinsics, decoder scratch, symbol estimates, and channel
// anchors.  The core modem code avoids heap allocation, so all large buffers
// arrive here from the host.

struct TurboEqualizerWorkspace
{
    // Per coded bit in CHANNEL (interleaved, symbol-major, MSB-first) order,
    // coded_total each: the a-priori fed to the demapper and its extrinsic.
    std::span<float> apriori_bits{};
    std::span<float> demapper_extrinsic{};
    // Demapper extrinsic in encoder (deinterleaved) order, coded_total.
    std::span<float> coded_extrinsic{};
    // One block of a-priori in encoder order before re-interleaving, and the
    // interleaver matrix scratch: plan.coded_bits each.
    std::span<float> coded_apriori{};
    std::span<float> interleaver_scratch{};
    // Repetition-combined decoder input and the decoder's extrinsic on the
    // coded bits: 2 * information_total each.
    std::span<float> decoder_channel{};
    std::span<float> decoder_extrinsic{};
    // siso_decode_rate_half forward metrics: alpha_floats.
    std::span<float> alpha_scratch{};
    // Previous iteration's hard decisions (early-exit test): information_total.
    std::span<std::uint8_t> previous_decoded{};
    // One block of scrambler tribits: plan.transmitted_symbols.
    std::span<std::uint8_t> scramble{};
    // Soft symbol mean and variance in the scrambled domain for every
    // transmitted symbol (probes carry their known value at variance 0):
    // symbols_total each.
    std::span<IQSample> symbol_mean{};
    std::span<float> symbol_variance{};
    // Channel anchors: anchors_total * cir_maximum_taps taps and anchors_total
    // anchor records.
    std::span<IQSample> anchor_channel{};
    std::span<TurboAnchor> anchors{};
};

// What the host sees after every iteration's decode (diagnostics only).

// Diagnostic snapshot emitted after each turbo iteration when an observer is
// installed.  This is not required for payload decoding, but it is essential for
// proving whether the loop is converging, tracking anchor behaviour, and finding
// fading cases where the channel is not recoverable.

struct TurboIterationReport
{
    std::size_t iteration{};
    std::size_t blocks{};
    // Hard information bits that changed versus the previous iteration (all
    // of them on iteration 1).
    std::size_t changed_bits{};
    // Mean a-priori variance of the data symbols this iteration cancelled
    // with (1 on iteration 1) and the mean LMMSE symbol gain it achieved.
    float mean_apriori_variance{};
    float mean_symbol_gain{};
    // Fraction of coded bits on which the decoder's extrinsic agrees in
    // sign with the channel observation (the seed-frequency arbitration's
    // score; about 0.5 for a decode of noise).
    float decoder_agreement{};
    IQSampleSpan equalized{};
    BitSpan decoded{};
    // The anchors this iteration ran with (1 + blocks * frames_per_block) and
    // their T/2 channels (cir_maximum_taps per anchor, support taps live).
    std::span<const TurboAnchor> anchors{};
    std::span<const IQSample> anchor_channel{};
    std::size_t anchor_taps{};
    std::size_t support{};
    std::size_t frames_per_block{};
};

// Receives each iteration's report (host trace only). A typed interface rather
// than a function pointer plus void* context, so the host's trace object is
// never recovered by a cast: this API never crosses the C ABI, and void*
// belongs only there (modem/api).
class TurboIterationObserver
{
public:
    virtual void on_iteration(const TurboIterationReport& report) noexcept = 0;

protected:
    TurboIterationObserver() = default;
    TurboIterationObserver(const TurboIterationObserver&) = default;
    TurboIterationObserver& operator=(const TurboIterationObserver&) = default;
    TurboIterationObserver(TurboIterationObserver&&) = default;
    TurboIterationObserver& operator=(TurboIterationObserver&&) = default;
    ~TurboIterationObserver() = default;
};

// Where the seed anchor's carrier ramp starts. The engine's
// anchor-to-anchor frequency nudge aliases beyond +-25/30 Hz (48/40-symbol
// frames), so the start must be within that of the truth, and neither
// source is reliable alone: measured on the governed seeds, the tracker's
// seed-epoch frequency sat 31-36 Hz off in a joint fade at the preamble tail
// (300L 60323/62847/63915, 150L 61045) while the preamble-wide training
// frequency was within 9 Hz, and on 300L 60222 / 150L 61063 the training
// frequency was 41 / -59 Hz off (a fading-biased race winner) while the
// tracker was right. `arbitrate` (default) runs the no-prior pass over the
// first block from each source and keeps the one whose decoder agrees best
// with its own channel observations; the others are single-source starts.

// Selects the source of the initial carrier-frequency estimate.  Deep fades can
// fool either the live tracker or the broader acquisition estimate, so the
// default can arbitrate by trying both on the first block.

enum class TurboSeedFrequency : std::uint8_t
{
    arbitrate,
    tracker,
    acquisition,
};

// Which probe rows the no-prior (iteration-1) anchors solve from. `clean`:
// only the probe rows whose regressors are all known symbols (the S4 rule).
// `weighted`: every probe row with the soft-row weight the later iterations
// use - unknown data regressors enter as zero-mean unit-variance terms
// weighted by the previous anchor's taps at those lags. `automatic`
// (default): weighted only where the clean rows are starved - fewer than
// turbo_clean_rows_minimum per polyphase, which on the long (5 ms) geometry
// is exactly the 16-symbol probe of 1200/2400 bps (one clean row for
// sixteen taps, so the anchors cannot follow a fade: measured on the
// 2400 bps 5 ms/1 Hz 30 dB row the no-prior pass decoded at chance,
// agreement 0.51, and lost 139 and 55 bits on two bursts; weighted rows
// decode both exactly at agreement 0.93 / 0.90). The 20-symbol probes and
// the 2 ms geometry keep 5-7 clean rows and the clean rule, whose governed
// evidence stands; on the -2 dB static unit fixture the weighted rows
// converge worse, so they are not applied where they are not needed.

// Selects which rows are allowed into the first anchor solves.  "Clean" rows are
// safest but may be too few under long multipath geometry; "weighted" rows use
// uncertain data rows with low confidence rather than dropping them entirely.

enum class TurboProbeRows : std::uint8_t
{
    automatic,
    clean,
    weighted,
};

inline constexpr std::size_t turbo_clean_rows_minimum = 3U;

// Runtime knobs for the turbo loop.  These are intentionally explicit because
// most options reflect real field failures found during governed campaigns:
// seed-frequency arbitration, seed-noise holding, clean vs weighted rows,
// channel re-estimation, observer hooks, and maximum iterations.

struct TurboEqualizerOptions
{
    // Maximum turbo passes; the loop early-exits when the SISO decoder's hard
    // decisions stop changing between iterations. Default 4. CLI:
    // --turbo-iterations N (rx_decode and app_decode).
    std::size_t iterations{4U};
    // Carrier-frequency seed source for the body ramp (see TurboSeedFrequency
    // above): arbitrate scores the tracker and acquisition hypotheses by
    // decoder agreement over the first block and picks the winner;
    // tracker/acquisition force one source. Default arbitrate. CLI:
    // --turbo-seed-frequency arbitrate|tracker|acquisition (rx_decode and
    // app_decode).
    TurboSeedFrequency seed_frequency{TurboSeedFrequency::arbitrate};
    // Iteration-1 anchors solve the channel from the probe's clean rows only
    // (five per polyphase against sixteen taps on the long geometry), so
    // their least-squares residual is a fit artefact, not a noise
    // measurement: left to update the running noise estimate it collapses
    // to a few percent of the seed's value within a handful of frames
    // (measured 0.002-0.005 against a seed of 0.055 at 7 dB), the LMMSE
    // degenerates toward zero-forcing on the two-path nulls and every LLR
    // is overconfident. Default: true (hold the seed's noise through iteration 1
    // and let the data-row anchors of later iterations measure it). false:
    // the pre-S5 per-anchor update. CLI: --turbo-noise held|fitted, where held
    // == true (rx_decode and app_decode).
    bool hold_seed_noise_iteration_one{true};
    // Iteration-1 anchor rows (see TurboProbeRows). Default automatic. CLI:
    // --turbo-rows auto|clean|weighted (rx_decode and app_decode).
    TurboProbeRows probe_rows{TurboProbeRows::automatic};
    // Re-solve the anchors on iterations >= 2 with the frame's data symbols
    // as soft-mean rows (decision-directed channel estimation); off keeps the
    // iteration-1 (probe-only) anchors. Default true. CLI: --turbo-reestimate
    // on|off (rx_decode and app_decode).
    bool reestimate{true};
    // Probe-residual per-frame noise tracking (iterations >= 2, needs
    // reestimate). Each frame's known probes are already equalized for the CIR
    // walk; their post-equalization residual |z - gain * d|^2 measures the true
    // local SINR, whereas the held seed noise_variance is a single burst-global
    // scalar from the preamble. Where a fade drives the local SINR below the
    // preamble average the held scalar leaves the demapper LLRs over-confident
    // and the SISO can plateau on a self-consistent wrong codeword. When set,
    // solve_anchor raises (never lowers) the per-frame noise scalar toward the
    // measured residual, softening those LLRs so the decoder can overturn them.
    // Raise-only and damped, so it cannot drive the zero-forcing collapse the
    // seed-noise hold guards against. Default off: the golden turbo vectors and
    // every shipped decode path are byte-for-byte unchanged until a caller opts
    // in. Uses the probe_residual/probe_model accumulators on each TurboAnchor.
    // NEW campaign lever (opt-in): the receiver-improvement campaign found it
    // has no measured authority at the SNR brinks (the probe residual is
    // in-sample, so kappa stays near 1); defaults are unchanged.
    // CLI:
    // --turbo-probe-noise on|off (rx_decode).
    bool probe_noise_tracking{false};
    // Damping factor on the SISO decoder's extrinsic before it is fed back to
    // the equalizer as a-priori (prepare_apriori). The max-log SISO produces
    // systematically over-magnitude extrinsics; fed back undamped they can
    // drive the equalizer+decoder into a self-consistent wrong codeword (the
    // measured 600L low-SNR brink converges to agreement 0.94, not 1.0). A
    // factor below 1 scales that feedback down so the loop can overturn a wrong
    // decision; only the decoder extrinsic is damped, never the channel
    // evidence or the other repetition copies. 1.0 is the shipped behaviour and
    // leaves every golden vector byte-for-byte unchanged; the literature range
    // is about 0.6-0.8. Values <= 0 or > 1 are clamped to (0, 1]. NEW campaign
    // lever (opt-in): the receiver-improvement campaign found it marginal
    // (~5% error-count change at best, never boundary-moving); defaults are
    // unchanged. CLI:
    // --turbo-extrinsic-damping F (rx_decode).
    float extrinsic_damping{1.0F};
    // Run the whole-transmission SISO decoder as exact log-MAP (max*) instead
    // of max-log (siso_decode_rate_half's use_log_map). NEW campaign lever
    // (opt-in). Campaign finding: mode-dependent and never boundary-moving --
    // it helps the repetition modes (300/150) and fast fades but hurts the
    // non-repetition slow-fade modes (600/1200), whose demapper LLRs are
    // already over-confident so the max* correction only amplifies the
    // miscalibration. Default false: the shipped max-log behaviour, every
    // golden vector byte-for-byte unchanged.
    // CLI: --turbo-log-map
    // on|off (rx_decode).
    bool log_map{false};
    // Genie channel-estimation experiment (G-DA-CE).
    // When set, solve_anchor
    // builds its least-squares CIR rows from the TRUE transmitted symbols
    // (genie_reference: one scrambled body tribit per body symbol, absolute
    // body-symbol index) at zero variance, instead of the decoder's soft
    // data-symbol decisions; perfect data-aided channel estimation through the
    // SAME LS machinery, taps, interpolation and noise model. It changes ONLY the
    // observations supplied to channel estimation; equalize_symbol's soft
    // cancellation and the SISO decoder still run on the real beliefs, so it is a
    // strictly estimation-only genie (not physical-truth H, not genie detection)
    // that isolates channel-estimation headroom within the receiver's own model.
    // Probes already carry their exact value, so the substitution is a no-op for
    // them and exact for data symbols. Default off / empty span: every shipped
    // decode and golden vector is byte-for-byte unchanged. genie_reference must
    // cover block_count * transmitted_symbols body tribits when enabled. CLI:
    // --genie-da-ce (rx_decode).
    bool genie_data_aided_ce{false};
    std::span<const std::uint8_t> genie_reference{};
    // G-reject-wrong: a variance-localizing genie that keeps the receiver's
    // OWN soft symbols but, using genie_reference only as an oracle, DROPS the
    // decision-directed CE row for any data symbol whose current MAP decision is wrong.
    // It never substitutes the correct symbol (that is genie_data_aided_ce). Measures how
    // much of the CE gap is wrong-but-confident decision contamination. Needs
    // genie_reference; default off = shipped decode/goldens byte-exact. CLI --genie-reject-wrong.
    bool genie_reject_wrong{false};
    // G-support: dominant/truncated-CIR genie. An oracle supplies only which
    // T/2 tap POSITIONS are physically active (genie_support_mask, 1 per active tap over
    // cir_maximum_taps); NOT the coefficients. solve_anchor then estimates only those taps
    // (non-support prior + regressor columns zeroed), cutting the estimated degrees of freedom
    // to reduce CE variance (variance-through-dimensionality, orthogonal to CE-R3c's
    // variance-through-time). Measures the dimensionality prize before a realizable
    // persistent-support detector is built. Needs the mask; default off. CLI --genie-support.
    bool genie_support{false};
    std::span<const std::uint8_t> genie_support_mask{};
    // Physical-channel projection genie (G-phys / G-phys-T2).
    // When genie_phys_inject is
    // set with a non-empty genie_phys_channel, solve_anchor estimates the anchor
    // noise model from the REAL (noisy) observations as usual, then OVERWRITES the
    // output CIR taps with genie_phys_channel for that anchor; anchor 0's seed taps
    // are likewise overwritten in run(). The span is anchors_total * cir_maximum_taps
    // IQ samples, T/2-spaced, tap index q + precursor; the same layout as
    // workspace.anchor_channel. The taps come from a prior G-DA-CE run on the
    // NOISE-FREE waveform (P1a): the projection of the physical channel into the
    // receiver's own T/2 basis, with estimation noise removed. The detector is fed
    // this channel while its noise estimate and equalize_symbol's soft cancellation
    // stay data-driven, so G-phys - G-DA-CE isolates the finite-SNR estimation-noise
    // cost within the T/2 model (it is NOT a richer representation; see the doc's
    // corrected interpretation). Default off / empty span: byte-for-byte unchanged.
    // CLI: --genie-phys <file> (rx_decode, app_decode).
    bool genie_phys_inject{false};
    std::span<const IQSample> genie_phys_channel{};
    // G-phys carrier-frame re-referencing. A T/2 CIR is expressed relative to its
    // run's per-anchor derotation phase, and the dump run (that produced
    // genie_phys_channel) and this run acquire independently; so their carrier
    // phases differ (measured ~1.25 rad constant offset). When genie_phys_theta is
    // non-empty (one theta_start per anchor, from the dump), the injected CIR for
    // anchor k is rotated by exp(j*(theta_clean_k - theta_noisy_k)) into THIS run's
    // frame, where theta_noisy_k is this run's live anchor phase. This keeps G-phys
    // channel-only: this run owns acquisition/timing/frequency; only the channel
    // SHAPE crosses, re-referenced. Empty = inject taps verbatim (self-inject
    // identity test, where the frames already match). See the carrier-frame correction.
    std::span<const float> genie_phys_theta{};
    // G-sync supplies both channel and synchronization truth. Instead of
    // re-referencing the injected CIR INTO this run's (noisy) carrier frame; which fails at
    // the brink because this run's own theta_start/frequency estimate is unreliable there --
    // genie_phys_force_frame OVERRIDES this run's per-anchor carrier frame with the reference
    // (dump) run's: theta_start <- genie_phys_theta[k], frequency <- genie_phys_frequency[k].
    // The signal is then derotated in the true frame the physical channel was measured in, the
    // re-reference collapses to verbatim (theta_clean_k - theta_start == 0), and cross-run
    // G-phys becomes valid at the cliff. Requires genie_phys_theta + genie_phys_frequency (one
    // per anchor, from the dump). Default off: byte-for-byte unchanged. CLI: --genie-sync.
    bool genie_phys_force_frame{false};
    std::span<const float> genie_phys_frequency{};
    // Errors-in-variables / EM channel estimation (CE-R2).
    // The shipped anchor solve
    // forms the LS normal matrix from the decoder's soft posterior symbol means
    // E[x_k|L] alone (E[X]^H E[X]), which attenuates taps estimated from
    // uncertain symbols. When set, solve_anchor also adds the soft-regressor
    // covariance sum_s w_s v_{s,i} (v = 1 - |mean|^2) to the normal-matrix
    // diagonal, completing the correct expected form E[X^H X] = E[X]^H E[X] + Cov
    // (the RHS E[X]^H y is already correct). This is the realizable estimator
    // that targets the G-DA-CE gap using information the decoder already produces.
    // Default off: every shipped decode and golden vector is byte-for-byte
    // unchanged. CLI: --turbo-eiv on|off (rx_decode, app_decode).
    bool eiv_channel_estimation{false};
    // Strict-EM variant of the CE-R2 experiment (CE-R2b). The default CE-R2
    // (eiv_channel_estimation alone) is a hybrid: it adds the posterior
    // covariance ON TOP of the production reliability row weight
    // noise/(noise+excess), which may penalize regressor uncertainty twice. When
    // this is also set, the anchor solve uses UNIFORM (noise-only) row weighting
    // instead, so R = sum_s E[X_s]^H E[X_s] + Cov and p = sum_s E[X_s]^H y_s is
    // the clean EM M-step for constant channel noise. Has no effect unless
    // eiv_channel_estimation is also set. Default off. CLI: --turbo-eiv-strict.
    bool eiv_uniform_weight{false};
    // Forward/backward CIR smoothing strength (CE-R3).
    // The shipped engine solves
    // each anchor CIR causally (previous-anchor ridge prior) and linearly
    // interpolates between adjacent anchors ;  it never uses FUTURE anchors to
    // reduce a given anchor's estimate variance. When > 0, after all of a block's
    // anchors are solved, a zero-phase forward-then-backward exponential smoother
    // with factor a = this value blends each anchor CIR with its temporal
    // neighbours before equalization, cutting per-anchor noise (the anchors are
    // far denser than the fade). This is the realizable lever the genie result
    // points at: variance reduction through temporal information. 0 = off (byte-
    // for-byte the shipped decode). Clamped to [0, 0.95]. CLI:
    // --turbo-cir-smoothing F (rx_decode, app_decode).
    float cir_smoothing{0.0F};
    // Adaptive (Doppler-aware) CIR smoothing sensitivity (CE-R3b). 0 = the fixed
    // zero-phase smoother above (strength cir_smoothing everywhere). > 0 makes the
    // per-neighbour blend factor self-limit on fast fades: a_eff = cir_smoothing *
    // exp(-sensitivity * ||H[k]-H[nbr]||^2 / (||H[k]||^2+||H[nbr]||^2)). When
    // consecutive anchor CIRs are similar (slow fade) it smooths at full strength;
    // when they differ (fast fade ;  the fixed smoother's failure mode) the blend
    // collapses toward the local estimate. Realizable ;  uses only the CIR
    // estimates, no true Doppler. Default 0. CLI: --turbo-cir-adaptive F.
    float cir_smoothing_adaptive{0.0F};
    // CE-R3c: make the adaptive fade-sense relative to the estimation-NOISE floor
    // instead of CIR energy. CE-R3b (energy-relative) throttles smoothing wherever
    // the anchor-to-anchor CIR change is large ;  but at the low-SNR conformance
    // brink that change is dominated by estimation noise, not fade, so it wrongly
    // shuts smoothing off exactly where it helps. When set (needs
    // cir_smoothing_adaptive > 0), the change is compared to the expected noise
    // floor d2_noise ≈ support·(noise_effective[k]/rows[k] + .../[nbr]): rel =
    // max(0, d2 − d2_noise)/d2_noise, so a change at the noise floor (slow fade,
    // noisy estimate) still smooths fully, while a change well above it (real fast
    // fade) throttles. Default off. CLI: --turbo-cir-noise-aware.
    bool cir_smoothing_noise_aware{false};
    // CE-R3c fast-fade self-cutoff ( hardening). The soft throttle
    // a_eff = a·exp(-sens·rel) still leaves residual smoothing at very fast fade, which
    // hurts beyond ~5-8 Hz Doppler (2x the M110 spec). When rel exceeds this cutoff; a
    // clear fast fade well above the estimation-noise floor, not noise; smoothing is fully
    // DISABLED for that blend (a_eff = 0). Keeps the in-spec (<=5 Hz) gain, removes the
    // beyond-spec penalty. Needs noise-aware adaptive smoothing (sens > 0). 0 = off (no
    // cutoff, current behaviour byte-exact). CLI: --turbo-cir-cutoff.
    float cir_smoothing_cutoff{0.0F};
    // CE-R5 ( realizable form of G-reject-wrong): robust/outlier-gated CIR
    // least-squares. A confident-but-wrong data symbol makes its decision-directed row
    // disagree with the prior-anchor CIR far beyond the noise; when cir_robust > 0 each
    // frame data row (iteration >= 2) is Huber-capped by its residual against the prior
    // CIR prediction; weight *= min(1, cir_robust * (noise_var + excess) / resid); so
    // gross outliers cannot bias the fit while confident-correct rows (resid ~ noise) pass
    // untouched. cir_robust is the K threshold (residual power / expected power); typical
    // 4-9. Truth-free (no genie). Default 0 = off = shipped decode/goldens byte-exact.
    // CLI: --turbo-cir-robust <K>.
    float cir_robust{0.0F};
    // Erasure mask: the fade erasure bound's measurement lever (terminal
    // fade case, the 144212Z clip; core PR feat/fade-erasure-harness). One
    // byte per body symbol, absolute body-symbol index from the first body symbol
    // of block 0 (genie_reference's layout), any non-zero value = erased: the
    // demapper extrinsic of that data symbol is set to zero on every iteration, so
    // the SISO decoder sees no channel evidence for its coded bits while the
    // equalizer, the anchors and the soft cancellation run as they do. Symbols past
    // the span's end are not erased; probe symbols carry no bits and are never
    // touched. Default empty: every shipped decode and golden vector is byte for
    // byte unchanged. A measurement seam, not a behaviour flag (it is outside the
    // rule that no switch re-enables a bug): the harness in
    // tests/m110a/turbo_erasure_sweep.cpp and the ws tool's --erasure set it, and
    // no receiver path does.
    std::span<const std::uint8_t> erasure_mask{};
    // Per-iteration diagnostic observer, not owned (host trace only; see
    // TurboIterationReport). Default null = none; there is no CLI flag; a
    // host installs one directly (e.g. rx_decode --diag-turbo).
    TurboIterationObserver* observer{nullptr};
};

// The decoder's agreement with the channel over a range of a decode's information
// bits: of the rate-1/2 coded bits 2 * first_bit to 2 * last_bit (encoder order), how
// many the final SISO pass's extrinsic agrees with in sign, and how many were counted
// (a bit where either figure is exactly zero is skipped). Counts, so the windows of a
// burst can pool them over the blocks each delivers:
// a window's guard blocks have free ends and read lower, and must not weigh in.
struct AgreementCount
{
    std::size_t agreeing{};
    std::size_t counted{};

    void add(const AgreementCount& other) noexcept
    {
        agreeing += other.agreeing;
        counted += other.counted;
    }

    // The fraction, as TurboEqualizer reports it in TurboIterationReport::decoder_agreement;
    // 0 when nothing was counted.
    [[nodiscard]] float ratio() const noexcept;
};

// Counts over [first_bit, last_bit) of the information bits, clipped to what both spans
// hold. decoder_channel and decoder_extrinsic are a TurboEqualizerWorkspace's after a run.
[[nodiscard]] AgreementCount count_decoder_agreement(std::span<const float> decoder_channel, std::span<const float> decoder_extrinsic, std::size_t first_bit, std::size_t last_bit) noexcept;

// Final summary of one run(): how many iterations ran, whether it converged,
// and which seed-frequency source was selected.

struct TurboEqualizerResult
{
    std::size_t iterations_run{};
    std::size_t changed_bits{};
    bool early_exit{};
    // The seed-frequency source the loop ran from (the arbitration's pick
    // or the single source requested) and its first-block agreement score.
    TurboSeedFrequency seed_frequency_used{TurboSeedFrequency::tracker};
    float seed_arbitration_score{};
    float seed_arbitration_other{};
};

// The main transmission-scope turbo equalizer.  Configure once for the burst
// shape and workspace, then run over a requested number of body blocks.

// -----------------------------------------------------------------------------
// Worked example pointer
// -----------------------------------------------------------------------------
// The full step-by-step "long division" walkthrough lives in the implementation
// comments in turbo_equalizer.cpp and in the standalone explainer.  At this
// interface level, the core flow is:
//   configure(seed, geometry, plan, workspace)
//   run(half_symbols, first_body_symbol, preamble_tail, block_count, options)
//   receive decoded hard bits, equalized symbols, and TurboEqualizerResult
// -----------------------------------------------------------------------------

class TurboEqualizer
{
public:
    // seed: the trained receiver's cir_channel_seed() (must be seeded);
    // feedforward_taps/cursor: the receiver's equalizer geometry, which sets
    // the LMMSE window and the CIR support (make_cir_layout); blocks: the
    // most blocks run() will be asked for (workspace sizing). Coded body
    // rates only (150-2400); 75 bps has no probes and 4800 no FEC.
    [[nodiscard]] Status configure(const BodyAdaptiveReceiver::CirChannelSeed& seed, std::size_t feedforward_taps, std::size_t cursor, const BodyBlockPlan& plan, std::size_t blocks,
                                   const TurboEqualizerWorkspace& workspace) noexcept;

    // Runs the turbo loop over the first block_count blocks of the body that
    // starts at symbol first_body_symbol of the T/2 stream half_symbols
    // (cursor sample of body symbol k at index 2 * (first_body_symbol + k) + 1;
    // the window reaches into the preamble tail and past the last block, and
    // positions outside the span read as zero). preamble_tail_tribits are the
    // transmitted tribits immediately before the body, newest last, so the
    // symbols the first window reaches back into are cancelled as known
    // (may be empty). decoded receives block_count * information_bits hard
    // bits from the final SISO pass; equalized receives block_count *
    // transmitted_symbols CSI-scaled outputs (z * gain / variance, scrambled
    // domain) of the final iteration so decode_body_block and the host's
    // reference diagnostics keep working on them.
    //
    // Iteration-1 memoization: the no-prior pass over a block depends only
    // on the stream and the seed, so consecutive calls with a growing
    // block_count and unchanged inputs reuse the blocks already equalized
    // (the host's EOM search grows the burst one block at a time). Any pass
    // with iterations >= 2 consumes the memo; the caller must pass the same
    // stream, offsets and equalized span while relying on it.
    [[nodiscard]] Status run(IQSampleSpan half_symbols, std::size_t first_body_symbol, BitSpan preamble_tail_tribits, std::size_t block_count, const TurboEqualizerOptions& options,
                             MutableBitSpan decoded, MutableIQSampleSpan equalized, TurboEqualizerResult& result) noexcept;

    [[nodiscard]] bool is_configured() const noexcept { return mConfigured; }

    [[nodiscard]] const TurboEqualizerLayout& layout() const noexcept { return mLayout; }

    [[nodiscard]] const CirLayout& cir_layout() const noexcept { return mCirLayout; }

    // After run(): the final pass's agreement over every block it ran, the counts behind
    // the decoder_agreement its observer reports.
    [[nodiscard]] AgreementCount decoder_agreement_count() const noexcept;

private:
    struct StreamSymbol
    {
        IQSample mean{};
        float variance{1.0F};
    };

    [[nodiscard]] StreamSymbol stream_symbol(std::ptrdiff_t symbol) const noexcept;
    [[nodiscard]] StreamSymbol body_stream_symbol(std::size_t symbol) const noexcept;
    void fill_scramble() noexcept;
    void compute_soft_symbols(bool use_priors) noexcept;
    void solve_anchor(std::size_t block, std::size_t frame, std::size_t iteration, float theta_start, float frequency, bool hold_noise, bool weighted_rows) noexcept;
    [[nodiscard]] Status equalize_symbol(std::size_t block, std::size_t frame, std::size_t block_symbol, const TurboAnchor& previous, const TurboAnchor& current,
                                         MutableIQSampleSpan equalized) noexcept;
    [[nodiscard]] Status walk_block(std::size_t block, std::size_t iteration, bool reestimate, bool hold_noise, bool weighted_rows, MutableIQSampleSpan equalized) noexcept;
    [[nodiscard]] Status decode_iteration(MutableBitSpan decoded) noexcept;
    [[nodiscard]] float decoder_agreement() const noexcept;
    [[nodiscard]] bool weighted_rows_selected(TurboProbeRows rows) const noexcept;
    [[nodiscard]] Status arbitrate_seed_frequency(const TurboEqualizerOptions& options, MutableBitSpan decoded, MutableIQSampleSpan equalized, TurboEqualizerResult& result) noexcept;
    [[nodiscard]] Status prepare_apriori() noexcept;

    BodyBlockPlan mPlan{};
    TurboEqualizerLayout mLayout{};
    TurboEqualizerWorkspace mWorkspace{};
    InterleaverSpec mInterleaver{};
    CirLayout mCirLayout{};
    std::size_t mFeedforwardTaps{};
    std::size_t mCursor{};
    std::ptrdiff_t mLagMinimum{};
    std::ptrdiff_t mLagMaximum{};
    // Inputs frozen for the duration of one run().
    IQSampleSpan mHalfSymbols{};
    std::size_t mFirstBodySymbol{};
    BitSpan mPreambleTail{};
    std::size_t mBlockCount{};
    std::size_t mCachedBlocks{};
    float mSeedTrackerFrequency{};
    float mSeedAcquisitionFrequency{};
    TurboSeedFrequency mSeedFrequencyUsed{TurboSeedFrequency::tracker};
    float mSeedArbitrationScore{};
    float mSeedArbitrationOther{};
    // Per-iteration accumulators for the report.
    float mGainSum{};
    std::size_t mGainCount{};
    // Per-run copy of TurboEqualizerOptions::probe_noise_tracking, read by
    // solve_anchor and equalize_symbol without widening their signatures.
    bool mProbeNoiseTracking{};
    // Per-run copy of TurboEqualizerOptions::extrinsic_damping (clamped to
    // (0, 1]), applied in prepare_apriori.
    float mExtrinsicDamping{1.0F};
    // Per-run copy of TurboEqualizerOptions::log_map, passed to
    // siso_decode_rate_half in decode_iteration.
    bool mLogMap{};
    // Per-run copies of TurboEqualizerOptions::genie_data_aided_ce /
    // genie_reference, read by solve_anchor to inject the true transmitted
    // symbols into the CIR least-squares rows (G-DA-CE experiment). false / empty
    // = shipped behaviour.
    bool mGenieDataAidedCe{};
    std::span<const std::uint8_t> mGenieReference{};
    // G-reject-wrong: drop decision-directed CE rows whose data symbol's MAP decision
    // disagrees with mGenieReference (oracle-gated reject, no substitution).
    bool mGenieRejectWrong{};
    // G-support (CE-14): restrict CIR estimation to the oracle-supplied active-tap mask.
    bool mGenieSupport{};
    std::span<const std::uint8_t> mGenieSupportMask{};
    // Per-run copies of TurboEqualizerOptions::genie_phys_inject / genie_phys_channel
    // (G-phys). When set, solve_anchor overwrites each anchor's output CIR taps with
    // the injected projection; false / empty = shipped behaviour.
    bool mGeniePhysInject{};
    std::span<const IQSample> mGeniePhysChannel{};
    // Per-run copy of TurboEqualizerOptions::genie_phys_theta (dump-run per-anchor
    // theta_start). Non-empty enables carrier-frame re-referencing of the injected
    // CIR; empty injects verbatim.
    std::span<const float> mGeniePhysTheta{};
    // Per-run copies of TurboEqualizerOptions::genie_phys_force_frame / genie_phys_frequency
    // (G-sync). When force-frame is set, solve_anchor overrides theta_start/frequency with the
    // dump run's values so the signal is derotated in the reference frame (reref then verbatim).
    bool mGeniePhysForceFrame{};
    std::span<const float> mGeniePhysFrequency{};
    // Per-run copy of TurboEqualizerOptions::eiv_channel_estimation, read by
    // solve_anchor to add the soft-regressor covariance to the CIR normal matrix.
    bool mEivChannelEstimation{};
    // Per-run copy of TurboEqualizerOptions::eiv_uniform_weight (CE-R2b strict EM).
    bool mEivUniformWeight{};
    // Per-run copy of TurboEqualizerOptions::cir_smoothing (CE-R3), clamped [0,0.95].
    float mCirSmoothing{};
    // Per-run copy of TurboEqualizerOptions::cir_smoothing_adaptive (CE-R3b).
    float mCirSmoothingAdaptive{};
    // Per-run copy of TurboEqualizerOptions::cir_smoothing_noise_aware (CE-R3c).
    bool mCirSmoothingNoiseAware{};
    // Per-run copy of TurboEqualizerOptions::cir_smoothing_cutoff (CE-R3c cutoff); 0 = off.
    float mCirSmoothingCutoff{};
    // Per-run copy of TurboEqualizerOptions::cir_robust (CE-R5); <= 0 = off.
    float mCirRobust{};
    // Per-run copy of TurboEqualizerOptions::erasure_mask, read by equalize_symbol;
    // empty = shipped behaviour.
    std::span<const std::uint8_t> mErasureMask{};
    bool mConfigured{};
    // Solver scratch, owned here so the host does not size it.
    CirPolyphaseProblem mEvenProblem{};
    CirPolyphaseProblem mOddProblem{};
    CirSolveScratch mSolveScratch{};
    std::array<IQSample, cir_polyphase_taps> mEvenTaps{};
    std::array<IQSample, cir_polyphase_taps> mOddTaps{};
    std::array<IQSample, cir_polyphase_taps> mEvenPrior{};
    std::array<IQSample, cir_polyphase_taps> mOddPrior{};
    std::array<IQSample, cir_maximum_taps> mChannel{};
    std::array<IQSample, cir_maximum_taps> mWindow{};
    std::array<IQSample, cir_maximum_taps> mResidual{};
    std::array<IQSample, cir_maximum_taps> mCursorColumn{};
    std::array<float, cir_maximum_taps> mDiagonal{};
};

#endif // M110_BODY_RECEIVER_CIR_ENGINE

} // namespace modem::m110a
