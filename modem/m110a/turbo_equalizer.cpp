// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

/*
================================================================================
M110A serial-tone receiver notes
File: turbo_equalizer.cpp
================================================================================

50,000 foot view
----------------
This file implements the LMMSE soft-interference-cancelling turbo equalizer.
Its job is to take the noisy, faded, multipath-corrupted T/2 sample stream for
an entire body burst and repeatedly improve the bit estimates by looping:

    soft equalizer -> soft demapper -> deinterleaver/repetition combiner ->
    SISO FEC decoder -> reinterleaved a-priori feedback -> soft equalizer again

The key idea is that the equalizer should not treat neighbouring data symbols
as random noise forever.  After the decoder has seen the code constraints, it
can say, "I now think this neighbouring symbol is probably this value."  The
next equalizer iteration can subtract that probable neighbour from the received
waveform before solving the current symbol.  That is soft interference
cancellation.

5th-grade version
-----------------
Suppose ten children shout numbers at the same time in a hallway, and the echo
makes the voices overlap.  At first you can only guess each number.  Later, you
learn the numbers must obey a secret pattern.  That helps you guess some voices
better.  Once you know some voices better, you subtract them from the echo and
listen again for the remaining voices.  Repeat this a few times and the answer
may become clear.

What the important words mean
-----------------------------
- LMMSE equalizer: a math filter that makes the "least bad" symbol estimate
  when there is noise and neighbouring-symbol interference.
- SISO decoder: soft-input/soft-output FEC decoder.  It consumes soft evidence
  and returns soft evidence instead of only hard bits.
- A-priori information: what the equalizer is told before looking again.
- Extrinsic information: new information produced by one stage that excludes
  the information that stage was already given.
- Anchor: a channel estimate at a particular time.  Anchors are solved at
  frame/probe positions and interpolated between.
- Soft symbol mean: the average constellation point implied by bit probabilities.
- Soft symbol variance: how uncertain that mean is.  Variance near 1 means
  high uncertainty; variance near 0 means low uncertainty.

High-level pass through this file
---------------------------------
1. turbo_equalizer_layout() validates the body mode and reports storage sizes.
2. TurboEqualizer::configure() validates the seed, geometry, interleaver and
   caller-owned workspace, then builds anchor 0 from the preamble training.
3. TurboEqualizer::run() performs one or more iterations over the requested
   body blocks.
4. compute_soft_symbols() converts decoder feedback into soft expected
   constellation points for every transmitted symbol.
5. solve_anchor() estimates the channel at each frame/probe boundary.
6. equalize_symbol() performs soft cancellation and LMMSE filtering for one
   symbol, then demaps it into soft bit evidence.
7. decode_iteration() deinterleaves/repetition-combines soft bits and runs the
   SISO convolutional decoder across the whole transmission.
8. prepare_apriori() feeds decoder knowledge back to the next iteration.
9. The loop stops early when the decoded hard bits stop changing.


Worked example: one tiny burst through TurboEqualizer::run()
------------------------------------------------------------
This is an intentionally small teaching example.  The real arrays are much
larger, but the order of operations is the same.

Assume the host has already found a serial-tone body burst and gives run():

    half_symbols         = the T/2 received sample stream
    first_body_symbol    = where the body starts in that stream
    preamble_tail_tribits= known symbols immediately before the body
    block_count          = 2 body blocks
    options.iterations   = 4

Step 1: run() checks the setup.
    It verifies configure() was called, verifies block_count is in range, and
    verifies the caller's decoded/equalized output spans are large enough.

Step 2: run() selects the starting carrier frequency.
    If options.seed_frequency is arbitrate, arbitrate_seed_frequency() tries
    the acquisition-derived frequency and the tracker-derived frequency on the
    first block.  The one whose decoder_agreement() score is better wins.

Step 3: iteration 1 starts with no prior knowledge.
    apriori_bits are filled with 0.0.  In LLR terms, 0.0 means "no opinion":
    the bit is just as likely to be 0 as 1.

Step 4: compute_soft_symbols(false) creates symbol beliefs.
    Known probe symbols become exact constellation points with variance 0.
    Unknown data symbols become mean 0, variance 1, representing no information about
    this symbol yet.

Step 5: walk_block() processes each block frame by frame.
    For every frame, solve_anchor() estimates the channel around the frame's
    probe area.  Then equalize_symbol() is called for every transmitted symbol
    in that frame.

Step 6: equalize_symbol() cleans one symbol.
    It interpolates the channel between two anchors, builds the T/2 sample
    window, subtracts any known or soft-known neighbours, solves the LMMSE
    filter, and calls psk8_soft_demapper_apriori() to produce soft bit evidence.

Step 7: decode_iteration() applies the code rules.
    It deinterleaves the demapper's soft bit evidence, combines repeated coded
    pairs, and runs siso_decode_rate_half() across the whole transmission.
    The result is hard information bits plus decoder extrinsic information.

Step 8: prepare_apriori() builds better hints.
    Before iteration 2, decoder feedback is reinterleaved back into channel
    order.  Each repeated copy gets a-priori evidence from the decoder and from
    the other copies, but not from itself.  This avoids circular reasoning.

Step 9: iterations 2..4 repeat with better guesses.
    compute_soft_symbols(true) now turns a-priori LLRs into soft symbol means
    and variances.  equalize_symbol() can subtract likely neighbouring symbols
    rather than treating them as pure noise.  If the hard bits stop changing,
    run() exits early.

Step 10: final outputs are returned.
    decoded contains the final hard information bits.  equalized contains the
    final CSI-scaled equalized symbols for diagnostics and compatibility with
    existing decode/reference tooling.

================================================================================
*/

#include "modem/m110a/turbo_equalizer.hpp"

#include "modem/common/convert.hpp"
#include "modem/common/dsp/timing_recovery.hpp"
#include "modem/common/fec/siso_decoder.hpp"
#include "modem/m110a/demapper.hpp"
#include "modem/m110a/interleaver.hpp"
#include "modem/m110a/scrambler.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <limits>

#include "modem/common/status.hpp"
namespace modem::m110a
{

using ::modem::common::approx_real;
using ::modem::common::as_real;
using ::modem::common::BitSpan;
using ::modem::common::CarrierTracker;
using ::modem::common::ChannelSidebandPolicy;
using ::modem::common::cir_cholesky_solve;
using ::modem::common::cir_maximum_rows;
using ::modem::common::cir_maximum_taps;
using ::modem::common::cir_noise_inflation;
using ::modem::common::cir_polyphase_solve;
using ::modem::common::cir_polyphase_taps;
using ::modem::common::cir_preamble_seed_symbols;
using ::modem::common::cir_residual_dof;
using ::modem::common::cir_tap_index;
using ::modem::common::DataRate;
using ::modem::common::element_or;
using ::modem::common::index_in;
using ::modem::common::interleaver_for;
using ::modem::common::IQSample;
using ::modem::common::IQSampleSpan;
using ::modem::common::make_cir_layout;
using ::modem::common::MutableBitSpan;
using ::modem::common::MutableIQSampleSpan;
using ::modem::common::raised_cosine_autocorrelation_half_lag;
using ::modem::common::Result;
using ::modem::common::rmath;
using ::modem::common::siso_alpha_scratch_size;
using ::modem::common::siso_decode_rate_half;
using ::modem::common::Status;
using ::modem::common::StatusCode;
using ::modem::common::to_offset;
using ::modem::common::to_subscript;
using ::modem::common::WaveformConfig;
using ::modem::common::WaveformFamily;

#if M110_BODY_RECEIVER_CIR_ENGINE

namespace
{

// Anchor-to-anchor channel correlation assumed by the ridge prior, the
// same design constant the cir_mmse walk uses (receiver.cpp): the prior's
// weight is the ratio of the measurement noise to the channel's own
// innovation over one anchor interval plus the prior's error.
constexpr float turbo_anchor_correlation = 0.87F;
// Noise-variance clamp of a per-anchor least-squares residual, as the CIR
// family clamps it: below the floor the ridge/MMSE terms vanish and the
// solve chases estimation noise; above the ceiling the residual is an
// outage, not a noise level.
constexpr float turbo_noise_floor = 1.0e-3F;
constexpr float turbo_noise_ceiling = 2.0F;
// A solved channel below this power is a fade the rows cannot identify:
// the anchor holds the previous estimate instead of adopting noise.
constexpr float turbo_channel_power_guard = 0.05F;
// Soft rows whose neighbours are nearly unknown still carry a little
// information; the floor keeps them from being dropped outright.
constexpr float turbo_row_weight_floor = 0.02F;
// Integral-only frequency nudge from the anchor-to-anchor rotation, with
// the CIR walk's gain and per-frame step bound.
constexpr float turbo_frequency_step_gain = 0.25F;
constexpr float turbo_frequency_step_limit = 5.0e-3F;
// Diagonal loading of the LMMSE covariance: the band-limited noise model
// and the signal term share an out-of-band nullspace (see
// cir_mmse_dfe_solve), so without a floor the filter's nullspace component
// is set by estimation noise over an arbitrarily small eigenvalue. The
// anchor's channel-estimation error (noise_effective - noise_variance) is
// loaded as a WHITE term in its own right (equalize_symbol); this jitter is
// only the factorization guard.
constexpr float turbo_jitter_scale = 2.0e-2F;
constexpr std::size_t turbo_jitter_attempts = 4U;
// Effective post-cancellation noise floor: at gain 1 (noiseless, all
// neighbours known) the model variance g(1-g) collapses to zero and the
// LLR scale would diverge.
constexpr float turbo_effective_variance_floor = 1.0e-4F;
constexpr float turbo_gain_floor = 1.0e-4F;
// Probe-residual noise tracking (TurboEqualizerOptions::probe_noise_tracking).
// kappa = (sum |z - gain * d_probe|^2) / (sum gain*(1-gain)) over a frame's
// known probes measures how far the model's post-equalization residual sits
// below the measured one: kappa > 1 means the held seed noise is too small for
// this frame's local SINR. The correction is deliberately raise-only (kappa is
// floored at 1) so it can only soften over-confident LLRs, never drive the
// LMMSE toward the zero-forcing collapse the seed-noise hold guards against;
// kappa is capped so one deep-fade frame cannot saturate the scalar, and only a
// fraction (track) of the indicated rise is taken per iteration so a single
// noisy frame cannot swing it (the loop re-derives the estimate each iteration,
// so it tracks a fade in and back out rather than ratcheting).
constexpr float turbo_probe_kappa_max = 4.0F;
constexpr float turbo_probe_track = 0.5F;

// -----------------------------------------------------------------------------
// ridge_lambda
// -----------------------------------------------------------------------------
// Detailed view:
// The channel estimate for one anchor is solved with a prior that says,
// "the channel probably looks somewhat like the previous anchor."  This helper
// chooses the strength of that prior.  A larger lambda means "trust the previous
// channel more"; a smaller lambda means "let the new measured rows move the
// channel more."
//
// 5th-grade view:
// If today's weather report is noisy, do not throw away yesterday's report.
// Use yesterday as a starting guess, but still listen to today's measurements.
// This function sets the weight of the initial estimate.
// -----------------------------------------------------------------------------

[[nodiscard]] float ridge_lambda(float noise_variance, std::size_t support_taps, float prior_power, float mean_row_weight) noexcept
{
    const auto support = as_real(support_taps);
    const auto innovation = 2.0F * (1.0F - turbo_anchor_correlation) * std::max(prior_power, 0.1F);
    const auto prior_error = support * noise_variance / std::max(mean_row_weight, 1.0F);
    const auto lambda = noise_variance * support / (innovation + prior_error);
    return lambda < 1.0F ? 1.0F : lambda > 16.0F ? 16.0F : lambda;
}

// The body mapping's constellation point for a source value: the
// mapped_tribit encode_body_block uses (1 bit -> 0/4, 2 bits -> gray << 1,
// 3 bits -> gray), before the scrambler.

// -----------------------------------------------------------------------------
// mapped_symbol
// -----------------------------------------------------------------------------
// Detailed view:
// Converts an unscrumbled source value into the ideal 8-PSK constellation point
// used by the body waveform.  One-bit, two-bit and three-bit channel symbols are
// mapped slightly differently, matching the normal transmit-side body mapping.
//
// 5th-grade view:
// This turns a small number into the dot on the phase circle where the radio
// should have transmitted it.
// -----------------------------------------------------------------------------

[[nodiscard]] IQSample mapped_symbol(std::uint8_t value, std::uint8_t width) noexcept
{
    return psk8_symbol(mapped_tribit(value, width));
}

// -----------------------------------------------------------------------------
// clamp_unit
// -----------------------------------------------------------------------------
// Keeps interpolation factors or variances inside the safe range [0, 1].
// This is a small guardrail function: it prevents roundoff or unusual anchor
// positions from asking later code to use impossible percentages.
// -----------------------------------------------------------------------------

[[nodiscard]] float clamp_unit(float value) noexcept
{
    return value < 0.0F ? 0.0F : value > 1.0F ? 1.0F : value;
}

} // namespace

// -----------------------------------------------------------------------------
// turbo_equalizer_layout
// -----------------------------------------------------------------------------
// 50K view:
// Before the turbo equalizer can run, the host must calculate how much memory to
// provide.  This function checks whether the requested waveform mode fits the
// turbo-equalizer contract and returns all required buffer sizes.
//
// Detailed view:
// The turbo equalizer only supports coded serial-tone body modes that have both
// data symbols and known probe symbols.  It rejects modes whose plan would break
// the assumptions needed by the soft demapper, deinterleaver, repetition combiner
// or whole-transmission SISO decoder.
//
// 5th-grade view:
// This is the packing list.  It says, "For this trip you need this many boxes
// for soft bits, this many boxes for symbols, and this many boxes for channel
// anchors."  If the trip is the wrong kind of trip, configuration fails.
// -----------------------------------------------------------------------------

Result<TurboEqualizerLayout> turbo_equalizer_layout(const BodyBlockPlan& plan, std::size_t blocks) noexcept
{
    if (blocks == 0U || plan.mode.data_rate == DataRate::bps75 || plan.mode.data_rate == DataRate::bps4800 || plan.unknown_symbols_per_probe == 0U || plan.known_symbols_per_probe == 0U ||
        plan.coded_bits == 0U || plan.information_bits == 0U || plan.fec_pair_repetitions == 0U || plan.information_bits_per_channel_symbol == 0U || plan.information_bits_per_channel_symbol > 3U ||
        plan.data_channel_symbols % plan.unknown_symbols_per_probe != 0U || (plan.data_channel_symbols / plan.unknown_symbols_per_probe) * plan.frame_symbols() != plan.transmitted_symbols ||
        plan.data_channel_symbols * plan.information_bits_per_channel_symbol != plan.coded_bits || plan.information_bits * 2U * plan.fec_pair_repetitions != plan.coded_bits)
    {
        return Status{StatusCode::invalid_argument, "turbo equalizer supports coded probe-framed body modes only"};
    }

    TurboEqualizerLayout layout{};
    layout.blocks = blocks;
    layout.frames_per_block = plan.data_channel_symbols / plan.unknown_symbols_per_probe;
    layout.symbols_total = blocks * plan.transmitted_symbols;
    layout.coded_total = blocks * plan.coded_bits;
    layout.information_total = blocks * plan.information_bits;
    layout.anchors_total = 1U + blocks * layout.frames_per_block;
    layout.alpha_floats = siso_alpha_scratch_size(layout.information_total);
    return layout;
}

// -----------------------------------------------------------------------------
// TurboEqualizer::configure
// -----------------------------------------------------------------------------
// 50K view:
// Prepares the equalizer for a specific burst shape, receiver geometry, preamble
// seed channel, and caller-supplied workspace.
//
// Detailed view:
// The ordinary receiver has already trained on the preamble and produced a
// CirChannelSeed.  configure() validates that seed, validates the feedforward
// equalizer geometry, obtains the interleaver for this body mode, verifies that
// every workspace span is large enough, and initializes anchor 0 from the
// preamble channel estimate.  Anchor 0 is the starting point for the whole body
// channel walk.
//
// 5th-grade view:
// Before cleaning a smudged sentence, use the starting estimate: "what did the
// radio channel look like during the preamble?"  This function checks the clue,
// checks the desk has enough paper, and sets up the first known checkpoint.
// -----------------------------------------------------------------------------

Status TurboEqualizer::configure(const BodyAdaptiveReceiver::CirChannelSeed& seed, std::size_t feedforward_taps, std::size_t cursor, const BodyBlockPlan& plan, std::size_t blocks,
                                 const TurboEqualizerWorkspace& workspace) noexcept
{
    mConfigured = false;
    mCachedBlocks = 0U;
    const auto layout = turbo_equalizer_layout(plan, blocks);

    if (!layout)
    {
        return layout.error();
    }

    if (!seed.seeded)
    {
        return {StatusCode::invalid_argument, "turbo equalizer needs a seeded preamble channel estimate"};
    }

    // The precursor candidates the seed search ranges over are 2..8; a
    // larger value would push the polyphase split past the short window.
    if (feedforward_taps == 0U || feedforward_taps > cir_maximum_taps || cursor >= feedforward_taps || seed.precursor > 8U)
    {
        return {StatusCode::invalid_argument, "turbo equalizer geometry is invalid"};
    }

    const auto cir_layout = make_cir_layout(feedforward_taps, seed.precursor);

    if (cir_layout.support > cir_maximum_taps || cir_layout.even_taps > cir_polyphase_taps || cir_layout.odd_taps > cir_polyphase_taps)
    {
        return {StatusCode::invalid_argument, "turbo equalizer channel support is unsupported"};
    }

    const auto& sizes = layout.value();

    if (workspace.apriori_bits.size() < sizes.coded_total || workspace.demapper_extrinsic.size() < sizes.coded_total || workspace.coded_extrinsic.size() < sizes.coded_total ||
        workspace.coded_apriori.size() < plan.coded_bits || workspace.interleaver_scratch.size() < plan.coded_bits || workspace.decoder_channel.size() < 2U * sizes.information_total ||
        workspace.decoder_extrinsic.size() < 2U * sizes.information_total || workspace.alpha_scratch.size() < sizes.alpha_floats || workspace.previous_decoded.size() < sizes.information_total ||
        workspace.scramble.size() < plan.transmitted_symbols || workspace.symbol_mean.size() < sizes.symbols_total || workspace.symbol_variance.size() < sizes.symbols_total ||
        workspace.anchor_channel.size() < sizes.anchors_total * cir_maximum_taps || workspace.anchors.size() < sizes.anchors_total)
    {
        return {StatusCode::buffer_too_small, "turbo equalizer workspace is too small"};
    }

    const WaveformConfig config{WaveformFamily::serial_tone, plan.mode.data_rate, plan.mode.interleave, ChannelSidebandPolicy::detect};
    const auto interleaver = interleaver_for(config);

    if (!interleaver)
    {
        return interleaver.error();
    }

    mPlan = plan;
    mLayout = sizes;
    mWorkspace = workspace;
    mInterleaver = interleaver.value();
    mCirLayout = cir_layout;
    mFeedforwardTaps = feedforward_taps;
    mCursor = cursor;
    // Symbol lags whose channel column touches the window (the same span
    // cir_mmse_dfe_solve treats as interference).
    mLagMinimum = -to_offset((cir_layout.precursor + (feedforward_taps - 1U - cursor) + 1U) / 2U);
    mLagMaximum = to_offset((cir_layout.postcursor + cursor) / 2U);

    // Anchor 0 is the preamble seed: its ramp is the ramp of the first body
    // frame, and its estimation-error inflation assumes the 48-symbol seed
    // span (two polyphase problems of ~24 rows each).
    auto& seed_anchor = mWorkspace.anchors[0];
    seed_anchor = TurboAnchor{};
    seed_anchor.position = seed.anchor_symbol;
    seed_anchor.noise_variance = seed.noise_variance;
    constexpr float seed_symbols = cir_preamble_seed_symbols;
    seed_anchor.noise_effective = seed.noise_variance * cir_noise_inflation(cir_layout.support, seed_symbols);
    seed_anchor.theta_start = seed.carrier_phase;
    seed_anchor.frequency = seed.carrier_frequency;
    seed_anchor.next_frequency = seed.carrier_frequency;
    mSeedTrackerFrequency = seed.carrier_frequency;
    mSeedAcquisitionFrequency = seed.acquisition_frequency;
    seed_anchor.rows = cir_preamble_seed_symbols;
    seed_anchor.held = false;

    for (std::size_t index = 0U; index < cir_layout.support; ++index)
    {
        seed_anchor.channel_power += std::norm(seed.channel[index]);
    }

    for (std::size_t index = 0U; index < cir_maximum_taps; ++index)
    {
        mWorkspace.anchor_channel[index] = index < cir_layout.support ? seed.channel[index] : IQSample{};
    }

    mConfigured = true;
    return Status::success();
}

// -----------------------------------------------------------------------------
// TurboEqualizer::stream_symbol
// -----------------------------------------------------------------------------
// Returns the best current belief about a transmitted symbol at a relative body
// position.  Negative positions may refer to known preamble-tail symbols.  Body
// positions refer to soft means/variances computed for this iteration.  Positions
// outside the available span are treated as zero.
//
// 5th-grade view:
// When the equalizer asks, "What was the neighbour next to this symbol?", this
// function distinguishes a known symbol, a soft estimate, or
// "there was nothing there."
// -----------------------------------------------------------------------------

TurboEqualizer::StreamSymbol TurboEqualizer::stream_symbol(std::ptrdiff_t symbol) const noexcept
{
    if (symbol < 0)
    {
        // The preamble tail is known: the first windows cancel it exactly.
        if (const auto index = index_in(std::ssize(mPreambleTail) + symbol, mPreambleTail.size()))
        {
            return {psk8_symbol(mPreambleTail[*index]), 0.0F};
        }

        return {};
    }

    return body_stream_symbol(to_subscript(symbol));
}

// -----------------------------------------------------------------------------
// TurboEqualizer::body_stream_symbol
// -----------------------------------------------------------------------------
// The body half of stream_symbol: a position at or after the first body symbol,
// so it is unsigned.  Positions past the decoded blocks are treated as zero.
// -----------------------------------------------------------------------------

TurboEqualizer::StreamSymbol TurboEqualizer::body_stream_symbol(std::size_t symbol) const noexcept
{
    if (symbol >= mBlockCount * mPlan.transmitted_symbols)
    {
        return {};
    }

    return {mWorkspace.symbol_mean[symbol], mWorkspace.symbol_variance[symbol]};
}

// -----------------------------------------------------------------------------
// TurboEqualizer::fill_scramble
// -----------------------------------------------------------------------------
// Builds the known scrambler tribit sequence for one transmitted body block.
// The receiver must account for this rotation before comparing received symbols
// to the nominal 8-PSK constellation.
// -----------------------------------------------------------------------------

void TurboEqualizer::fill_scramble() noexcept
{
    BodyDataRandomizer randomizer;

    for (std::size_t symbol = 0U; symbol < mPlan.transmitted_symbols; ++symbol)
    {
        mWorkspace.scramble[symbol] = randomizer.next_tribit();
    }
}

// -----------------------------------------------------------------------------
// TurboEqualizer::compute_soft_symbols
// -----------------------------------------------------------------------------
// 50K view:
// Converts bit-level a-priori information into symbol-level mean and variance
// for every transmitted symbol in the burst.
//
// Detailed view:
// Known probe symbols are assigned their exact scrambled constellation value with
// zero variance.  Unknown data symbols on iteration 1 are zero mean and unit
// variance: no prior symbol information is available.  On later iterations, the decoder's
// feedback LLRs are converted into bit probabilities, the probabilities are used
// to average over every possible constellation candidate, and the resulting mean
// is rotated by the scrambler.  Variance is approximately 1 - |mean|^2.
//
// 5th-grade view:
// At first, unknown letters are blank.  After the decoder gives hints, each
// blank becomes a weighted guess like "70% A and 30% E."  The equalizer can then
// subtract the average guess from the noisy radio echo.
// -----------------------------------------------------------------------------

void TurboEqualizer::compute_soft_symbols(bool use_priors) noexcept
{
    const auto unknown = mPlan.unknown_symbols_per_probe;
    const auto known = mPlan.known_symbols_per_probe;
    const auto frame_symbols = unknown + known;
    const auto frames = mLayout.frames_per_block;
    const auto bits = mPlan.information_bits_per_channel_symbol;
    const auto candidates = 1U << bits;
    fill_scramble();

    for (std::size_t block = 0U; block < mBlockCount; ++block)
    {
        for (std::size_t symbol = 0U; symbol < mPlan.transmitted_symbols; ++symbol)
        {
            const auto frame = symbol / frame_symbols;
            const auto within = symbol % frame_symbols;
            const auto index = block * mPlan.transmitted_symbols + symbol;
            const auto scramble = mWorkspace.scramble[symbol];

            if (within >= unknown)
            {
                // Probe: the transmitted value is known exactly (the last
                // four symbols of a 20-symbol probe are forced to zero
                // before scrambling, as encode_body_block emits them).
                const auto probe_index = within - unknown;
                const std::uint8_t known_value = frame + 2U == frames ? mPlan.designators.d1 : frame + 1U == frames ? mPlan.designators.d2 : std::uint8_t{0U};
                const auto probe_tribit = known == 20U && probe_index >= 16U ? 0U : body_channel_symbol_tribit(known_value, probe_index);
                mWorkspace.symbol_mean[index] = psk8_symbol(tribit_add(probe_tribit, scramble));
                mWorkspace.symbol_variance[index] = 0.0F;
                continue;
            }

            if (!use_priors)
            {
                mWorkspace.symbol_mean[index] = IQSample{};
                mWorkspace.symbol_variance[index] = 1.0F;
                continue;
            }

            const auto data_index = frame * unknown + within;
            const auto apriori = mWorkspace.apriori_bits.subspan(block * mPlan.coded_bits + data_index * bits, bits);
            // Soft symbol under independent bit priors: P(bit = 0) =
            // 1 / (1 + exp(-La)); a saturated La drives exp to 0 or inf,
            // which the division turns into exactly 1 or 0.
            std::array<float, 3U> probability_zero{};

            for (std::uint8_t bit = 0U; bit < bits; ++bit)
            {
                probability_zero[bit] = 1.0F / (1.0F + rmath::exp(-apriori[bit]));
            }

            IQSample mean{};

            for (std::size_t value = 0U; value < candidates; ++value)
            {
                auto probability = 1.0F;

                for (std::uint8_t bit = 0U; bit < bits; ++bit)
                {
                    const bool bit_value = ((value >> (bits - bit - 1U)) & 1U) != 0U;
                    probability *= bit_value ? 1.0F - probability_zero[bit] : probability_zero[bit];
                }

                mean += probability * mapped_symbol(::modem::common::narrow<std::uint8_t>(value), bits);
            }

            // The receiver sees the scrambled point, so the mean rotates by
            // the scrambler before it is cancelled from the observation.
            mean *= psk8_symbol(scramble);
            mWorkspace.symbol_mean[index] = mean;
            mWorkspace.symbol_variance[index] = clamp_unit(1.0F - std::norm(mean));
        }
    }
}

// -----------------------------------------------------------------------------
// TurboEqualizer::solve_anchor
// -----------------------------------------------------------------------------
// 50K view:
// Estimates the channel impulse response at one frame/probe anchor.
//
// Detailed view:
// A body frame contains unknown data symbols followed by known probe symbols.
// The anchor solve uses those known probe rows on iteration 1.  On later
// iterations, if re-estimation is enabled, it may also use data-symbol rows whose
// values are represented by soft means and reliability weights.  The solve is
// split into even and odd T/2 polyphase problems.  The previous anchor is used
// as a ridge prior so the channel estimate changes smoothly instead of chasing
// noise.  The result includes channel taps, noise estimates, anchor position,
// and a small frequency-ramp nudge for the next frame.
//
// 5th-grade view:
// This builds a checkpoint that says, "Around here, the radio channel probably
// smeared the symbols in this shape."  If the current evidence is too weak, it
// keeps using the previous checkpoint rather than inventing a bad one.
// -----------------------------------------------------------------------------

void TurboEqualizer::solve_anchor(std::size_t block, std::size_t frame, std::size_t iteration, float theta_start, float frequency, bool hold_noise, bool weighted_rows) noexcept
{
    const auto& layout = mCirLayout;
    const auto unknown = mPlan.unknown_symbols_per_probe;
    const auto known = mPlan.known_symbols_per_probe;
    const auto frame_first = frame * (unknown + known);
    const auto probe_first = frame_first + unknown;
    const auto base = block * mPlan.transmitted_symbols;
    const auto anchor_index = 1U + block * mLayout.frames_per_block + frame;
    // G-sync (--genie-sync): force this anchor's carrier frame to the reference (dump) run's
    // theta_start + frequency BEFORE any derotation, so the signal is derotated in the frame the
    // injected physical channel was measured in. With theta_start == mGeniePhysTheta[k], the
    // G-phys re-reference below collapses to verbatim, so cross-run injection is valid even at
    // the brink where this run's own carrier estimate is unreliable. Off / short spans = shipped.
    if (mGeniePhysForceFrame && anchor_index < mGeniePhysTheta.size() && anchor_index < mGeniePhysFrequency.size())
    {
        theta_start = mGeniePhysTheta[anchor_index];
        frequency = mGeniePhysFrequency[anchor_index];
    }
    const auto& previous = mWorkspace.anchors[anchor_index - 1U];
    const auto previous_channel = mWorkspace.anchor_channel.subspan((anchor_index - 1U) * cir_maximum_taps, cir_maximum_taps);
    auto& anchor = mWorkspace.anchors[anchor_index];
    auto channel_out = mWorkspace.anchor_channel.subspan(anchor_index * cir_maximum_taps, cir_maximum_taps);
    anchor.theta_start = theta_start;
    anchor.frequency = frequency;
    // Consume the previous iteration's probe-residual accumulators for this
    // frame (filled by equalize_symbol) and clear them for this iteration's
    // refill. Read here, before every return path, so a held anchor cannot
    // carry a stale sum into the next iteration.
    const auto probe_residual_prev = anchor.probe_residual;
    const auto probe_model_prev = anchor.probe_model;
    anchor.probe_residual = 0.0F;
    anchor.probe_model = 0.0F;

    // G-support: an oracle mask marks which T/2 tap positions are physically active. When set,
    // non-support taps are excluded from the fit (prior + regressor column zeroed) so only the
    // active dimensions are estimated; lower DOF, lower variance. Off = every tap active.
    const auto tap_active = [&](bool is_even_phase, std::size_t index) noexcept -> bool
    {
        if (!mGenieSupport)
        {
            return true;
        }

        const auto global = cir_tap_index(layout, is_even_phase, index);
        return global >= mGenieSupportMask.size() || mGenieSupportMask[global] != 0U;
    };

    for (std::size_t index = 0U; index < layout.even_taps; ++index)
    {
        mEvenPrior[index] = tap_active(true, index) ? previous_channel[cir_tap_index(layout, true, index)] : IQSample{};
    }

    for (std::size_t index = 0U; index < layout.odd_taps; ++index)
    {
        mOddPrior[index] = tap_active(false, index) ? previous_channel[cir_tap_index(layout, false, index)] : IQSample{};
    }

    mEvenProblem.rows = 0U;
    mEvenProblem.taps = layout.even_taps;
    mOddProblem.rows = 0U;
    mOddProblem.taps = layout.odd_taps;
    // Errors-in-variables covariance accumulators (CE-R2): per-tap sum_s w_s v_{s,i}
    // added to the normal-matrix diagonal when mEivChannelEstimation is set.
    std::array<float, cir_polyphase_taps> even_cov{};
    std::array<float, cir_polyphase_taps> odd_cov{};
    float weight_sum{};
    float centroid_sum{};
    const auto sample_at = [&](std::size_t symbol, std::ptrdiff_t offset) noexcept -> IQSample { return element_or(mHalfSymbols, to_offset((mFirstBodySymbol + symbol) * 2U + 1U) + offset); };

    // Iteration 1 has no data information: only rows whose regressors are
    // all known (probe or preamble) symbols have their true transmitted values, exactly the CIR
    // walk's decision-free "clean" anchor. Later iterations add the frame's
    // data symbols as rows and let every row's regressors take the soft
    // means, weighted by the inverse of the residual variance the unknown
    // symbols leave behind under the previous anchor's taps: (1 - v) alone
    // would ignore how many uncertain symbols a 16-tap row sums.
    // G-DA-CE includes the frame's data symbols as rows from iteration 1 too:
    // with true symbols they are clean regressors, so perfect data-aided CE is
    // available on the very first anchor solve.
    const auto row_first = (iteration >= 2U || mGenieDataAidedCe) ? frame_first : probe_first;
    const auto row_end = probe_first + known;

    for (std::size_t symbol = row_first; symbol < row_end; ++symbol)
    {
        const auto absolute = base + symbol;
        const auto theta = theta_start + frequency * as_real(symbol - frame_first);

        // G-reject-wrong: for a frame DATA symbol ([frame_first, probe_first)), drop both
        // polyphase rows when the receiver's current MAP decision disagrees with the genie
        // truth; a wrong-but-confident soft mean would bias the CIR fit. Oracle only: the
        // correct symbol is NOT revealed to the estimator (that is mGenieDataAidedCe).
        // Probes are exact, so they are never gated. Off / empty reference = shipped path.
        if (mGenieRejectWrong && symbol < probe_first && absolute < mGenieReference.size() && psk8_hard_demapper(body_stream_symbol(absolute).mean) != mGenieReference[absolute])
        {
            continue;
        }

        for (std::size_t phase = 0U; phase < 2U; ++phase)
        {
            const bool is_even = phase == 0U;
            auto& problem = is_even ? mEvenProblem : mOddProblem;
            const auto first_lag = is_even ? layout.even_first_lag : layout.odd_first_lag;
            const auto tap_count = is_even ? layout.even_taps : layout.odd_taps;
            const auto& prior = is_even ? mEvenPrior : mOddPrior;

            if (problem.rows >= cir_maximum_rows)
            {
                continue;
            }

            auto& row = problem.regressors[problem.rows];
            float excess{};
            bool clean = true;
            // Per-tap regressor variance v_{s,i} of this row, for the CE-R2
            // covariance accumulation (zero for known/genie symbols).
            std::array<float, cir_polyphase_taps> row_var{};

            auto source = to_offset(absolute) - first_lag;

            for (std::size_t index = 0U; index < tap_count; ++index, --source)
            {
                if (!tap_active(is_even, index))
                {
                    // G-support: non-active tap -> zero regressor column so the LS estimates it
                    // as identically 0 (its prior is 0 too), excluding it from the fit.
                    row[index] = IQSample{};
                    continue;
                }

                const auto truth = index_in(source, mGenieReference.size());

                if (mGenieDataAidedCe && truth)
                {
                    // G-DA-CE: this body symbol's TRUE transmitted constellation
                    // point at zero variance (a perfect data-aided observation).
                    // Probes already carry their exact value, so this is a no-op
                    // for them and exact for data symbols; either way the row
                    // stays clean and fully weighted. Only the CIR observation is
                    // replaced; equalize_symbol's cancellation is untouched.
                    row[index] = psk8_symbol(mGenieReference[*truth]);
                    continue;
                }

                const auto stream = stream_symbol(source);
                row[index] = stream.mean;

                if (stream.variance > 0.0F)
                {
                    clean = false;
                    excess += std::norm(prior[index]) * stream.variance;
                    row_var[index] = stream.variance;
                }
            }

            if (iteration < 2U && !clean && !weighted_rows)
            {
                continue;
            }

            // CE-R2b strict EM: uniform (noise-only) row weighting, so the
            // posterior covariance is the sole uncertainty term (no double
            // penalty). Otherwise the production reliability weight.
            auto weight = (mEivChannelEstimation && mEivUniformWeight) ? 1.0F : std::max(previous.noise_variance / (previous.noise_variance + excess), turbo_row_weight_floor);
            const auto observation = is_even ? sample_at(absolute, 0) * std::polar(1.0F, -theta) : sample_at(absolute, -1) * std::polar(1.0F, -(theta - 0.5F * frequency));
            // CE-R5 robust outlier gate: a confident-but-wrong data symbol makes this
            // decision-directed row disagree with the prior-anchor CIR far beyond the noise.
            // Huber-cap the weight by the residual against the prior CIR prediction so gross
            // outliers cannot bias the fit; confident-correct rows (resid ~ expected) pass
            // untouched. Data symbols only (probes are exact), iteration >= 2 (iteration 1 has
            // no decisions), and never under uniform-weight EM. Truth-free.
            if (mCirRobust > 0.0F && symbol < probe_first && iteration >= 2U && !(mEivChannelEstimation && mEivUniformWeight))
            {
                IQSample predicted{};

                for (std::size_t index = 0U; index < tap_count; ++index)
                {
                    predicted += prior[index] * row[index];
                }

                const auto residual = std::norm(observation - predicted);
                const auto expected = previous.noise_variance + excess + turbo_noise_floor;

                if (residual > mCirRobust * expected)
                {
                    weight *= mCirRobust * expected / residual;
                    weight = std::max(weight, turbo_row_weight_floor * turbo_row_weight_floor);
                }
            }

            problem.observations[problem.rows] = observation;
            problem.weights[problem.rows] = weight;
            ++problem.rows;
            weight_sum += weight;
            centroid_sum += weight * as_real(symbol);

            if (mEivChannelEstimation)
            {
                auto& cov = is_even ? even_cov : odd_cov;

                for (std::size_t index = 0U; index < tap_count; ++index)
                {
                    cov[index] += weight * row_var[index];
                }
            }
        }
    }

    const auto mean_row_weight = 0.5F * weight_sum;
    bool hold = mEvenProblem.rows == 0U || mOddProblem.rows == 0U;
    float lambda{};
    float even_residual{};
    float odd_residual{};
    anchor.rows = mEvenProblem.rows + mOddProblem.rows;
    anchor.lambda = 0.0F;
    anchor.channel_power = 0.0F;
    anchor.held = false;

    if (!hold)
    {
        float prior_power{};

        for (std::size_t index = 0U; index < layout.support; ++index)
        {
            prior_power += std::norm(previous_channel[index]);
        }

        lambda = ridge_lambda(previous.noise_variance, layout.support, prior_power, mean_row_weight);
        anchor.lambda = lambda;
        const auto epsilon = 1.0e-3F * std::max(mean_row_weight, 1.0F);
        const auto even_augment = mEivChannelEstimation ? std::span<const float>{even_cov.data(), layout.even_taps} : std::span<const float>{};
        const auto odd_augment = mEivChannelEstimation ? std::span<const float>{odd_cov.data(), layout.odd_taps} : std::span<const float>{};
        hold = !cir_polyphase_solve(mEvenProblem, lambda, epsilon, mEvenPrior, mSolveScratch, mEvenTaps, even_residual, even_augment).is_ok() ||
               !cir_polyphase_solve(mOddProblem, lambda, epsilon, mOddPrior, mSolveScratch, mOddTaps, odd_residual, odd_augment).is_ok();
    }

    if (!hold)
    {
        // Taps below the estimation-noise level are pruned, as the CIR walk
        // prunes them: a spurious small tap would be cancelled from every
        // neighbour's observation as if it were real.
        mChannel.fill(IQSample{});
        const auto prune_threshold = 2.0F * previous.noise_variance / (mean_row_weight + lambda);
        float channel_power{};

        for (std::size_t index = 0U; index < layout.even_taps; ++index)
        {
            const auto value = std::norm(mEvenTaps[index]) < prune_threshold ? IQSample{} : mEvenTaps[index];
            mChannel[cir_tap_index(layout, true, index)] = value;
            channel_power += std::norm(value);
        }

        for (std::size_t index = 0U; index < layout.odd_taps; ++index)
        {
            const auto value = std::norm(mOddTaps[index]) < prune_threshold ? IQSample{} : mOddTaps[index];
            mChannel[cir_tap_index(layout, false, index)] = value;
            channel_power += std::norm(value);
        }

        // G-phys: replace the data-fit taps with the injected physical-channel
        // projection HERE, before channel_power, the carrier-rotation frequency
        // step, the next anchor's ridge prior and channel_out are derived; so the
        // whole pipeline is consistent with the injected channel, exactly as if the
        // estimator had returned it. The noise estimate below stays data-driven (it
        // is the data fit's residual, formed above). The CIR and the per-anchor
        // derotation are coupled, so injecting only the output taps (not mChannel)
        // desynchronises frequency tracking; this early replacement avoids that.
        if (mGeniePhysInject && (anchor_index + 1U) * cir_maximum_taps <= mGeniePhysChannel.size())
        {
            const auto truth = mGeniePhysChannel.subspan(anchor_index * cir_maximum_taps, cir_maximum_taps);
            // Re-reference the injected CIR into THIS run's carrier frame:
            // rotate by exp(j*(theta_clean_k - theta_noisy_k)) where theta_noisy_k
            // is this anchor's live phase (theta_start). Empty theta = verbatim.
            const auto rotation = (anchor_index < mGeniePhysTheta.size()) ? std::polar(1.0F, mGeniePhysTheta[anchor_index] - theta_start) : IQSample{1.0F, 0.0F};
            channel_power = 0.0F;

            for (std::size_t index = 0U; index < cir_maximum_taps; ++index)
            {
                mChannel[index] = truth[index] * rotation;
                channel_power += std::norm(mChannel[index]);
            }
        }

        anchor.channel_power = channel_power;
        hold = channel_power < turbo_channel_power_guard;
    }

    if (hold)
    {
        anchor.held = true;
        // Nothing identifiable at this probe: carry the previous estimate
        // forward at the probe centre so the interpolation stays defined.
        for (std::size_t index = 0U; index < cir_maximum_taps; ++index)
        {
            channel_out[index] = previous_channel[index];
        }

        // G-phys: even a held (unidentifiable) anchor is fed the injected
        // physical-channel projection rather than the carried-forward estimate,
        // keeping the data-driven held noise model. Re-referenced into this run's
        // carrier frame like the identified path above.
        if (mGeniePhysInject && (anchor_index + 1U) * cir_maximum_taps <= mGeniePhysChannel.size())
        {
            const auto truth = mGeniePhysChannel.subspan(anchor_index * cir_maximum_taps, cir_maximum_taps);
            const auto rotation = (anchor_index < mGeniePhysTheta.size()) ? std::polar(1.0F, mGeniePhysTheta[anchor_index] - theta_start) : IQSample{1.0F, 0.0F};

            for (std::size_t index = 0U; index < cir_maximum_taps; ++index)
            {
                channel_out[index] = truth[index] * rotation;
            }
        }

        anchor.noise_variance = previous.noise_variance;
        anchor.noise_effective = previous.noise_effective;
        anchor.position = approx_real(base + probe_first) + 0.5F * as_real(known - 1U); // absolute burst position: past 2^24 on a long burst
        anchor.next_frequency = frequency;
        return;
    }

    const auto retention = mean_row_weight / (mean_row_weight + lambda);
    const auto degrees = cir_residual_dof(weight_sum, layout.support, retention);
    const auto residual = (even_residual + odd_residual) / degrees;
    const auto clamped = residual < turbo_noise_floor ? turbo_noise_floor : residual > turbo_noise_ceiling ? turbo_noise_ceiling : residual;
    // A probe-only anchor (iteration 1) has fewer rows than taps: its
    // residual is not a noise measurement (see hold_seed_noise_iteration_one).
    auto estimate = 0.5F * previous.noise_variance + 0.5F * clamped;
    // Probe-residual fade correction (raise-only, damped): where the previous
    // iteration's post-equalization residual over this frame's known probes
    // exceeded the model's gain*(1-gain) prediction, the held/re-estimated
    // scalar is too small for the local SINR, so raise it toward the measured
    // residual. Never lowered below the re-estimate: that is the zero-forcing
    // direction the seed-noise hold exists to prevent (see turbo_probe_*).
    if (mProbeNoiseTracking && !hold_noise && probe_model_prev > 0.0F)
    {
        const auto ratio = probe_residual_prev / probe_model_prev;
        const auto kappa = ratio <= 1.0F ? 1.0F : ratio > turbo_probe_kappa_max ? turbo_probe_kappa_max : ratio;
        estimate *= 1.0F + turbo_probe_track * (kappa - 1.0F);
        estimate = estimate > turbo_noise_ceiling ? turbo_noise_ceiling : estimate;
    }

    anchor.noise_variance = hold_noise ? previous.noise_variance : estimate;
    // Estimation-error inflation for the LMMSE noise term, as the CIR
    // family's sigma_effective: a solved channel is only as good as its rows.
    anchor.noise_effective = anchor.noise_variance * cir_noise_inflation(layout.support, 2.0F * (mean_row_weight + lambda));
    // The estimate belongs to the observation times that produced it, so
    // the anchor sits at their weighted centroid rather than the probe's
    // nominal centre (clean rows are the probe's second half; soft rows
    // pull it into the frame).
    anchor.position = approx_real(base) + centroid_sum / weight_sum; // absolute burst position

    // Integral-only frequency correction from the anchor-to-anchor rotation
    // of the channel estimate, applied to the next frame's ramp so the
    // interpolated taps do not have to follow a residual carrier ramp.
    IQSample rotation{};

    for (std::size_t index = 0U; index < layout.support; ++index)
    {
        rotation += mChannel[index] * std::conj(previous_channel[index]);
    }

    const auto span = std::max(anchor.position - previous.position, 1.0F);
    auto frequency_step = turbo_frequency_step_gain * std::arg(rotation) / span;
    frequency_step = frequency_step > turbo_frequency_step_limit ? turbo_frequency_step_limit : frequency_step < -turbo_frequency_step_limit ? -turbo_frequency_step_limit : frequency_step;
    constexpr auto maximum = CarrierTracker::default_maximum_frequency_radians_per_symbol;
    auto next_frequency = frequency + frequency_step;
    anchor.next_frequency = next_frequency > maximum ? maximum : next_frequency < -maximum ? -maximum : next_frequency;

    for (std::size_t index = 0U; index < cir_maximum_taps; ++index)
    {
        channel_out[index] = mChannel[index];
    }
}

// -----------------------------------------------------------------------------
// TurboEqualizer::equalize_symbol
// -----------------------------------------------------------------------------
// 50K view:
// Equalizes one transmitted symbol using the interpolated channel estimate and
// the current soft beliefs about neighbouring symbols.
//
// Detailed view:
// For the target symbol, this function interpolates between the previous and
// current channel anchors, extracts the derotated T/2 receive window, subtracts
// the soft means of neighbouring symbols, builds the residual covariance matrix
// from neighbour uncertainty, band-limited noise and channel-estimation error,
// solves the LMMSE filter, produces a CSI-scaled equalized output symbol, and
// demaps unknown data symbols into extrinsic bit LLRs.  Known probes are
// equalized for diagnostics/channel walk support but are not demapped as data.
//
// 5th-grade view:
// This is the cleanup step for one smeared letter.  It looks at nearby letters,
// subtracts the estimated interfering symbols, and then asks, "after removing
// that mess, what is this letter most likely to be?"
// -----------------------------------------------------------------------------

Status TurboEqualizer::equalize_symbol(std::size_t block, std::size_t frame, std::size_t block_symbol, const TurboAnchor& previous, const TurboAnchor& current, MutableIQSampleSpan equalized) noexcept
{
    const auto& layout = mCirLayout;
    const auto taps = mFeedforwardTaps;
    const auto unknown = mPlan.unknown_symbols_per_probe;
    const auto known = mPlan.known_symbols_per_probe;
    const auto frame_first = frame * (unknown + known);
    const auto absolute = block * mPlan.transmitted_symbols + block_symbol;
    const auto anchor_index = 1U + block * mLayout.frames_per_block + frame;
    const auto previous_channel = mWorkspace.anchor_channel.subspan((anchor_index - 1U) * cir_maximum_taps, cir_maximum_taps);
    const auto current_channel = mWorkspace.anchor_channel.subspan(anchor_index * cir_maximum_taps, cir_maximum_taps);

    // Per-symbol channel: linear interpolation between the bracketing
    // anchors (held at the trailing anchor past its centroid).
    const auto alpha = clamp_unit((approx_real(absolute) - previous.position) / std::max(current.position - previous.position, 1.0F)); // absolute burst position

    for (std::size_t index = 0U; index < layout.support; ++index)
    {
        mChannel[index] = (1.0F - alpha) * previous_channel[index] + alpha * current_channel[index];
    }

    const auto noise_variance = (1.0F - alpha) * previous.noise_variance + alpha * current.noise_variance;
    const auto noise_effective = (1.0F - alpha) * previous.noise_effective + alpha * current.noise_effective;
    // The anchors' channel-estimation error enters the residual as
    // sum_j dh_j s_j: the polyphase LS error is white across the T/2 taps
    // (about half its energy out of band), so its covariance is white on
    // the window, (per-tap error variance) * (active lags) * I, which is
    // exactly the anchor's noise_effective - noise_variance. Scaling the
    // band-limited R by it instead would protect only the in-band
    // directions and leave the cancelled neighbours' estimation error to
    // be amplified through the out-of-band near-nullspace once the
    // a-priori variances fall.
    const auto estimation_loading = std::max(noise_effective - noise_variance, 0.0F);

    // Derotated T/2 window around the cursor sample, the make_equalizer_window
    // convention: tap t sits t - cursor half-symbols from the cursor and the
    // ramp phasor advances by -frequency/2 per tap.
    const auto frequency = current.frequency;
    const auto theta = current.theta_start + frequency * as_real(block_symbol - frame_first);
    const auto phasor_step = std::polar(1.0F, -0.5F * frequency);
    auto phasor = std::polar(1.0F, -(theta - 0.5F * frequency * as_real(mCursor)));
    auto index = to_offset((mFirstBodySymbol + absolute) * 2U + 1U) - to_offset(mCursor);

    for (std::size_t tap = 0U; tap < taps; ++tap, ++index)
    {
        const auto sample = index_in(index, mHalfSymbols.size());
        mWindow[tap] = sample ? mHalfSymbols[*sample] * phasor : IQSample{};
        phasor *= phasor_step;
    }

    // Channel column of symbol lag j on the window: h_j[t] = c[t - cursor + 2j].
    const auto cursor_offset = to_offset(mCursor);
    const auto precursor_offset = to_offset(layout.precursor);
    const auto support_offset = to_offset(layout.support);
    const auto taps_offset = to_offset(taps);
    const auto column_first = [&](std::ptrdiff_t lag) noexcept { return cursor_offset - 2 * lag - precursor_offset; };
    const auto column = [&](std::ptrdiff_t lag, std::size_t tap) noexcept -> IQSample
    { return element_or(std::span<const IQSample>{mChannel.data(), layout.support}, to_offset(tap) - column_first(lag)); };

    for (std::size_t tap = 0U; tap < taps; ++tap)
    {
        mCursorColumn[tap] = column(0, tap);
        mResidual[tap] = mWindow[tap];
    }

    // Soft residual covariance: every neighbour weighted by its a-priori
    // variance (probes and the known preamble at zero, the centre at one),
    // plus the band-limited noise and the white estimation-error loading. The exact per-symbol variances cost
    // nothing extra here because the interpolated channel already forces a
    // solve per symbol, and they honour the probes that flank a third of
    // every data symbol's neighbours as interference-free.
    auto matrix = std::span<IQSample>{mSolveScratch.matrix.data(), taps * taps};

    for (std::size_t element = 0U; element < taps * taps; ++element)
    {
        matrix[element] = IQSample{};
    }

    for (auto lag = mLagMinimum; lag <= mLagMaximum; ++lag)
    {
        const auto neighbour = lag == 0 ? StreamSymbol{IQSample{}, 1.0F} : stream_symbol(to_offset(absolute) - lag);
        const auto first = column_first(lag);
        const auto low_signed = std::max<std::ptrdiff_t>(first, 0);
        const auto high_signed = std::min<std::ptrdiff_t>(first + support_offset - 1, taps_offset - 1);

        if (high_signed < low_signed)
        {
            continue;
        }

        const auto low = to_subscript(low_signed);
        const auto high = to_subscript(high_signed);

        // Soft cancellation of the neighbour's mean (the centre keeps its
        // own contribution: its prior enters only through the demapper).
        if (lag != 0 && (neighbour.mean.real() != 0.0F || neighbour.mean.imag() != 0.0F))
        {
            for (std::size_t tap = low; tap <= high; ++tap)
            {
                mResidual[tap] -= neighbour.mean * column(lag, tap);
            }
        }

        if (!(neighbour.variance > 0.0F))
        {
            continue;
        }

        for (std::size_t row = low; row <= high; ++row)
        {
            const auto weighted = neighbour.variance * column(lag, row);

            for (std::size_t col = row; col <= high; ++col)
            {
                matrix[row * taps + col] += weighted * std::conj(column(lag, col));
            }
        }
    }

    float trace{};

    for (std::size_t row = 0U; row < taps; ++row)
    {
        for (std::size_t col = row; col < taps; ++col)
        {
            matrix[row * taps + col] += IQSample{noise_variance * raised_cosine_autocorrelation_half_lag(col - row), 0.0F};
        }

        matrix[row * taps + row] += IQSample{estimation_loading, 0.0F};
        mDiagonal[row] = matrix[row * taps + row].real();
        trace += mDiagonal[row];
    }

    auto rhs = std::span<IQSample>{mSolveScratch.vector.data(), taps};
    auto jitter_scale = turbo_jitter_scale;
    bool solved = false;

    for (std::size_t attempt = 0U; attempt < turbo_jitter_attempts && !solved; ++attempt)
    {
        // The factorization overwrites the diagonal and the lower triangle
        // and leaves the strictly upper triangle alone, so each attempt
        // reloads the diagonal (with its jitter) and mirrors the upper
        // triangle back down before solving.
        const auto jitter = jitter_scale * trace / as_real(taps);

        for (std::size_t row = 0U; row < taps; ++row)
        {
            matrix[row * taps + row] = IQSample{mDiagonal[row] + jitter, 0.0F};

            for (std::size_t col = 0U; col < row; ++col)
            {
                matrix[row * taps + col] = std::conj(matrix[col * taps + row]);
            }

            rhs[row] = mCursorColumn[row];
        }

        solved = cir_cholesky_solve(matrix, rhs, taps, 1.0e-7F * trace / as_real(taps)).is_ok();
        jitter_scale *= 10.0F;
    }

    const auto within = block_symbol % (unknown + known);
    IQSample z{};
    auto gain = 0.0F;

    if (solved)
    {
        IQSample gain_complex{};

        for (std::size_t tap = 0U; tap < taps; ++tap)
        {
            z += std::conj(rhs[tap]) * mResidual[tap];
            gain_complex += std::conj(rhs[tap]) * mCursorColumn[tap];
        }

        gain = gain_complex.real();
    }

    // g = h0^H M^{-1} h0 lies in (0, 1] for a PD covariance that contains
    // h0 h0^H; the clamp only guards rounding at the ends.
    gain = gain < turbo_gain_floor ? turbo_gain_floor : gain > 1.0F ? 1.0F : gain;
    const auto effective_variance = std::max(gain * (1.0F - gain), turbo_effective_variance_floor);
    // CSI contract: the plain max-log demapper's distance differences on
    // z * g / nu equal the properly 1/nu-weighted differences on z.
    equalized[absolute] = solved ? z * (gain / effective_variance) : IQSample{};

    if (within >= unknown)
    {
        // Decision-free probe residual for optional per-frame noise tracking.
        // The transmitted probe symbol is known exactly (compute_soft_symbols
        // set symbol_mean at zero variance), so |z - gain * d|^2 is the true
        // post-equalization residual and gain*(1-gain) the model's predicted
        // residual; the owning anchor accumulates both across this frame's
        // probes for the next iteration's solve_anchor. No effect on the
        // equalized output, so the feature is inert unless opted in.
        if (mProbeNoiseTracking && solved)
        {
            const auto d = mWorkspace.symbol_mean[absolute];
            const auto residual = z - gain * d;
            auto& owner = mWorkspace.anchors[anchor_index];
            owner.probe_residual += std::norm(residual);
            owner.probe_model += gain * (1.0F - gain);
        }

        return Status::success();
    }

    const auto data_index = frame * unknown + within;
    const auto bits = mPlan.information_bits_per_channel_symbol;
    const auto offset = block * mPlan.coded_bits + data_index * bits;
    auto extrinsic = mWorkspace.demapper_extrinsic.subspan(offset, bits);
    // An erased symbol (TurboEqualizerOptions::erasure_mask) gives the decoder no
    // channel evidence, exactly as an unsolved one: zero extrinsic, no gain counted.
    const auto erased = element_or(mErasureMask, to_offset(absolute), std::uint8_t{0}) != 0U;

    if (!solved || erased)
    {
        for (std::uint8_t bit = 0U; bit < bits; ++bit)
        {
            extrinsic[bit] = 0.0F;
        }

        return Status::success();
    }

    mGainSum += gain;
    ++mGainCount;
    const auto derotated = z * std::conj(psk8_symbol(mWorkspace.scramble[block_symbol]));
    return psk8_soft_demapper_apriori(derotated, gain, effective_variance, bits, mWorkspace.apriori_bits.subspan(offset, bits), extrinsic);
}

// -----------------------------------------------------------------------------
// TurboEqualizer::walk_block
// -----------------------------------------------------------------------------
// Walks one interleaver block frame-by-frame.  Each frame gets a channel anchor,
// then every symbol in that frame is equalized.  This is the block-level bridge
// between the high-level iteration loop and the low-level per-symbol LMMSE work.
// -----------------------------------------------------------------------------

Status TurboEqualizer::walk_block(std::size_t block, std::size_t iteration, bool reestimate, bool hold_noise, bool weighted_rows, MutableIQSampleSpan equalized) noexcept
{
    const auto unknown = mPlan.unknown_symbols_per_probe;
    const auto known = mPlan.known_symbols_per_probe;
    const auto frame_symbols = unknown + known;
    const auto frames = mLayout.frames_per_block;
    fill_scramble();

    // Forward pass: solve every anchor CIR for the block (causal, ridge-prior).
    for (std::size_t frame = 0U; frame < frames; ++frame)
    {
        if (iteration < 2U || reestimate)
        {
            const auto anchor_index = 1U + block * frames + frame;
            // The frame's ramp continues the previous frame's phase-
            // continuously at the frequency that frame's anchor nudged to;
            // the seed anchor's phase is already the phase at body symbol 0.
            const auto& previous = mWorkspace.anchors[anchor_index - 1U];
            const auto theta_start = anchor_index == 1U ? previous.theta_start : previous.theta_start + previous.frequency * as_real(frame_symbols);
            solve_anchor(block, frame, iteration, theta_start, previous.next_frequency, hold_noise && iteration < 2U, weighted_rows && iteration < 2U);
        }
    }

    // CE-R3: zero-phase forward-backward exponential smoothing of this block's
    // anchor CIRs. The solve above is causal (each anchor sees only the past via
    // its ridge prior); this adds the FUTURE anchors, cutting per-anchor estimate
    // variance where the fade is slow relative to the anchor rate. Off (a == 0)
    // leaves anchor_channel untouched, so the decode is byte-for-byte unchanged.
    if (mCirSmoothing > 0.0F && frames >= 2U)
    {
        const auto a = mCirSmoothing;
        const auto sens = mCirSmoothingAdaptive;
        const auto first = 1U + block * frames;
        const auto last = first + frames - 1U;

        const auto noise_aware = mCirSmoothingNoiseAware;
        const auto support_f = as_real(mCirLayout.support);

        // Expected ||H[k]-H[nbr]||^2 from estimation noise alone (CE-R3c): the
        // per-tap CIR error variance ~ noise_effective/rows, summed over support
        // for two independent anchors. Negative sentinel = energy-relative (R3b).
        const auto noise_floor = [&](std::size_t ai, std::size_t nbr) noexcept -> float
        {
            if (!noise_aware)
            {
                return -1.0F;
            }

            const auto& A = mWorkspace.anchors[ai];
            const auto& B = mWorkspace.anchors[nbr];
            const auto rows_a = std::max(1.0F, as_real(A.rows));
            const auto rows_b = std::max(1.0F, as_real(B.rows));
            return support_f * (A.noise_effective / rows_a + B.noise_effective / rows_b);
        };

        // Blend one anchor CIR toward a neighbour. CE-R3b/c: shrink the blend when
        // the CIR change signals a real fade; relative to CIR energy (R3b) or to
        // the estimation-noise floor (R3c, so noise does not masquerade as fade).
        const auto blend = [&](std::span<IQSample> cur, std::span<const IQSample> nbr, float nfloor) noexcept
        {
            auto a_eff = a;

            if (sens > 0.0F)
            {
                float d2 = 0.0F;
                float e2 = 0.0F;

                for (std::size_t t = 0U; t < cir_maximum_taps; ++t)
                {
                    d2 += std::norm(cur[t] - nbr[t]);
                    e2 += std::norm(cur[t]) + std::norm(nbr[t]);
                }

                const auto rel = nfloor >= 0.0F ? std::max(0.0F, d2 - nfloor) / (nfloor + 1.0e-12F) : d2 / (e2 + 1.0e-9F);
                a_eff = a * rmath::exp(-sens * rel);

                // CE-R3c fast-fade cutoff: a change this far above the noise floor is a real
                // fast fade; disable smoothing entirely rather than leave residual bias.
                if (mCirSmoothingCutoff > 0.0F && rel > mCirSmoothingCutoff)
                {
                    a_eff = 0.0F;
                }
            }

            for (std::size_t t = 0U; t < cir_maximum_taps; ++t)
            {
                cur[t] = (1.0F - a_eff) * cur[t] + a_eff * nbr[t];
            }
        };

        for (std::size_t ai = first + 1U; ai <= last; ++ai) // forward pass
        {
            blend(mWorkspace.anchor_channel.subspan(ai * cir_maximum_taps, cir_maximum_taps), mWorkspace.anchor_channel.subspan((ai - 1U) * cir_maximum_taps, cir_maximum_taps),
                  noise_floor(ai, ai - 1U));
        }

        for (std::size_t ai = last; ai-- > first;) // backward pass (ai runs last-1 .. first)
        {
            blend(mWorkspace.anchor_channel.subspan(ai * cir_maximum_taps, cir_maximum_taps), mWorkspace.anchor_channel.subspan((ai + 1U) * cir_maximum_taps, cir_maximum_taps),
                  noise_floor(ai, ai + 1U));
        }
    }

    // Equalize every symbol from the (possibly smoothed) anchor CIRs.
    for (std::size_t frame = 0U; frame < frames; ++frame)
    {
        const auto anchor_index = 1U + block * frames + frame;
        const auto& previous = mWorkspace.anchors[anchor_index - 1U];
        const auto& current = mWorkspace.anchors[anchor_index];

        for (std::size_t symbol = frame * frame_symbols; symbol < (frame + 1U) * frame_symbols; ++symbol)
        {
            const auto status = equalize_symbol(block, frame, symbol, previous, current, equalized);

            if (!status.is_ok())
            {
                return status;
            }
        }
    }

    return Status::success();
}

// -----------------------------------------------------------------------------
// TurboEqualizer::decode_iteration
// -----------------------------------------------------------------------------
// 50K view:
// Takes the demapper's soft bit evidence and runs the whole-transmission SISO
// FEC decoder.
//
// Detailed view:
// For each block, demapper extrinsic LLRs are deinterleaved into encoder order.
// Repeated FEC output pairs are combined so the decoder sees each encoded bit
// once with all repetition evidence included.  Then a soft-input/soft-output
// rate-1/2 decoder runs across the entire body stream as one continuous trellis.
// The output is both hard decoded bits and decoder extrinsic information.
//
// 5th-grade view:
// The equalizer gives many messy clues.  This function puts the clues back into
// their original order, combines duplicate clues, and lets the error-correction
// code constraints select the most likely message bits.
// -----------------------------------------------------------------------------

Status TurboEqualizer::decode_iteration(MutableBitSpan decoded) noexcept
{
    const auto coded = mPlan.coded_bits;
    const auto information = mPlan.information_bits;
    const auto repetitions = mPlan.fec_pair_repetitions;

    for (std::size_t block = 0U; block < mBlockCount; ++block)
    {
        const auto status = body_deinterleave_soft(std::span<const float>{mWorkspace.demapper_extrinsic}.subspan(block * coded, coded), mWorkspace.interleaver_scratch,
                                                   mWorkspace.coded_extrinsic.subspan(block * coded, coded), mInterleaver);

        if (!status.is_ok())
        {
            return status;
        }

        // Repetition combine (body_block_soft_metrics' sum of the R copies):
        // every copy's channel information reaches the decoder once.
        for (std::size_t index = 0U; index < information; ++index)
        {
            const auto base = block * coded + index * 2U * repetitions;
            float t1{};
            float t2{};

            for (std::size_t repeat = 0U; repeat < repetitions; ++repeat)
            {
                t1 += mWorkspace.coded_extrinsic[base + repeat * 2U];
                t2 += mWorkspace.coded_extrinsic[base + repeat * 2U + 1U];
            }

            mWorkspace.decoder_channel[2U * (block * information + index)] = t1;
            mWorkspace.decoder_channel[2U * (block * information + index) + 1U] = t2;
        }
    }

    const auto information_used = mBlockCount * information;
    // One continuous trellis over the whole transmission from encoder state
    // 0 with a free end, the shipped continuous-Viterbi contract.
    return siso_decode_rate_half(std::span<const float>{mWorkspace.decoder_channel}.first(2U * information_used), {}, mWorkspace.decoder_extrinsic.first(2U * information_used),
                                 decoded.first(information_used), {}, mWorkspace.alpha_scratch.first(siso_alpha_scratch_size(information_used)), 0U, false, mLogMap);
}

// -----------------------------------------------------------------------------
// TurboEqualizer::weighted_rows_selected
// -----------------------------------------------------------------------------
// Decides whether iteration-1 anchor solving should use only perfectly clean
// probe rows or include weighted rows when the clean rows are too few.  This is
// an engineering compromise for long delay-spread geometry where a short probe
// may not contain enough clean equations to solve a useful channel anchor.
// -----------------------------------------------------------------------------

bool TurboEqualizer::weighted_rows_selected(TurboProbeRows rows) const noexcept
{
    if (rows != TurboProbeRows::automatic)
    {
        return rows == TurboProbeRows::weighted;
    }

    // Clean rows per polyphase: probe symbols whose whole regressor span
    // (precursor/2 symbols ahead, (postcursor-1)/2 behind) lies inside the
    // probe. Fewer than the minimum (known - ahead - behind < minimum) is
    // tested without the subtraction, so no count goes negative.
    const auto ahead = mCirLayout.precursor / 2U;
    const auto behind = (mCirLayout.postcursor - 1U) / 2U;
    return mPlan.known_symbols_per_probe < ahead + behind + turbo_clean_rows_minimum;
}

// -----------------------------------------------------------------------------
// TurboEqualizer::decoder_agreement
// -----------------------------------------------------------------------------
// Scores whether the SISO decoder's extrinsic opinions agree in sign with the
// channel evidence.  Around 0.5 means the decoder is no better than a coin flip.
// A high value means the channel evidence and code constraints are reinforcing
// each other.  This is mainly used for seed-frequency arbitration diagnostics.
// -----------------------------------------------------------------------------

float TurboEqualizer::decoder_agreement() const noexcept
{
    return decoder_agreement_count().ratio();
}

AgreementCount TurboEqualizer::decoder_agreement_count() const noexcept
{
    return count_decoder_agreement(mWorkspace.decoder_channel, mWorkspace.decoder_extrinsic, 0U, mBlockCount * mPlan.information_bits);
}

float AgreementCount::ratio() const noexcept
{
    // Counts over every coded bit of the burst (2^24 in about an hour at 2400 bps): the rounding
    // approx_real, not mean()'s checked as_real. Same value as mean(as_real(agree), counted).
    return counted == 0U ? 0.0F : approx_real(agreeing) / approx_real(counted);
}

AgreementCount count_decoder_agreement(std::span<const float> decoder_channel, std::span<const float> decoder_extrinsic, std::size_t first_bit, std::size_t last_bit) noexcept
{
    AgreementCount count{};
    const auto end = std::min({2U * last_bit, decoder_channel.size(), decoder_extrinsic.size()});

    for (std::size_t index = 2U * first_bit; index < end; ++index)
    {
        const auto channel = decoder_channel[index];
        const auto extrinsic = decoder_extrinsic[index];

        if (channel == 0.0F || extrinsic == 0.0F)
        {
            continue;
        }

        ++count.counted;
        count.agreeing += (channel > 0.0F) == (extrinsic > 0.0F) ? 1U : 0U;
    }

    return count;
}

// The no-prior pass over the first block from each seed-frequency source,
// scored by the decoder's agreement with its channel observations: a ramp
// tens of Hz off rotates every interpolated channel and the demapper's
// LLRs stop supporting any codeword (agreement near 0.5), while the right
// ramp decodes the block with the extrinsics siding with the observations
// on nearly every bit. The winner's block-0 pass stays memoized (the
// caller's iteration 1 continues from block 1), so the arbitration costs
// one extra no-prior pass over one block.

// -----------------------------------------------------------------------------
// TurboEqualizer::arbitrate_seed_frequency
// -----------------------------------------------------------------------------
// 50K view:
// Chooses whether to start the turbo loop using the acquisition frequency or the
// tracker's frequency.
//
// Detailed view:
// Under deep fading, either the preamble-wide acquisition frequency or the live
// tracker frequency can be wrong.  This function runs a no-prior first-block
// pass from each candidate starting frequency, decodes that block, compares
// decoder agreement scores, and keeps the better source.  The winning first
// block remains memoized so the main run can continue without wasting work.
//
// 5th-grade view:
// Two scouts disagree about where the trail starts.  Try the first few steps
// from both scouts' starting points.  Keep the scout whose path best matches
// the map.
// -----------------------------------------------------------------------------

Status TurboEqualizer::arbitrate_seed_frequency(const TurboEqualizerOptions& options, MutableBitSpan decoded, MutableIQSampleSpan equalized, TurboEqualizerResult& result) noexcept
{
    const auto saved_block_count = mBlockCount;
    mBlockCount = 1U;
    const auto coded_one = mPlan.coded_bits;

    for (std::size_t index = 0U; index < coded_one; ++index)
    {
        mWorkspace.apriori_bits[index] = 0.0F;
    }

    compute_soft_symbols(false);
    const std::array<TurboSeedFrequency, 2U> sources{TurboSeedFrequency::acquisition, TurboSeedFrequency::tracker};
    std::array<float, 2U> scores{};
    auto& seed_anchor = mWorkspace.anchors[0];

    for (std::size_t candidate = 0U; candidate < sources.size(); ++candidate)
    {
        const auto start = sources[candidate] == TurboSeedFrequency::acquisition ? mSeedAcquisitionFrequency : mSeedTrackerFrequency;
        seed_anchor.frequency = start;
        seed_anchor.next_frequency = start;
        mGainSum = 0.0F;
        mGainCount = 0U;
        const auto walked = walk_block(0U, 1U, options.reestimate, options.hold_seed_noise_iteration_one, weighted_rows_selected(options.probe_rows), equalized);
        const auto status = walked.is_ok() ? decode_iteration(decoded) : walked;

        if (!status.is_ok())
        {
            mBlockCount = saved_block_count;
            return status;
        }

        scores[candidate] = decoder_agreement();
    }

    // Ties (both sources equal, the common case on a healthy burst where the
    // tracker refined the training hypothesis) go to the tracker, which was
    // evaluated last and therefore already sits in the memo.
    const auto winner = scores[0] > scores[1] ? 0U : 1U;
    mSeedFrequencyUsed = sources[winner];
    mSeedArbitrationScore = scores[winner];
    mSeedArbitrationOther = scores[1U - winner];
    result.seed_frequency_used = mSeedFrequencyUsed;
    result.seed_arbitration_score = mSeedArbitrationScore;
    result.seed_arbitration_other = mSeedArbitrationOther;

    if (winner != sources.size() - 1U)
    {
        const auto start = sources[winner] == TurboSeedFrequency::acquisition ? mSeedAcquisitionFrequency : mSeedTrackerFrequency;
        seed_anchor.frequency = start;
        seed_anchor.next_frequency = start;
        mGainSum = 0.0F;
        mGainCount = 0U;
        const auto walked = walk_block(0U, 1U, options.reestimate, options.hold_seed_noise_iteration_one, weighted_rows_selected(options.probe_rows), equalized);

        if (!walked.is_ok())
        {
            mBlockCount = saved_block_count;
            return walked;
        }
    }

    mBlockCount = saved_block_count;
    // Block 0 of iteration 1 is now memoized for the winner; run() continues
    // from block 1 and keeps the gain accumulators.
    mCachedBlocks = 1U;
    return Status::success();
}

// -----------------------------------------------------------------------------
// TurboEqualizer::prepare_apriori
// -----------------------------------------------------------------------------
// 50K view:
// Builds the feedback that will be used by the next turbo iteration.
//
// Detailed view:
// For each repeated coded-bit copy, the next a-priori value is formed from the
// decoder extrinsic plus the other copies' channel information, excluding that
// copy's own demapper evidence.  This prevents circular reasoning.  The result
// is interleaved back into channel/symbol order so the next demapper/equalizer
// pass can use it.
//
// 5th-grade view:
// When giving a student a hint for one answer, do not just repeat that same
// student's own guess back to them.  Use the teacher's rulebook plus what the
// other copies said.
// -----------------------------------------------------------------------------

Status TurboEqualizer::prepare_apriori() noexcept
{
    const auto coded = mPlan.coded_bits;
    const auto information = mPlan.information_bits;
    const auto repetitions = mPlan.fec_pair_repetitions;

    for (std::size_t block = 0U; block < mBlockCount; ++block)
    {
        // Copy i's a-priori is everything known about its coded bit except
        // its own observation: the decoder extrinsic plus the OTHER copies'
        // demapper extrinsics (the combined decoder input minus copy i).
        for (std::size_t index = 0U; index < information; ++index)
        {
            for (std::size_t repeat = 0U; repeat < repetitions; ++repeat)
            {
                for (std::size_t position = 0U; position < 2U; ++position)
                {
                    const auto coded_index = index * 2U * repetitions + repeat * 2U + position;
                    const auto decoder_index = 2U * (block * information + index) + position;
                    // Damp only the decoder extrinsic (turbo feedback); the
                    // channel evidence and the other copies' demapper extrinsics
                    // (decoder_channel - coded_extrinsic) pass through at full
                    // weight. mExtrinsicDamping is 1.0 by default (no change).
                    mWorkspace.coded_apriori[coded_index] =
                        mExtrinsicDamping * mWorkspace.decoder_extrinsic[decoder_index] + mWorkspace.decoder_channel[decoder_index] - mWorkspace.coded_extrinsic[block * coded + coded_index];
                }
            }
        }

        const auto status =
            body_interleave_soft(std::span<const float>{mWorkspace.coded_apriori}.first(coded), mWorkspace.interleaver_scratch, mWorkspace.apriori_bits.subspan(block * coded, coded), mInterleaver);

        if (!status.is_ok())
        {
            return status;
        }
    }

    return Status::success();
}

// -----------------------------------------------------------------------------
// TurboEqualizer::run
// -----------------------------------------------------------------------------
// 50K view:
// This is the main turbo loop.
//
// Detailed view:
// run() validates the requested block count and output buffers, freezes the
// input stream pointers for this pass, selects the seed frequency, then iterates:
//
//   1. set first-iteration priors to zero or use prepared feedback,
//   2. compute soft expected symbols,
//   3. walk/equalize every requested block,
//   4. SISO-decode the whole transmission,
//   5. report diagnostics,
//   6. stop if hard decisions stopped changing,
//   7. prepare a-priori feedback for the next iteration.
//
// Iteration-1 block results may be memoized across growing burst searches.
//
// 5th-grade view:
// This function keeps doing "clean the signal, check the secret code rules,
// feed the better hints back" until either the answer stops changing or the
// allowed number of tries is used up.
// -----------------------------------------------------------------------------

Status TurboEqualizer::run(IQSampleSpan half_symbols, std::size_t first_body_symbol, BitSpan preamble_tail_tribits, std::size_t block_count, const TurboEqualizerOptions& options,
                           MutableBitSpan decoded, MutableIQSampleSpan equalized, TurboEqualizerResult& result) noexcept
{
    result = TurboEqualizerResult{};

    if (!mConfigured)
    {
        return {StatusCode::invalid_configuration, "turbo equalizer is not configured"};
    }

    if (block_count == 0U || block_count > mLayout.blocks || options.iterations == 0U)
    {
        return {StatusCode::invalid_argument, "turbo equalizer run request is invalid"};
    }

    const auto symbols_used = block_count * mPlan.transmitted_symbols;
    const auto information_used = block_count * mPlan.information_bits;

    if (half_symbols.size() < (first_body_symbol + symbols_used) * 2U)
    {
        return {StatusCode::invalid_argument, "turbo equalizer stream does not cover the requested blocks"};
    }

    if (decoded.size() < information_used || equalized.size() < symbols_used)
    {
        return {StatusCode::buffer_too_small, "turbo equalizer output buffers are too small"};
    }

    mHalfSymbols = half_symbols;
    mFirstBodySymbol = first_body_symbol;
    mPreambleTail = preamble_tail_tribits;
    mBlockCount = block_count;
    mProbeNoiseTracking = options.probe_noise_tracking;
    mExtrinsicDamping = options.extrinsic_damping <= 0.0F ? 1.0F : options.extrinsic_damping > 1.0F ? 1.0F : options.extrinsic_damping;
    mLogMap = options.log_map;
    mGenieDataAidedCe = options.genie_data_aided_ce && !options.genie_reference.empty();
    mGenieReference = options.genie_reference;
    mGenieRejectWrong = options.genie_reject_wrong && !options.genie_reference.empty();
    mGenieSupport = options.genie_support && !options.genie_support_mask.empty();
    mGenieSupportMask = options.genie_support_mask;
    mEivChannelEstimation = options.eiv_channel_estimation;
    mEivUniformWeight = options.eiv_uniform_weight;
    mCirSmoothing = options.cir_smoothing <= 0.0F ? 0.0F : options.cir_smoothing > 0.95F ? 0.95F : options.cir_smoothing;
    mCirSmoothingAdaptive = options.cir_smoothing_adaptive < 0.0F ? 0.0F : options.cir_smoothing_adaptive;
    mCirSmoothingNoiseAware = options.cir_smoothing_noise_aware;
    mCirSmoothingCutoff = options.cir_smoothing_cutoff < 0.0F ? 0.0F : options.cir_smoothing_cutoff;
    mCirRobust = options.cir_robust <= 0.0F ? 0.0F : options.cir_robust;
    mErasureMask = options.erasure_mask;
    mGeniePhysInject = options.genie_phys_inject && !options.genie_phys_channel.empty();
    mGeniePhysChannel = options.genie_phys_channel;
    mGeniePhysTheta = options.genie_phys_theta;
    mGeniePhysForceFrame = options.genie_phys_force_frame;
    mGeniePhysFrequency = options.genie_phys_frequency;
    // G-phys: overwrite the preamble seed (anchor 0) taps with the injected
    // projection too, so the whole burst is equalized against the physical
    // channel. solve_anchor handles anchors >= 1; this covers anchor 0, whose
    // taps configure() set from acquisition. The seed CIR is re-referenced into
    // this run's carrier frame (exp(j*(theta_clean_0 - theta_noisy_seed))) when
    // genie_phys_theta is supplied, matching solve_anchor's per-anchor rotation.
    if (mGeniePhysInject && cir_maximum_taps <= mGeniePhysChannel.size())
    {
        const auto seed_truth = mGeniePhysChannel.subspan(0U, cir_maximum_taps);
        const auto seed_rotation = mGeniePhysTheta.empty() ? IQSample{1.0F, 0.0F} : std::polar(1.0F, mGeniePhysTheta[0] - mWorkspace.anchors[0].theta_start);

        for (std::size_t index = 0U; index < cir_maximum_taps; ++index)
        {
            mWorkspace.anchor_channel[index] = seed_truth[index] * seed_rotation;
        }
    }
    const auto coded_used = block_count * mPlan.coded_bits;
    // The seed anchor's ramp (see TurboSeedFrequency). A memoized pass
    // continues from the source the first pass settled on.
    bool arbitrated_this_call = false;

    if (mCachedBlocks == 0U)
    {
        auto& seed_anchor = mWorkspace.anchors[0];
        const auto single = options.seed_frequency == TurboSeedFrequency::acquisition ? mSeedAcquisitionFrequency : mSeedTrackerFrequency;
        seed_anchor.frequency = single;
        seed_anchor.next_frequency = single;
        mSeedFrequencyUsed = options.seed_frequency == TurboSeedFrequency::acquisition ? TurboSeedFrequency::acquisition : TurboSeedFrequency::tracker;
        mSeedArbitrationScore = 0.0F;
        mSeedArbitrationOther = 0.0F;

        if (options.seed_frequency == TurboSeedFrequency::arbitrate)
        {
            const auto status = arbitrate_seed_frequency(options, decoded, equalized, result);

            if (!status.is_ok())
            {
                return status;
            }

            arbitrated_this_call = true;
        }
    }

    result.seed_frequency_used = mSeedFrequencyUsed;
    result.seed_arbitration_score = mSeedArbitrationScore;
    result.seed_arbitration_other = mSeedArbitrationOther;

    for (std::size_t iteration = 1U; iteration <= options.iterations; ++iteration)
    {
        if (iteration == 1U)
        {
            for (std::size_t index = 0U; index < coded_used; ++index)
            {
                mWorkspace.apriori_bits[index] = 0.0F;
            }
        }

        compute_soft_symbols(iteration >= 2U);
        float variance_sum{};
        std::size_t variance_count{};
        const auto frame_symbols = mPlan.frame_symbols();

        for (std::size_t index = 0U; index < symbols_used; ++index)
        {
            if ((index % mPlan.transmitted_symbols) % frame_symbols < mPlan.unknown_symbols_per_probe)
            {
                variance_sum += mWorkspace.symbol_variance[index];
                ++variance_count;
            }
        }

        // The gain report covers every block this pass equalized; a memoized
        // iteration-1 pass keeps accumulating across calls (it equalizes only
        // the new blocks), so the average stays over all memoized blocks.
        if (iteration >= 2U || (mCachedBlocks == 0U && !arbitrated_this_call))
        {
            mGainSum = 0.0F;
            mGainCount = 0U;
        }

        for (std::size_t block = 0U; block < block_count; ++block)
        {
            if (iteration == 1U && block < mCachedBlocks)
            {
                continue;
            }

            const auto walked = walk_block(block, iteration, options.reestimate, options.hold_seed_noise_iteration_one, weighted_rows_selected(options.probe_rows), equalized);

            if (!walked.is_ok())
            {
                // A pass that failed part-way has half-rewritten the
                // workspace, so none of it stays memoized.
                mCachedBlocks = 0U;
                return walked;
            }
        }

        mCachedBlocks = iteration == 1U ? std::max(mCachedBlocks, block_count) : 0U;
        const auto status = decode_iteration(decoded);

        if (!status.is_ok())
        {
            return status;
        }

        std::size_t changed{};

        for (std::size_t index = 0U; index < information_used; ++index)
        {
            changed += iteration == 1U || mWorkspace.previous_decoded[index] != decoded[index] ? 1U : 0U;
            mWorkspace.previous_decoded[index] = decoded[index];
        }

        result.iterations_run = iteration;
        result.changed_bits = changed;

        if (options.observer != nullptr)
        {
            TurboIterationReport report{};
            report.iteration = iteration;
            report.blocks = block_count;
            report.changed_bits = changed;
            // Both counts run over every symbol of the burst (past 2^24 within hours): the
            // rounding approx_real, not mean()'s checked as_real; same values as mean().
            report.mean_apriori_variance = variance_count == 0U ? 1.0F : variance_sum / approx_real(variance_count);
            report.mean_symbol_gain = mGainCount == 0U ? 0.0F : mGainSum / approx_real(mGainCount);
            report.decoder_agreement = decoder_agreement();
            report.equalized = IQSampleSpan{equalized.data(), symbols_used};
            report.decoded = BitSpan{decoded.data(), information_used};
            const auto anchors_used = 1U + block_count * mLayout.frames_per_block;
            report.anchors = std::span<const TurboAnchor>{mWorkspace.anchors.data(), anchors_used};
            report.anchor_channel = std::span<const IQSample>{mWorkspace.anchor_channel.data(), anchors_used * cir_maximum_taps};
            report.anchor_taps = cir_maximum_taps;
            report.support = mCirLayout.support;
            report.frames_per_block = mLayout.frames_per_block;
            options.observer->on_iteration(report);
        }

        if (iteration >= 2U && changed == 0U)
        {
            result.early_exit = true;
            break;
        }

        if (iteration < options.iterations)
        {
            const auto prepared = prepare_apriori();

            if (!prepared.is_ok())
            {
                return prepared;
            }
        }
    }

    return Status::success();
}

#endif // M110_BODY_RECEIVER_CIR_ENGINE

} // namespace modem::m110a
