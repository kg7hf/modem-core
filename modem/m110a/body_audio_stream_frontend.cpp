// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

/*
================================================================================
body_audio_stream_frontend.cpp - streaming matched filter + early-late timing
================================================================================
The streaming twin of matched_filter_and_recover_timing (synchronization.cpp):
complex-mix each 48 kHz sample against the 1800 Hz carrier into a ring, RRC matched-
filter (161 taps, rolloff 0.35), and run an early-late timing loop. All state
is retained across calls, so the recovered symbols are INVARIANT to how the sample
stream is split into blocks. The timing position is a rebased integer+fraction pair
(precision over a long capture). There is no whole-buffer phase search; the loop pulls in
during the preamble, and an optional windowed phase search (set_phase_search), which
the receiver runs while it searches and acquires, keeps a loop started near half a symbol
off the peaks from hanging there for about 2000 symbols, longer than a short-interleave
preamble: it moves the loop half a symbol, onto the peaks. Also driven by the owner: the
type-2 rate integrator (configure_timing_tracker, set_timing_rate_mode), bounded
around a rate center, and the half-symbol move back when acquisition chose the early half
(select_early_half). The audio is conditioned upstream: on the hosts ReceiveInputStage
(receive_input_stage.cpp) runs the band-limiting pre-filter and the CW canceller once per
source, ahead of the capture ring and of every receiver.
  INPUT  : SampleSpan captured audio.
  OUTPUT : BodyFrontendSymbol {early, on_time} per symbol (T/2 pair).
Teaching walkthrough: modem/m110a/audio-front-end-explainer.md
================================================================================
*/

#include "modem/m110a/body_audio_stream_frontend.hpp"

#include "modem/common/convert.hpp"
#include "modem/common/dsp/timing_recovery.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>

#include "modem/common/status.hpp"
namespace modem::m110a
{

using ::modem::common::approx_real;
using ::modem::common::as_real;
using ::modem::common::clamp_to_size;
using ::modem::common::floor_to;
using ::modem::common::IQSample;
using ::modem::common::make_root_raised_cosine_taps;
using ::modem::common::ring_slot;
using ::modem::common::round_to;
using ::modem::common::SampleSpan;
using ::modem::common::Status;
using ::modem::common::StatusCode;
using ::modem::common::timing_error_normalization;

// A sample at magnitude 0.999 or more counts as clipped (clipped_samples); full scale is 1.0.
constexpr float clip_threshold = 0.999F;
// The phase search's off-time energy is the mean of the early and late points.
constexpr float off_time_points = 2.0F;

// -----------------------------------------------------------------------------
// BodyAudioStreamFrontend::initialize  (build the matched filter and set the loop)
// -----------------------------------------------------------------------------
// 50K view: Builds the receive filter for the given rolloff, sets the proportional loop's
//   gain and step limit, and starts a fresh stream.
// Detailed view: Rejects a gain that is negative or NaN, and a step limit that is not
//   positive (NaN included), with invalid_argument. Builds the matched_filter_taps (161)
//   root-raised-cosine taps for receive_rolloff with make_root_raised_cosine_taps
//   (energy-normalized) and returns its status if it fails. Then stores the gain and the
//   step limit, marks the object initialized and calls reset(). The detector and the
//   tracker are configured by their own calls, which persist across this one;
//   configure_timing_tracker clamps its rates to the step limit set here, so it comes after.
// 5th-grade view: Cut the listening filter to shape and set how far the tap may move on
//   each beat.
// -----------------------------------------------------------------------------
Status BodyAudioStreamFrontend::initialize(float timing_loop_gain, float maximum_timing_step, float receive_rolloff) noexcept
{
    if (!(timing_loop_gain >= 0.0F) || !(maximum_timing_step > 0.0F))
    {
        return {StatusCode::invalid_argument, "invalid streaming front-end timing configuration"};
    }

    const auto taps_status = make_root_raised_cosine_taps(body_audio_samples_per_symbol, receive_rolloff, mTaps);

    if (!taps_status.is_ok())
    {
        return taps_status;
    }

    mTimingLoopGain = timing_loop_gain;
    mMaximumTimingStep = maximum_timing_step;
    mInitialized = true;
    reset();
    return Status::success();
}

// -----------------------------------------------------------------------------
// BodyAudioStreamFrontend::reset  (start a new stream epoch)
// -----------------------------------------------------------------------------
// 50K view: Starts over for a new stream (the owner calls it on a capture discontinuity and
//   when a burst is aborted): everything that depends on the audio so far is cleared, and
//   the configuration stays.
// Detailed view: Clears the baseband ring and the sample, symbol and clip counts, sets the
//   carrier index to 0 and puts the first on-time point at timing_start_sample (170: the
//   filter's full length plus half a symbol) with no fraction. Holds the rate integrator
//   (set_timing_rate_mode(held): the rate goes to the center and the running mean is
//   marked); the gain, bound, center and detector persist. Turns the phase search off and
//   clears its window, and clears the Gardner detector's previous on-time sample. The phase
//   search's move count is kept. The symbol count restarts at zero, so an owner that keeps
//   absolute symbol indices across a reset keeps its own count (see select_early_half).
// 5th-grade view: Wipe the slate and put your finger back at the start.
// -----------------------------------------------------------------------------
void BodyAudioStreamFrontend::reset() noexcept
{
    mBasebandRing.fill(IQSample{});
    mWrittenSamples = 0U;
    mCarrierIndex = 0U;
    mSymbolsProduced = 0U;
    mPositionSample = timing_start_sample;
    mPositionFraction = 0.0F;
    // The type-2 rate integrator is held at its center (zero by default) until the owner has it
    // track a preamble (set_timing_rate_mode); the configured gain, bound and center persist.
    set_timing_rate_mode(TimingRateMode::held);
    mPhaseSearch = false;
    mPhaseOnEnergy = 0.0F;
    mPhaseOffEnergy = 0.0F;
    mPhaseWindowSymbols = 0U;
    mPhaseWindowsOff = 0U;
    mPhaseFastGain = false;
    mClippedSamples = 0U;
    mPreviousOnTime = IQSample{};
    mHasPreviousOnTime = false;
    mTimingEnergyMean = 0.0F;
}

// -----------------------------------------------------------------------------
// BodyAudioStreamFrontend::configure_timing_tracker  (the type-2 loop's gain, bound and center)
// -----------------------------------------------------------------------------
// 50K view: Adds a rate integrator to the proportional timing loop (flag-gated, default off).
//   The baseline loop is proportional-only (type-1): under a constant sample-clock (ppm)
//   offset it settles at a standing timing-phase error, and at large ppm (as the required
//   error approaches the edge of the detector's S-curve) it can no longer hold it; timing
//   slips, the T/2 CIR walks off the eye, and decode fails past about +/-500-800 ppm (worse
//   on longer bursts, because the slip is cumulative). The integrator (the same structure as
//   the decision-directed carrier PLL, CarrierTracker) absorbs the ppm as a standing
//   samples-per-symbol rate with zero steady-state timing error, extending clock tolerance
//   to >= +/-1000 ppm.
// Detailed view: integral_gain 0, a negative gain, or enabled false sets the gain to 0, and
//   process() stays byte for byte the type-1 loop. rate_bound caps what the integrator can
//   learn, in samples per symbol beyond 20 (100 ppm is 0.002): by default the per-symbol
//   step budget (0.20, 10,000 ppm: the product's loop unchanged); it is clamped to that
//   budget, and a bound that is not positive fixes the integrator at the center. The bound
//   is the tools' experiment on what a rate learned through fading may reach: the live
//   tracker walked to -0.025 samples per symbol (1250 ppm) on fading NVIS 300L bursts whose
//   capture clocks are tens of ppm, and the owner's judgement of the rate does not run
//   before 20 s, so on a short burst the integrator runs unjudged at full gain to the end.
//   rate_center is the rate the integrator holds at and starts tracking from, with the
//   bound around it (both ends inside the step budget); it is clamped to the budget, and 0
//   if it is not finite. Zero by default (held is then the type-1 loop, byte for byte); an
//   input's known clock makes held a loop that follows that clock (lane B of the two-lane
//   receiver: a 60 ppm capture clock held at zero drifts about six symbols over a 40 s
//   burst, and the equalizer's support never re-centres). The rate is set to the center at
//   once. The per-symbol correction keeps its own step clamp whatever the bound. The
//   configuration persists across reset(); the integrator itself integrates only while the
//   owner has it tracking (set_timing_rate_mode), stands while frozen, and stands at the
//   center while held. Call after initialize(): the clamps read its step limit.
// 5th-grade view: Give the tapper a helper who learns how fast the sender's clock runs: how
//   quickly the helper learns, where the guess starts, and how far it may wander from there.
// -----------------------------------------------------------------------------
void BodyAudioStreamFrontend::configure_timing_tracker(bool enabled, float integral_gain, float rate_bound, float rate_center) noexcept
{
    // integral_gain 0 (or disabled) => type-1 (byte-exact shipped loop).
    mTimingIntegralGain = (enabled && integral_gain > 0.0F) ? integral_gain : 0.0F;
    mTimingRateBound = rate_bound > 0.0F ? std::min(rate_bound, mMaximumTimingStep) : 0.0F;
    mTimingRateCenter = std::isfinite(rate_center) ? std::clamp(rate_center, -mMaximumTimingStep, mMaximumTimingStep) : 0.0F;
    mTimingRate = mTimingRateCenter;
}

// -----------------------------------------------------------------------------
// BodyAudioStreamFrontend::timing_rate_mean  (the integrator's mean rate since the mark)
// -----------------------------------------------------------------------------
// 50K view: The mean of the integrator's rate over the symbols produced since the last mark,
//   which is what the owner judges the clock by: through fading the instantaneous rate
//   swings with the path walk while its mean over tens of seconds stays near the clock
//   offset.
// Detailed view: process() adds the rate, as a fixed-point integer (rate x 2^20,
//   timing_rate_mean_scale), to a 64-bit sum for every symbol it produces on the type-2
//   path (a held integrator at a zero center adds nothing), so a window of 10^5 symbols
//   loses nothing to float rounding; this divides the sum by the scale and the count. 0
//   with no symbol since the mark. Measured through pathsim on 75L at 2 dB under Watterson
//   1 ms / 0.5 Hz: the rate 5 s in ranged 0.0005-0.0130 for a true 350 ppm clock and
//   0.0008-0.0113 for none, while the mean over 5-40 s stayed at or below 0.0018 with no
//   clock and at or above 0.0052 for 250-500 ppm clocks.
// 5th-grade view: Average the helper's guesses over a long time: one guess wobbles, the
//   average does not.
// -----------------------------------------------------------------------------
float BodyAudioStreamFrontend::timing_rate_mean() const noexcept
{
    // The sum is at most 2^20 x 0.2 x 2^32 and the rounding of its float image (past
    // 2^24) is far below the rate's own resolution.
    return mTimingRateSamples == 0U ? 0.0F : approx_real(mTimingRateSum) / (timing_rate_mean_scale * as_real(mTimingRateSamples));
}

// -----------------------------------------------------------------------------
// BodyAudioStreamFrontend::filtered_at  (the matched filter's output at one sample)
// -----------------------------------------------------------------------------
// 50K view: The RRC matched filter, evaluated only at the samples the interpolator reads:
//   with the early-late detector a symbol costs 6 x 161 = 966 tap products (three points,
//   two filter outputs each) instead of 20 x 161 = 3220 to filter every sample.
// Detailed view: A causal convolution over the baseband ring: the sum over tap k of
//   mTaps[k] x ring[sample_index - k], for up to matched_filter_taps taps. Taps reaching
//   before sample zero are skipped (clamp_to_size(sample_index + 1, taps)), the same
//   start-of-stream truncation as the batch matched filter, so the values are those a full
//   filter run gives at the same points. The static_assert beside raw_ring_size proves the
//   ring still holds the deepest sample read.
// 5th-grade view: Only listen closely at the moments you are going to check.
// -----------------------------------------------------------------------------
IQSample BodyAudioStreamFrontend::filtered_at(std::uint64_t sample_index) const noexcept
{
    // Causal convolution with the same start-of-stream truncation as the
    // batch matched filter: taps reaching before sample zero are skipped.
    const auto available = clamp_to_size(sample_index + 1U, matched_filter_taps);
    IQSample sum{};

    for (std::size_t tap = 0U; tap < available; ++tap)
    {
        sum += mTaps[tap] * mBasebandRing[ring_slot<raw_ring_size>(sample_index - tap)];
    }

    return sum;
}

// -----------------------------------------------------------------------------
// BodyAudioStreamFrontend::interpolate_at  (the filter's output between two samples)
// -----------------------------------------------------------------------------
// 50K view: The matched-filter output at a fractional sample position, for the loop's
//   early, on-time and late points.
// Detailed view: A straight line between filtered_at(n) and filtered_at(n + 1):
//   y(n + mu) = y[n] + mu x (y[n + 1] - y[n]), 0 <= mu < 1. It reads one sample past n,
//   which is why process() waits for position + half + 2 samples before it produces a
//   symbol.
// 5th-grade view: Halfway between two marks on a ruler, read halfway between their numbers.
// -----------------------------------------------------------------------------
IQSample BodyAudioStreamFrontend::interpolate_at(std::uint64_t sample_index, float fraction) const noexcept
{
    const auto lower = filtered_at(sample_index);
    const auto upper = filtered_at(sample_index + 1U);
    return lower + fraction * (upper - lower);
}

// -----------------------------------------------------------------------------
// BodyAudioStreamFrontend::select_early_half  (move the symbol grid back half a symbol)
// -----------------------------------------------------------------------------
// 50K view: Acquisition correlated the preamble on both halves of the T/2 pairs and the
//   early half won; this moves the loop so every pair from here on is on the winning grid
//   (the on-time point moves to where the early point was).
// Detailed view: Moves the next decision point back half_symbol_samples (10 samples, T/2),
//   keeping the fraction, so the next symbol's early point lands where the last symbol's
//   on-time point was and that point is produced twice; the owner skips the duplicate
//   (BodyReceiveTimingAlignment). Clears the Gardner detector's previous on-time sample and
//   the phase search's window sums and off-window count, which were read on the old grid.
//   Returns symbols_produced(), the index of the first symbol on the moved grid, counted in
//   this front end's epoch: reset() restarts it at zero on a capture discontinuity or an
//   abort, while the owner's ring and tap indices keep counting from the start of the
//   stream, so an owner with absolute indices uses its own next index as the seam
//   (BodyReceiveStream::select_candidate_half). The owner calls it at most once per burst,
//   when it commits a preamble found on the early half, so symbols have been produced.
// 5th-grade view: You found you had been tapping half a beat late; move your finger back
//   half a beat once, and keep tapping from there.
// -----------------------------------------------------------------------------
std::uint64_t BodyAudioStreamFrontend::select_early_half() noexcept
{
    mPositionSample -= half_symbol_samples;
    mHasPreviousOnTime = false;
    mPhaseOnEnergy = 0.0F;
    mPhaseOffEnergy = 0.0F;
    mPhaseWindowSymbols = 0U;
    mPhaseWindowsOff = 0U;
    return mSymbolsProduced;
}

// -----------------------------------------------------------------------------
// BodyAudioStreamFrontend::process  (audio in, T/2 symbol pairs out)
// -----------------------------------------------------------------------------
// 50K view: Mixes each sample of a block to baseband into the ring, then produces every
//   symbol whose late point the ring now covers, running the timing loop once per symbol.
//   All state stays in the object, so the symbols are the same, bit for bit, however the
//   stream is cut into blocks.
// Detailed view: (1) Checks: not initialized returns unavailable; a block of more than
//   maximum_block_samples, or an output with room for fewer than block / 20 + 2 symbols
//   (timing corrections can slide one extra symbol into a block), returns invalid_argument.
//   (2) Per sample: count it as clipped at clip_threshold or more; write
//   2 x sample x conj(body_carrier_table[n mod 80]) into the ring (the factor 2 makes the
//   baseband term the symbol's own amplitude; the image at 3600 Hz is left for the filter
//   to remove); advance the carrier index, wrapping at 80. (3) While the late point's
//   lookahead exists (position + half + 2 <= samples written) and the output has room:
//   interpolate the early and on-time points at position - 10 and position, with the same
//   fraction, and emit {early, on_time}; the early-late detector also interpolates the late
//   point at position + 10, and the Gardner detector reads the previous on-time sample
//   instead. The error is
//   normalized by the energy of the points it read, never by less than a fixed fraction of
//   that energy's running mean (timing_error_normalization). With the
//   phase search on, the symbol adds to the window's sums, and a window's end may move the
//   loop half a symbol and sets the next window's gain (set_phase_search). The correction
//   is the type-1 expression, clamp(gain x error / energy, +-step), or, with the tracker
//   configured and not held at a zero center, the type-2 one: while tracking the rate first
//   integrates the normalized error at the integral gain, clamped to the bound around the
//   center inside the step budget; the rate is added to the running mean's sum; and the
//   correction is clamp(gain x normalized error + rate, +-step). The fraction gains 20 plus
//   the correction plus any phase move, and its whole part moves into the sample count, so
//   the position keeps its precision over a long capture.
// 5th-grade view: Take the whistle out of every sample as it comes in; whenever there is
//   enough sound past the next beat, read the beat and nudge the tap earlier or later.
// -----------------------------------------------------------------------------
Status BodyAudioStreamFrontend::process(SampleSpan captured, std::span<BodyFrontendSymbol> output, std::size_t& produced) noexcept
{
    produced = 0U;

    if (!mInitialized)
    {
        return {StatusCode::unavailable, "streaming front end is not initialized"};
    }

    if (captured.size() > maximum_block_samples || output.size() < captured.size() / body_audio_samples_per_symbol + 2U)
    {
        return {StatusCode::invalid_argument, "streaming front-end block buffers are invalid"};
    }

    for (const auto sample : captured)
    {
        if (std::fabs(sample) >= clip_threshold)
        {
            ++mClippedSamples;
        }

        // The CW canceller no longer sits here: ReceiveInputStage conditions the audio once per
        // source (the band-limiting pre-filter, then the CW canceller), ahead of the capture
        // ring and of every receiver, so what this front end mixes is already what the
        // routes will read.
        const float mixed_input = sample;

        // Mix down with the conjugate carrier: the table entry for this sample number mod 80.
        mBasebandRing[ring_slot<raw_ring_size>(mWrittenSamples)] = 2.0F * mixed_input * std::conj(body_carrier_table[mCarrierIndex]);
        ++mWrittenSamples;

        // The carrier index is the sample number mod 80, kept as a wrapping counter: a 64-bit
        // remainder per sample would be a library call on a part without a 64-bit divider.
        if (++mCarrierIndex == body_carrier_period_samples)
        {
            mCarrierIndex = 0U;
        }
    }

    // The late interpolation point reads filtered samples up to
    // position + half + 1, so a symbol is ready once that lookahead exists.
    while (mPositionSample + half_symbol_samples + 2U <= mWrittenSamples && produced < output.size())
    {
        const auto early = interpolate_at(mPositionSample - half_symbol_samples, mPositionFraction);
        const auto on_time = interpolate_at(mPositionSample, mPositionFraction);
        output[produced].early = early;
        output[produced].on_time = on_time;
        ++produced;
        ++mSymbolsProduced;

        float timing_error = 0.0F;
        float energy = 0.0F;
        float off_time_energy = 0.0F;
        if (mTimingDetector == TimingDetector::gardner)
        {
            // Gardner needs no late sample, so it is not interpolated. The first symbol has no
            // previous on-time sample, so it contributes no error.
            timing_error = mHasPreviousOnTime ? gardner_timing_error(mPreviousOnTime, on_time, early) : 0.0F;
            energy = std::norm(mPreviousOnTime) + std::norm(on_time) + std::norm(early);
            off_time_energy = std::norm(early);
            mPreviousOnTime = on_time;
            mHasPreviousOnTime = true;
        }
        else
        {
            const auto late = interpolate_at(mPositionSample + half_symbol_samples, mPositionFraction);
            timing_error = early_late_timing_error(early, on_time, late);
            energy = std::norm(early) + std::norm(on_time) + std::norm(late);
            off_time_energy = (std::norm(early) + std::norm(late)) / off_time_points;
        }
        // The level-invariant energy floor of the whole-capture loop (timing_error_normalization,
        // timing_recovery.hpp).
        const auto normalization = timing_error_normalization(energy, mTimingEnergyMean);

        // The phase search (set_phase_search): more energy half a symbol off the loop's
        // points than on them, summed over a window, is the signature of a loop hung half a
        // symbol off the peaks; it is moved half a symbol forward, onto them.
        float phase_move = 0.0F;
        if (mPhaseSearch)
        {
            mPhaseOnEnergy += std::norm(on_time);
            mPhaseOffEnergy += off_time_energy;

            if (++mPhaseWindowSymbols >= phase_search_window_symbols)
            {
                mPhaseWindowsOff = mPhaseOffEnergy > mPhaseOnEnergy * (1.0F + phase_search_margin) ? mPhaseWindowsOff + 1U : 0U;
                mPhaseFastGain = mPhaseOffEnergy > mPhaseOnEnergy * phase_search_fast_gain_ratio;

                if (mPhaseWindowsOff >= 2U)
                {
                    phase_move = as_real(half_symbol_samples);
                    ++mPhaseSearchMoves;
                    mPhaseWindowsOff = 0U;
                }

                mPhaseOnEnergy = 0.0F;
                mPhaseOffEnergy = 0.0F;
                mPhaseWindowSymbols = 0U;
            }
        }

        // The fast gain runs only while the search is on and the last window read clearly off
        // the peaks; otherwise the tracking gain.
        const auto loop_gain = mPhaseSearch && mPhaseFastGain ? phase_search_loop_gain : mTimingLoopGain;
        float correction = 0.0F;
        if (mTimingIntegralGain > 0.0F && (mTimingRateMode != TimingRateMode::held || mTimingRateCenter != 0.0F))
        {
            // Type-2 loop (flag-gated, and only while the owner has it tracking or frozen, or
            // held at a non-zero center): the rate integrator carries a constant ppm clock
            // offset so the proportional term only nulls residual jitter; the on-time point
            // stays eye-centered at large ppm instead of settling at a standing early-late
            // offset (type-1) that the loop eventually cannot hold. Same integrate-then-advance
            // form as CarrierTracker::update; mTimingRate is clamped to the rate bound around
            // the center, inside the step budget. The default bound is the per-symbol step
            // budget (>> any realistic ppm rate), which bounds the value only; a tighter bound
            // (configure_timing_tracker) is the tools' experiment on what a rate learned
            // through fading may reach. Otherwise what keeps idle noise from winding it up is
            // the hold in search, and what keeps a rate learned under a fade from costing a
            // body is the owner's retire rule. Frozen (the bench's oracle) or held, the
            // rate stands.
            const auto normalized_error = timing_error / normalization;

            if (mTimingRateMode == TimingRateMode::tracking)
            {
                mTimingRate = std::clamp(mTimingRate + mTimingIntegralGain * normalized_error, std::max(mTimingRateCenter - mTimingRateBound, -mMaximumTimingStep),
                                         std::min(mTimingRateCenter + mTimingRateBound, mMaximumTimingStep));
            }

            // The running mean's sum (timing_rate_mean), in fixed point.
            mTimingRateSum += round_to<std::int64_t>(mTimingRate * timing_rate_mean_scale);
            ++mTimingRateSamples;

            correction = std::clamp(loop_gain * normalized_error + mTimingRate, -mMaximumTimingStep, mMaximumTimingStep);
        }
        else
        {
            // Type-1 (default, and the type-2 tracker while held at zero): byte-for-byte the
            // shipped proportional-only expression.
            correction = std::clamp(loop_gain * timing_error / normalization, -mMaximumTimingStep, mMaximumTimingStep);
        }
        // One symbol on, plus the correction and any phase move; the whole part goes into the
        // sample count, so the fraction keeps its precision over a long capture.
        mPositionFraction += as_real(body_audio_samples_per_symbol) + correction + phase_move;
        const auto whole = std::floor(mPositionFraction);
        mPositionSample += floor_to<std::uint64_t>(whole); // whole is already integral and positive
        mPositionFraction -= whole;
    }

    return Status::success();
}

} // namespace modem::m110a
