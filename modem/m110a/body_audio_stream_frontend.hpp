// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

#include "modem/common/status.hpp"
#include "modem/common/types.hpp"
#include "modem/m110a/body_waveform.hpp"

#include <algorithm>
#include <array>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <span>

// =============================================================================
// body_audio_stream_frontend.hpp - streaming matched filter + early-late timing
// =============================================================================
// The streaming front end: 1800 Hz mix, RRC matched filter, fractional timing,
// block-split invariant. Emits BodyFrontendSymbol {early, on_time} T/2 pairs. The
// streaming twin of matched_filter_and_recover_timing.
// Its owner (BodyReceiveStream) drives three optional pieces: the phase search while it looks
// for and acquires a preamble, the type-2 rate integrator with its bound and center
//, and the half-symbol move back when acquisition chose the early half
// (select_early_half). On the hosts the audio arrives conditioned: ReceiveInputStage
// runs the band-limiting pre-filter and the CW canceller ahead of this front end, once per
// audio source.
// Teaching walkthrough: modem/m110a/audio-front-end-explainer.md
// =============================================================================

namespace modem::m110a
{

using ::modem::common::IQSample;
using ::modem::common::SampleSpan;
using ::modem::common::Status;

// One recovered channel symbol from the streaming front end: the half-symbol
// sample T/2 before the decision point and the on-time decision sample, in
// the [early, on_time] order matched_filter_and_recover_timing emits.
struct BodyFrontendSymbol
{
    IQSample early{};
    IQSample on_time{};
};

// -----------------------------------------------------------------------------
// early_late_timing_error  (the shipped timing-error detector, one symbol)
// -----------------------------------------------------------------------------
// 50K view: The early-late timing error for one symbol: which way the pulse peak lies from
//   the on-time sample, the signal the timing loop steers by.
// Detailed view: Re{(late - early) * conj(on_time)}: the samples half a symbol late and half
//   a symbol early, differenced and weighted by the on-time sample. Positive when the pulse
//   peak lies after the on-time sample, so the loop samples later; negative when it lies
//   before. Its mean is zero on the peaks and also half a symbol off them, between two
//   peaks: the unstable zero the phase search moves a loop off (set_phase_search).
//   Multiplying by the conjugate makes the result independent of the carrier phase, so the
//   loop runs before the carrier is tracked. process() divides it by the three points'
//   energy before it applies the gain.
// 5th-grade view: Listen just before and just after the beat; if the "after" side is
//   louder, tap a little later next time.
// -----------------------------------------------------------------------------
[[nodiscard]] inline float early_late_timing_error(IQSample early, IQSample on_time, IQSample late) noexcept
{
    return std::real((late - early) * std::conj(on_time));
}

// -----------------------------------------------------------------------------
// gardner_timing_error  (the alternative timing-error detector, one symbol)
// -----------------------------------------------------------------------------
// 50K view: Gardner's timing error for one symbol (TimingDetector::gardner): the same
//   steering signal as the early-late error, from points the loop reads anyway, with no
//   late sample.
// Detailed view: Re{(previous_on_time - on_time) * conj(early)}: the previous on-time
//   sample minus this one, weighted by the sample half a symbol before this on-time (the
//   early sample, which sits between the two on-time samples). It needs no late sample, so
//   process() interpolates two points a symbol instead of three. Like the early-late error
//   it is positive when the peaks lie after the on-time samples, and it is independent of
//   the carrier phase because it multiplies by a conjugate. A symbol with no previous
//   on-time sample (the first after reset(), a detector change or select_early_half)
//   contributes no error.
// 5th-grade view: Compare this beat with the last one and listen halfway between them;
//   what is heard there says whether the taps come early or late.
// -----------------------------------------------------------------------------
[[nodiscard]] inline float gardner_timing_error(IQSample previous_on_time, IQSample on_time, IQSample early) noexcept
{
    return std::real((previous_on_time - on_time) * std::conj(early));
}

// Which timing-error detector drives the front end's timing loop. early_late is the
// shipped detector; gardner is the alternative. Both use the same normalization, loop
// gain and step limit.
enum class TimingDetector : std::uint8_t
{
    early_late,
    gardner,
};

// What the type-2 rate integrator does with each symbol's timing error (set_timing_rate_mode).
// held: it stands at the rate center (configure_timing_tracker). At the default zero center
// the loop is the type-1 loop, byte for byte the tracker-off expression; a non-zero center is
// carried as a fixed rate.
// tracking: it integrates at the integral gain, learning the clock rate and carrying it.
// frozen: it stands at the rate it has (freeze_timing_rate; the bench's oracle, a loop given
// the true clock). The receiver holds on an idle line, tracks from the first preamble
// candidate, and once the clock has had time to be learned either retires the integrator
// (held, when the rate it found is one the proportional loop carries alone) or keeps it
// tracking at the one gain; it never freezes, and it never runs the integrator slow: through
// pathsim's Watterson 1 ms / 0.5 Hz (Table 10.1 long rows, 100 seeds) an integrator slowed
// for the body carried a fade-contaminated rate it could not correct and lost 4-5% of the
// decodes the running one keeps, and one frozen locks in a rate that at low SNR is not the
// clock yet.
enum class TimingRateMode : std::uint8_t
{
    held,
    tracking,
    frozen,
};

// Streaming equivalent of the host receive front end: complex mix at the
// 1800 Hz carrier, root-raised-cosine matched filter, and early-late
// fractional timing, consuming capture blocks of any size with all state
// retained across calls. The output for a given sample stream is invariant
// to how that stream is split into blocks. Differences from the batch
// matched_filter_and_recover_timing are deliberate and bounded: the timing
// position is held as a rebased integer/fraction pair so precision does not
// degrade over a long capture the way a single float position does, there is
// no whole-buffer integer-phase energy search: its stand-in is the phase search
// (set_phase_search), the same energy comparison made with the three points the
// loop already interpolates, which the owner runs while it looks for a preamble
// (started near half a symbol off the peaks the loop otherwise hangs on the
// detector's unstable zero for up to 2000 symbols, longer than the short
// interleaver's 1440-symbol preamble), and the matched
// filter is evaluated only at the interpolation points, which produces the
// identical values at those points.
class BodyAudioStreamFrontend
{
public:
    // Eight symbols TOTAL span at 20 samples per symbol = 161 taps, matching
    // the host reference receiver's timing filter exactly (tools/rx_decode
    // timing_filter_taps), not the transmitter's longer shaping filter.
    static constexpr std::size_t matched_filter_span_symbols = 8U;
    static constexpr std::size_t matched_filter_taps = matched_filter_span_symbols * body_audio_samples_per_symbol + 1U;
    // The default receive-filter rolloff; initialize() takes another (0.25 is the
    // alternative that has been exercised). The tap count does not depend on it.
    static constexpr float matched_filter_rolloff = 0.35F;
    // The proportional loop's gain on the normalized timing error, and the most the loop moves
    // its position in one symbol, in samples (0.20 is also the rate integrator's budget:
    // 10,000 ppm). With the 0.35 rolloff these are the values the receiver's conformance
    // results were measured with (audio-front-end-explainer.md, maintainer notes).
    static constexpr float default_timing_loop_gain = 0.08F;
    static constexpr float default_maximum_timing_step = 0.20F;
    // Type-2 rate-integrator gain while tracking (see configure_timing_tracker). Ki/Kp = 0.0025,
    // gentler than the carrier PLL's 0.01 ratio because the timing-error detector (early-late,
    // the shipped one) carries a fading-correlated bias the carrier phase detector does not; at
    // Ki/Kp = 0.01 (0.0008) the integrator wound up on ~1-2% of Watterson-corner fading
    // realizations (a catastrophic decode where the un-tracked path was clean; caught by a
    // 60-seed dwell, missed by an 8-seed gate). 0.0002 learns +-1000 ppm within a burst at the
    // Table 10.1 SNRs (6000-11000 symbols at 4 dB) and still tracks +-2000 ppm on AWGN.
    static constexpr float default_timing_integral_gain = 0.0002F;
    // The largest block one process() call takes: 10 ms at 48 kHz. It sizes the ring
    // (raw_ring_size) and the output (maximum_block_symbols).
    static constexpr std::size_t maximum_block_samples = 480U;
    // Timing corrections can slide one extra symbol into a block.
    static constexpr std::size_t maximum_block_symbols = maximum_block_samples / body_audio_samples_per_symbol + 2U;

    // Builds the matched filter for receive_rolloff, sets the proportional loop and resets;
    // invalid_argument for a negative or NaN gain, or a step limit that is not positive.
    [[nodiscard]] Status initialize(float timing_loop_gain = default_timing_loop_gain, float maximum_timing_step = default_maximum_timing_step,
                                    float receive_rolloff = matched_filter_rolloff) noexcept;
    // Starts a new stream epoch: the ring, the counts and the timing position start over, the
    // rate integrator is held and the phase search is off; the configuration stays.
    void reset() noexcept;

    // One block of at most maximum_block_samples in; the symbols it completes into output
    // (room for captured.size() / 20 + 2 needed), their count into produced.
    [[nodiscard]] Status process(SampleSpan captured, std::span<BodyFrontendSymbol> output, std::size_t& produced) noexcept;

    // The symbols produced since the last reset() (this front end's epoch).
    [[nodiscard]] std::uint64_t symbols_produced() const noexcept { return mSymbolsProduced; }

    // Acquisition selected the early half. Move the next decision point back T/2;
    // the returned output index is local to this frontend epoch (reset starts at zero).
    // Owners with absolute ring/tap indices must translate or use their own next index.
    // Call only after symbols have been produced (the receiver commits a preamble).
    [[nodiscard]] std::uint64_t select_early_half() noexcept;

    // Samples at magnitude 0.999 (clip_threshold) or more since the last reset().
    [[nodiscard]] std::uint32_t clipped_samples() const noexcept { return mClippedSamples; }

    // -------------------------------------------------------------------------
    // configure_timing_detector  (select the timing-error detector)
    // -------------------------------------------------------------------------
    // 50K view: Selects which detector steers the timing loop: early_late (the default,
    //   byte for byte the shipped loop) or gardner.
    // Detailed view: Sets the detector and clears the Gardner detector's previous on-time
    //   sample, so the next symbol contributes no Gardner error. The choice persists across
    //   reset() (which clears the previous on-time sample again) and takes effect from the
    //   next process() call. Both detectors use the same normalization, loop gain and step
    //   limit.
    // 5th-grade view: Pick which way of listening for the beat the tapper uses.
    // -------------------------------------------------------------------------
    void configure_timing_detector(TimingDetector detector) noexcept
    {
        mTimingDetector = detector;
        mHasPreviousOnTime = false;
    }

    // Type-2 symbol-timing tracker (flag-gated, default off): a rate integrator at
    // integral_gain beside the proportional loop, bounded to rate_bound around rate_center
    // (samples per symbol beyond 20; 100 ppm is 0.002). The defaults leave the product's loop
    // byte for byte unchanged. Persists across reset(); call after initialize().
    void configure_timing_tracker(bool enabled, float integral_gain = default_timing_integral_gain, float rate_bound = default_maximum_timing_step, float rate_center = 0.0F) noexcept;

    // The bound and the center as configure_timing_tracker clamped them.
    [[nodiscard]] float timing_rate_bound() const noexcept { return mTimingRateBound; }
    [[nodiscard]] float timing_rate_center() const noexcept { return mTimingRateCenter; }

    // -------------------------------------------------------------------------
    // set_timing_rate_mode  (what the rate integrator does from the next symbol)
    // -------------------------------------------------------------------------
    // 50K view: The owner's control of the rate integrator: held on a line with no
    //   signal, tracking from the first preamble candidate, and held again (retired) when
    //   the rate it found is small once the clock has had time to be learned. reset()
    //   holds it.
    // Detailed view: Takes effect from the next process() call, and changes the loop only
    //   when the tracker is configured. held sets the integrator to the center (zero by
    //   default, and process() then runs the type-1 loop, the same expression as the
    //   tracker-off loop, so the symbols are those of the default receiver; a non-zero
    //   center is carried as the rate). tracking then integrates from where the rate stands
    //   (the center after a hold) at the integral gain; frozen keeps the rate as it stands
    //   and integrates nothing. Every call marks the running mean (mark_timing_rate_mean).
    //   The owner holds on a line with no signal because the closed-loop timing error is not
    //   zero-mean there: a free-running integrator walks over minutes of idle noise to rates
    //   the next preamble cannot pull in from (after 300 s of -57 dBFS white Gaussian line it
    //   stood at +0.06 to +0.16 samples per symbol, and a 2400L preamble then failed to pull
    //   in).
    // 5th-grade view: Tell the clock-learner to rest, to learn, or to keep the answer it has.
    // -------------------------------------------------------------------------
    void set_timing_rate_mode(TimingRateMode mode) noexcept
    {
        if (mode == TimingRateMode::held)
        {
            mTimingRate = mTimingRateCenter;
        }

        mTimingRateMode = mode;
        mark_timing_rate_mean();
    }

    // Starts the running mean of the rate (timing_rate_mean) over: every mode change marks,
    // and the owner marks again once the pull-in is over.
    void mark_timing_rate_mean() noexcept
    {
        mTimingRateSum = 0;
        mTimingRateSamples = 0U;
    }

    // The integrator's mean rate over the symbols since the last mark: what the owner judges
    // the clock by, not timing_rate(). 0 with no symbol since the mark.
    [[nodiscard]] float timing_rate_mean() const noexcept;

    // -------------------------------------------------------------------------
    // freeze_timing_rate  (stand the integrator at a given rate: the bench's oracle)
    // -------------------------------------------------------------------------
    // 50K view: Freezes the integrator at a given rate, a loop given the true clock, for the
    //   bench; the receiver never freezes.
    // Detailed view: The rate is in samples per symbol beyond the nominal 20 (100 ppm is
    //   0.002), clamped to the step budget only, not to the bound around the center that
    //   clamps the integrator. With the tracker off the rate is ignored and only the mode
    //   changes, so the diagnostic keeps its value (zero unless a center was configured) and
    //   process() stays the type-1 loop. Unlike set_timing_rate_mode it does not mark the
    //   running mean.
    // 5th-grade view: Tell the clock-learner the right answer and have it stop learning.
    // -------------------------------------------------------------------------
    void freeze_timing_rate(float rate) noexcept
    {
        if (mTimingIntegralGain > 0.0F)
        {
            mTimingRate = std::clamp(rate, -mMaximumTimingStep, mMaximumTimingStep);
        }

        mTimingRateMode = TimingRateMode::frozen;
    }

    [[nodiscard]] TimingRateMode timing_rate_mode() const noexcept { return mTimingRateMode; }

    // The phase search (set_phase_search). The window, in produced symbols, over which it
    // sums the on-time and the off-time energy.
    static constexpr std::uint32_t phase_search_window_symbols = 120U;
    // How much more energy off time than on time, in two windows running, moves the loop half a
    // symbol (noise alone moves the two sums apart by a few per cent).
    static constexpr float phase_search_margin = 0.06F;
    // The proportional gain for the window after one that read clearly off the peaks: three
    // times the tracking gain. Measured through pathsim on fading channels: the fast gain
    // through acquire damps the rate integrator's early wander, and 0.40 jittered the long
    // preamble on a clock's standing offset and cost the 75L true-clock cell (2 dB, Watterson
    // 1 ms / 0.5 Hz, a 250-500 ppm clock); 0.24 with the 0.92 ratio keeps most of both.
    static constexpr float phase_search_loop_gain = 0.24F;
    // The off-time to on-time energy ratio past which the next window runs at the fast gain:
    // a loop more than about a sixth of a symbol off the peaks (on the peaks it reads about
    // 0.86).
    static constexpr float phase_search_fast_gain_ratio = 0.92F;

    // -------------------------------------------------------------------------
    // set_phase_search  (turn the phase search on or off)
    // -------------------------------------------------------------------------
    // 50K view: The stream counterpart of the batch receiver's integer-phase energy search:
    //   it finds a loop hung half a symbol off the peaks and moves it onto them, and speeds
    //   the loop up while it is clearly off them. The owner enables it while it looks for
    //   and acquires a preamble (the start of a burst, where the loop can be anywhere in the
    //   symbol) and disables it once a burst is committed, so a locked body is never moved
    //   and tracks at the tracking gain.
    // Detailed view: A change of state clears the window's sums and counts and the fast-gain
    //   flag; a call with the state it already has changes nothing. While on, process()
    //   sums, over every phase_search_window_symbols produced symbols, the on-time energy and
    //   the energy half a symbol off it (the mean of early and late; early alone with the
    //   Gardner detector), from the three points the loop already reads. A loop on the peaks
    //   reads more energy on time: half a symbol off, where two neighbouring pulses overlap,
    //   a stream of raised-cosine pulses at rolloff 0.35 reads about 0.83 of its on-time
    //   energy, and about 0.86 through the transmitter's 0.25 and this filter's 0.35
    //   root-raised-cosine pair (a single pulse keeps only 0.38 there). One hung half a
    //   symbol off the peaks reads more off time, so when the off-time sum exceeds the
    //   on-time sum by phase_search_margin in two windows running, the loop is moved half a
    //   symbol forward, onto the peaks, and pulls in from there within a few hundred symbols
    //   instead of sliding off the detector's unstable zero for up to 2000 (two windows, so
    //   noise alone, whose sums differ by a few per cent, never moves a locked loop). The
    //   same comparison schedules the gain: a window whose off-time energy came within
    //   phase_search_fast_gain_ratio of the on-time energy (the loop more than about a sixth
    //   of a symbol off the peaks, where the error is small and the pull-in slow) runs the
    //   next window's proportional loop at phase_search_loop_gain, and any other window runs
    //   it at the tracking gain, so a loop already on the peaks is not jittered (measured
    //   through pathsim at the 600S, 1200S and 2400S Table 10.1 SNRs: a fixed fast gain in
    //   search cost one to four bursts of a hundred at the start phases the plain loop
    //   handled). Keyed to the produced symbol count, so the output stays invariant to how
    //   the audio is cut into blocks. Off by default and after reset(): disabled, process()
    //   is byte-for-byte the plain loop.
    // 5th-grade view: If the off-beat sounds louder than the beat being tapped, the taps are
    //   between the beats: jump half a beat. If it is nearly as loud, move the taps faster
    //   for a while.
    // -------------------------------------------------------------------------
    void set_phase_search(bool enabled) noexcept
    {
        if (enabled != mPhaseSearch)
        {
            mPhaseSearch = enabled;
            mPhaseOnEnergy = 0.0F;
            mPhaseOffEnergy = 0.0F;
            mPhaseWindowSymbols = 0U;
            mPhaseWindowsOff = 0U;
            mPhaseFastGain = false;
        }
    }

    [[nodiscard]] bool phase_search() const noexcept { return mPhaseSearch; }

    // Diagnostic: how many times the phase search has moved the loop since construction
    // (neither initialize() nor reset() clears it).
    [[nodiscard]] std::uint32_t phase_search_moves() const noexcept { return mPhaseSearchMoves; }

    // Diagnostic: the integrated samples-per-symbol rate (the center while held, zero by
    // default; with the tracker off it never integrates).
    [[nodiscard]] float timing_rate() const noexcept { return mTimingRate; }

    // Diagnostics: where the loop will read its next on-time sample, as the stream sample
    // number (counted from the first sample ever given to process()) and the fraction of a
    // sample past it. Together they are the timing position of symbol symbols_produced(), so
    // a bench can measure the loop against the transmitter's symbol grid directly instead of
    // through the symbol decisions.
    [[nodiscard]] std::uint64_t timing_position_sample() const noexcept { return mPositionSample; }
    [[nodiscard]] float timing_position_fraction() const noexcept { return mPositionFraction; }

private:
    // The deepest read of one produced symbol is the early interpolation
    // point's oldest filter tap: position - half symbol - (taps - 1). The
    // produce loop can trail the write head by up to eleven samples, and a
    // whole maximum-size block is written before production runs, so the
    // ring must retain (taps - 1) + half + 11 + maximum_block_samples = 661
    // samples of history. 1024 holds that with margin.
    static constexpr std::size_t raw_ring_size = 1024U;
    static constexpr std::size_t raw_ring_mask = raw_ring_size - 1U;
    static_assert(raw_ring_size >= matched_filter_taps - 1U + body_audio_samples_per_symbol / 2U + 11U + maximum_block_samples);
    static constexpr std::size_t half_symbol_samples = body_audio_samples_per_symbol / 2U;
    // Matches the batch first-symbol placement (filter group delay) plus half
    // a symbol so the early interpolation point stays inside history.
    static constexpr std::uint64_t timing_start_sample = matched_filter_taps - 1U + half_symbol_samples;

    // The matched filter's output at one stream sample, and linearly interpolated between two.
    [[nodiscard]] IQSample filtered_at(std::uint64_t sample_index) const noexcept;
    [[nodiscard]] IQSample interpolate_at(std::uint64_t sample_index, float fraction) const noexcept;

    std::array<float, matched_filter_taps> mTaps{};
    std::array<IQSample, raw_ring_size> mBasebandRing{};
    std::uint64_t mWrittenSamples{};
    std::uint64_t mSymbolsProduced{};
    std::uint64_t mPositionSample{};
    float mPositionFraction{};
    float mTimingLoopGain{};
    float mMaximumTimingStep{};
    // Type-2 timing tracker (configure_timing_tracker). integral_gain 0 = type-1
    // (byte-exact default); >0 enables the rate integrator. mTimingRate is the
    // integrated samples-per-symbol clock-rate estimate; it integrates while
    // mTimingRateMode is tracking, stands while frozen, and stands at mTimingRateCenter
    // while held (zero by default; set_timing_rate_mode).
    float mTimingIntegralGain{};
    float mTimingRate{};
    float mTimingRateBound{default_maximum_timing_step}; // the integrator's cap around the center (configure_timing_tracker)
    float mTimingRateCenter{};                           // the rate held at and tracked from; zero by default
    // The rate summed over the symbols since the last mark (mark_timing_rate_mean), as a
    // fixed-point integer (rate x 2^20 per symbol) so a window of 10^5 symbols loses
    // nothing to float rounding.
    static constexpr float timing_rate_mean_scale = 1048576.0F;
    std::int64_t mTimingRateSum{};
    std::uint32_t mTimingRateSamples{};
    TimingRateMode mTimingRateMode{TimingRateMode::held};
    TimingDetector mTimingDetector{TimingDetector::early_late};
    // Phase search (set_phase_search): the window's on-time and off-time energy sums, the
    // symbols in the window so far, and the moves made.
    bool mPhaseSearch{};
    float mPhaseOnEnergy{};
    float mPhaseOffEnergy{};
    std::uint32_t mPhaseWindowSymbols{};
    std::uint32_t mPhaseWindowsOff{}; // windows running that read more energy off time
    bool mPhaseFastGain{};            // the last window read more energy off time: fast loop gain
    std::uint32_t mPhaseSearchMoves{};
    // The running mean of the three points' energy behind the timing error's level-invariant floor
    // (timing_error_normalization, modem/common/dsp/timing_recovery.hpp). reset() clears it.
    float mTimingEnergyMean{};
    // Gardner state: the previous symbol's on-time sample, valid once one symbol has been produced.
    IQSample mPreviousOnTime{};
    bool mHasPreviousOnTime{};
    std::uint32_t mClippedSamples{};
    std::size_t mCarrierIndex{}; // sample number mod body_carrier_period_samples
    bool mInitialized{};
};

} // namespace modem::m110a
