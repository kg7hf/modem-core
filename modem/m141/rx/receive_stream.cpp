// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#include "modem/m141/rx/receive_stream.hpp"

#include "modem/common/convert.hpp"
#include "modem/m141/rx/symbol_timing.hpp"
#include "modem/m141/rx/tone_detector.hpp"

// =============================================================================
// receive_stream.cpp - continuous input and symbol timing
// =============================================================================
// 50K view: Keep symbol alignment across arbitrary input blocks while allowing a
// new transmitter to acquire its own phase.
//
// Detailed view: Searching evaluates the newest raw-history window. Adopting a
// phase replays available history above mReplayFloor. Tracking feeds complete
// symbols to the shared word tracker and periodically compares a candidate phase
// against the held phase on the same window. The comparison margin, dead band and
// word-acquisition grace keep small search fluctuations from resetting progress.
// The held phase is an absolute input position modulo ale_samples_per_symbol,
// so windows beginning at different input positions remain comparable.
//
// 5th-grade view: A live input has no end-of-file marker. Keep looking for better
// timing while no word has locked, then protect an established word while checking
// for a new transmission. Do not confuse a timing candidate with a decoded word.
// =============================================================================

namespace modem::m141
{
namespace
{

// Distance between two symbol alignments, the short way round the symbol.
[[nodiscard]] std::size_t alignment_distance(std::size_t left, std::size_t right) noexcept
{
    const std::size_t difference = (left > right) ? (left - right) : (right - left);
    return (difference > (ale_samples_per_symbol / 2U)) ? (ale_samples_per_symbol - difference) : difference;
}

// Whether a challenging alignment's score beats the incumbent's (both on one window):
// by the retime margin, or - where `by_shortfall` - by halving the shortfall from a
// perfect score, which is what a ratio cannot show on a clean signal (maybe_retime()).
[[nodiscard]] bool beats(float challenger, float incumbent, bool by_shortfall) noexcept
{
    const bool clearly_better = challenger > (incumbent * ale_stream_retime_margin);
    const bool settles_misalignment = by_shortfall && ((1.0F - incumbent) > (ale_stream_retime_shortfall_ratio * (1.0F - challenger)));
    return clearly_better || settles_misalignment;
}

} // namespace

::modem::common::Status Ale2GReceiveStream::open(const Ale2GReceiveOptions& options, Ale2GWordSink* sink) noexcept
{
    mOptions = options;
    mSink = sink;
    mOpen = true;
    reset();
    return ::modem::common::Status::success();
}

void Ale2GReceiveStream::reset() noexcept
{
    mTracker.configure(mOptions);
    mState = Ale2GStreamState::searching;
    mHistoryFilled = 0U;
    mSearchWait = ale_stream_search_samples;
    mReplayFloor = 0U;
    mStagingFilled = 0U;
    mStagingSkip = 0U;
    mIdleSymbols = 0U;
    mSymbolsSinceRetime = 0U;
    mOffset = 0U;
    mHeldLock = false;
    mHeldPeak = 0.0F;
    mStatistics = Ale2GStreamStatistics{};
    // Unrelated recording: the estimated-SNR state and its cursor go too.
    mInputCursor = 0U;
    mSnrFloor = 0U;
    mSnrBlockFilled = 0U;
    mSnrBaseline.invalidate();
    mStagingStartSample = 0U;
    clear_snr_symbols();
}

// 50K view: Invalidate a measurement reference without interrupting decoding.
// Detailed view: Clear the raw baseline, partial baseline block and aligned SNR
// summaries. Preserve decoder state and sample cursor. A word spanning this fence
// cannot gather all of its required summaries and therefore has no SNR value.
// 5th-grade view: Continue reading the message, but stop comparing it with noise
// measured before a known gain, source or channel change.
void Ale2GReceiveStream::invalidate_snr_baseline() noexcept
{
    // Metric-only fence: the decoder, its alignment, the tracker's word phase
    // and the input cursor all stay; the learned baseline, the partial quiet
    // block and the aligned measurement history go. A word accepted after the
    // fence whose symbols predate it finds no summaries and carries no figure.
    mSnrBaseline.invalidate();
    mSnrBlockFilled = 0U;
    mSnrFloor = mInputCursor;
    clear_snr_symbols();
}

void Ale2GReceiveStream::clear_snr_symbols() noexcept
{
    for (SnrSymbolSummary& summary : mSnrSymbols)
    {
        summary = SnrSymbolSummary{};
    }
}

void Ale2GReceiveStream::push_snr_block_sample(float sample) noexcept
{
    // The baseline learner's fixed 8 ms blocks, cut from the raw input in
    // consume() only - replay never reaches here, so a sample is learned once.
    mSnrBlock[mSnrBlockFilled] = sample;
    ++mSnrBlockFilled;

    if (mSnrBlockFilled < ale_snr_block_samples)
    {
        return;
    }

    mSnrBlockFilled = 0U;
    Ale2GToneEnergies energies{};

    if (ale_detect_tones(std::span<const float>{mSnrBlock.data(), mSnrBlock.size()}, energies).is_ok())
    {
        mSnrBaseline.push_block(energies, mInputCursor);
    }
}

void Ale2GReceiveStream::attach_tone_snr(Ale2GReceivedWord& word) noexcept
{
    if (word.symbol_index < (ale_symbols_per_word - 1U))
    {
        return;
    }

    const std::size_t first_ordinal = word.symbol_index - (ale_symbols_per_word - 1U);
    double sum = 0.0;
    std::uint64_t first_sample = 0U;

    for (std::size_t ordinal = first_ordinal; ordinal <= word.symbol_index; ++ordinal)
    {
        const SnrSymbolSummary& summary = mSnrSymbols[ordinal % snr_symbol_summary_ring];

        if (!summary.valid || (summary.ordinal != ordinal))
        {
            return; // a summary aged out or was fenced away: no figure
        }

        if (ordinal == first_ordinal)
        {
            first_sample = summary.first_sample;
        }

        sum += summary.power;
    }

    const double mean = sum / static_cast<double>(ale_symbols_per_word);
    Ale2GToneSnr measurement{};

    if (mSnrBaseline.measure(mean, ale_symbols_per_word, first_sample, measurement))
    {
        word.tone_snr = measurement;
    }
}

bool Ale2GReceiveStream::export_snr_baseline_seed(Ale2GToneSnrBaselineSeed& out) const noexcept
{
    return mOpen && mSnrBaseline.export_seed(mInputCursor, out);
}

bool Ale2GReceiveStream::import_snr_baseline_seed(const Ale2GToneSnrBaselineSeed& seed) noexcept
{
    return mOpen && mSnrBaseline.import_seed(seed);
}

void Ale2GReceiveStream::clear_snr_baseline_seed() noexcept
{
    mSnrBaseline.clear_seed();
}

void Ale2GReceiveStream::release_alignment() noexcept
{
    // The protocol layer saw a transmission end; the stale alignment would
    // otherwise consume the next burst's leading words until the tracker's
    // own miss budget ran out. begin_search() already expresses exactly the
    // intended state: tracker reset, lock-hold cleared, raw baseline kept.
    if (mOpen && (mState == Ale2GStreamState::tracking))
    {
        begin_search();
    }
}

void Ale2GReceiveStream::begin_search() noexcept
{
    mState = Ale2GStreamState::searching;
    // Search the history at once (at the next sample) once it holds a window: a lock
    // lost to a wrong alignment mid-transmission is corrected while the transmission's
    // start is still in the history to replay. At the end of a transmission the search
    // may hand back the alignment just left; the next transmission is then caught by
    // the unlocked retime, a window later at most, and replayed from the history.
    mSearchWait = (mHistoryFilled >= ale_stream_search_samples) ? 1U : (ale_stream_search_samples - mHistoryFilled);
    mStagingFilled = 0U;
    mStagingSkip = 0U;
    mIdleSymbols = 0U;
    mSymbolsSinceRetime = 0U;
    mHeldLock = false;
    mHeldPeak = 0.0F;
    mTracker.configure(mOptions);
    // The tracker's symbol ordinals restart with it: the aligned measurement
    // history restarts too. The raw baseline learner is deliberately NOT
    // touched - an internal retime is not a channel change.
    clear_snr_symbols();
}

// 50K view: Establish a new symbol phase without losing retained input history.
// Detailed view: Only a timing change during acquisition can keep older tone
// observations. A new search or replacement of a held lock starts clean.
// Replay from the new phase at or after mReplayFloor, without relearning noise.
// 5th-grade view: Re-read recent samples at the new timing, but never deliver an
// already emitted word or count the same noise samples twice.
void Ale2GReceiveStream::adopt(std::size_t phase, float dominance) noexcept
{
    const bool retiming_acquisition = (mState == Ale2GStreamState::tracking) && !mHeldLock;
    mState = Ale2GStreamState::tracking;
    mOffset = phase;
    mIdleSymbols = 0U;
    mSymbolsSinceRetime = 0U;
    mHeldLock = false;
    mStagingFilled = 0U;
    mStagingSkip = 0U;
    // The word history describes the alignment being left behind, so it goes with it.
    mLastWordMismatches = ale_acquisition_maximum_mismatches;
    mSymbolsSinceWord = 0U;
    mHaveWord = false;
    ++mStatistics.acquisitions;
    mStatistics.timing_offset = phase;
    mStatistics.timing_dominance = dominance;
    mHeldPeak = dominance; // what this alignment has shown so far (maybe_retime)
    // Replay the whole raw history from the new alignment, so the symbols already heard
    // are decoded rather than discarded - a transmission's first word among them, which
    // usually began before the window the search found it in. Never from before
    // the end of the last word emitted, so no word is delivered twice. Whatever is left
    // over is a partial symbol and becomes the start of the staging buffer.
    //
    // Replay never advances the input cursor or feeds the baseline learner again: each
    // replayed symbol's input position comes from the history's own position.
    const std::uint64_t history_start = mInputCursor - mHistoryFilled;
    std::uint64_t first = (history_start > mReplayFloor) ? history_start : mReplayFloor;
    first += (phase + ale_samples_per_symbol - static_cast<std::size_t>(first % ale_samples_per_symbol)) % ale_samples_per_symbol;

    // The raw history holds less than one word. At a retime the old symbol
    // ends at the cursor. Round the overlap to the nearest old boundary,
    // including the partial symbol that will finish on subsequent input.
    const auto overlap = static_cast<std::size_t>((first < mInputCursor) ? (mInputCursor - first) : 0U);
    const std::size_t replace = (overlap + ale_samples_per_symbol / 2U) / ale_samples_per_symbol;

    if (!retiming_acquisition || !mTracker.rewind_uncommitted(replace))
    {
        mTracker.configure(mOptions);
        clear_snr_symbols();
    }

    while ((first + ale_samples_per_symbol) <= mInputCursor)
    {
        const auto position = static_cast<std::size_t>(first - history_start);

        for (std::size_t index = 0U; index < ale_samples_per_symbol; ++index)
        {
            mStaging[index] = mHistory[position + index];
        }

        mStagingFilled = ale_samples_per_symbol;
        mStagingStartSample = first;
        push_symbol();

        if (mState != Ale2GStreamState::tracking)
        {
            return; // replay changed the receiver back to searching
        }

        first += ale_samples_per_symbol;
    }

    mStagingFilled = 0U;
    mStagingStartSample = first;

    for (std::uint64_t sample = first; sample < mInputCursor; ++sample)
    {
        mStaging[mStagingFilled] = mHistory[static_cast<std::size_t>(sample - history_start)];
        ++mStagingFilled;
    }
}

void Ale2GReceiveStream::push_history(float sample) noexcept
{
    if (mHistoryFilled >= ale_stream_history_samples)
    {
        const std::size_t keep = ale_stream_history_samples - ale_samples_per_symbol;

        for (std::size_t index = 0U; index < keep; ++index)
        {
            mHistory[index] = mHistory[index + ale_samples_per_symbol];
        }

        mHistoryFilled = keep;
    }

    mHistory[mHistoryFilled] = sample;
    ++mHistoryFilled;
}

// The newest whole-symbol-aligned search window of the history (aligned to the
// history's start, which slides by whole symbols). Empty until a window is held.
std::span<const float> Ale2GReceiveStream::newest_window() const noexcept
{
    if (mHistoryFilled < ale_stream_search_samples)
    {
        return {};
    }

    const std::size_t start = ((mHistoryFilled - ale_stream_search_samples) / ale_samples_per_symbol) * ale_samples_per_symbol;
    return std::span<const float>{mHistory.data() + start, ale_stream_search_samples};
}

// The input position of newest_window()'s first sample.
std::uint64_t Ale2GReceiveStream::window_start_sample() const noexcept
{
    const std::size_t start = ((mHistoryFilled - ale_stream_search_samples) / ale_samples_per_symbol) * ale_samples_per_symbol;
    return (mInputCursor - mHistoryFilled) + start;
}

bool Ale2GReceiveStream::window_has_signal(std::span<const float> window) noexcept
{
    float power = 0.0F;

    for (const float sample : window)
    {
        power += sample * sample;
    }

    power = ::modem::common::mean(power, window.size()); // an empty window reads 0, as 0 / 1 did
    return power > ale_stream_silence_power;
}

void Ale2GReceiveStream::push_symbol() noexcept
{
    Ale2GToneEnergies energies{};

    if (!ale_detect_tones(std::span<const float>{mStaging.data(), mStaging.size()}, energies).is_ok())
    {
        mStagingFilled = 0U;
        return;
    }
    mStagingFilled = 0U;
    ++mStatistics.symbols_demodulated;
    ++mSymbolsSinceRetime;
    // An early word does not shorten the protection against a large
    // timing change. Age the lock from the original ranking deadline.
    if (!mTracker.in_ranking_period())
    {
        ++mSymbolsSinceWord;
    }
    // The aligned symbol's measurement summary, keyed by the ordinal the
    // tracker is about to give it. Passive: nothing below reads it back.
    {
        double power = 0.0;

        for (const float value : energies.energy)
        {
            power += static_cast<double>(value);
        }

        SnrSymbolSummary& summary = mSnrSymbols[mTracker.symbols_seen() % snr_symbol_summary_ring];
        summary.power = power;
        summary.first_sample = mStagingStartSample;
        summary.ordinal = mTracker.symbols_seen();
        summary.valid = mStagingStartSample >= mSnrFloor;
    }
    Ale2GReceivedWord word{};

    if (mTracker.push(energies, word))
    {
        ++mStatistics.words_emitted;
        mReplayFloor = mStagingStartSample + ale_samples_per_symbol; // the word's last symbol ends here
        mIdleSymbols = 0U;
        mHeldLock = true;
        mLastWordMismatches = word.symbol_mismatches;
        mSymbolsSinceWord = 0U;
        mHaveWord = true;
        // A decoding burst must never thaw the baseline, and the word's own
        // measurement is attached before delivery - absent unless every
        // policy condition holds.
        mSnrBaseline.note_word(mInputCursor);
        attach_tone_snr(word);

        if (mSink != nullptr)
        {
            mSink->on_word(word);
        }

        return;
    }

    if (mTracker.locked())
    {
        mHeldLock = true;
        mIdleSymbols = 0U;
        return;
    }

    // Lock lost after having held one: the transmission this alignment belonged to has
    // ended. Search again, so the next station - whose alignment is unrelated - can be
    // acquired. This is the DECODER's own signal, which is the only thing that works
    // near the noise floor (see the header comment).
    ++mIdleSymbols;

    if (mHeldLock)
    {
        begin_search();
        return;
    }

    if (mIdleSymbols >= ale_stream_acquire_symbols)
    {
        begin_search();
    }
}

void Ale2GReceiveStream::maybe_retime() noexcept
{
    // Cheap while things are going well: a search costs 384 offsets x 16 symbols of
    // Goertzel, so it runs often only while nothing has locked and rarely once one has.
    // An exact tone match settles word phase, but a small correction
    // to symbol timing can still save the next word during a fade.
    const bool settled = mHeldLock && !mTracker.in_ranking_period();
    const std::size_t cadence = settled ? ale_stream_locked_retime_symbols : ale_stream_retime_symbols;

    if ((mSymbolsSinceRetime < cadence) || (mHistoryFilled < ale_stream_search_samples))
    {
        return;
    }

    mSymbolsSinceRetime = 0U;
    const std::span<const float> window = newest_window();

    if (!window_has_signal(window))
    {
        return;
    }

    // The newest search window. Its offsets are relative to its own first sample, so
    // the held alignment (an input phase) is brought to that frame before comparing:
    // comparing a window-relative offset with one from another window would be off by
    // the windows' distance modulo a symbol.
    const Ale2GTimingEstimate timing = ale_search_symbol_timing(window, mOptions.remove_tone_background);
    const auto window_phase = static_cast<std::size_t>(window_start_sample() % ale_samples_per_symbol);
    const std::size_t held = (mOffset + ale_samples_per_symbol - window_phase) % ale_samples_per_symbol;
    mHeldPeak *= ale_stream_held_peak_decay;

    if (alignment_distance(timing.offset, held) <= ale_stream_retime_tolerance)
    {
        mHeldPeak = (timing.dominance > mHeldPeak) ? timing.dominance : mHeldPeak;
        return; // same alignment: leave the tracker's ring and its lock alone
    }

    // A DIFFERENT alignment is not automatically a better one, so both are scored on
    // the SAME window and the incumbent keeps the alignment unless it is beaten by a
    // clear margin. Scoring two offsets against each other is a relative question and
    // therefore sound at any SNR - unlike thresholding one score, which is not (see the
    // header). Without the margin, search jitter would restart word-phase acquisition
    // for nothing; without the comparison, a momentary fade could hand the receiver a
    // worse alignment than the one it already had.
    //
    // Near a score of 1, the ratio margin may reject a useful small change. During
    // acquisition the shortfall comparison can accept that improvement instead.
    // Once locked, only the ratio comparison can trigger a full reacquisition.
    //
    // A fade can temporarily lower the held phase's score without changing its
    // timing. Compare against the greater of its current score and a decaying
    // recent peak so one weak window does not immediately replace a working phase.
    // Decay eventually permits a new transmitter to establish different timing.
    const float measured = ale_score_alignment(window, held, mOptions.remove_tone_background);
    mHeldPeak = (measured > mHeldPeak) ? measured : mHeldPeak;
    const float incumbent = mHeldPeak;
    const float challenger = ale_score_alignment(window, timing.offset, mOptions.remove_tone_background);
    const std::size_t new_phase = (window_phase + timing.offset) % ale_samples_per_symbol;

    // A small correction moves symbol boundaries while keeping word phase. This
    // avoids restarting acquisition for a refinement that wins on the current
    // window. A larger phase change uses adopt() and must satisfy its deferral rule.
    if (alignment_distance(timing.offset, held) <= ale_stream_nudge_samples)
    {
        if (beats(challenger, measured, true))
        {
            nudge(new_phase);
        }

        return;
    }

    if (beats(challenger, incumbent, !mHeldLock) && !adopt_deferred())
    {
        adopt(new_phase, challenger);
    }
}

// Whether a better alignment should still wait rather than be adopted now.
bool Ale2GReceiveStream::adopt_deferred() const noexcept
{
    // A full adopt resets word phase. Reacquiring during a short acknowledgment can
    // consume the remaining address words before the new phase produces output.
    // Defer while a recent accepted word meets the stricter acquisition residual
    // limit and the tracker remains locked. The stricter limit avoids protecting
    // a merely plausible wrong phase with a consistently large residual.
    //
    // Recency expires after two word periods. A finished or failing transmission
    // therefore cannot postpone timing correction indefinitely.
    const bool recent_word = mHaveWord && (mSymbolsSinceWord <= (2U * ale_symbols_per_word));
    const bool clean_word = mLastWordMismatches <= ale_acquisition_maximum_mismatches;

    // Nor in the middle of acquiring word phase: the tracker has found an acceptable word
    // at this alignment and commits to its phase within a word period. Adopting now would
    // throw that word away and restart acquisition from nothing. Bounded by the
    // tracker's own deadline: the candidate becomes a lock, or is dropped, within one
    // word period.
    return (recent_word && clean_word && mTracker.locked()) || mTracker.acquiring();
}

// Move the symbol boundaries to `phase`, close to the held one, without restarting the
// tracker: the symbol being staged is rebuilt from the history at the new phase. Moving
// later skips the few samples between the boundaries; moving earlier re-reads them, and
// a symbol that becomes whole on the way is pushed. Word phase and any lock survive.
void Ale2GReceiveStream::nudge(std::size_t phase) noexcept
{
    const std::size_t distance = alignment_distance(phase, mOffset);
    const bool later = ((mOffset + distance) % ale_samples_per_symbol) == phase;
    const std::uint64_t history_start = mInputCursor - mHistoryFilled;
    // Where the symbol being staged starts: the next sample when nothing is staged yet
    // (the retime runs just after a symbol completes).
    const std::uint64_t staged_start = (mStagingFilled == 0U) ? mInputCursor : mStagingStartSample;
    std::uint64_t start = later ? (staged_start + distance) : (staged_start - distance);

    if (start < history_start)
    {
        return; // the new boundary is not in the history: keep the alignment held
    }

    mOffset = phase;
    ++mStatistics.nudges;

    if (start > mInputCursor)
    {
        // Later than anything heard: the samples up to the new boundary are skipped as
        // they arrive (consume()).
        mStagingFilled = 0U;
        mStagingSkip = static_cast<std::size_t>(start - mInputCursor);
        return;
    }

    while ((start + ale_samples_per_symbol) <= mInputCursor)
    {
        for (std::size_t index = 0U; index < ale_samples_per_symbol; ++index)
        {
            mStaging[index] = mHistory[static_cast<std::size_t>(start - history_start) + index];
        }

        mStagingFilled = ale_samples_per_symbol;
        mStagingStartSample = start;
        push_symbol();

        if (mState != Ale2GStreamState::tracking)
        {
            return;
        }

        start += ale_samples_per_symbol;
    }

    mStagingFilled = 0U;
    mStagingStartSample = start;

    for (std::uint64_t sample = start; sample < mInputCursor; ++sample)
    {
        mStaging[mStagingFilled] = mHistory[static_cast<std::size_t>(sample - history_start)];
        ++mStagingFilled;
    }
}

void Ale2GReceiveStream::consume(float sample) noexcept
{
    // The real input cursor: once per raw sample, before anything else, so
    // every measurement position is exact whatever the caller's block sizes.
    // statistics.samples_consumed cannot serve (it moves per caller block).
    ++mInputCursor;
    push_snr_block_sample(sample);
    push_history(sample);

    if (mState == Ale2GStreamState::searching)
    {
        if (--mSearchWait != 0U)
        {
            return;
        }

        const std::span<const float> window = newest_window();

        if (window_has_signal(window))
        {
            const Ale2GTimingEstimate timing = ale_search_symbol_timing(window, mOptions.remove_tone_background);
            const auto window_phase = static_cast<std::size_t>(window_start_sample() % ale_samples_per_symbol);
            adopt((window_phase + timing.offset) % ale_samples_per_symbol, timing.dominance);
        }
        else
        {
            // Digital silence: look again a symbol later, so a transmission starting
            // mid-window is picked up at most one symbol late.
            mSearchWait = ale_samples_per_symbol;
        }

        return;
    }

    // Tracking: the symbol under the acquired alignment (after any samples a nudge to a
    // later boundary skips).
    if (mStagingSkip != 0U)
    {
        --mStagingSkip;
        return;
    }

    if (mStagingFilled == 0U)
    {
        mStagingStartSample = mInputCursor - 1U; // this sample's own position
    }

    mStaging[mStagingFilled] = sample;
    ++mStagingFilled;

    if (mStagingFilled >= ale_samples_per_symbol)
    {
        push_symbol();

        if (mState == Ale2GStreamState::tracking)
        {
            maybe_retime();
        }
    }
}

void Ale2GReceiveStream::process_audio(std::span<const float> audio) noexcept
{
    if (!mOpen)
    {
        return;
    }

    for (const float sample : audio)
    {
        consume(sample);
    }

    mStatistics.samples_consumed += audio.size();
}

} // namespace modem::m141
