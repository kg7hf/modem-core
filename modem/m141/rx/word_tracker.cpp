// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#include "modem/m141/rx/word_tracker.hpp"

#include "modem/m141/fec/word_coding.hpp"
#include "modem/m141/rx/soft_word_decoder.hpp"

#include <span>

// =============================================================================
// word_tracker.cpp
// =============================================================================
// WORD SYNCHRONIZATION. There is no unique sync word in 2G ALE (A.5.2.5): a receiver
// self-synchronizes on valid word phase and may begin reading anywhere after the start
// of a transmission. Trying every phase forever is nevertheless wrong: a repeated word
// makes the symbol stream 49-bit periodic, and some ROTATIONS of it decode to valid
// codeword pairs with a small residual. A residual threshold alone cannot always
// separate such a rotation from a noisy word at the correct phase.
//
// So the tracker ACQUIRES a phase and then keeps it. Acquisition evaluates a full word
// period (49 phases) and commits to the BEST candidate by residual rather than to the
// first one that happens to decode, so an alias cannot win merely by arriving first.
// Tracking then decodes only on the locked phase, and unlocks after a run of failures
// so a new transmission, or a re-tune, can be picked up.
// =============================================================================

namespace modem::m141
{

void Ale2GWordTracker::configure(const Ale2GReceiveOptions& options) noexcept
{
    mOptions = options;
    reset();
}

void Ale2GWordTracker::reset() noexcept
{
    mRing = {};
    mHead = 0U;
    mFilled = 0U;
    mSymbols = 0U;
    mLocked = false;
    mLockedPhase = 0U;
    mConsecutiveMisses = 0U;
    mHaveCandidate = false;
    mCandidate = Ale2GReceivedWord{};
    mCandidateDeadline = 0U;
    mAccumulatedLlrs = {};
    mAccumulatedWords = 0U;
    mBackground = Ale2GToneBackground{};
}

// 50K view: update raw history before decoding a complete symbol window.
// Detailed view: advance the ring and symbol counter, then refresh background
// from raw energies on the existing cadence. Decoding waits until the ring is full.
// 5th-grade view: keep the incoming measurements in order before comparing them.
bool Ale2GWordTracker::append_symbol(const Ale2GToneEnergies& energies, std::size_t symbol, bool excise) noexcept
{
    // Keep the raw tone energies, not just the decision: the hard engine takes their
    // argmax, the soft engine derives calibrated LLRs from them. Raw is also what the
    // background estimate must see - whitening the history with a previous estimate
    // would drive it toward zero over successive passes.
    mRing[mHead] = energies;
    mHead = (mHead + 1U) % ale_symbols_per_word;

    if (mFilled < ale_symbols_per_word)
    {
        ++mFilled;
    }

    ++mSymbols;

    // `mRing` holds `mFilled` valid entries: the leading ones while filling, all of
    // them once wrapped. Steady interference does not need per-symbol tracking, so the
    // estimate is refreshed on a coarse cadence and held in between.
    if (excise && ((symbol % ale_background_update_symbols) == 0U))
    {
        mBackground = ale_estimate_tone_background(std::span<const Ale2GToneEnergies>{mRing.data(), mFilled});
    }

    return mFilled >= ale_symbols_per_word;
}

// 50K view: apply phase acquisition or locked-phase tracking to one decoded slot.
// Detailed view: a locked miss counts toward loss of synchronization. Acquisition
// ranks accepted candidates until the original deadline, then resets accumulated
// evidence on commitment. No decoder or acceptance threshold is changed here.
// 5th-grade view: keep a working alignment through a short fade, but search again
// after repeated misses. While searching, compare the candidates before choosing.
bool Ale2GWordTracker::accept_candidate(const Ale2GReceivedWord& candidate_word, bool accepted, Ale2GReceivedWord& word) noexcept
{
    if (mLocked)
    {
        if (accepted)
        {
            word = candidate_word;
            mConsecutiveMisses = 0U;
            return true;
        }

        ++mConsecutiveMisses;

        if (mConsecutiveMisses >= ale_sync_loss_words)
        {
            mLocked = false;
            mHaveCandidate = false;
            mAccumulatedLlrs = {};
            mAccumulatedWords = 0U;
        }

        return false;
    }

    // Searching: rank candidates over one full word period, then commit the best.
    if (accepted)
    {
        if (!mHaveCandidate)
        {
            mHaveCandidate = true;
            mCandidate = candidate_word;
            mCandidateDeadline = candidate_word.symbol_index + ale_symbols_per_word - 1U;
        }
        else if (candidate_word.symbol_mismatches < mCandidate.symbol_mismatches)
        {
            mCandidate = candidate_word;
        }
    }

    if (mHaveCandidate && (candidate_word.symbol_index >= mCandidateDeadline))
    {
        word = mCandidate;
        mLocked = true;
        mLockedPhase = mCandidate.symbol_index % ale_symbols_per_word;
        mConsecutiveMisses = 0U;
        mHaveCandidate = false;
        mAccumulatedLlrs = {};
        mAccumulatedWords = 0U;
        return true;
    }

    return false;
}

bool Ale2GWordTracker::push(const Ale2GToneEnergies& energies, Ale2GReceivedWord& word) noexcept
{
    const bool excise = mOptions.remove_tone_background;
    const Ale2GEngine engine = mOptions.engine;
    // Index of THIS symbol. Everything below is expressed against it, so the tracker
    // behaves identically whether the symbols arrive one block at a time or all at once.
    const std::size_t symbol = mSymbols;
    if (!append_symbol(energies, symbol, excise))
    {
        return false;
    }

    const std::size_t phase = symbol % ale_symbols_per_word;

    // While locked, only the locked phase is examined - that is what makes an alias at
    // another phase unreachable rather than merely improbable.
    if (mLocked && (phase != mLockedPhase))
    {
        return false;
    }

    // Oldest-first view of the ring: the trailing 49 symbols in transmit order,
    // whitened by the current background so that every decision below - argmax, vote,
    // LLR and residual alike - is made on excess energy over each tone's own persistent
    // level rather than on raw energy.
    std::array<Ale2GToneEnergies, ale_symbols_per_word> window{};
    std::array<std::uint8_t, ale_symbols_per_word> hard_window{};
    std::size_t silent_symbols = 0U; // digital zeros: no energy in any bin

    for (std::size_t index = 0U; index < ale_symbols_per_word; ++index)
    {
        window[index] = mRing[(mHead + index) % ale_symbols_per_word];
        silent_symbols += (window[index].dominance() == 0.0F) ? 1U : 0U;

        if (excise)
        {
            mBackground.remove(window[index]);
        }

        hard_window[index] = window[index].hard_symbol();
    }

    // Re-encode residual of a candidate word against the symbols actually received in
    // this slot: how many of the 49 the word fails to explain.
    const auto residual_of = [&hard_window](std::uint32_t value) noexcept
    {
        const Ale2GEncodedWord reference = ale_encode_word(value);
        std::uint8_t count = 0U;

        for (std::size_t index = 0U; index < ale_symbols_per_word; ++index)
        {
            if (reference.symbols[index] != hard_window[index])
            {
                ++count;
            }
        }

        return count;
    };
    Ale2GDecodedWord decoded{};
    const bool soft_engine = (engine != Ale2GEngine::hard);
    std::array<float, ale_frame_bit_count> slot_llrs{};
    std::uint8_t slot_votes = 0U;

    if (soft_engine)
    {
        ale_word_frame_llrs(std::span<const Ale2GToneEnergies, ale_symbols_per_word>{window}, std::span<float, ale_frame_bit_count>{slot_llrs}, slot_votes);
        decoded = ale_decode_frame_llrs(std::span<const float, ale_frame_bit_count>{slot_llrs}, slot_votes);
    }
    else
    {
        decoded = ale_decode_word(std::span<const std::uint8_t, ale_symbols_per_word>{hard_window});
    }

    // ---- cross-word combining ---------------------------------------------------
    // Only meaningful once word phase is locked, where consecutive slots really are
    // consecutive words. Two hypotheses compete: this slot alone, and this slot added
    // to everything accumulated so far (which assumes the word repeated). The
    // single-word decode arbitrates: if it is CLEAN and disagrees, the transmission
    // moved on and the accumulator is stale, so it resets. If it is dirty and
    // disagrees, this slot is simply bad - and discarding hard-won accumulated evidence
    // on the word of a bad slot is exactly the mistake that leaves the fading floor in
    // place.
    if ((engine == Ale2GEngine::soft_cross_word) && mLocked)
    {
        std::array<float, ale_frame_bit_count> combined{};

        for (std::size_t index = 0U; index < ale_frame_bit_count; ++index)
        {
            combined[index] = mAccumulatedLlrs[index] + slot_llrs[index];
        }

        const Ale2GDecodedWord accumulated_decode = ale_decode_frame_llrs(std::span<const float, ale_frame_bit_count>{combined}, slot_votes);
        const bool disagrees = (accumulated_decode.word != decoded.word);
        const bool slot_is_clean = (residual_of(decoded.word) <= ale_cross_word_reset_mismatches);

        if (disagrees && slot_is_clean && (mAccumulatedWords > 0U))
        {
            // A clean slot carrying a different word: the transmission changed.
            mAccumulatedLlrs = slot_llrs;
            mAccumulatedWords = 1U;
        }
        else
        {
            mAccumulatedLlrs = combined;
            ++mAccumulatedWords;

            if (mAccumulatedWords >= ale_cross_word_minimum)
            {
                decoded = accumulated_decode;
            }
        }
    }

    const std::uint32_t corrections = decoded.errors_a + decoded.errors_b;
    // The corrections cap is a HARD-path discriminator: it expresses Golay's
    // bounded-distance radius. The ML decoder is deliberately not limited to that
    // radius, so applying the cap to it would throw away the very gain it exists for.
    // In soft mode the residual is the discriminator that matters.
    // A slot that is mostly digital silence (a muted or stalled input: every bin exactly
    // zero) carries no evidence, yet its decode can land inside the locked tracker's
    // tolerant residual limit. Reject it rather than extending a frame with a
    // decoded hypothesis that has too little nonzero input support.
    bool accepted = decoded.valid && (decoded.vote_disagreements <= mOptions.maximum_vote_disagreements) && (soft_engine || (corrections <= mOptions.maximum_errors)) &&
                    ((2U * silent_symbols) <= ale_symbols_per_word);
    std::uint8_t mismatches = 0U;

    if (accepted)
    {
        // Re-encode residual: how many of the 49 received symbols the decoded word
        // fails to explain. FEC-independent, and the measure acquisition ranks
        // candidate phases by. It also catches the miscorrections extended Golay can
        // produce when the true error weight is >= 5.
        mismatches = residual_of(decoded.word);
        // Conservative while acquiring, tolerant while tracking: a phase is kept once
        // chosen, so a marginal candidate must not be allowed to claim it.
        const std::uint8_t residual_limit = mLocked
                                                ? mOptions.maximum_symbol_mismatches
                                                : ((mOptions.maximum_symbol_mismatches < ale_acquisition_maximum_mismatches) ? mOptions.maximum_symbol_mismatches : ale_acquisition_maximum_mismatches);
        accepted = (mismatches <= residual_limit);
    }

    const Ale2GReceivedWord candidate_word{decoded.word, decoded.errors_a, decoded.errors_b, decoded.vote_disagreements, mismatches, symbol};

    return accept_candidate(candidate_word, accepted, word);
}

} // namespace modem::m141
