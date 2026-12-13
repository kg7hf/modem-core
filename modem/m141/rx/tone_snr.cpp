// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#include "modem/m141/rx/tone_snr.hpp"

#include <cmath>

// =============================================================================
// tone_snr.cpp - quiet-baseline learner: blocks, snapshots, freeze/thaw, measure
// =============================================================================
// The policy constants and their reasons live in the header; this file only
// enforces them, in the order a block arrives: ring the block, maybe thaw,
// maybe freeze, maybe snapshot. measure() never looks at the live ring - only
// at snapshots that provably predate both the freeze trigger and the word.
// =============================================================================

namespace modem::m141
{

void Ale2GToneSnrBaseline::push_block(const Ale2GToneEnergies& energies, std::uint64_t end_sample) noexcept
{
    float power = 0.0F;

    for (const float value : energies.energy)
    {
        power += value;
    }

    const bool finite_positive = std::isfinite(power) && (power > 0.0F);
    // A silent or non-finite block is neither baseline nor activity: digital
    // silence would make a muted input read as an infinitely quiet channel.
    Block block{};
    block.power = power;
    block.dominated = finite_positive && (energies.dominance() >= ale_snr_dominance_limit);
    block.qualifying = finite_positive && !block.dominated;

    if (block.qualifying)
    {
        mLastQualifyingEnd = end_sample;
    }

    mBlocks[mBlockHead] = block;
    mBlockHead = (mBlockHead + 1U) % ale_snr_block_ring;

    if (mBlockCount < ale_snr_block_ring)
    {
        ++mBlockCount;
    }

    if (mFrozen)
    {
        ++mBlocksSinceFreeze;

        // Thaw only on sustained quiet - never mid-burst, and never while a
        // weak-but-decoding transmission is still producing words. The quiet
        // criterion reads the whole ring, so it may only run once the ring
        // holds nothing but POST-freeze blocks: right after a freeze it is
        // still full of the pre-trigger quiet that preceded the burst.
        if ((mBlockCount == ale_snr_block_ring) && (mBlocksSinceFreeze >= ale_snr_block_ring))
        {
            std::size_t quiet = 0U;

            for (const Block& held : mBlocks)
            {
                quiet += held.dominated ? 0U : 1U;
            }

            const bool word_silence = !mHaveWord || ((end_sample - mLastWordSample) >= ale_snr_thaw_word_silence_samples);

            if ((quiet >= ale_snr_thaw_quiet_blocks) && word_silence)
            {
                mFrozen = false;
                mChosen = false;
                mChoiceValid = false;
                mChoiceExternal = false;
                mBlocksSinceSnapshot = 0U;
            }
        }

        return;
    }

    // Freeze on sustained activity: at least 4 dominated of the latest 8.
    if (mBlockCount >= ale_snr_freeze_window)
    {
        std::size_t dominated = 0U;

        for (std::size_t back = 1U; back <= ale_snr_freeze_window; ++back)
        {
            const std::size_t index = (mBlockHead + ale_snr_block_ring - back) % ale_snr_block_ring;
            dominated += mBlocks[index].dominated ? 1U : 0U;
        }

        if (dominated >= ale_snr_freeze_dominated)
        {
            mFrozen = true;
            mFreezeSample = end_sample;
            const std::uint64_t window_samples = ale_snr_freeze_window * ale_snr_block_samples;
            mFreezeTriggerStartSample = (end_sample > window_samples) ? (end_sample - window_samples) : 0U;
            mBlocksSinceFreeze = 0U;
            mChosen = false;
            mChoiceValid = false;
            mChoiceExternal = false;
            return; // the trigger window's blocks never enter a snapshot
        }
    }

    ++mBlocksSinceSnapshot;

    if (mBlocksSinceSnapshot >= ale_snr_snapshot_interval_blocks)
    {
        mBlocksSinceSnapshot = 0U;
        record_snapshot(end_sample);
    }
}

void Ale2GToneSnrBaseline::record_snapshot(std::uint64_t end_sample) noexcept
{
    double sum = 0.0;
    std::size_t count = 0U;

    for (std::size_t index = 0U; index < mBlockCount; ++index)
    {
        const Block& block = mBlocks[index];

        if (block.qualifying)
        {
            sum += static_cast<double>(block.power);
            ++count;
        }
    }

    if (count < ale_snr_minimum_baseline_blocks)
    {
        return; // not enough credible quiet; no snapshot rather than a thin one
    }

    Snapshot snapshot{};
    snapshot.mean_power = sum / static_cast<double>(count);
    snapshot.blocks = count;
    snapshot.end_sample = end_sample;
    snapshot.last_qualifying_end = mLastQualifyingEnd;
    mSnapshots[mSnapshotHead] = snapshot;
    mSnapshotHead = (mSnapshotHead + 1U) % ale_snr_snapshot_ring;

    if (mSnapshotCount < ale_snr_snapshot_ring)
    {
        ++mSnapshotCount;
    }
}

void Ale2GToneSnrBaseline::note_word(std::uint64_t input_sample) noexcept
{
    mHaveWord = true;
    mLastWordSample = input_sample;

    // A burst that DECODES without ever tripping the dominance trigger is
    // still a burst: left unfrozen, the learner would keep recording "quiet"
    // snapshots that contain known ALE, and a later strengthening of the same
    // burst would freeze onto a contaminated baseline. Any accepted word
    // therefore freezes the learner too - and since every snapshot back to
    // the burst's unseen start is suspect, this latch cannot use ANY of this
    // visit's snapshots. Without a seed it is latched UNKNOWN. With an
    // imported prior-visit seed, THAT trusted quiet is deliberately latched
    // here - at this actual path - as the burst's one reference: the weak
    // burst measures against the prior visit's quiet, never against blocks
    // its own signal contaminated, and the source never swaps mid-burst.
    if (!mFrozen)
    {
        mFrozen = true;
        mFreezeSample = input_sample;
        mFreezeTriggerStartSample = input_sample;
        mBlocksSinceFreeze = 0U;
        mChosen = true;
        mChoiceValid = mSeedInstalled;
        mChoiceExternal = mSeedInstalled;

        if (mSeedInstalled)
        {
            mChoice = mSeed;
        }

        // Suspect history is DROPPED, not merely distrusted: the burst's
        // unseen start means every retained snapshot may contain it, and
        // right after the thaw - before the first post-thaw record - the
        // export would otherwise hand that contaminated history out as
        // trusted quiet. A dominance freeze keeps its snapshots because its
        // trigger PROVES where the burst began; this freeze cannot. The
        // installed seed and this burst's latched reference are untouched.
        mSnapshots = {};
        mSnapshotHead = 0U;
        mSnapshotCount = 0U;
    }
}

void Ale2GToneSnrBaseline::invalidate() noexcept
{
    *this = Ale2GToneSnrBaseline{};
}

bool Ale2GToneSnrBaseline::export_seed(std::uint64_t current_sample, Ale2GToneSnrBaselineSeed& out) const noexcept
{
    // Only trusted quiet leaves the learner: a frozen learner is mid-burst
    // (or latched unknown after a weak decode), and an unproven one has
    // nothing credible. The newest snapshot is quiet by construction - it
    // was recorded unfrozen with at least the minimum qualifying blocks -
    // and an imported seed can never be here: seeds never enter the
    // snapshot ring, so an unsuperseded seed leaves the export refusing and
    // the host's existing entry (with its original age) standing.
    if (mFrozen || (mSnapshotCount == 0U))
    {
        return false;
    }

    const Snapshot& newest = mSnapshots[(mSnapshotHead + ale_snr_snapshot_ring - 1U) % ale_snr_snapshot_ring];

    if (newest.last_qualifying_end > current_sample)
    {
        return false; // a cursor from another stream is not this observation's clock
    }

    // The identity and age come from the newest QUALIFYING quiet block the
    // snapshot saw, not the record moment: snapshots keep being recorded on
    // the 8-block cadence while non-qualifying blocks (a muted input) trail
    // the real quiet, and those must re-export as the SAME observation with
    // a growing age, never as new ones.
    out.mean_block_power = newest.mean_power;
    out.quiet_blocks = static_cast<std::uint32_t>(newest.blocks); // at most the 64-block ring
    out.observed_end_sample = newest.last_qualifying_end;
    out.age_samples = current_sample - newest.last_qualifying_end;
    return true;
}

bool Ale2GToneSnrBaseline::import_seed(const Ale2GToneSnrBaselineSeed& seed) noexcept
{
    // Arrival-only, and a refusal is never silent: whatever the reason, a
    // previously installed seed is cleared, so an older observation cannot
    // remain active past a failed refresh. The evidence bar is the
    // learner's own snapshot minimum - a seed may not be thinner than what
    // this learner would have recorded itself.
    if (mFrozen || mHaveWord || (seed.quiet_blocks < ale_snr_minimum_baseline_blocks) || !std::isfinite(seed.mean_block_power) || (seed.mean_block_power <= 0.0))
    {
        clear_seed();
        return false;
    }

    mSeedInstalled = true;
    mSeed.mean_power = seed.mean_block_power;
    mSeed.blocks = seed.quiet_blocks;
    mSeed.end_sample = 0U; // the exporting stream's position is not this stream's
    return true;
}

void Ale2GToneSnrBaseline::clear_seed() noexcept
{
    // Only the seed: the live learner and an already-latched burst
    // reference (a copy in mChoice) stay untouched - the burst keeps the
    // one reference it selected, bounded by the freeze lifetime cap.
    mSeedInstalled = false;
    mSeed = Snapshot{};
}

void Ale2GToneSnrBaseline::choose_reference(std::uint64_t first_signal_sample) noexcept
{
    // The burst's FIRST accepted word chooses the ONE reference it will
    // keep: the newest snapshot that ended before both the freeze trigger's
    // window and the word itself, at most 2 s old at the word's start - and
    // where no such snapshot exists (a burst that froze on arrival before
    // this visit learned its own quiet), an imported prior-visit seed is
    // latched instead, as an EXTERNAL reference. A first word that finds
    // neither makes the whole burst unknown; the source never swaps
    // mid-burst.
    mChosen = true;
    mChoiceValid = false;
    mChoiceExternal = false;

    for (std::size_t back = 1U; back <= mSnapshotCount; ++back)
    {
        const std::size_t index = (mSnapshotHead + ale_snr_snapshot_ring - back) % ale_snr_snapshot_ring;
        const Snapshot& candidate = mSnapshots[index];

        if ((candidate.end_sample <= mFreezeTriggerStartSample) && (candidate.end_sample <= first_signal_sample))
        {
            const std::uint64_t age = first_signal_sample - candidate.end_sample;

            if (age <= ale_snr_baseline_maximum_age_samples)
            {
                mChoice = candidate;
                mChoiceValid = true;
            }

            break; // newest predating snapshot fixes the choice, valid or not
        }
    }

    if (!mChoiceValid && mSeedInstalled)
    {
        mChoice = mSeed;
        mChoiceValid = true;
        mChoiceExternal = true;
    }
}

// 50K view: Attach an estimated tone-band SNR only when a baseline is qualified.
// Detailed view: Require frozen activity and select one reference for the burst.
// Prefer a recent pre-burst quiet snapshot; an installed host-validated seed is the
// fallback. Check the freeze lifetime and finite positive powers before writing
// out. A failed call leaves out unchanged; the caller must respect the false return.
// 5th-grade view: Compare the word with noise measured before it started. If that
// comparison is unavailable or too old, report no measurement rather than zero.
bool Ale2GToneSnrBaseline::measure(double signal_mean_power, std::size_t signal_symbols, std::uint64_t first_signal_sample, Ale2GToneSnr& out) noexcept
{
    if (!mFrozen)
    {
        // A burst that never tripped the dominance freeze gets no figure: the
        // live ring would be contaminated by the signal itself.
        return false;
    }

    if (!mChosen)
    {
        choose_reference(first_signal_sample);
    }

    if (!mChoiceValid)
    {
        return false;
    }

    // The frozen baseline serves a long burst, but not for ever: the cap is
    // on the FREEZE's age at the word. A word may legitimately start before
    // the freeze itself (the trigger needs 4 dominated blocks), so only a
    // word later than the freeze accrues age. The cap binds the latched
    // reference identically whatever its source - a two-minute burst has
    // outlived any claim its pre-burst reference still describes the
    // channel - and so does the credibility check below.
    const std::uint64_t freeze_age = (first_signal_sample > mFreezeSample) ? (first_signal_sample - mFreezeSample) : 0U;

    if (freeze_age > ale_snr_freeze_lifetime_samples)
    {
        return false;
    }

    if ((signal_symbols == 0U) || !std::isfinite(signal_mean_power) || (signal_mean_power <= 0.0) || (mChoice.mean_power <= 0.0) || (signal_mean_power <= mChoice.mean_power))
    {
        return false; // no credible positive signal above the baseline
    }

    out.signal_plus_noise_power = signal_mean_power;
    out.noise_power = mChoice.mean_power;
    out.signal_symbols = signal_symbols;
    out.baseline_symbols = mChoice.blocks;
    out.baseline_end_sample = mChoiceExternal ? 0U : mChoice.end_sample;
    out.first_signal_sample = first_signal_sample;
    out.baseline_external = mChoiceExternal;
    return true;
}

} // namespace modem::m141
