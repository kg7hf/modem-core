// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once
#include "modem/m141/profiles/ale_2g_profile.hpp"
#include "modem/m141/rx/receive_types.hpp"
#include "modem/m141/rx/tone_detector.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

// =============================================================================
// tone_snr.hpp - the quiet-baseline estimated SNR for accepted 2G ALE words
// =============================================================================
// An APPROXIMATE received-power SNR, not SINAD and not the RF LQA register: the
// mean 8-tone-bank power of an accepted word's 49 aligned symbols against the
// mean 8-tone-bank power of the same bands learned from the quiet channel just
// before the burst. Both sides use the identical ale_detect_tones() projection
// over 384-sample windows, so the ratio is self-consistent and flat gain
// cancels. Nothing here alters a decoder decision; the measurement only
// observes.
//
// HOW THE BASELINE IS LEARNED. The raw input is cut into fixed 8 ms blocks (384
// samples, phase fixed at the stream's start - independent of caller chunking
// and of acquisition replay). A block QUALIFIES for the baseline when it is not
// tone-dominated (peak/sum < 0.5) and its power is finite and positive. The
// learner keeps the latest 64 blocks; every 8 blocks, while unfrozen, it
// records a SNAPSHOT (mean qualifying power, count, end sample) when at least
// 32 of the 64 qualify. The 48-snapshot ring spans ~3 s, enough to reach back
// past the worst delayed first word (~147-symbol acquisition plus 48-symbol
// late delivery, ~1.6 s).
//
// FREEZE / THAW. Sustained activity - at least 4 tone-dominated blocks among
// the latest 8, never a single spike - FREEZES the learner. The measurement for
// a frozen burst uses the newest snapshot that ended BEFORE the freeze
// trigger's own 8-block window AND before the first accepted word's first
// sample; that snapshot must be at most 2 s old at that word's start, or the
// whole burst reports unknown. Once chosen, the snapshot serves every later
// word of the burst while the freeze is younger than 120 s; past the cap the
// figure is unknown until quiet. The learner THAWS - never while active - only
// when the latest 64 blocks hold at least 56 non-dominated AND no word has
// been accepted for 784 ms.
//
// Measurement limitations:
//  - A burst too weak to trip the dominance freeze (tone-band SNR near or
//    below 0 dB) never freezes the learner, so its words carry NO figure: the
//    live ring would be contaminated by the signal itself and a poisoned
//    baseline will not be reported.
//  - AGC / device compression between the quiet baseline and the burst is
//    UNMEASURED here and can bias the estimate either way; the figure is only
//    valid as an SNR estimate when the gain state is unchanged. The host's
//    fence (invalidate) exists for known source, channel or gain changes.
//
// AGGREGATION (for the terminal): combine words with weighted LINEAR sums
// before the single log:
//   snr_db = 10*log10( (sum_i s_i*n_i - sum_i b_i*n_i) / (sum_i b_i*n_i) )
// with s_i = signal_plus_noise_power, b_i = noise_power and n_i =
// signal_symbols of word i. Never average dB values.
// =============================================================================

namespace modem::m141
{

// One baseline block is one nominal symbol of raw input: 384 samples, 8 ms.
inline constexpr std::size_t ale_snr_block_samples = ale_samples_per_symbol;
// The learner's window: the latest 64 blocks, 512 ms.
inline constexpr std::size_t ale_snr_block_ring = 64U;
// A snapshot needs at least this many qualifying blocks of the 64.
inline constexpr std::size_t ale_snr_minimum_baseline_blocks = 32U;
// A block with peak/sum at or above this is tone-dominated: activity, never baseline.
inline constexpr float ale_snr_dominance_limit = 0.5F;
// Freeze on sustained activity: at least 4 dominated among the latest 8 blocks.
inline constexpr std::size_t ale_snr_freeze_window = 8U;
inline constexpr std::size_t ale_snr_freeze_dominated = 4U;
// Thaw only when the latest 64 blocks hold at least 56 non-dominated...
inline constexpr std::size_t ale_snr_thaw_quiet_blocks = 56U;
// ...and no word has been accepted for 784 ms (one 49-symbol word plus the
// 48-symbol late-delivery window), so a weak-but-decoding sounding never thaws.
inline constexpr std::uint64_t ale_snr_thaw_word_silence_samples = 98U * ale_samples_per_symbol;
// The chosen snapshot must be at most this old at the first accepted word's start.
inline constexpr std::uint64_t ale_snr_baseline_maximum_age_samples = std::uint64_t{2U} * ale_audio_sample_rate_hz.hertz();
// A frozen baseline serves a long burst at most this long; past it, unknown until quiet.
inline constexpr std::uint64_t ale_snr_freeze_lifetime_samples = std::uint64_t{120U} * ale_audio_sample_rate_hz.hertz();
// Snapshot cadence and history: one per 8 blocks (64 ms), 48 kept (~3 s).
inline constexpr std::size_t ale_snr_snapshot_interval_blocks = 8U;
inline constexpr std::size_t ale_snr_snapshot_ring = 48U;

// A portable snapshot of trusted quiet for a host-owned per-channel cache
// (the "aged seed"). Device-independent and clockless: no channel identity,
// no gain state, no wall time - the HOST owns per-channel keying, age policy
// (the 120 s hard cap included) and capture-path validity, and the core
// applies no de-aging. observed_end_sample is the snapshot's raw-input
// position in ITS OWN stream: the observation's identity, so re-exporting
// the same snapshot returns the same value and an old observation can never
// be stamped as newly observed; age_samples is the exact age at export -
// the samples from the end of the snapshot's last qualifying quiet block to
// the export call, in the exporting stream's 48 kHz sample count - from
// which the host computes the observation time it keeps for the life of its
// cache entry. Both are the host's freshness bookkeeping only - import
// never reinterprets them against the new stream's cursor.
struct Ale2GToneSnrBaselineSeed
{
    double mean_block_power{};           // mean qualifying 8 ms block power, ale_detect_tones scale
    std::uint32_t quiet_blocks{};        // evidence behind the mean; 0 = empty
    std::uint64_t observed_end_sample{}; // the snapshot's position in the exporting stream
    std::uint64_t age_samples{};         // exact age at the moment of export
};

// The quiet-baseline learner and per-word combiner. Fixed storage, no heap, no
// device knowledge; the stream feeds it raw fixed-phase blocks and asks it to
// qualify each accepted word's measurement. All positions are RAW INPUT sample
// indices from one monotonic cursor the caller owns.
class Ale2GToneSnrBaseline
{
public:
    // One completed fixed 8 ms raw-input block. `end_sample` is one past the
    // block's last raw sample.
    void push_block(const Ale2GToneEnergies& energies, std::uint64_t end_sample) noexcept;

    // The decoder accepted a word around this input position; feeds only the
    // thaw rule (a decoding burst must never thaw the baseline).
    void note_word(std::uint64_t input_sample) noexcept;

    // The host's fence: a known source, channel or gain change. Forgets every
    // learned block, snapshot, freeze and choice; the caller keeps its cursor.
    void invalidate() noexcept;

    // Qualify one accepted word's measurement against the pre-burst baseline.
    // `signal_mean_power` is the word's mean per-symbol 8-bin power on the
    // ale_detect_tones scale; `first_signal_sample` is the word's first raw
    // sample. Returns false - and the word carries NO figure - unless every
    // policy condition holds. Latches the chosen snapshot for the burst.
    [[nodiscard]] bool measure(double signal_mean_power, std::size_t signal_symbols, std::uint64_t first_signal_sample, Ale2GToneSnr& out) noexcept;

    // Export the newest trusted quiet snapshot for the host's cache. Succeeds
    // ONLY while unfrozen with a recorded qualifying snapshot - trusted quiet
    // at the moment of export; a frozen or unproven learner returns false, so a
    // mid-burst or contaminated state never leaves it. An IMPORTED seed can
    // never be re-exported: seeds never enter the snapshot ring, so until
    // this visit's own quiet records a snapshot export returns false - a
    // revisit with no new quiet keeps the host's existing entry and its
    // original age untouched. `current_sample` is the caller's input cursor,
    // for the exact age. A cheap const read: call it after each new quiet
    // snapshot and once before the fence.
    [[nodiscard]] bool export_seed(std::uint64_t current_sample, Ale2GToneSnrBaselineSeed& out) const noexcept;

    // Install a prior-visit seed as the EXTERNAL baseline. ARRIVAL-ONLY:
    // call after the fence, before any activity has frozen the learner and
    // before any word of this visit - a frozen or word-bearing learner
    // returns false. Only the power and evidence count are read - the position
    // fields belong to the host's bookkeeping. Refused (returns false) when
    // the evidence is below the learner's own snapshot minimum (32 blocks)
    // or the power is not finite and positive - and EVERY refusal also
    // clears any previously installed seed, so an older seed can never
    // silently remain active past a failed refresh. FRESHNESS is the host's:
    // it retains the seed's original age and, when its policy expires the
    // observation during a quiet dwell, calls clear_seed(); a burst that has
    // already latched the seed keeps it for that burst (bounded by the
    // existing per-burst freeze lifetime cap) - validity is max age at the
    // burst's selection, never permanence.
    [[nodiscard]] bool import_seed(const Ale2GToneSnrBaselineSeed& seed) noexcept;

    // Forget ONLY the imported seed: the live quiet learner, any in-progress
    // burst and its already-latched reference stay untouched.
    void clear_seed() noexcept;

    [[nodiscard]] bool frozen() const noexcept { return mFrozen; }

private:
    struct Block
    {
        float power{};
        bool qualifying{};
        bool dominated{};
    };

    struct Snapshot
    {
        double mean_power{};
        std::size_t blocks{};
        std::uint64_t end_sample{};
        // The end of the newest QUALIFYING quiet block at record time: the
        // observation's true identity for seed export. end_sample above is
        // the record moment (every 8 blocks) and keeps serving the live
        // 2 s/freeze rules unchanged; the two differ when non-qualifying
        // blocks (digital silence, a muted input) trail the real quiet, and
        // exporting the record moment would stamp the SAME quiet data as a
        // new observation again and again.
        std::uint64_t last_qualifying_end{};
    };

    void record_snapshot(std::uint64_t end_sample) noexcept;
    void choose_reference(std::uint64_t first_signal_sample) noexcept;

    std::array<Block, ale_snr_block_ring> mBlocks{};
    std::size_t mBlockHead{};  // next write position
    std::size_t mBlockCount{}; // 0..ale_snr_block_ring
    std::size_t mBlocksSinceSnapshot{};
    std::uint64_t mLastQualifyingEnd{}; // end of the newest qualifying block

    std::array<Snapshot, ale_snr_snapshot_ring> mSnapshots{};
    std::size_t mSnapshotHead{};  // next write position
    std::size_t mSnapshotCount{}; // 0..ale_snr_snapshot_ring

    bool mFrozen{};
    std::uint64_t mFreezeSample{};             // input position at the freeze
    std::uint64_t mFreezeTriggerStartSample{}; // start of the 8-block trigger window
    // Blocks seen since the freeze: the thaw's quiet criterion reads the full
    // 64-block ring, which right after a freeze still holds PRE-trigger quiet
    // - enough for one stray non-dominated block to look like 56/64 and thaw
    // mid-burst before the first word even decodes. Thaw evidence must be
    // entirely post-freeze, so the criterion waits out one whole ring.
    std::size_t mBlocksSinceFreeze{};

    bool mHaveWord{};
    std::uint64_t mLastWordSample{};

    // The ONE reference chosen by the burst's first accepted word - this
    // visit's own snapshot, or the imported seed where no valid snapshot
    // exists - latched for the rest of the freeze. A first word that finds
    // neither makes the whole burst unknown; the source never swaps
    // mid-burst, and every later check (freeze lifetime, credibility) runs
    // on the latched reference identically for both sources.
    bool mChosen{};
    bool mChoiceValid{};
    bool mChoiceExternal{}; // the latched reference is the imported seed
    Snapshot mChoice{};

    // The imported prior-visit seed, held as an external baseline. Its
    // end_sample stays 0: the position belongs to the exporting stream and
    // is never reinterpreted here.
    bool mSeedInstalled{};
    Snapshot mSeed{};
};

} // namespace modem::m141
