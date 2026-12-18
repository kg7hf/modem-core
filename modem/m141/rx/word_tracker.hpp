// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

/*
Word acquisition and tracking

50K view
---------
Ale2GWordTracker turns aligned tone-energy symbols into accepted 24-bit words.
Both the batch receiver and the live receiver use this class, so word-phase
selection, decoding and acceptance rules have one implementation.

Detailed view
-------------
A 49-symbol ring supplies candidate word windows. ALE has no unique sync word
(A.5.2.5), so acquisition compares candidates across a word period. A repeated
word can produce a rotation that also decodes to a valid codeword pair; selecting
the first decodable window would permit a stable false phase. Before a candidate
can lead, check whether rotating its own tones yields a substantially lower
re-encode residual. With one fewer mismatch the rotation must also gain
more than one mean peak in predicted energy. Only contiguous received
windows can establish word phase. The first accepted window starts a
49-position comparison. Only a lower mismatch count can displace the
leader. An accepted match on all 49 tones can therefore lock immediately.
An imperfect leader can also lock early during initial acquisition. The
comparison must fit inside the original timing grace. A leading TO that
needed Golay correction can lock after 17 more symbols if all 51 fresh
bits match the start of a repeat (a full 49-bit frame plus two bits).
Each predicted tone must have positive energy and every other bin must
stay below 75% of it. Check once from the current leader's end, after
ranking the new window. Keep the first word's position and diagnostics.

For immediate early lock both halves must need zero corrections,
every symbol must have energy and the total
deficit must be less than one mean peak. A rival bin at or above 75% of
the prediction makes a symbol uncertain. With up to five uncertain symbols,
each valid hard rotation normally needs at least seven misses and must
trail by at least two mean peaks. An ordinary TO (alphanumerics with
optional trailing fill) with one miss can also beat a six-miss rotation
if every differing tone clearly favors the leader
(all other bins below 75% of its prediction). At least three differences
must fall in the suffix starting at the rival cut. Their lead alone
must exceed two mean peaks, and all other rotations must miss at least
eight tones. For six to ten uncertain symbols, their peaks together must
fall below five mean peaks. If two copies of a bit are disputed, the
predicted tone in the third copy must beat the strongest bin carrying
the opposite bit by more than the sum of the two disputed peaks. Check
each such bit separately. Three disputed copies leave no clear one.
Each rotation must then miss at least two more tones than the uncertain
count and trail by at least four mean peaks. Otherwise rank as usual.
While in_ranking_period() is true, the stream continues to refine symbol
timing at its initial rate, including after early lock.

Once locked, only that phase is decoded. A configured number of consecutive
misses releases the lock. This tolerates short fades without repeatedly searching
for a new phase. Acquisition uses a stricter residual limit than tracking because
an incorrect initial phase can contaminate many later words. Above ten tone
mismatches, a soft candidate may compete up to sixteen if both halves need
zero sign corrections, every combined bit has a definite sign and S49 favors
zero. The configured ceiling and the rotation check still apply. After a
miss, a soft word with more than sixteen mismatches must also account for
at least three quarters of the sum of the per-symbol peak energies.

During tracking, all three engines check words above sixteen mismatches
against alternative Golay halves. A competing word that gains more than
one average peak in total predicted energy vetoes the decision. The
tracker counts one miss and never emits the competing word. Hard mode
uses tone energies for this check after making its hard bit decisions.
For a weak soft return from a gap, or at 24 or more mismatches in a soft
mode, also vary the six weakest signs per half. In those slots the
proposed word must itself lead each rival by at least one mean peak.

The checks serve different purposes. Hard Golay corrections alone can accept
noise inside a correction sphere. Vote disagreement detects inconsistent copies,
but repeated words can have consistent copies at a wrong rotation. Re-encoding
checks the decoded hypothesis against the received symbol sequence. These checks
reduce false acceptance; their thresholds are policy, not a proof that every
accepted word was transmitted.

Store raw energies in the ring and apply background removal while decoding.
Feeding corrected energies back into the estimator would change its own reference.
Cross-word mode resets accumulated confidence on a clean change or when the
current slot fits a different word better within the tracking limit. reset() clears phase and
accumulation state; callers must use it when continuity is broken.

All member storage is fixed. Use sizeof(Ale2GWordTracker) in the intended build
for memory budgeting instead of assuming the ring is the whole object. Acquisition
examines more hypotheses than tracking, so budget execution time separately.

5th-grade view
--------------
Try the possible word boundaries, choose the best-supported one, and keep it
through a short fade. If that boundary stops producing acceptable words, search
again. A plausible codeword alone is not enough to establish the boundary.

*/

#include "modem/m141/fec/word_coding.hpp"
#include "modem/m141/profiles/ale_2g_profile.hpp"
#include "modem/m141/rx/receive_types.hpp"
#include "modem/m141/rx/tone_background.hpp"
#include "modem/m141/rx/tone_detector.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace modem::m141
{

// The accumulated evidence for one word position, and the rules that determine when
// that evidence is good enough to emit.
class Ale2GWordTracker
{
public:
    // Thresholds, engine and excision. Safe to call before any push; re-configuring
    // mid-stream also resets, because a threshold change invalidates a locked phase
    // that was chosen under the old one.
    void configure(const Ale2GReceiveOptions& options) noexcept;

    // Forget everything except the configuration: the ring, the phase lock, the
    // background estimate and the cross-word accumulator.
    void reset() noexcept;

    // Replace the last replay_symbols observations on the next pushes. Only
    // uncommitted history can be shortened. False leaves the tracker untouched
    // if there is no older prefix or a word phase has already been proposed.
    [[nodiscard]] bool rewind_uncommitted(std::size_t replay_symbols) noexcept;

    // Feed one symbol's tone energies, in receive order. Returns true when a word was
    // accepted, filling `word`.
    //
    // The energies must be RAW - not already background-corrected. The tracker forms
    // its background estimate from this history, and whitening the history with a
    // previous estimate would drive it toward zero over successive passes.
    [[nodiscard]] bool push(const Ale2GToneEnergies& energies, Ale2GReceivedWord& word) noexcept;

    [[nodiscard]] std::size_t symbols_seen() const noexcept { return mSymbols; }
    // Word phase is being acquired: an acceptable word has been found at this alignment
    // and the tracker commits to its phase within a word period (or on a better one).
    [[nodiscard]] bool acquiring() const noexcept { return mHaveCandidate; }

    // The first candidate starts a 49-position ranking period. A clear
    // winner can lock early. Keep refining symbol timing until the same
    // period has elapsed, even if no more word phases need decoding.
    [[nodiscard]] bool in_ranking_period() const noexcept { return mRankingRemaining != 0U; }

    [[nodiscard]] bool locked() const noexcept { return mLocked; }

    // The most recent per-tone background, in tribit order. All zero when excision is
    // off or there has not yet been enough history.
    [[nodiscard]] const std::array<float, ale_tone_count>& tone_background() const noexcept { return mBackground.level; }

private:
    // Store raw history before estimating its background; report whether a full word is available.
    [[nodiscard]] bool append_symbol(const Ale2GToneEnergies& energies, std::size_t symbol, bool excise) noexcept;
    // Compare the single-slot and repeated-word hypotheses against the current tones.
    [[nodiscard]] Ale2GDecodedWord combine_slot(const Ale2GDecodedWord& slot, const std::array<float, ale_frame_bit_count>& llrs, const std::array<std::uint8_t, ale_symbols_per_word>& tones) noexcept;
    // Require extra support for a noisy start or a weak return from a fade.
    [[nodiscard]] bool accepts_residual(const Ale2GDecodedWord& decoded, std::uint8_t mismatches, const std::array<float, ale_frame_bit_count>& llrs,
                                        const std::array<Ale2GToneEnergies, ale_symbols_per_word>& window, const std::array<std::uint8_t, ale_symbols_per_word>& tones) const noexcept;
    // Apply acquisition ranking or locked-phase miss handling after decoding the current slot.
    [[nodiscard]] bool accept_candidate(const Ale2GReceivedWord& candidate_word, bool accepted, const std::array<std::uint8_t, ale_symbols_per_word>& tones,
                                        const std::array<Ale2GToneEnergies, ale_symbols_per_word>& window, Ale2GReceivedWord& word) noexcept;

    Ale2GReceiveOptions mOptions{};

    std::array<Ale2GToneEnergies, ale_symbols_per_word> mRing{};
    std::size_t mHead{};
    std::size_t mFilled{};
    std::size_t mSymbols{};
    std::size_t mPhaseStart{}; // ordinal of the first symbol at the replacement timing

    bool mLocked{};
    bool mHaveCandidate{};
    std::size_t mLockedPhase{};
    std::size_t mConsecutiveMisses{};

    Ale2GReceivedWord mCandidate{};
    std::size_t mRankingRemaining{};

    std::array<float, ale_frame_bit_count> mAccumulatedLlrs{};
    std::size_t mAccumulatedWords{};

    Ale2GToneBackground mBackground{};
};

} // namespace modem::m141
