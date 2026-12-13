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
the first decodable window would permit a stable false phase. Candidate ranking
uses re-encode residual before committing to a phase.

Once locked, only that phase is decoded. A configured number of consecutive
misses releases the lock. This tolerates short fades without repeatedly searching
for a new phase. Acquisition uses a stricter residual limit than tracking because
an incorrect initial phase can contaminate many later words.

The checks serve different purposes. Hard Golay corrections alone can accept
noise inside a correction sphere. Vote disagreement detects inconsistent copies,
but repeated words can have consistent copies at a wrong rotation. Re-encoding
checks the decoded hypothesis against the received symbol sequence. These checks
reduce false acceptance; their thresholds are policy, not a proof that every
accepted word was transmitted.

Store raw energies in the ring and apply background removal while decoding.
Feeding corrected energies back into the estimator would change its own reference.
Cross-word mode also retains compatible repeated-word confidence and resets it
when a sufficiently clean contradictory word arrives. reset() clears phase and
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

    [[nodiscard]] bool locked() const noexcept { return mLocked; }

    // The most recent per-tone background, in tribit order. All zero when excision is
    // off or there has not yet been enough history.
    [[nodiscard]] const std::array<float, ale_tone_count>& tone_background() const noexcept { return mBackground.level; }

private:
    // Store raw history before estimating its background; report whether a full word is available.
    [[nodiscard]] bool append_symbol(const Ale2GToneEnergies& energies, std::size_t symbol, bool excise) noexcept;
    // Apply acquisition ranking or locked-phase miss handling after decoding the current slot.
    [[nodiscard]] bool accept_candidate(const Ale2GReceivedWord& candidate_word, bool accepted, Ale2GReceivedWord& word) noexcept;

    Ale2GReceiveOptions mOptions{};

    std::array<Ale2GToneEnergies, ale_symbols_per_word> mRing{};
    std::size_t mHead{};
    std::size_t mFilled{};
    std::size_t mSymbols{};

    bool mLocked{};
    std::size_t mLockedPhase{};
    std::size_t mConsecutiveMisses{};

    bool mHaveCandidate{};
    Ale2GReceivedWord mCandidate{};
    std::size_t mCandidateDeadline{};

    std::array<float, ale_frame_bit_count> mAccumulatedLlrs{};
    std::size_t mAccumulatedWords{};

    Ale2GToneBackground mBackground{};
};

} // namespace modem::m141
