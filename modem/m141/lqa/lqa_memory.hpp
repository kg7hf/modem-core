// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once
#include "modem/common/convert.hpp"
#include "modem/common/status.hpp"
#include "modem/common/types.hpp"

/*
================================================================================
lqa_memory.hpp - 2G ALE Link Quality Analysis memory (A.5.4.1)
================================================================================
WHAT THIS IS

  Which channel should I call on?

  A scanning station hears traffic on many channels.  Every frame it decodes
  carries, for free, a measurement of how good that channel was at that moment.
  This module remembers those measurements per channel, ages them, and answers
  the only question that matters: rank them, best first.

  A.5.4.1 says LQA memory holds BER / SINAD / multipath scores per channel and
  that "the best-scoring channels are tried first when calling".  That sentence
  is the entire contract of this file.

--------------------------------------------------------------------------------
TEACHING NOTES

1. The score is INVERTED relative to the measurement, exactly once, here.
   A.5.4.1.1's coarse BER is the count of non-unanimous 2-of-3 votes out of 48:
   range 0..48, and HIGHER IS WORSE.  A.5.4.1 says higher presented scores mean
   BETTER channels.  Both are true, and they point opposite ways, so something
   has to flip - and it flips in exactly one place:

       score = ale_lqa_votes_per_word - vote_disagreements      // 48 - n

   Nothing downstream re-inverts.  Every score in this header, in the ranking
   and in the caller's hands is "higher is better".  Every raw
   `vote_disagreements` anywhere in the receiver is "higher is worse".  If you
   ever find yourself writing `48 -` a second time, one of the two is wrong.

2. Only the BER score is defined by the standard.  SINAD and MP are carried,
   not invented.
   The mined standard text gives the coarse BER formula and says LQA memory
   holds SINAD and multipath too - but not how those are scored or combined.
   So this module stores them when a caller supplies them, reports them back
   untouched, and ranks on the BER score alone.  Inventing a weighted sum here
   would manufacture a conformance claim out of a gap.  When the scoring is
   known, `effective_score` is the one function that changes.

3. Aging is a POLICY, not a standard value.
   Nothing in A.5.4.1 says how long an observation stays relevant; sounding
   periods are explicitly a network-management decision.  So aging is one
   configurable span and one straight-line decay, and the default is declared a
   choice rather than a conformance value:

       effective = smoothed_score * max(0, 1 - age / decay_span_ms)

   One knob, one formula.  A second threshold would be a second thing to get
   wrong, and the standard does not ask for one.

4. "Never heard" and "heard, long ago" are DIFFERENT, and the caller chooses.
   A channel decayed to zero is known-bad-or-forgotten.  A channel never
   observed is unknown - and an unknown channel may well be worth trying, since
   the alternative is never discovering it recovered.  That trade is network
   policy, so this module reports the distinction as `Ale2GChannelStatus` and
   leaves selection to its caller: `best_channel` returns only ranked channels,
   and `ranked_channels` hands back every channel with its status so a caller
   can implement its own exploration rule.

5. No clock of its own; ages use the caller's millisecond timeline.
   The signed difference of uint32_t stamps handles counter wrap while intervals
   remain shorter than half the counter range. A future-stamped observation is
   clamped to age zero. The caller must not retain observations across a clock
   reset or a gap long enough to make the ordering ambiguous.

6. Storage policy sits OUTSIDE the demodulator.
   This module includes no receiver header and has no dependency on tones,
   symbols or words.  It takes plain measurements in and gives rankings out, so
   the demodulator never grows a database and the database never grows a
   demodulator.  Channels are caller-assigned indices, not frequencies: what a
   channel IS belongs to the channel list, which is the caller's.

7. Bounded and allocation-free.
   Fixed capacity, `std::array`, no heap at any point.  Ranking sorts into the
   caller's span by selection sort - at `ale_lqa_max_channels` entries that is
   trivially cheap, and it needs no scratch buffer of its own.
================================================================================
*/

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace modem::m141
{

// The A.5.4.1.1 vote count is over the 48 coded bits of one word, so the coarse
// BER - and therefore the score derived from it - lives in 0..48.
inline constexpr std::uint8_t ale_lqa_votes_per_word = 48U;

// Capacity. Ten channels is the scan-cycle example the standard's timing works
// from; 32 leaves room for a real deployment channel list without pretending to
// be unbounded.
inline constexpr std::size_t ale_lqa_max_channels = 32U;

// Policy defaults, declared as CHOICES (teaching note 3), not conformance values.
inline constexpr std::uint32_t ale_lqa_default_decay_span_ms = 3600000U; // one hour
inline constexpr float ale_lqa_default_smoothing = 0.5F;                 // new obs counts half

// One frame's worth of link quality, as measured by the receiver that decoded it.
struct Ale2GLqaObservation
{
    // A.5.4.1.1 coarse BER: non-unanimous 2-of-3 votes out of 48. HIGHER IS WORSE.
    // This is `Ale2GWordDiagnostics::vote_disagreements` summed/averaged over the
    // frame by the caller - the receiver already produces it per word.
    std::uint8_t vote_disagreements{};

    // Carried, not scored (teaching note 2). Meaning is the caller's.
    std::uint8_t sinad{};
    std::uint8_t multipath{};
    bool has_sinad{false};
    bool has_multipath{false};
};

enum class Ale2GChannelStatus : std::uint8_t
{
    unobserved, // never heard on - unknown, not bad
    ranked,     // observed recently enough to carry weight
    stale,      // observed, but decayed to nothing
};

struct Ale2GChannelRank
{
    std::size_t channel{};
    float score{};                // age-decayed, HIGHER IS BETTER, 0..48
    float smoothed_score{};       // before decay, for diagnostics
    std::uint32_t age_ms{};       // since the last observation
    std::uint16_t observations{}; // how many have landed on this channel
    Ale2GChannelStatus status{Ale2GChannelStatus::unobserved};

    // Last carried values; meaningless unless the matching flag is set.
    std::uint8_t sinad{};
    std::uint8_t multipath{};
    bool has_sinad{false};
    bool has_multipath{false};
};

struct Ale2GLqaConfig
{
    // Straight-line decay span. An observation this old scores zero.
    std::uint32_t decay_span_ms{ale_lqa_default_decay_span_ms};

    // EWMA weight given to each new observation, in (0, 1]. 1.0 keeps only the
    // most recent; small values remember a long history.
    float smoothing{ale_lqa_default_smoothing};
};

// Per-channel LQA memory: observe, age, rank. See teaching note 6 - this owns no
// receiver state and no channel definitions, only scores against indices.
class Ale2GLqaMemory
{
public:
    Ale2GLqaMemory() noexcept = default;

    // Sizes the memory and clears it. `channel_count` must be 1..ale_lqa_max_channels;
    // `smoothing` must be in (0, 1]; `decay_span_ms` must be non-zero.
    [[nodiscard]] ::modem::common::Status configure(std::size_t channel_count, const Ale2GLqaConfig& config) noexcept;

    // Records one frame's measurement against a channel. Rejects an out-of-range
    // channel or a vote count above 48 rather than clamping - a count over 48 means
    // the caller summed instead of averaging, and silently clamping would hide it.
    [[nodiscard]] ::modem::common::Status observe(std::size_t channel, const Ale2GLqaObservation& observation, std::uint32_t now_ms) noexcept;

    // One channel's current standing.
    [[nodiscard]] ::modem::common::Result<Ale2GChannelRank> rank(std::size_t channel, std::uint32_t now_ms) const noexcept;

    // The best channel to call on, or `unavailable` when none is ranked - which is
    // the appropriate result on a cold start, and the caller's cue to explore.
    [[nodiscard]] ::modem::common::Result<std::size_t> best_channel(std::uint32_t now_ms) const noexcept;

    // Every channel, best first, written into the caller's span. Ties break toward
    // the more recently observed, then the lower index, so the order is total and
    // repeatable. `out` must hold at least channel_count() entries.
    [[nodiscard]] ::modem::common::Status ranked_channels(std::span<Ale2GChannelRank> out, std::uint32_t now_ms) const noexcept;

    void clear() noexcept;

    [[nodiscard]] std::size_t channel_count() const noexcept { return mChannelCount; }

    [[nodiscard]] const Ale2GLqaConfig& config() const noexcept { return mConfig; }

private:
    struct Entry
    {
        float smoothed_score{};
        std::uint32_t last_ms{};
        std::uint16_t observations{};
        std::uint8_t sinad{};
        std::uint8_t multipath{};
        bool has_sinad{false};
        bool has_multipath{false};
    };

    [[nodiscard]] Ale2GChannelRank rank_entry(std::size_t channel, std::uint32_t now_ms) const noexcept;

    std::array<Entry, ale_lqa_max_channels> mEntries{};
    Ale2GLqaConfig mConfig{};
    std::size_t mChannelCount{};
};

// Age of a stamp, wrap-safe (teaching note 5). A stamp in the future gives zero.
[[nodiscard]] std::uint32_t ale_lqa_elapsed_ms(std::uint32_t then_ms, std::uint32_t now_ms) noexcept;

// The one inversion (teaching note 1): A.5.4.1.1 vote count -> presented score.
[[nodiscard]] constexpr float ale_lqa_score_from_votes(std::uint8_t vote_disagreements) noexcept
{
    const std::uint8_t clamped = vote_disagreements > ale_lqa_votes_per_word ? ale_lqa_votes_per_word : vote_disagreements;
    return ::modem::common::as_real(ale_lqa_votes_per_word - clamped);
}

} // namespace modem::m141
