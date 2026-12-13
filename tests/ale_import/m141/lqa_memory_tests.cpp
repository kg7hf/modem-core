// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// LQA memory tests: A.5.4.1 per-channel link quality, aging and ranking.
//
// Three cases distinguish the main failure modes.
//
// The first is the INVERSION test. A.5.4.1.1's coarse BER counts non-unanimous votes,
// where higher is worse; A.5.4.1 says higher presented scores are better. The module
// flips that in exactly one place, and a second flip anywhere would be invisible in
// normal operation and catastrophic in selection - it would make the engine reliably
// choose the worst channel it knows. So the orientation is pinned at both ends.
//
// The second is the WRAP test. A 32-bit millisecond counter wraps every 49.7 days. An
// observation stamped just before the wrap, aged with a plain unsigned subtraction,
// reads as ~49 days old and drops off the ranking the instant the clock rolls - on a
// station that has been up for seven weeks, every channel it knows goes stale at once.
//
// The third is the gate: two channels of differing quality, and the memory must pick
// the better one. That is Gate 8 in miniature.

#include "modem/m141/lqa/lqa_memory.hpp"
#include "tests/ale_import/m141/ale_2g_test_support.hpp"

#include <cstdint>

namespace modem_test
{

using ::modem::common::StatusCode;
using ::modem::m141::Ale2GChannelRank;
using ::modem::m141::Ale2GChannelStatus;
using ::modem::m141::Ale2GLqaConfig;
using ::modem::m141::Ale2GLqaMemory;
using ::modem::m141::Ale2GLqaObservation;
using ::modem::m141::ale_lqa_elapsed_ms;
using ::modem::m141::ale_lqa_max_channels;
using ::modem::m141::ale_lqa_score_from_votes;

namespace
{

using namespace modem::m141;

[[nodiscard]] Ale2GLqaObservation votes(std::uint8_t disagreements) noexcept
{
    Ale2GLqaObservation observation{};
    observation.vote_disagreements = disagreements;
    return observation;
}

[[nodiscard]] Ale2GLqaMemory make_memory(std::size_t channels, std::uint32_t decay_span_ms, float smoothing) noexcept
{
    Ale2GLqaMemory memory{};
    Ale2GLqaConfig config{};
    config.decay_span_ms = decay_span_ms;
    config.smoothing = smoothing;
    CHECK(memory.configure(channels, config).is_ok());
    return memory;
}

// --------------------------------------------------------------------------------
// The inversion (teaching note 1) - pinned at both ends and in the middle.
void test_score_orientation() noexcept
{
    // A perfect word: no disagreements. Best possible score.
    CHECK(nearly_equal(ale_lqa_score_from_votes(0U), 48.0F, 1.0e-6F));
    // Every vote split: the worst the measurement can report. Worst possible score.
    CHECK(nearly_equal(ale_lqa_score_from_votes(48U), 0.0F, 1.0e-6F));
    // Monotone, and the right way round: MORE disagreements must score LOWER.
    CHECK(ale_lqa_score_from_votes(4U) > ale_lqa_score_from_votes(20U));
    CHECK(nearly_equal(ale_lqa_score_from_votes(12U), 36.0F, 1.0e-6F));
    // Out-of-range input is clamped in the pure helper (it cannot report), but
    // observe() rejects it - see test_observe_rejects_impossible_counts.
    CHECK(nearly_equal(ale_lqa_score_from_votes(200U), 0.0F, 1.0e-6F));
}

// --------------------------------------------------------------------------------
void test_configure_validates() noexcept
{
    Ale2GLqaMemory memory{};
    Ale2GLqaConfig config{};
    CHECK(!memory.configure(0U, config).is_ok());
    CHECK(!memory.configure(ale_lqa_max_channels + 1U, config).is_ok());
    config.decay_span_ms = 0U;
    CHECK(!memory.configure(4U, config).is_ok());
    config.decay_span_ms = 1000U;
    config.smoothing = 0.0F;
    CHECK(!memory.configure(4U, config).is_ok());
    config.smoothing = 1.5F;
    CHECK(!memory.configure(4U, config).is_ok());
    config.smoothing = 1.0F;
    CHECK(memory.configure(4U, config).is_ok());
    CHECK(memory.channel_count() == 4U);
    // Unconfigured memory refuses work rather than reading uninitialised entries.
    Ale2GLqaMemory fresh{};
    CHECK(!fresh.observe(0U, votes(0U), 0U).is_ok());
    CHECK(!fresh.best_channel(0U));
}

// --------------------------------------------------------------------------------
void test_observe_rejects_impossible_counts() noexcept
{
    Ale2GLqaMemory memory = make_memory(2U, 1000U, 1.0F);
    // 48 is the maximum the A.5.4.1.1 voter can produce; 49 means the caller summed
    // per-word counts instead of averaging them. Rejected, not clamped, so the bug
    // surfaces instead of becoming a plausible score.
    CHECK(memory.observe(0U, votes(48U), 0U).is_ok());
    CHECK(!memory.observe(0U, votes(49U), 0U).is_ok());
    // Out-of-range channel.
    CHECK(!memory.observe(2U, votes(0U), 0U).is_ok());
}

// --------------------------------------------------------------------------------
// A first observation must set the level outright. Seeding the EWMA from zero would
// make a PERFECT first frame read as half-bad purely for being first - and on a cold
// start every channel's first frame is first.
void test_first_observation_is_not_smoothed_against_zero() noexcept
{
    Ale2GLqaMemory memory = make_memory(1U, 100000U, 0.5F);
    CHECK(memory.observe(0U, votes(0U), 0U).is_ok());
    const auto ranked = memory.rank(0U, 0U);
    CHECK(ranked.has_value());
    CHECK(nearly_equal(ranked.value().smoothed_score, 48.0F, 1.0e-6F));
    CHECK(ranked.value().observations == 1U);
}

// --------------------------------------------------------------------------------
void test_smoothing_tracks_a_change() noexcept
{
    Ale2GLqaMemory memory = make_memory(1U, 100000U, 0.5F);
    // Perfect, then fully split: with alpha 0.5 the level must land exactly halfway.
    CHECK(memory.observe(0U, votes(0U), 0U).is_ok());  // score 48
    CHECK(memory.observe(0U, votes(48U), 0U).is_ok()); // score 0
    auto ranked = memory.rank(0U, 0U);
    CHECK(ranked.has_value());
    CHECK(nearly_equal(ranked.value().smoothed_score, 24.0F, 1.0e-6F));
    // And again: 24 -> 12.
    CHECK(memory.observe(0U, votes(48U), 0U).is_ok());
    ranked = memory.rank(0U, 0U);
    CHECK(ranked.has_value());
    CHECK(nearly_equal(ranked.value().smoothed_score, 12.0F, 1.0e-6F));
    // alpha = 1 keeps only the newest.
    Ale2GLqaMemory newest = make_memory(1U, 100000U, 1.0F);
    CHECK(newest.observe(0U, votes(0U), 0U).is_ok());
    CHECK(newest.observe(0U, votes(24U), 0U).is_ok());
    const auto only_newest = newest.rank(0U, 0U);
    CHECK(only_newest.has_value());
    CHECK(nearly_equal(only_newest.value().smoothed_score, 24.0F, 1.0e-6F));
}

// --------------------------------------------------------------------------------
void test_decay_and_staleness() noexcept
{
    Ale2GLqaMemory memory = make_memory(1U, 1000U, 1.0F);
    CHECK(memory.observe(0U, votes(0U), 0U).is_ok()); // score 48 at t = 0
    // Fresh: full score.
    auto ranked = memory.rank(0U, 0U);
    CHECK(ranked.has_value());
    CHECK(ranked.value().status == Ale2GChannelStatus::ranked);
    CHECK(nearly_equal(ranked.value().score, 48.0F, 1.0e-4F));
    // Half the span: half the score, and the smoothed level is untouched.
    ranked = memory.rank(0U, 500U);
    CHECK(ranked.has_value());
    CHECK(ranked.value().status == Ale2GChannelStatus::ranked);
    CHECK(nearly_equal(ranked.value().score, 24.0F, 1.0e-4F));
    CHECK(nearly_equal(ranked.value().smoothed_score, 48.0F, 1.0e-6F));
    CHECK(ranked.value().age_ms == 500U);
    // At and past the span: stale, score zero, but the observation count is kept -
    // "heard, long ago" stays distinguishable from "never heard".
    ranked = memory.rank(0U, 1000U);
    CHECK(ranked.has_value());
    CHECK(ranked.value().status == Ale2GChannelStatus::stale);
    CHECK(nearly_equal(ranked.value().score, 0.0F, 1.0e-6F));
    CHECK(ranked.value().observations == 1U);
    ranked = memory.rank(0U, 5000U);
    CHECK(ranked.has_value());
    CHECK(ranked.value().status == Ale2GChannelStatus::stale);
    // Never observed is its own status, not a zero score.
    Ale2GLqaMemory cold = make_memory(1U, 1000U, 1.0F);
    const auto unseen = cold.rank(0U, 0U);
    CHECK(unseen.has_value());
    CHECK(unseen.value().status == Ale2GChannelStatus::unobserved);
    CHECK(unseen.value().observations == 0U);
}

// --------------------------------------------------------------------------------
// The wrap. A 32-bit millisecond counter rolls every 49.7 days; the embedded targets
// run a free-running timer that really does.
void test_age_is_wrap_safe() noexcept
{
    const std::uint32_t before_wrap = 0xFFFFF000U;
    const std::uint32_t after_wrap = 0x00001000U; // 8192 ms later, across the roll
    CHECK(ale_lqa_elapsed_ms(before_wrap, after_wrap) == 8192U);
    CHECK(ale_lqa_elapsed_ms(0U, 1000U) == 1000U);
    // A stamp in the future (a stepped clock) reads as age zero, NOT as ~49 days.
    CHECK(ale_lqa_elapsed_ms(1000U, 0U) == 0U);
    // End to end: an observation taken just before the wrap must still rank after it.
    Ale2GLqaMemory memory = make_memory(1U, 60000U, 1.0F);
    CHECK(memory.observe(0U, votes(0U), before_wrap).is_ok());
    const auto ranked = memory.rank(0U, after_wrap);
    CHECK(ranked.has_value());
    CHECK(ranked.value().age_ms == 8192U);
    CHECK(ranked.value().status == Ale2GChannelStatus::ranked);
    // A plain unsigned subtraction here would have produced ~4.29e9 ms and dropped
    // this channel off the ranking entirely.
    CHECK(ranked.value().score > 40.0F);
}

// --------------------------------------------------------------------------------
// Gate 8 in miniature: quality differs, the memory picks the better channel.
void test_selects_the_better_channel() noexcept
{
    Ale2GLqaMemory memory = make_memory(3U, 600000U, 1.0F);
    CHECK(memory.observe(0U, votes(30U), 1000U).is_ok()); // poor    -> 18
    CHECK(memory.observe(1U, votes(2U), 1000U).is_ok());  // good    -> 46
    CHECK(memory.observe(2U, votes(14U), 1000U).is_ok()); // middling-> 34
    const auto best = memory.best_channel(1000U);
    CHECK(best.has_value());
    CHECK(best.value() == 1U);
    // Full ordering, best first.
    std::array<Ale2GChannelRank, 3U> order{};
    CHECK(memory.ranked_channels(order, 1000U).is_ok());
    CHECK(order[0].channel == 1U);
    CHECK(order[1].channel == 2U);
    CHECK(order[2].channel == 0U);
    CHECK(order[0].score > order[1].score);
    CHECK(order[1].score > order[2].score);

    // The ranking must FOLLOW the channel: batter channel 1 until it is the worst.
    for (int i = 0; i < 3; ++i)
    {
        CHECK(memory.observe(1U, votes(44U), 2000U).is_ok()); // -> 4
    }

    const auto moved = memory.best_channel(2000U);
    CHECK(moved.has_value());
    CHECK(moved.value() == 2U);
}

// --------------------------------------------------------------------------------
void test_cold_start_and_ordering_of_unranked() noexcept
{
    Ale2GLqaMemory memory = make_memory(3U, 1000U, 1.0F);
    // Cold start: no channel is ranked. Not an error - the caller's cue to explore.
    const auto nothing = memory.best_channel(0U);
    CHECK(!nothing);
    CHECK(nothing.error().code == StatusCode::unavailable);
    // Channel 0 observed then allowed to decay; channel 1 observed and fresh;
    // channel 2 never heard.
    CHECK(memory.observe(0U, votes(0U), 0U).is_ok());
    CHECK(memory.observe(1U, votes(24U), 5000U).is_ok());
    std::array<Ale2GChannelRank, 3U> order{};
    CHECK(memory.ranked_channels(order, 5000U).is_ok());
    // Ranked first, then never-heard, then decayed (a tie-break convention, not a
    // recommendation - the caller has `status` and may reorder).
    CHECK(order[0].channel == 1U);
    CHECK(order[0].status == Ale2GChannelStatus::ranked);
    CHECK(order[1].channel == 2U);
    CHECK(order[1].status == Ale2GChannelStatus::unobserved);
    CHECK(order[2].channel == 0U);
    CHECK(order[2].status == Ale2GChannelStatus::stale);
    // A span smaller than the channel count is refused, not silently truncated.
    std::array<Ale2GChannelRank, 2U> too_small{};
    CHECK(!memory.ranked_channels(too_small, 5000U).is_ok());
}

// --------------------------------------------------------------------------------
// SINAD and multipath are carried, not scored (teaching note 2).
void test_sinad_and_multipath_are_carried_untouched() noexcept
{
    Ale2GLqaMemory memory = make_memory(1U, 100000U, 1.0F);
    Ale2GLqaObservation observation = votes(4U);
    observation.sinad = 21U;
    observation.has_sinad = true;
    CHECK(memory.observe(0U, observation, 0U).is_ok());
    auto ranked = memory.rank(0U, 0U);
    CHECK(ranked.has_value());
    CHECK(ranked.value().has_sinad);
    CHECK(ranked.value().sinad == 21U);
    CHECK(!ranked.value().has_multipath);
    // The score comes from the BER alone: same votes, different SINAD, same score.
    Ale2GLqaMemory other = make_memory(1U, 100000U, 1.0F);
    Ale2GLqaObservation different = votes(4U);
    different.sinad = 3U;
    different.has_sinad = true;
    CHECK(other.observe(0U, different, 0U).is_ok());
    const auto other_rank = other.rank(0U, 0U);
    CHECK(other_rank.has_value());
    CHECK(nearly_equal(ranked.value().score, other_rank.value().score, 1.0e-6F));
    // An observation that carries no SINAD must not erase one already held.
    CHECK(memory.observe(0U, votes(4U), 10U).is_ok());
    ranked = memory.rank(0U, 10U);
    CHECK(ranked.has_value());
    CHECK(ranked.value().has_sinad);
    CHECK(ranked.value().sinad == 21U);
}

} // namespace

void run_ale_2g_lqa_memory_tests() noexcept
{
    test_score_orientation();
    test_configure_validates();
    test_observe_rejects_impossible_counts();
    test_first_observation_is_not_smoothed_against_zero();
    test_smoothing_tracks_a_change();
    test_decay_and_staleness();
    test_age_is_wrap_safe();
    test_selects_the_better_channel();
    test_cold_start_and_ordering_of_unranked();
    test_sinad_and_multipath_are_carried_untouched();
}

} // namespace modem_test
