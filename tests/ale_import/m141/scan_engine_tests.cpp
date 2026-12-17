// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// Scan-engine tests: A.4.2 scanning, A.5.3 sounding, A.5.4.1 channel selection.
//
// Four of these carry the weight.
//
//   * GATE 8. A simulated multi-channel run where quality differs, and the engine
//     must call on the better channel - and FOLLOW it when the ranking changes.
//     This is the plan's Gate 8 at the engine level: the LQA memory proves the
//     ranking in isolation; this proves the engine acts on it.
//
//   * The SOUNDING must outlast the scan period. Sizing it against a guessed repeat
//     count instead of Ts = C x Tdrw is the exact factor-of-three trap that made the
//     scanning call too short (HANDOFF.md section 5); this pins the length to the
//     standard's own figure.
//
//   * The DWELL step is wrap-safe. A 32-bit millisecond counter rolls every 49.7
//     days and the embedded timer really does; a plain now >= deadline would step
//     early or never across the roll.
//
//   * Sounding is OFF unless asked for. A station must not put unrequested soundings
//     on a shared channel (A.5.3 makes the cadence a network decision).

#include "modem/m141/scan/scan_engine.hpp"
#include "tests/ale_import/m141/ale_2g_test_support.hpp"

#include <array>
#include <cstdint>
#include <tuple>

namespace modem_test
{

using ::modem::m141::Ale2GChannelRank;
using ::modem::m141::Ale2GLqaObservation;
using ::modem::m141::Ale2GScanAction;
using ::modem::m141::Ale2GScanConfig;
using ::modem::m141::Ale2GScanEngine;
using ::modem::m141::Ale2GScanEvent;
using ::modem::m141::Ale2GScanState;
using ::modem::m141::ale_lqa_max_channels;
using ::modem::m141::ale_scan_period_ms;

namespace
{

using namespace modem::m141;

[[nodiscard]] Ale2GLqaObservation votes(std::uint8_t disagreements) noexcept
{
    Ale2GLqaObservation observation{};
    observation.vote_disagreements = disagreements;
    return observation;
}

// A fresh engine, configured and started at t = 0. `smoothing` defaults to 1.0 so a
// single observation sets a channel's level outright, which keeps the selection tests
// reading in terms of the votes they feed.
[[nodiscard]] Ale2GScanEngine make_engine(std::size_t channels, std::uint32_t dwell_ms, std::uint32_t sounding_period_ms, float smoothing = 1.0F) noexcept
{
    Ale2GScanEngine engine{};
    Ale2GScanConfig config{};
    config.dwell_ms = dwell_ms;
    config.sounding_period_ms = sounding_period_ms;
    config.lqa.smoothing = smoothing;
    config.lqa.decay_span_ms = 600000U;
    CHECK(engine.configure("KG7HF", channels, config).is_ok());
    return engine;
}

// --------------------------------------------------------------------------------
void test_configure_validates() noexcept
{
    Ale2GScanEngine engine{};
    Ale2GScanConfig config{};
    // Empty and over-long own addresses are rejected (A.5.2.3.2 limit).
    CHECK(!engine.configure("", 4U, config).is_ok());
    CHECK(!engine.configure("TOOLONGADDRESS16", 4U, config).is_ok());
    // A zero dwell would never step off a channel.
    config.dwell_ms = 0U;
    CHECK(!engine.configure("KG7HF", 4U, config).is_ok());
    config.dwell_ms = 200U;
    // Channel count is validated by the LQA memory it configures.
    CHECK(!engine.configure("KG7HF", 0U, config).is_ok());
    CHECK(!engine.configure("KG7HF", ale_lqa_max_channels + 1U, config).is_ok());
    CHECK(engine.configure("KG7HF", 4U, config).is_ok());
    CHECK(engine.channel_count() == 4U);
    CHECK(engine.state() == Ale2GScanState::idle);
    CHECK(engine.own_address() == "KG7HF");
    // An unstarted engine does nothing on a tick and refuses to observe.
    CHECK(engine.on_tick(1000U).action == Ale2GScanAction::none);
    CHECK(!engine.observe(votes(0U), 0U).is_ok());
}

// --------------------------------------------------------------------------------
void test_start_steps_the_channel_list() noexcept
{
    Ale2GScanEngine engine = make_engine(3U, 200U, 0U);
    const Ale2GScanEvent started = engine.start(0U);
    CHECK(started.action == Ale2GScanAction::listen);
    CHECK(started.channel == 0U);
    CHECK(engine.state() == Ale2GScanState::scanning);
    // Inside the dwell, nothing happens.
    CHECK(engine.on_tick(199U).action == Ale2GScanAction::none);
    CHECK(engine.channel() == 0U);
    // At the dwell, step to the next channel.
    Ale2GScanEvent stepped = engine.on_tick(200U);
    CHECK(stepped.action == Ale2GScanAction::listen);
    CHECK(stepped.channel == 1U);
    stepped = engine.on_tick(400U);
    CHECK(stepped.channel == 2U);
    // And wrap back to the first channel.
    stepped = engine.on_tick(600U);
    CHECK(stepped.action == Ale2GScanAction::listen);
    CHECK(stepped.channel == 0U);
}

// --------------------------------------------------------------------------------
// The dwell deadline must survive the 32-bit millisecond wrap.
void test_dwell_step_is_wrap_safe() noexcept
{
    Ale2GScanEngine engine = make_engine(2U, 200U, 0U);
    const std::uint32_t base = 0xFFFFFFF0U; // 16 ms before the counter rolls
    CHECK(engine.start(base).channel == 0U);
    // 150 ms later - across the roll - the dwell has NOT expired.
    CHECK(engine.on_tick(base + 150U).action == Ale2GScanAction::none);
    // 250 ms later it has, and the step fires exactly once.
    const Ale2GScanEvent stepped = engine.on_tick(base + 250U);
    CHECK(stepped.action == Ale2GScanAction::listen);
    CHECK(stepped.channel == 1U);
    // A plain now >= deadline would have fired at base + 150 (deadline wrapped below
    // now) or never - this asserts it did neither.
}

// --------------------------------------------------------------------------------
void test_observe_records_on_the_current_channel() noexcept
{
    Ale2GScanEngine engine = make_engine(3U, 200U, 0U);
    CHECK(engine.start(0U).channel == 0U);
    // Heard a clean frame on channel 0.
    CHECK(engine.observe(votes(0U), 0U).is_ok());
    // Step to channel 1 and hear a poor one.
    CHECK(engine.on_tick(200U).channel == 1U);
    CHECK(engine.observe(votes(40U), 200U).is_ok());
    // The memory holds each against the channel it was heard on.
    const auto ch0 = engine.lqa().rank(0U, 200U);
    const auto ch1 = engine.lqa().rank(1U, 200U);
    CHECK(ch0.has_value());
    CHECK(ch1.has_value());
    CHECK(ch0.value().score > ch1.value().score);
    // An impossible observation is rejected, not clamped (the LQA memory's contract).
    CHECK(!engine.observe(votes(49U), 200U).is_ok());
}

// --------------------------------------------------------------------------------
// GATE 8: quality differs across channels; the engine selects the better one and
// follows the ranking when it changes.
void test_gate8_selects_and_follows_the_better_channel() noexcept
{
    Ale2GScanEngine engine = make_engine(5U, 200U, 0U);
    // Cold start: no channel is ranked, but selection still returns a channel to
    // explore rather than failing - the engine always has somewhere to call.
    const auto cold = engine.select_call_channel(0U);
    CHECK(cold.has_value());
    // Scan the list once, hearing a frame of different quality on each channel.
    CHECK(engine.start(1000U).channel == 0U);
    CHECK(engine.observe(votes(30U), 1000U).is_ok()); // ch0 poor     -> 18
    CHECK(engine.on_tick(1200U).channel == 1U);
    CHECK(engine.observe(votes(2U), 1200U).is_ok()); // ch1 good     -> 46
    CHECK(engine.on_tick(1400U).channel == 2U);
    CHECK(engine.observe(votes(14U), 1400U).is_ok()); // ch2 middling -> 34
    CHECK(engine.on_tick(1600U).channel == 3U);
    CHECK(engine.observe(votes(40U), 1600U).is_ok()); // ch3 bad      -> 8
    CHECK(engine.on_tick(1800U).channel == 4U);
    CHECK(engine.observe(votes(10U), 1800U).is_ok()); // ch4 good-ish -> 38
    // The engine calls on the best-scoring channel.
    const auto best = engine.select_call_channel(1800U);
    CHECK(best.has_value());
    CHECK(best.value() == 1U);
    // Full order, best first.
    std::array<Ale2GChannelRank, 5U> order{};
    CHECK(engine.ranked_channels(order, 1800U).is_ok());
    CHECK(order[0].channel == 1U);
    CHECK(order[1].channel == 4U);
    CHECK(order[2].channel == 2U);
    // Now channel 1 goes bad. Scan back around to it and hear it degrade.
    CHECK(engine.on_tick(2000U).channel == 0U);
    CHECK(engine.on_tick(2200U).channel == 1U);
    CHECK(engine.observe(votes(46U), 2200U).is_ok()); // ch1 now the worst -> 2
    // Selection follows: channel 4 is now the best.
    const auto moved = engine.select_call_channel(2200U);
    CHECK(moved.has_value());
    CHECK(moved.value() == 4U);
}

// --------------------------------------------------------------------------------
// A sounding must outlast the scan period, or a scanning receiver may never land on
// it while it is transmitting.
void test_sounding_outlasts_the_scan_period() noexcept
{
    Ale2GScanEngine engine = make_engine(5U, 200U, 1000U);
    CHECK(engine.start(0U).action == Ale2GScanAction::listen);
    // At the cadence a sounding pass begins.
    const Ale2GScanEvent sound = engine.on_tick(1000U);
    CHECK(sound.action == Ale2GScanAction::transmit_sounding);
    CHECK(sound.channel == 0U);
    CHECK(engine.state() == Ale2GScanState::sounding);
    // The frame is a real, non-empty sounding whose air time exceeds Ts = C x Tdrw.
    CHECK(engine.outgoing().word_count() > 0U);
    CHECK(engine.outgoing().duration_ms() >= ale_scan_period_ms(5U));
    // While sounding, the engine is transmitting, not listening: it refuses to observe.
    CHECK(!engine.observe(votes(0U), 1000U).is_ok());
}

// --------------------------------------------------------------------------------
// A STATED SOUNDING LENGTH OVERRIDES THE DERIVATION, which asks the wrong question: 2C + 2
// measures how long OUR scan takes, and what a sounding must outlast is the LISTENER's scan
// period. One channel derives 4 words (1568 ms) while the stations we want to reach scan
// nineteen (14.9 s), so the sounding is transmitted every time and heard almost never.
void test_sounding_words_can_be_stated() noexcept
{
    // Derived, for contrast: one channel gives 2(1) + 2 = 4 words.
    {
        Ale2GScanEngine engine = make_engine(1U, 200U, 1000U);
        CHECK(engine.start(0U).action == Ale2GScanAction::listen);
        CHECK(engine.on_tick(1000U).action == Ale2GScanAction::transmit_sounding);
        CHECK(engine.outgoing().word_count() == 4U);
    }

    // Stated: 40 words, HFLINK's 15-second convention, on that same single channel.
    {
        Ale2GScanEngine engine{};
        Ale2GScanConfig config{};
        config.dwell_ms = 200U;
        config.sounding_period_ms = 1000U;
        config.sounding_words = 40U;
        CHECK(engine.configure("KG7HF", 1U, config).is_ok());
        CHECK(engine.start(0U).action == Ale2GScanAction::listen);
        CHECK(engine.on_tick(1000U).action == Ale2GScanAction::transmit_sounding);
        CHECK(engine.outgoing().word_count() == 40U);
        CHECK(engine.outgoing().duration_ms() == 40U * ale_redundant_word_ms);
    }

    // ROUNDED UP, NEVER DOWN: a repeat is the whole address chain, and KG7HF is 5 characters =
    // 2 words, so 39 asked for is 40 sent. An odd length cannot be produced at all.
    {
        Ale2GScanEngine engine{};
        Ale2GScanConfig config{};
        config.dwell_ms = 200U;
        config.sounding_period_ms = 1000U;
        config.sounding_words = 39U;
        CHECK(engine.configure("KG7HF", 1U, config).is_ok());
        CHECK(engine.start(0U).action == Ale2GScanAction::listen);
        CHECK(engine.on_tick(1000U).action == Ale2GScanAction::transmit_sounding);
        CHECK(engine.outgoing().word_count() == 40U);
    }

    // THE FRAME IS THE CEILING. 64 words is all one frame holds (ale_max_frame_words), so a
    // longer request is capped rather than refused: 25.09 s is the longest sounding this format
    // can carry, and nineteen channels at a 1400 ms dwell is already past it.
    {
        Ale2GScanEngine engine{};
        Ale2GScanConfig config{};
        config.dwell_ms = 200U;
        config.sounding_period_ms = 1000U;
        config.sounding_words = 200U;
        CHECK(engine.configure("KG7HF", 1U, config).is_ok());
        CHECK(engine.start(0U).action == Ale2GScanAction::listen);
        CHECK(engine.on_tick(1000U).action == Ale2GScanAction::transmit_sounding);
        CHECK(engine.outgoing().word_count() == 64U);
    }
}

// --------------------------------------------------------------------------------
// SOUNDING AT START, instead of one whole period of silence first. Observed on the air
// With --sound-period 300 and the first sounding at 329284 ms, five and a half minutes
// before the station said anything at all.
void test_sounding_at_start_is_opt_in() noexcept
{
    // The default is unchanged: nothing is due until the period elapses.
    {
        Ale2GScanEngine engine = make_engine(2U, 200U, 1000U);
        CHECK(engine.start(0U).action == Ale2GScanAction::listen);
        CHECK(engine.on_tick(1U).action != Ale2GScanAction::transmit_sounding);
        CHECK(engine.on_tick(999U).action != Ale2GScanAction::transmit_sounding);
        CHECK(engine.on_tick(1000U).action == Ale2GScanAction::transmit_sounding);
    }

    // Asked for: the listen event still comes FIRST, so the radio reaches the channel and
    // settles, and the sounding goes out on the next tick.
    {
        Ale2GScanEngine engine{};
        Ale2GScanConfig config{};
        config.dwell_ms = 200U;
        config.sounding_period_ms = 1000U;
        config.sound_at_start = true;
        CHECK(engine.configure("KG7HF", 2U, config).is_ok());
        CHECK(engine.start(0U).action == Ale2GScanAction::listen);
        CHECK(engine.on_tick(0U).action == Ale2GScanAction::transmit_sounding);
    }

    // And it cannot switch sounding ON. A.5.3 sounding is a policy, not a default: no period
    // means nothing is transmitted, asked for at start or not.
    {
        Ale2GScanEngine engine{};
        Ale2GScanConfig config{};
        config.dwell_ms = 200U;
        config.sounding_period_ms = 0U;
        config.sound_at_start = true;
        CHECK(engine.configure("KG7HF", 2U, config).is_ok());
        CHECK(engine.start(0U).action == Ale2GScanAction::listen);
        CHECK(engine.on_tick(0U).action != Ale2GScanAction::transmit_sounding);
        CHECK(engine.on_tick(100000U).action != Ale2GScanAction::transmit_sounding);
    }
}

// --------------------------------------------------------------------------------
// JITTER, so successive soundings are independent trials against a scanning receiver instead of
// the same trial repeated. A fixed 300 s period over a 14.896 s scan period is 20.14 cycles, so
// each sounding lands only about 2 s further into the listener's cycle than the last: if one
// falls in the gap between its visits to our channel, so do the next several.
void test_sounding_jitter_spreads_the_period() noexcept
{
    // Above the ceiling is REFUSED, not clamped: at 100 a period of zero is drawable, and a
    // zero period is a sounding on every tick.
    {
        Ale2GScanEngine engine{};
        Ale2GScanConfig config{};
        config.dwell_ms = 200U;
        config.sounding_period_ms = 1000U;
        config.sounding_jitter_percent = 51U;
        CHECK(!engine.configure("KG7HF", 2U, config).is_ok());
        config.sounding_jitter_percent = ale_max_sounding_jitter_percent;
        CHECK(engine.configure("KG7HF", 2U, config).is_ok());
    }

    // Off by default: every gap is exactly the period, to the millisecond.
    {
        Ale2GScanEngine engine = make_engine(1U, 200U, 1000U);
        CHECK(engine.start(0U).action == Ale2GScanAction::listen);
        std::uint32_t at = 0U;

        for (std::uint32_t pass = 0U; pass < 5U; ++pass)
        {
            CHECK(engine.on_tick(at + 999U).action != Ale2GScanAction::transmit_sounding);
            at += 1000U;
            CHECK(engine.on_tick(at).action == Ale2GScanAction::transmit_sounding);
            std::ignore = engine.on_transmit_complete(at);
        }
    }

    // On: the gaps VARY, stay inside [period - p%, period + p%], and are REPLAYABLE from the
    // seed - the same discipline the link station's slot PRNG follows, so a run can be redone
    // from the one number the station prints at start-up.
    const auto gaps = [](std::uint32_t seed) noexcept
    {
        Ale2GScanEngine engine{};
        Ale2GScanConfig config{};
        config.dwell_ms = 200U;
        config.sounding_period_ms = 1000U;
        config.sounding_jitter_percent = 20U; // so every gap is 800..1200 ms
        CHECK(engine.configure("KG7HF", 1U, config).is_ok());
        engine.seed_random(seed);
        CHECK(engine.start(0U).action == Ale2GScanAction::listen);

        std::array<std::uint32_t, 16U> out{};
        std::uint32_t at = 0U;

        for (std::size_t pass = 0U; pass < out.size(); ++pass)
        {
            std::uint32_t waited = 0U;

            // Walk the clock forward to whenever this sounding actually becomes due.
            while (engine.on_tick(at).action != Ale2GScanAction::transmit_sounding)
            {
                ++at;
                ++waited;
                CHECK(waited <= 1200U); // it must become due inside the upper bound
            }

            out[pass] = waited;
            std::ignore = engine.on_transmit_complete(at);
        }

        return out;
    };

    const std::array<std::uint32_t, 16U> first = gaps(12345U);
    const std::array<std::uint32_t, 16U> again = gaps(12345U);
    const std::array<std::uint32_t, 16U> other = gaps(999U);
    bool varied = false;
    bool differs_by_seed = false;

    for (std::size_t index = 0U; index < first.size(); ++index)
    {
        CHECK(first[index] >= 800U);         // period - 20%
        CHECK(first[index] <= 1200U);        // period + 20%
        CHECK(first[index] == again[index]); // same seed, same sequence

        if (first[index] != first[0U])
        {
            varied = true;
        }

        if (first[index] != other[index])
        {
            differs_by_seed = true;
        }
    }

    CHECK(varied);          // not a constant dressed up as a draw
    CHECK(differs_by_seed); // and the seed is what chooses the sequence
}

// --------------------------------------------------------------------------------
void test_sounding_pass_covers_every_channel_then_resumes() noexcept
{
    Ale2GScanEngine engine = make_engine(3U, 200U, 1000U);
    CHECK(engine.start(0U).channel == 0U);
    // Cadence fires: sound channel 0, then 1, then 2, one per completed transmit.
    CHECK(engine.on_tick(1000U).channel == 0U);
    Ale2GScanEvent next = engine.on_transmit_complete(1400U);
    CHECK(next.action == Ale2GScanAction::transmit_sounding);
    CHECK(next.channel == 1U);
    next = engine.on_transmit_complete(1800U);
    CHECK(next.action == Ale2GScanAction::transmit_sounding);
    CHECK(next.channel == 2U);
    // The pass is complete: back to listening, and scanning resumes.
    next = engine.on_transmit_complete(2200U);
    CHECK(next.action == Ale2GScanAction::listen);
    CHECK(engine.state() == Ale2GScanState::scanning);
    // The cadence re-armed off the pass end (2200 ms): within the fresh dwell and
    // before the next cadence, nothing is due; the sounding fires one period later.
    CHECK(engine.on_tick(2300U).action == Ale2GScanAction::none);
    CHECK(engine.on_tick(3200U).action == Ale2GScanAction::transmit_sounding);
}

// --------------------------------------------------------------------------------
// The CONCLUSION of the periodic soundings is the deployment's choice, and the default
// is the one that invites nothing.
//
// This matters for a station that scans in order to BE CALLED. A TWAS pass announces an
// address and rejects every response, so it advertises a station nobody may answer; a
// station waiting for traffic wants TIS. Both are unilateral and neither carries an
// addressee, so this changes what we INVITE and not what silences other listeners - that
// is the addressing check in Ale2GLinkStation (note 3 above).
void test_sounding_conclusion_is_configurable() noexcept
{
    // Default: TWAS, without anyone asking for it.
    {
        Ale2GScanEngine engine = make_engine(2U, 200U, 1000U);
        CHECK(engine.start(0U).action == Ale2GScanAction::listen);
        CHECK(engine.on_tick(1000U).action == Ale2GScanAction::transmit_sounding);
        CHECK(engine.outgoing().word_count() > 0U);
        CHECK(ale_word_type(engine.outgoing().words()[0]) == Ale2GWordType::twas);
    }

    // Asked for TIS: every sounding of the pass concludes TIS, not just the first.
    {
        Ale2GScanEngine engine{};
        Ale2GScanConfig config{};
        config.dwell_ms = 200U;
        config.sounding_period_ms = 1000U;
        config.sounding_conclusion = Ale2GWordType::tis;
        CHECK(engine.configure("KG7HF", 2U, config).is_ok());
        CHECK(engine.start(0U).action == Ale2GScanAction::listen);
        CHECK(engine.on_tick(1000U).action == Ale2GScanAction::transmit_sounding);
        CHECK(ale_word_type(engine.outgoing().words()[0]) == Ale2GWordType::tis);
        // The second channel of the same pass, rebuilt by on_transmit_complete.
        const Ale2GScanEvent next = engine.on_transmit_complete(1400U);
        CHECK(next.action == Ale2GScanAction::transmit_sounding);
        CHECK(next.channel == 1U);
        CHECK(ale_word_type(engine.outgoing().words()[0]) == Ale2GWordType::tis);
    }

    // A word type that is not a conclusion is refused by configure(), not an hour later
    // when the first pass comes due.
    {
        Ale2GScanEngine engine{};
        Ale2GScanConfig config{};
        config.dwell_ms = 200U;
        config.sounding_period_ms = 1000U;
        config.sounding_conclusion = Ale2GWordType::to;
        CHECK(!engine.configure("KG7HF", 2U, config).is_ok());
    }
}

// --------------------------------------------------------------------------------
// Sounding is opt-in: a period of zero never puts one on the air.
void test_sounding_is_off_by_default() noexcept
{
    Ale2GScanEngine engine = make_engine(3U, 200U, 0U);
    CHECK(engine.start(0U).action == Ale2GScanAction::listen);

    for (std::uint32_t now = 200U; now <= 100000U; now += 200U)
    {
        CHECK(engine.on_tick(now).action != Ale2GScanAction::transmit_sounding);
    }
}

// --------------------------------------------------------------------------------
// suspend()/resume() take the station off scanning for a handshake and put it back.
void test_suspend_and_resume() noexcept
{
    Ale2GScanEngine engine = make_engine(3U, 200U, 1000U);
    CHECK(engine.start(0U).channel == 0U);
    engine.suspend();
    CHECK(engine.state() == Ale2GScanState::suspended);
    // Suspended: no stepping and no sounding, however much time passes.
    CHECK(engine.on_tick(5000U).action == Ale2GScanAction::none);
    CHECK(engine.state() == Ale2GScanState::suspended);
    // Observing is still allowed - a handshake channel is a known channel.
    CHECK(engine.observe(votes(4U), 5000U).is_ok());
    // Resume returns to listening and re-arms the cadence, so a sounding does not fire
    // the instant a link drops.
    const Ale2GScanEvent resumed = engine.resume(5000U);
    CHECK(resumed.action == Ale2GScanAction::listen);
    CHECK(engine.state() == Ale2GScanState::scanning);
    CHECK(engine.on_tick(5999U).action != Ale2GScanAction::transmit_sounding);
    CHECK(engine.on_tick(6000U).action == Ale2GScanAction::transmit_sounding);
}

} // namespace

void run_ale_2g_scan_engine_tests() noexcept
{
    test_configure_validates();
    test_start_steps_the_channel_list();
    test_dwell_step_is_wrap_safe();
    test_observe_records_on_the_current_channel();
    test_gate8_selects_and_follows_the_better_channel();
    test_sounding_outlasts_the_scan_period();
    test_sounding_pass_covers_every_channel_then_resumes();
    test_sounding_words_can_be_stated();
    test_sounding_at_start_is_opt_in();
    test_sounding_jitter_spreads_the_period();
    test_sounding_conclusion_is_configurable();
    test_sounding_is_off_by_default();
    test_suspend_and_resume();
}

} // namespace modem_test
