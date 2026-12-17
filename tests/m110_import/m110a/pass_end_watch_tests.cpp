// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// pass_end_watch_tests - a held 75 bps burst's end watch (modem/m110a/pass_end_watch.hpp,
//) on synthetic audio: a tone on the 1800 Hz carrier, then silence;
// and the watch's cap (seventy_five_watch_cap_sample).
// =============================================================================

#include "modem/common/convert.hpp"
#include "modem/m110a/capture_routes.hpp"
#include "modem/m110a/pass_end_watch.hpp"
#include "modem/m110a/streaming_burst_decoder.hpp"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <vector>

using ::modem::m110a::AudioRequestKind;
using ::modem::m110a::CaptureWindow;
using ::modem::m110a::end_line_samples;
using ::modem::m110a::end_quiet_windows;
using ::modem::m110a::end_window_samples;
using ::modem::m110a::pass_cost_floor_samples;
using ::modem::m110a::PassEndWatch;
using ::modem::m110a::seventy_five_watch_cap_sample;

namespace
{

constexpr std::uint64_t rate = 48000U;
constexpr float carrier_hz = 1800.0F;
constexpr float tone_amplitude = 0.5F;

// Silence, then a tone on the carrier over [tone_first, tone_last), then silence to `total`.
std::vector<float> tone_capture(std::uint64_t tone_first, std::uint64_t tone_last, std::uint64_t total)
{
    std::vector<float> audio(::modem::common::narrow<std::size_t>(total), 0.0F);
    for (auto sample = tone_first; sample < std::min(tone_last, total); ++sample)
    {
        const auto phase = 2.0 * std::numbers::pi * static_cast<double>(carrier_hz) * static_cast<double>(sample) / static_cast<double>(rate);
        audio[::modem::common::narrow<std::size_t>(sample)] = tone_amplitude * static_cast<float>(std::cos(phase));
    }
    return audio;
}

// The host's part: each step the watch asks for, copied from the capture (short past its end),
// until the watch is over. Returns the steps served.
constexpr std::size_t most_steps = 10000U; // a watch that never ends fails the case, not the run

std::size_t run_watch(PassEndWatch& watch, const std::vector<float>& audio)
{
    std::size_t steps = 0U;
    while (watch.active() && steps < most_steps)
    {
        const auto request = watch.request(::modem::common::narrow<std::uint32_t>(steps));
        REQUIRE(request.kind == AudioRequestKind::second_pass_watch);
        const auto first = std::min(::modem::common::narrow<std::size_t>(request.first_sample), audio.size());
        const auto last = std::min(::modem::common::narrow<std::size_t>(request.last_sample), audio.size());
        const std::vector<float> copy(audio.begin() + ::modem::common::to_offset(first), audio.begin() + ::modem::common::to_offset(last));
        watch.observe(copy, CaptureWindow{request.first_sample, request.last_sample, false, false});
        ++steps;
    }
    return steps;
}

constexpr std::uint64_t preamble_start = 2U * rate;
constexpr std::uint64_t receiver_end = 10U * rate; // where pass 1 let go
constexpr std::uint64_t transmission_end = 30U * rate;
constexpr std::uint64_t far_cap = transmission_end + 60U * rate; // a cap the watch never reaches

} // namespace

TEST_CASE("The watch finds where the transmission stopped after the receiver let go", "[two_pass][pass_end_watch]")
{
    const auto audio = tone_capture(preamble_start, transmission_end, transmission_end + 10U * rate);
    PassEndWatch watch{preamble_start, receiver_end, far_cap};
    REQUIRE(watch.active());
    // The line and the burst are measured first, both already in the past.
    CHECK(watch.request(0U).immediate);
    CHECK(watch.request(0U).last_sample == preamble_start);
    CHECK(watch.request(0U).first_sample == preamble_start - end_line_samples);
    const auto steps = run_watch(watch, audio);
    CHECK(steps > 2U);
    REQUIRE_FALSE(watch.active());
    CHECK(watch.quiet_found());
    CHECK_FALSE(watch.capped());
    // The quiet run's first window is where the tone stopped, to the window.
    CHECK(watch.ended_at() >= transmission_end);
    CHECK(watch.ended_at() <= transmission_end + end_window_samples);
    CHECK_FALSE(watch.request(99U).ready); // done: nothing more to ask
}

TEST_CASE("A transmission still on at the cap ends the watch there", "[two_pass][pass_end_watch]")
{
    const auto cap = receiver_end + 5U * rate;
    const auto audio = tone_capture(preamble_start, transmission_end, transmission_end);
    PassEndWatch watch{preamble_start, receiver_end, cap};
    static_cast<void>(run_watch(watch, audio));
    REQUIRE_FALSE(watch.active());
    CHECK_FALSE(watch.quiet_found());
    CHECK(watch.capped());
    CHECK(watch.ended_at() == cap);
}

TEST_CASE("A new burst's preamble ends a running watch, and pulls a finished one back to it", "[two_pass][pass_end_watch]")
{
    const auto next_preamble = receiver_end + 3U * rate;
    SECTION("a running watch ends at the new preamble")
    {
        PassEndWatch watch{preamble_start, receiver_end, far_cap};
        watch.cap_at(next_preamble);
        CHECK_FALSE(watch.active());
        CHECK(watch.capped());
        CHECK(watch.ended_at() == next_preamble);
    }
    SECTION("a cap before the receiver's end keeps the burst's own audio")
    {
        PassEndWatch watch{preamble_start, receiver_end, far_cap};
        watch.cap_at(receiver_end - rate);
        CHECK(watch.ended_at() == receiver_end);
    }
    SECTION("a finished watch past the new preamble is pulled back; one before it stays")
    {
        const auto audio = tone_capture(preamble_start, transmission_end, transmission_end + 10U * rate);
        PassEndWatch watch{preamble_start, receiver_end, far_cap};
        static_cast<void>(run_watch(watch, audio));
        const auto found = watch.ended_at();
        watch.cap_at(found + rate);
        CHECK(watch.ended_at() == found);
        CHECK_FALSE(watch.capped());
        watch.cap_at(next_preamble);
        CHECK(watch.ended_at() == next_preamble);
        CHECK(watch.capped());
    }
}

TEST_CASE("A watch that cannot tell the burst from the line ends at the receiver's end", "[two_pass][pass_end_watch]")
{
    SECTION("the burst's own stretch is silent")
    {
        const auto audio = tone_capture(0U, 0U, transmission_end);
        PassEndWatch watch{preamble_start, receiver_end, transmission_end};
        static_cast<void>(run_watch(watch, audio));
        CHECK_FALSE(watch.active());
        CHECK_FALSE(watch.quiet_found());
        CHECK_FALSE(watch.capped());
        CHECK(watch.ended_at() == receiver_end);
    }
    SECTION("no room before the cap")
    {
        PassEndWatch watch{preamble_start, receiver_end, receiver_end};
        CHECK_FALSE(watch.active());
        CHECK(watch.ended_at() == receiver_end);
        CHECK(watch.capped());
    }
}

TEST_CASE("The watch stops early enough for the pass to finish before the deadline", "[two_pass][pass_end_watch]")
{
    constexpr std::uint64_t first = 1U * rate;
    constexpr std::uint64_t end = 61U * rate;
    constexpr std::uint64_t limit = 120U * rate;
    // No deadline: the watch's own limit past the end.
    CHECK(seventy_five_watch_cap_sample(first, end, 0U, limit) == end + limit);
    // A deadline 120 s after the end: the window to the cap, over four, plus the floor, fits before it.
    constexpr std::uint64_t deadline = end + 120U * rate;
    const auto cap = seventy_five_watch_cap_sample(first, end, deadline, limit);
    CHECK(cap > end);
    CHECK(cap < deadline);
    CHECK(cap + (cap - first) / 4U + pass_cost_floor_samples <= deadline);
    // A deadline that leaves no room: the burst's own end.
    CHECK(seventy_five_watch_cap_sample(first, end, end, limit) == end);
    CHECK(seventy_five_watch_cap_sample(first, end, first + pass_cost_floor_samples, limit) == end);
}
