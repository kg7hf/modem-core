// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// receive_input_stage_tests - the audio conditioning stage the hosts run ( phase 1)
// =============================================================================
// The stage holds the first delay_samples() of a run back and then hands out one sample per
// sample in, each the raw sample of the same position, conditioned. With the band-limiting
// pre-filter alone the delay is its group delay and a tone in the band comes out at its own
// position and amplitude; with the canceller on as well the delay is both together, and a
// quiet line (nothing for the canceller to find) comes out exactly as the filter alone hands
// it out. An event announced between blocks comes due where the conditioned stream reaches
// its raw position, with its offset inside a block that is not aligned to it, in either
// configuration; and flush() hands out what is held and settles the events still pending.
// Built with no member at all the stage is the identity; the option-off build checks it.
// =============================================================================

#include "modem/m110a/receive_input_stage.hpp"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <vector>

using ::modem::m110a::ReceiveInputEvent;
using ::modem::m110a::ReceiveInputSettings;
using ::modem::m110a::ReceiveInputStage;

namespace
{

constexpr std::uint32_t lcg_multiplier = 1664525U;
constexpr std::uint32_t lcg_increment = 1013904223U;
constexpr float lcg_range = 4294967296.0F;
constexpr float line_level = 0.02F;
#if M110_RECEIVE_BAND_LIMIT
constexpr double sample_rate_hz = 48000.0;
constexpr std::size_t filter_delay = 1000U;
#if M110_CW_TONE_CANCELLER
constexpr std::size_t canceller_delay = 36000U;
#endif
#endif

// A fixed pseudo-random line at a quiet level: no line for the canceller to find.
std::vector<float> quiet_line(std::size_t count, std::uint32_t seed)
{
    std::vector<float> samples(count);
    std::uint32_t state = seed;
    for (auto& sample : samples)
    {
        state = state * lcg_multiplier + lcg_increment;
        sample = (static_cast<float>(state) / lcg_range - 0.5F) * line_level;
    }
    return samples;
}

#if M110_RECEIVE_BAND_LIMIT
std::vector<float> tone(std::size_t count, double hz, float amplitude)
{
    std::vector<float> samples(count);
    for (std::size_t n = 0U; n < count; ++n)
    {
        samples[n] = amplitude * static_cast<float>(std::sin(2.0 * std::numbers::pi * hz * static_cast<double>(n) / sample_rate_hz));
    }
    return samples;
}

ReceiveInputStage stage_with(bool cw_cancel, std::size_t block)
{
    ReceiveInputStage stage;
    ReceiveInputSettings settings;
    settings.cw_cancel = cw_cancel;
    stage.configure(settings, block);
    return stage;
}

// The members' delay padded up to whole blocks: what delay_samples() must report.
std::size_t padded(std::size_t members, std::size_t block)
{
    return ((members + block - 1U) / block) * block;
}

// The whole line through the stage in blocks, then flush(): the conditioned stream, which
// must be held back for delay_samples() (the members' delay padded to whole blocks) and then
// come out one whole block per block, on the host's grid; flush() hands out the rest.
std::vector<float> run(ReceiveInputStage& stage, const std::vector<float>& line, std::size_t block)
{
    const std::size_t delay = stage.delay_samples();
    REQUIRE(delay % block == 0U);
    std::vector<float> out;
    out.reserve(line.size());
    for (std::size_t first = 0U; first < line.size(); first += block)
    {
        const std::size_t count = std::min(block, line.size() - first);
        const auto conditioned = stage.process(std::span<const float>{line}.subspan(first, count));
        const std::size_t expected = first + count <= delay ? 0U : std::min(count, first + count - delay);
        REQUIRE(conditioned.size() == expected);
        out.insert(out.end(), conditioned.begin(), conditioned.end());
    }
    REQUIRE(out.size() == line.size() - std::min(delay, line.size()));
    const auto tail = stage.flush();
    REQUIRE(tail.size() == std::min(delay, line.size()));
    out.insert(out.end(), tail.begin(), tail.end());
    REQUIRE(out.size() == line.size());
    return out;
}

// An announced gap and a discontinuity come due where the conditioned stream reaches their
// raw positions, inside blocks not aligned to them.
void check_events_due_at_raw_positions(ReceiveInputStage& stage)
{
    const std::size_t delay = stage.delay_samples();
    constexpr std::size_t block = 300U; // not a divisor of either delay
    constexpr std::size_t blocks_before_gap = 5U;
    constexpr std::uint32_t gap_frames = 480U;
    constexpr std::uint32_t gap_lower = 240U;
    const auto line = quiet_line(block, 13U);
    std::size_t fed = 0U;
    std::size_t emitted = 0U;
    for (std::size_t i = 0U; i < blocks_before_gap; ++i)
    {
        emitted += stage.process(line).size();
        fed += block;
        CHECK(stage.due_events().empty());
    }
    const std::size_t gap_raw = fed;
    stage.announce_capture_gap(gap_frames, gap_lower);
    emitted += stage.process(line).size();
    fed += block;
    CHECK(stage.due_events().empty()); // not yet: the conditioned stream is delay behind
    const std::size_t discontinuity_raw = fed;
    stage.announce_discontinuity();

    bool gap_seen = false;
    bool discontinuity_seen = false;
    while (fed < discontinuity_raw + delay + 2U * block)
    {
        const std::size_t output_first = emitted;
        emitted += stage.process(line).size();
        fed += block;
        for (const auto& event : stage.due_events())
        {
            if (event.kind == ReceiveInputEvent::Kind::capture_gap)
            {
                CHECK_FALSE(gap_seen);
                gap_seen = true;
                CHECK(output_first + event.offset == gap_raw);
                CHECK(event.offset < block);
                CHECK(event.report_frames == gap_frames);
                CHECK(event.lower_bound_frames == gap_lower);
            }
            else
            {
                CHECK_FALSE(discontinuity_seen);
                discontinuity_seen = true;
                CHECK(output_first + event.offset == discontinuity_raw);
                CHECK(event.offset < block);
            }
        }
    }
    CHECK(gap_seen);
    CHECK(discontinuity_seen);
}

#endif
} // namespace

#if !M110_RECEIVE_BAND_LIMIT

TEST_CASE("input stage: nothing enabled is the identity, with events due at once", "[input_stage]")
{
    ReceiveInputStage stage;
    stage.configure(ReceiveInputSettings{}, 480U);
    CHECK_FALSE(stage.conditioning());
    CHECK(stage.delay_samples() == 0U);
    const auto line = quiet_line(480U, 7U);
    constexpr std::uint32_t gap_frames = 96U;
    constexpr std::uint32_t gap_lower = 48U;
    stage.announce_capture_gap(gap_frames, gap_lower);
    const auto out = stage.process(line);
    CHECK(out.data() == line.data());
    CHECK(out.size() == line.size());
    REQUIRE(stage.due_events().size() == 1U);
    CHECK(stage.due_events()[0].kind == ReceiveInputEvent::Kind::capture_gap);
    CHECK(stage.due_events()[0].offset == 0U);
    CHECK(stage.due_events()[0].report_frames == gap_frames);
    CHECK(stage.due_events()[0].lower_bound_frames == gap_lower);
    CHECK(stage.residual().empty());
    static_cast<void>(stage.process(line));
    CHECK(stage.due_events().empty());
    CHECK(stage.flush().empty());
}

#else

TEST_CASE("input stage: the pre-filter alone holds its group delay back, padded to whole blocks, and hands a tone out at its own position", "[input_stage]")
{
    constexpr std::size_t block = 240U; // the terminal's block
    auto stage = stage_with(false, block);
    CHECK(stage.conditioning());
    CHECK(stage.block_samples() == block);
    CHECK(stage.member_delay_samples() == filter_delay);
    REQUIRE(stage.delay_samples() == padded(filter_delay, block)); // 1,200: five blocks
    CHECK(stage.residual().empty());

    constexpr std::size_t count = 9600U;
    constexpr float amplitude = 0.5F;
    const auto line = tone(count, 1000.0, amplitude);
    const auto out = run(stage, line, block);
    // Each conditioned sample is the raw sample of the same position, through the filter: the
    // tone at its amplitude, once the filter's start-up (its taps' span) is past, and until
    // the flush's zeros reach back into the last span.
    for (std::size_t n = 2U * filter_delay; n + 2U * filter_delay < count; ++n)
    {
        REQUIRE(std::abs(out[n] - line[n]) < 1.0e-3F);
    }
    CHECK(stage.residual().empty());
}

TEST_CASE("input stage: with the pre-filter alone, events come due at their raw positions", "[input_stage]")
{
    auto stage = stage_with(false, 300U);
    check_events_due_at_raw_positions(stage);
}

TEST_CASE("input stage: the padded delay follows the host's block", "[input_stage]")
{
    for (const std::size_t block : {1U, 240U, 300U, 480U})
    {
        auto stage = stage_with(false, block);
        CHECK(stage.delay_samples() == padded(filter_delay, block));
        CHECK(stage.delay_samples() >= filter_delay);
        CHECK(stage.delay_samples() - filter_delay < block);
    }
}

TEST_CASE("input stage: the pre-filter's flush hands out the held samples and settles a pending event at the end", "[input_stage]")
{
    constexpr std::size_t block = 480U;
    auto stage = stage_with(false, block);
    constexpr std::uint32_t gap_frames = 10U;
    const auto line = quiet_line(block, 17U);
    CHECK(stage.process(line).empty());                 // all held: the run is shorter than the delay
    stage.announce_capture_gap(gap_frames, gap_frames); // after the block: due at the very end
    const auto tail = stage.flush();
    CHECK(tail.size() == block);
    REQUIRE(stage.due_events().size() == 1U);
    CHECK(stage.due_events()[0].offset == tail.size());
}

#if M110_CW_TONE_CANCELLER

TEST_CASE("input stage: the canceller adds its delay and leaves a quiet line as the filter hands it out", "[input_stage]")
{
    constexpr std::size_t block = 240U;
    auto filtered = stage_with(false, block);
    auto cleaned = stage_with(true, block);
    CHECK(cleaned.conditioning());
    CHECK(cleaned.member_delay_samples() == filter_delay + canceller_delay);
    REQUIRE(cleaned.delay_samples() == padded(filter_delay + canceller_delay, block)); // 37,200: 155 blocks

    const std::size_t count = 2U * cleaned.delay_samples() + 10U * block;
    const auto line = quiet_line(count, 11U);
    const auto reference = run(filtered, line, block);
    const auto out = run(cleaned, line, block);
    // No line born, nothing cancelled: the canceller's output is its input, so the two streams
    // are the same samples at the same positions.
    for (std::size_t m = 0U; m < count; ++m)
    {
        REQUIRE(out[m] == reference[m]);
    }
    CHECK(cleaned.canceller().births() == 0U);
    CHECK(cleaned.canceller().cancelled_samples() == 0U);
}

TEST_CASE("input stage: with the canceller on, events come due at their raw positions", "[input_stage]")
{
    auto stage = stage_with(true, 300U);
    check_events_due_at_raw_positions(stage);
}

TEST_CASE("input stage: the residual follows the block that came out", "[input_stage]")
{
    constexpr std::size_t block = 480U;
    auto stage = stage_with(true, block);
    const auto line = quiet_line(block, 19U);
    const std::size_t blocks = stage.delay_samples() / block + 2U;
    for (std::size_t i = 0U; i < blocks; ++i)
    {
        const auto out = stage.process(line);
        CHECK(stage.residual().size() == out.size());
    }
    const auto tail = stage.flush();
    CHECK(stage.residual().size() == tail.size());
}

#endif
#endif
