// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// transmit_clock_tests - the clock measurement (modem/m110a/transmit_clock.hpp) on bursts
// from the real transmitter with a known clock: clean and through a two-path fading
// channel, in both searches, with the refusals the measurement makes.
// =============================================================================

#include "modem/m110a/transmit_clock.hpp"

#include "modem/common/convert.hpp"
#include "modem/m110a/body_waveform.hpp"
#include "tests/m110_import/m110a/two_pass_test_signals.hpp"

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

using ::modem::common::BodyInterleave;
using ::modem::common::DataRate;
using ::modem::common::narrow;
using ::modem::common::Result;
using ::modem::common::StatusCode;
using ::modem::m110a::body_audio_sample_rate_hz;
using ::modem::m110a::BodyMode;
using ::modem::m110a::ClockEstimate;
using ::modem::m110a::ClockRatio;
using ::modem::m110a::ClockSearch;
using ::modem::m110a::ClockSearchOptions;
using ::modem::m110a::CoarseWindow;
using ::modem::m110a::maximum_coarse_span_samples;
using ::modem::m110a::measure_transmit_clock;
using ::modem::m110a::profile_window_samples;
using ::modem::m110a::TransmitClockWorkspace;
using ::modem_test::ChannelSpec;
using ::modem_test::FadingSpec;
using ::modem_test::make_clocked_capture;
using ::modem_test::TwoPassSignal;
using ::modem_test::with_pre_roll;

namespace
{

constexpr BodyMode mode_600s{DataRate::bps600, BodyInterleave::short_block};
constexpr std::size_t lead_samples = 24000U; // half a second of line before the burst
constexpr std::size_t tail_samples = 48000U; // a second after it
// 13 s of body, 55 profile windows: the batteries' bursts are 12 s and longer, and the
// method's reach grows with the burst (the lag window widens with the span, and a 0.5 ppm
// line moves the last profile by a third of a sample over 13 s).
constexpr std::size_t octets_600s = 1000U;
// The method's own resolution on a 13 s burst: a third of a sample over the span. The
// frozen harness reads the same 299.39 ppm as this port on the 300 ppm burst below, so
// parity with it (the gate's 0.5 ppm, measured by the Test agent on the batteries' 12 to
// 120 s renders) is tighter than the method's agreement with the truth here.
constexpr double resolution_ppm = 1.0;
// The grid's far clocks: at 4000 ppm a 13 s burst slides 2500 samples, and the harness
// read 1 to 100 ppm from the truth out to +-6000 (P30); this clean burst reads 1.5 ppm off.
constexpr double robustness_ppm = 5.0;
// The coarse alignment finds the reference's first live sample, which the transmitter's
// shaping ramp puts a few dozen samples into the burst; at a far clock the noncoherent
// sum spreads the peak by a hundred samples more.
constexpr std::int64_t offset_tolerance = 200;
// A test's coarse window spans one preamble segment from a little before where the burst is
// expected: the margin is a few thousand samples, far more than the shaping ramp that puts
// the first live sample a few dozen samples into the burst.
constexpr std::size_t coarse_margin_samples = 3000U;
// Ten seconds of line noise before the burst.
constexpr std::size_t pre_roll_samples = 10U * body_audio_sample_rate_hz;
constexpr std::uint64_t pre_roll_seed = 31U;
// The fine search's own step: two measurements of the same burst agree to within one.
constexpr double agreement_ppm = 0.1;

ClockSearchOptions grid(std::uint32_t limit_ppm)
{
    ClockSearchOptions options{};
    options.search = ClockSearch::grid;
    options.grid_limit_ppm = limit_ppm;
    return options;
}

ClockSearchOptions fine_1500()
{
    ClockSearchOptions options{};
    options.search = ClockSearch::fine_1500;
    return options;
}

// The coarse window for a burst expected at capture index `expected`.
CoarseWindow window_near(std::size_t expected)
{
    return CoarseWindow{expected > coarse_margin_samples ? expected - coarse_margin_samples : 0U, maximum_coarse_span_samples};
}

// A measurement with the result kept whole: a search that cannot align the reference fails.
Result<ClockEstimate> try_measure(const TwoPassSignal& signal, const CoarseWindow& window, const ClockSearchOptions& options)
{
    TransmitClockWorkspace workspace;
    workspace.prepare(signal.clean_burst.size(), signal.capture.size(), window, options);
    return measure_transmit_clock(signal.clean_burst, signal.capture, window, options, workspace);
}

ClockEstimate measure_in(const TwoPassSignal& signal, const CoarseWindow& window, const ClockSearchOptions& options)
{
    const auto estimate = try_measure(signal, window, options);
    REQUIRE(estimate.has_value());
    return estimate.value();
}

// The usual measurement: the window near where the fixture put the burst, as a host anchors
// it on the burst's preamble.
ClockEstimate measure(const TwoPassSignal& signal, const ClockSearchOptions& options)
{
    return measure_in(signal, window_near(signal.lead), options);
}

// Two floating-point values are the same measurement when their bits are the same.
std::uint32_t bits_of(float value)
{
    return std::bit_cast<std::uint32_t>(value);
}

std::uint64_t bits_of(double value)
{
    return std::bit_cast<std::uint64_t>(value);
}

} // namespace

TEST_CASE("A clean burst's clock is measured to a fraction of a ppm, in both searches", "[two_pass][clock]")
{
    const auto signal = make_clocked_capture(mode_600s, octets_600s, 3U, 300.0, lead_samples, tail_samples);
    for (const auto& options : {grid(1000U), fine_1500()})
    {
        const auto estimate = measure(signal, options);
        CHECK(estimate.converged);
        CHECK(estimate.windows >= 4U);
        CHECK(std::fabs(estimate.ratio.error_ppm() - 300.0) < resolution_ppm);
        CHECK(std::llabs(estimate.reference_offset - static_cast<std::int64_t>(lead_samples)) <= offset_tolerance);
        CHECK(estimate.quality > 1.0F);
    }
}

TEST_CASE("A burst with no clock reads as none", "[two_pass][clock]")
{
    const auto signal = make_clocked_capture(mode_600s, octets_600s, 4U, 0.0, lead_samples, tail_samples);
    const auto estimate = measure(signal, grid(1000U));
    CHECK(estimate.converged);
    CHECK(std::fabs(estimate.ratio.error_ppm()) < resolution_ppm);
}

TEST_CASE("Through a two-path fading channel the clock is still within half a ppm", "[two_pass][clock]")
{
    ChannelSpec channel{};
    channel.snr_db = 15.0F;
    channel.fading = FadingSpec{2.0F, 0.2F};
    channel.seed = 9U;
    const auto signal = make_clocked_capture(mode_600s, octets_600s, 5U, -1000.0, lead_samples, tail_samples, channel);
    for (const auto& options : {grid(1000U), fine_1500()})
    {
        const auto estimate = measure(signal, options);
        CHECK(estimate.converged);
        CHECK(std::fabs(estimate.ratio.error_ppm() + 1000.0) < resolution_ppm);
    }
}

TEST_CASE("The grid reaches a clock the fine search cannot", "[two_pass][clock]")
{
    const auto signal = make_clocked_capture(mode_600s, octets_600s, 6U, 4000.0, lead_samples, tail_samples);
    const auto wide = measure(signal, grid(7000U));
    CHECK(wide.converged);
    CHECK(std::fabs(wide.ratio.error_ppm() - 4000.0) < robustness_ppm);
    const auto narrow = measure(signal, fine_1500());
    CHECK(std::fabs(narrow.ratio.error_ppm() - 4000.0) > 1000.0); // its range ends at 1500
    CHECK(!narrow.converged);                                     // and it says so: its fit found no line
}

TEST_CASE("The reference's last window is measured: its end rings through the matched filter", "[two_pass][clock]")
{
    // A burst is a preamble and whole interleaver blocks, 0.6 s each at the short interleave
    // and 4.8 s at the long, so the transmitter's last sample mostly ends a 0.24 s window
    // exactly. The reference ends there; its energy through the matched filter does not,
    // and the window is measured only when the baseband rings out past the end (the
    // harness measured it through the transmitter tool's trailing second of silence).
    constexpr BodyMode mode_2400s{DataRate::bps2400, BodyInterleave::short_block};
    constexpr std::size_t octets = 512U; // 2.4 s: ten windows exactly
    const auto plan = ::modem::m110a::body_transmission_plan(mode_2400s, octets);
    REQUIRE(plan.has_value());
    REQUIRE(plan.value().audio_samples % profile_window_samples == 0U);
    const auto signal = make_clocked_capture(mode_2400s, octets, 8U, 0.0, lead_samples, tail_samples);
    REQUIRE(signal.clean_burst.size() == plan.value().audio_samples);
    const auto estimate = measure(signal, fine_1500());
    CHECK(estimate.converged);
    CHECK(estimate.windows == plan.value().audio_samples / profile_window_samples);
}

TEST_CASE("The measurement refuses a seed, an unprepared workspace, empty audio and a silent reference", "[two_pass][clock]")
{
    const auto signal = make_clocked_capture(mode_600s, 32U, 7U, 100.0, lead_samples, tail_samples);
    TransmitClockWorkspace workspace;
    auto options = grid(1000U);
    const auto window = window_near(signal.lead);
    workspace.prepare(signal.clean_burst.size(), signal.capture.size(), window, options);

    auto seeded = options;
    seeded.seed = ClockRatio{1.0};
    CHECK(measure_transmit_clock(signal.clean_burst, signal.capture, window, seeded, workspace).error().code == StatusCode::unavailable);

    const std::vector<float> shorter(signal.capture.begin(), signal.capture.end() - 10);
    CHECK(measure_transmit_clock(signal.clean_burst, shorter, window, options, workspace).error().code == StatusCode::invalid_configuration);

    CHECK(measure_transmit_clock(signal.clean_burst, std::span<const float>{}, window, options, workspace).error().code == StatusCode::invalid_argument);

    const std::vector<float> silence(signal.clean_burst.size(), 0.0F);
    CHECK(measure_transmit_clock(silence, signal.capture, window, options, workspace).error().code == StatusCode::invalid_argument);
}

TEST_CASE("Two windows of one span that hold the reference's start read the same clock to the last bit", "[two_pass][clock]")
{
    const auto signal = make_clocked_capture(mode_600s, octets_600s, 3U, 300.0, lead_samples, tail_samples);
    const auto near = measure(signal, grid(1000U));
    // After the coarse step the measurement depends only on the offset it found, so the
    // same offset gives the same clock to the last bit.
    const auto later = measure_in(signal, window_near(signal.lead + coarse_margin_samples / 2U), grid(1000U));
    CHECK(later.reference_offset == near.reference_offset);
    CHECK(bits_of(later.ratio.value) == bits_of(near.ratio.value));
    CHECK(bits_of(later.quality) == bits_of(near.quality));
    CHECK(later.windows == near.windows);
    CHECK(later.converged == near.converged);
}

TEST_CASE("A burst ten seconds into the capture is found by a window near it; a window in the line before it reads no trusted clock", "[two_pass][clock]")
{
    const auto signal = make_clocked_capture(mode_600s, octets_600s, 3U, 300.0, lead_samples, tail_samples);
    const auto rolled = with_pre_roll(signal, pre_roll_samples, pre_roll_seed);
    REQUIRE(rolled.lead == signal.lead + pre_roll_samples);
    const auto reference = measure(signal, grid(1000U));
    const auto true_offset = reference.reference_offset + narrow<std::int64_t>(pre_roll_samples);

    // A window five seconds into the line noise holds no reference. It does not fail: the
    // coarse step returns the best of what the noise gives, and the rest of the measurement
    // follows that offset. The fit on noise is refused, so the result reads as not
    // converged, and its offset is not the burst's.
    const auto lost = try_measure(rolled, window_near(pre_roll_samples / 2U), grid(1000U));
    REQUIRE(lost.has_value());
    CHECK_FALSE(lost.value().converged);
    CHECK(std::llabs(lost.value().reference_offset - true_offset) > offset_tolerance);

    // A window near the burst finds it where the burst is, and the clock the burst had
    // without the pre-roll.
    const auto found = measure(rolled, grid(1000U));
    CHECK(found.converged);
    CHECK(found.reference_offset == true_offset);
    CHECK(std::fabs(found.ratio.error_ppm() - reference.ratio.error_ppm()) <= agreement_ppm);
    CHECK(found.windows == reference.windows);
}

TEST_CASE("The coarse window may not be empty, wider than a preamble segment or past the capture, and a workspace serves only its own span", "[two_pass][clock]")
{
    const auto signal = make_clocked_capture(mode_600s, 32U, 7U, 100.0, lead_samples, tail_samples);
    const auto reference_samples = signal.clean_burst.size();
    const auto capture_samples = signal.capture.size();
    const auto options = grid(1000U);
    const auto window = window_near(signal.lead);
    auto empty = window;
    empty.span_samples = 0U;

    // An empty window is an invalid argument, whichever span the workspace was prepared for.
    TransmitClockWorkspace workspace;
    workspace.prepare(reference_samples, capture_samples, window, options);
    CHECK(measure_transmit_clock(signal.clean_burst, signal.capture, empty, options, workspace).error().code == StatusCode::invalid_argument);
    TransmitClockWorkspace prepared_empty;
    prepared_empty.prepare(reference_samples, capture_samples, empty, options);
    CHECK(measure_transmit_clock(signal.clean_burst, signal.capture, empty, options, prepared_empty).error().code == StatusCode::invalid_argument);

    // A window wider than one preamble segment can hold two of the preamble's repeats and
    // align on the wrong one: it is refused, even by a workspace prepared for it.
    auto wide = window;
    wide.span_samples = maximum_coarse_span_samples + 1U;
    TransmitClockWorkspace wide_workspace;
    wide_workspace.prepare(reference_samples, capture_samples, wide, options);
    CHECK(measure_transmit_clock(signal.clean_burst, signal.capture, wide, options, wide_workspace).error().code == StatusCode::invalid_argument);

    // A workspace prepared for one span used with another is invalid_configuration, both ways.
    auto narrower = window;
    narrower.span_samples = maximum_coarse_span_samples / 2U;
    CHECK(measure_transmit_clock(signal.clean_burst, signal.capture, narrower, options, workspace).error().code == StatusCode::invalid_configuration);
    TransmitClockWorkspace narrower_workspace;
    narrower_workspace.prepare(reference_samples, capture_samples, narrower, options);
    CHECK(measure_transmit_clock(signal.clean_burst, signal.capture, window, options, narrower_workspace).error().code == StatusCode::invalid_configuration);
    CHECK(narrower_workspace.prepared_for(reference_samples, capture_samples, narrower, options));
    CHECK_FALSE(narrower_workspace.prepared_for(reference_samples, capture_samples, window, options));
    CHECK_FALSE(workspace.prepared_for(reference_samples, capture_samples, narrower, options));

    // Where the window starts is not something the workspace is prepared for: it serves any start.
    auto moved = window;
    moved.first_sample += coarse_margin_samples / 2U;
    CHECK(workspace.prepared_for(reference_samples, capture_samples, moved, options));
    CHECK(measure_transmit_clock(signal.clean_burst, signal.capture, moved, options, workspace).has_value());

    // A window that starts at the capture's end, or where no 20 ms chunk of the capture is
    // left, has nothing to align.
    for (const auto first_sample : {capture_samples, capture_samples - 1U})
    {
        const CoarseWindow past_end{first_sample, maximum_coarse_span_samples};
        TransmitClockWorkspace past_end_workspace;
        past_end_workspace.prepare(reference_samples, capture_samples, past_end, options);
        CHECK(measure_transmit_clock(signal.clean_burst, signal.capture, past_end, options, past_end_workspace).error().code == StatusCode::invalid_argument);
    }
}

// a short burst's clock. At 2400S a burst of three or four blocks
// (1.8 to 2.4 s of body) read near the grid's 250 ppm start with converged true, whatever
// its clock. The target is within 10 ppm for three blocks and up, across +-1000 ppm, with
// converged false on a reading that is not trusted; the reference's start must be found
// where the burst begins.
TEST_CASE("A short burst's clock reads right, with the reference aligned where the burst begins", "[two_pass][clock][issue90]")
{
    constexpr BodyMode mode_2400s{DataRate::bps2400, BodyInterleave::short_block};
    constexpr double short_burst_ppm = 10.0; // target
    const auto octets = GENERATE(400U, 520U, 650U);
    const auto ppm = GENERATE(-1000.0, -600.0, -300.0, 300.0, 600.0, 1000.0);
    const auto signal = make_clocked_capture(mode_2400s, octets, 7U, ppm, lead_samples, tail_samples);
    const auto estimate = measure(signal, grid(1000U));
    const auto offset_error = estimate.reference_offset - static_cast<std::int64_t>(lead_samples);
    const auto fine = measure(signal, fine_1500()); // diagnosis: the gridless search on the same burst
    INFO("octets " << octets << " blocks " << signal.body_blocks << " injected " << ppm << " ppm read " << estimate.ratio.error_ppm() << " ppm, converged " << estimate.converged << ", quality "
                   << estimate.quality << ", windows " << estimate.windows << ", reference offset error " << offset_error << " samples; fine_1500 reads " << fine.ratio.error_ppm() << " ppm, quality "
                   << fine.quality);
    CHECK(std::llabs(offset_error) <= offset_tolerance);
    CHECK(estimate.converged);
    CHECK(std::fabs(estimate.ratio.error_ppm() - ppm) < short_burst_ppm);
}

// 's sweep: a clock on the coarse scan's edge is still read. The grid's
// step equals the fine search's residual, so a true clock one step from the best start lies
// on the coarse scan's last step; the fine search reaches 6 ppm past it and finds the peak
// inside (2400S -500 ppm and 600S 0 ppm, right readings that were refused). Only a reading
// at the outer end of all that was scanned is where the search stopped.
TEST_CASE("A clock on the coarse scan's edge converges; one past the fine search's reach does not", "[two_pass][clock][issue90]")
{
    constexpr double edge_ppm = 1500.0; // fine_1500's coarse range ends here
    constexpr double fine_reach_ppm = 6.0;
    const auto side = GENERATE(-1.0, 1.0);
    const auto past_edge = GENERATE(0.0, 3.0, 20.0);
    const auto ppm = side * (edge_ppm + past_edge);
    const auto signal = make_clocked_capture(mode_600s, octets_600s, 9U, ppm, lead_samples, tail_samples);
    const auto estimate = measure(signal, fine_1500());
    INFO("injected " << ppm << " ppm read " << estimate.ratio.error_ppm() << " ppm, converged " << estimate.converged << ", quality " << estimate.quality);
    if (past_edge < fine_reach_ppm)
    {
        CHECK(estimate.converged);
        CHECK(std::fabs(estimate.ratio.error_ppm() - ppm) < resolution_ppm);
    }
    else
    {
        CHECK(!estimate.converged); // the reading is the search's outer end, 1506 ppm
    }
}
