// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// two_pass_receiver_tests - pass 2 end to end (modem/m110a/two_pass_receiver.hpp): the
// burst rebuilt from pass 1's bytes, the clock measured, the capture re-sampled, and the
// whole-burst decoder reading the re-sampled capture exactly where the clocked one failed.
// =============================================================================

#include "modem/m110a/two_pass_receiver.hpp"

#include "modem/common/convert.hpp"
#include "modem/m110a/body_waveform.hpp"
#include "modem/m110a/serial_burst_decode.hpp"
#include "modem/m110a/transmit_clock.hpp"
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
using ::modem::common::StatusCode;
using ::modem::m110a::body_audio_sample_rate_hz;
using ::modem::m110a::body_audio_samples_per_symbol;
using ::modem::m110a::body_block_plan;
using ::modem::m110a::body_preamble_symbols;
using ::modem::m110a::BodyMode;
using ::modem::m110a::ClockEstimate;
using ::modem::m110a::ClockSearch;
using ::modem::m110a::ClockSearchOptions;
using ::modem::m110a::CoarseWindow;
using ::modem::m110a::decode_serial_burst;
using ::modem::m110a::FirstPassDecode;
using ::modem::m110a::maximum_coarse_span_samples;
using ::modem::m110a::measure_transmit_clock;
using ::modem::m110a::prepare_second_pass;
using ::modem::m110a::SecondPassOptions;
using ::modem::m110a::SerialBurstDecodeOptions;
using ::modem::m110a::TransmitClockWorkspace;
using ::modem::m110a::TwoPassWorkspace;
using ::modem_test::ChannelSpec;
using ::modem_test::FadingSpec;
using ::modem_test::make_clocked_capture;
using ::modem_test::with_pre_roll;

namespace
{

constexpr BodyMode mode_2400s{DataRate::bps2400, BodyInterleave::short_block};
constexpr std::size_t octets_2400s = 3000U; // 10 s of body: 41 profile windows, enough for the grid's every-fourth scoring
constexpr std::size_t lead_samples = 24000U;
constexpr std::size_t tail_samples = 48000U;
constexpr double clock_ppm = 1000.0;
constexpr double resolution_ppm = 1.0; // the method's own, on a 10 s burst (transmit_clock_tests)
// A reference sized from the capture's duration outlasts the burst into the line after it;
// the windows there hold no peak and blunt the fit by a few ppm.
constexpr double overrun_ppm = 5.0;
constexpr std::size_t acquisition_scan_symbols = 2400U; // the whole-burst decoder scans a second for the preamble
constexpr std::size_t bits_per_octet = 8U;
// Ten seconds of line noise before the burst.
constexpr std::size_t pre_roll_samples = 10U * body_audio_sample_rate_hz;
constexpr std::uint64_t pre_roll_seed = 41U;
// Ten seconds of silence after the burst, as long as the burst itself.
constexpr std::size_t long_tail_samples = 10U * body_audio_sample_rate_hz;
// This file's own coarse window, for a measurement outside pass 2: one preamble segment
// from a little before the burst.
constexpr std::size_t coarse_margin_samples = 3000U;
// A burst this close to the capture's start has less than pass 2's half window before it.
constexpr std::size_t short_lead_samples = 3000U;
// The fine search's own step: two measurements of the same burst agree to within one.
constexpr double agreement_ppm = 0.1;

ChannelSpec quiet_channel()
{
    ChannelSpec channel{};
    channel.snr_db = 25.0F;
    channel.seed = 21U;
    return channel;
}

SerialBurstDecodeOptions decode_options()
{
    SerialBurstDecodeOptions options{};
    options.acquisition_start_symbols = acquisition_scan_symbols;
    return options;
}

// The audio samples of one body block at `mode`.
std::size_t block_samples_of(BodyMode mode)
{
    const auto plan = body_block_plan(mode);
    REQUIRE(plan.has_value());
    return plan.value().transmitted_symbols * body_audio_samples_per_symbol;
}

// The octets the whole blocks of `audio_samples` of burst hold past its preamble: how pass 2
// sizes a reference when pass 1 completed no block (reference_length in two_pass_receiver.cpp).
std::size_t octets_in_audio(BodyMode mode, std::size_t audio_samples)
{
    const auto plan = body_block_plan(mode);
    REQUIRE(plan.has_value());
    const auto preamble_samples = body_preamble_symbols(mode.interleave) * body_audio_samples_per_symbol;
    REQUIRE(audio_samples > preamble_samples);
    const auto blocks = (audio_samples - preamble_samples) / block_samples_of(mode);
    return blocks * plan.value().information_bits / bits_per_octet;
}

// Two floating-point values are the same measurement when their bits are the same.
std::uint64_t bits_of(double value)
{
    return std::bit_cast<std::uint64_t>(value);
}

// Pass 1's hand-over with the burst's first preamble sample, which anchors pass 2's clock
// alignment. The fixture's burst starts with its preamble, at the lead.
FirstPassDecode anchored_at(FirstPassDecode first_pass, std::size_t preamble_sample)
{
    first_pass.first_preamble_sample = preamble_sample;
    return first_pass;
}

} // namespace

TEST_CASE("Pass 2 from pass 1's bytes removes the clock, and the burst decodes exactly", "[two_pass][receiver]")
{
    const auto signal = make_clocked_capture(mode_2400s, octets_2400s, 5U, clock_ppm, lead_samples, tail_samples, quiet_channel());
    const auto first_pass = anchored_at(FirstPassDecode{signal.mode, signal.payload, true, signal.body_blocks}, signal.lead);
    TwoPassWorkspace workspace;
    std::vector<float> resampled(signal.capture.size());
    const auto report = prepare_second_pass(signal.capture, first_pass, SecondPassOptions{}, workspace, resampled);
    REQUIRE(report.has_value());
    CHECK(report.value().clock.converged);
    CHECK(std::fabs(report.value().clock.ratio.error_ppm() - clock_ppm) < resolution_ppm);
    CHECK(report.value().reference_octets == signal.payload.size()); // the EOM told pass 1 the length
    CHECK_FALSE(report.value().length_from_capture);
    CHECK(report.value().reference_samples == workspace.reference_audio().size());

    const auto second = decode_serial_burst(resampled, decode_options());
    REQUIRE(second.has_value());
    CHECK(second.value().eom_found);
    CHECK(second.value().payload == signal.payload);
}

TEST_CASE("Pass 2 from an empty decode still finds the clock: the preamble and the probes carry it", "[two_pass][receiver]")
{
    const auto signal = make_clocked_capture(mode_2400s, octets_2400s, 8U, -clock_ppm, lead_samples, tail_samples, quiet_channel());
    const auto first_pass = anchored_at(FirstPassDecode{signal.mode, {}, false, signal.body_blocks}, signal.lead);
    TwoPassWorkspace workspace;
    std::vector<float> resampled(signal.capture.size());
    const auto report = prepare_second_pass(signal.capture, first_pass, SecondPassOptions{}, workspace, resampled);
    REQUIRE(report.has_value());
    CHECK(report.value().clock.converged);
    CHECK(std::fabs(report.value().clock.ratio.error_ppm() + clock_ppm) < resolution_ppm);
    CHECK(report.value().reference_octets >= signal.payload.size()); // the completed blocks' octets, zeros
    CHECK_FALSE(report.value().length_from_capture);

    const auto second = decode_serial_burst(resampled, decode_options());
    REQUIRE(second.has_value());
    CHECK(second.value().payload == signal.payload);
}

TEST_CASE("With no block completed the reference's length comes from the capture's duration", "[two_pass][receiver]")
{
    const auto signal = make_clocked_capture(mode_2400s, octets_2400s, 9U, clock_ppm, lead_samples, tail_samples);
    const auto first_pass = anchored_at(FirstPassDecode{signal.mode, {}, false, 0U}, signal.lead);
    TwoPassWorkspace workspace;
    std::vector<float> resampled(signal.capture.size());
    SecondPassOptions options{};
    options.clock.search = ClockSearch::fine_1500;
    const auto report = prepare_second_pass(signal.capture, first_pass, options, workspace, resampled);
    REQUIRE(report.has_value());
    CHECK(report.value().length_from_capture);
    CHECK(report.value().reference_octets >= signal.payload.size()); // the capture outlasts the burst by its tail
    CHECK(report.value().clock.converged);
    CHECK(std::fabs(report.value().clock.ratio.error_ppm() - clock_ppm) < overrun_ppm);
}

TEST_CASE("Pass 2 refuses an output of another length, a burst with nothing to rebuild, and one no preamble anchors", "[two_pass][receiver]")
{
    const auto signal = make_clocked_capture(mode_2400s, 32U, 10U, 0.0, lead_samples, tail_samples);
    TwoPassWorkspace workspace;
    std::vector<float> wrong_length(signal.capture.size() - 1U);
    const FirstPassDecode first_pass{signal.mode, signal.payload, true, signal.body_blocks};
    CHECK(prepare_second_pass(signal.capture, first_pass, SecondPassOptions{}, workspace, wrong_length).error().code == StatusCode::invalid_argument);

    const std::vector<float> short_capture(100U, 0.0F);
    std::vector<float> resampled(short_capture.size());
    const FirstPassDecode nothing{signal.mode, {}, false, 0U};
    CHECK(prepare_second_pass(short_capture, nothing, SecondPassOptions{}, workspace, resampled).error().code == StatusCode::invalid_argument);

    // Without the burst's first preamble sample nothing anchors the clock's alignment, and a
    // search over the capture can lock a preamble segment late: pass 2 does not run,
    // and measures nothing.
    std::vector<float> full_length(signal.capture.size());
    const auto unanchored = prepare_second_pass(signal.capture, first_pass, SecondPassOptions{}, workspace, full_length);
    REQUIRE_FALSE(unanchored.has_value());
    CHECK(unanchored.error().code == StatusCode::unavailable);
    CHECK_FALSE(workspace.clock_reading().has_value());
}

TEST_CASE("Pass 2 finds a burst ten seconds into the capture when the preamble's position is known", "[two_pass][receiver]")
{
    const auto signal = make_clocked_capture(mode_2400s, octets_2400s, 5U, clock_ppm, lead_samples, tail_samples, quiet_channel());
    const auto rolled = with_pre_roll(signal, pre_roll_samples, pre_roll_seed);
    FirstPassDecode first_pass{signal.mode, signal.payload, true, signal.body_blocks};

    // The same burst without the pre-roll is the reference.
    TwoPassWorkspace workspace;
    std::vector<float> resampled(signal.capture.size());
    const auto reference = prepare_second_pass(signal.capture, anchored_at(first_pass, signal.lead), SecondPassOptions{}, workspace, resampled);
    REQUIRE(reference.has_value());

    // A preamble placed in the pre-roll puts the window in line noise. The clock read there is
    // not the burst's, and it is refused: the pass is unavailable, and nothing is
    // re-sampled on it.
    first_pass.first_preamble_sample = pre_roll_samples / 2U;
    TwoPassWorkspace blind_workspace;
    std::vector<float> rolled_resampled(rolled.capture.size());
    const auto blind = prepare_second_pass(rolled.capture, first_pass, SecondPassOptions{}, blind_workspace, rolled_resampled);
    REQUIRE_FALSE(blind.has_value());
    CHECK(blind.error().code == StatusCode::unavailable);
    // The refused reading stays in the workspace for the host's record, until the next call;
    // a call that fails before it measures leaves none.
    REQUIRE(blind_workspace.clock_reading().has_value());
    const auto refused = blind_workspace.clock_reading().value_or(ClockEstimate{});
    CHECK_FALSE(refused.converged);
    CHECK(refused.windows > 0U);
    std::vector<float> wrong_length(rolled.capture.size() - 1U);
    CHECK(prepare_second_pass(rolled.capture, first_pass, SecondPassOptions{}, blind_workspace, wrong_length).error().code == StatusCode::invalid_argument);
    CHECK_FALSE(blind_workspace.clock_reading().has_value());

    // With the burst's own preamble it searches half a segment either side of it, and finds
    // the burst where the fixture put it, with the clock it has without the pre-roll.
    first_pass.first_preamble_sample = rolled.lead;
    TwoPassWorkspace bounded_workspace;
    const auto report = prepare_second_pass(rolled.capture, first_pass, SecondPassOptions{}, bounded_workspace, rolled_resampled);
    REQUIRE(report.has_value());
    CHECK(report.value().clock.converged);
    REQUIRE(bounded_workspace.clock_reading().has_value());
    CHECK(bounded_workspace.clock_reading().value_or(ClockEstimate{}).reference_offset == report.value().clock.reference_offset);
    CHECK(std::fabs(report.value().clock.ratio.error_ppm() - reference.value().clock.ratio.error_ppm()) <= agreement_ppm);
    CHECK(report.value().clock.reference_offset == reference.value().clock.reference_offset + narrow<std::int64_t>(pre_roll_samples));
    CHECK(report.value().reference_octets == reference.value().reference_octets);
    CHECK(report.value().reference_samples == reference.value().reference_samples);
    CHECK_FALSE(report.value().length_from_capture);
    CHECK(rolled_resampled.size() == rolled.capture.size());

    // The re-sampled capture is on the nominal clock: measured again around the burst, it
    // has none left.
    const CoarseWindow again{rolled.lead - coarse_margin_samples, maximum_coarse_span_samples};
    const ClockSearchOptions search{};
    TransmitClockWorkspace again_workspace;
    again_workspace.prepare(bounded_workspace.reference_audio().size(), rolled_resampled.size(), again, search);
    const auto left = measure_transmit_clock(bounded_workspace.reference_audio(), rolled_resampled, again, search, again_workspace);
    REQUIRE(left.has_value());
    CHECK(std::fabs(left.value().ratio.error_ppm()) < resolution_ppm);
}

TEST_CASE("With no block completed and the burst's bounds known the reference's length comes from the burst, not the capture", "[two_pass][receiver]")
{
    // A clock that lengthens the burst, so that it holds all of its blocks by duration.
    const auto signal = make_clocked_capture(mode_2400s, octets_2400s, 9U, -clock_ppm, lead_samples, long_tail_samples);
    const auto burst_end = signal.capture.size() - long_tail_samples;
    const auto burst_samples = burst_end - signal.lead;
    FirstPassDecode first_pass{signal.mode, {}, false, 0U};
    SecondPassOptions options{};
    options.clock.search = ClockSearch::fine_1500;
    TwoPassWorkspace workspace;
    std::vector<float> resampled(signal.capture.size());

    // With the preamble alone it is the capture's duration, tail and all.
    first_pass.first_preamble_sample = signal.lead;
    const auto unbounded = prepare_second_pass(signal.capture, first_pass, options, workspace, resampled);
    REQUIRE(unbounded.has_value());
    CHECK(unbounded.value().length_from_capture);
    CHECK(unbounded.value().reference_octets == octets_in_audio(signal.mode, signal.capture.size()));

    // With the end as well it is the burst's, still counted as taken from the audio's
    // duration, and the reference is the burst's own length.
    first_pass.end_sample = burst_end;
    const auto bounded = prepare_second_pass(signal.capture, first_pass, options, workspace, resampled);
    REQUIRE(bounded.has_value());
    CHECK(bounded.value().length_from_capture);
    CHECK(bounded.value().reference_octets == octets_in_audio(signal.mode, burst_samples));
    CHECK(bounded.value().reference_octets < unbounded.value().reference_octets);
    CHECK(bounded.value().reference_octets >= signal.payload.size()); // the burst's blocks carry the message
    // The reference is the burst's length, give or take the one block that the end-of-message
    // and the coder's flush add to octets that already fill the burst's blocks.
    CHECK(bounded.value().reference_samples >= signal.clean_burst.size());
    CHECK(bounded.value().reference_samples <= signal.clean_burst.size() + block_samples_of(signal.mode));
    CHECK(bounded.value().reference_samples < unbounded.value().reference_samples);
    CHECK(bounded.value().clock.converged);
    CHECK(std::fabs(bounded.value().clock.ratio.error_ppm() + clock_ppm) < overrun_ppm); // the block past the burst blunts the fit

    // An end that does not lie past the preamble is no bound: the length is the capture's again.
    for (const auto end : {signal.lead, signal.lead - 1U})
    {
        first_pass.end_sample = end;
        const auto backwards = prepare_second_pass(signal.capture, first_pass, options, workspace, resampled);
        REQUIRE(backwards.has_value());
        CHECK(backwards.value().length_from_capture);
        CHECK(backwards.value().reference_octets == unbounded.value().reference_octets);
    }
}

TEST_CASE("A preamble near the capture's start anchors the window at its first sample, and pass 2 measures as the clock measurement alone does", "[two_pass][receiver]")
{
    constexpr std::size_t pass_two_span_samples = 8000U; // pass 2's window: 4000 samples either side of the preamble
    const auto signal = make_clocked_capture(mode_2400s, octets_2400s, 5U, clock_ppm, short_lead_samples, tail_samples, quiet_channel());
    const auto first_pass = anchored_at(FirstPassDecode{signal.mode, signal.payload, true, signal.body_blocks}, signal.lead);
    SecondPassOptions options{};
    options.clock.search = ClockSearch::fine_1500;
    TwoPassWorkspace workspace;
    std::vector<float> resampled(signal.capture.size());
    const auto report = prepare_second_pass(signal.capture, first_pass, options, workspace, resampled);
    REQUIRE(report.has_value());
    CHECK(std::fabs(report.value().clock.ratio.error_ppm() - clock_ppm) < resolution_ppm);

    // The same reference through the measurement with the window from the first sample.
    const CoarseWindow from_start{0U, pass_two_span_samples};
    TransmitClockWorkspace clock_workspace;
    clock_workspace.prepare(workspace.reference_audio().size(), signal.capture.size(), from_start, options.clock);
    const auto alone = measure_transmit_clock(workspace.reference_audio(), signal.capture, from_start, options.clock, clock_workspace);
    REQUIRE(alone.has_value());
    CHECK(report.value().clock.reference_offset == alone.value().reference_offset);
    CHECK(bits_of(report.value().clock.ratio.value) == bits_of(alone.value().ratio.value));
    CHECK(report.value().clock.windows == alone.value().windows);
}

// the coarse alignment can lock one 0.2 s preamble segment late.
// A short-interleave preamble repeats its sync pattern each segment, so with the burst's
// preamble known (as the streaming decoder passes it) the search must stay within half a
// segment of it. Through the Table 10.1 channel (2 ms, 1 Hz) at 25 dB with a 4 s lead, these
// 2400S bursts at -1000 ppm slipped by about +9700 samples (one segment) before the fix.
TEST_CASE("With the preamble known, pass 2 aligns the reference within half a preamble segment", "[two_pass][receiver][issue92]")
{
    constexpr std::size_t lead_four_seconds = 4U * body_audio_sample_rate_hz;
    constexpr std::size_t slip_octets = 540U; // three blocks at 2400S
    constexpr double slip_ppm = -1000.0;
    constexpr std::int64_t half_segment_samples = 4800; // a preamble segment is 0.2 s
    const auto seed = GENERATE(as<std::uint64_t>{}, 6U, 8U, 12U, 32U);
    ChannelSpec channel{};
    channel.snr_db = 25.0F;
    channel.fading = FadingSpec{2.0F, 1.0F};
    channel.seed = narrow<std::uint32_t>(seed);
    const auto signal = make_clocked_capture(mode_2400s, slip_octets, seed, slip_ppm, lead_four_seconds, tail_samples, channel);
    FirstPassDecode first_pass{signal.mode, signal.payload, true, signal.body_blocks};
    first_pass.first_preamble_sample = lead_four_seconds;
    first_pass.end_sample = lead_four_seconds + signal.clean_burst.size();
    TwoPassWorkspace workspace;
    std::vector<float> resampled(signal.capture.size());
    SecondPassOptions options{};
    const auto report = prepare_second_pass(signal.capture, first_pass, options, workspace, resampled);
    if (report.has_value())
    {
        const auto offset_error = report.value().clock.reference_offset - static_cast<std::int64_t>(lead_four_seconds);
        INFO("seed " << seed << " reference offset error " << offset_error << " samples, clock " << report.value().clock.ratio.error_ppm() << " ppm");
        CHECK(std::llabs(offset_error) < half_segment_samples);
    }
}
