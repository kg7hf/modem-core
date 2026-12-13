// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// serial_burst_decode_tests - the whole-block decode (decode_serial_burst) and its
// 4800 bps single-path gate.
// -----------------------------------------------------------------------------
// The host decodes a captured burst whole with decode_serial_burst, and at 4800 bps
// uncoded its whole-burst levers (geometry race, re-anchor, sequence detector) are the
// product default. They exist for two-path channels and cost accuracy on a single path,
// so a provisional burst (its preamble shows a single path) whose every block passes the
// known-probe check is decoded with the plain engine instead, and single_path_confirmed
// says so. The cases use one 64-octet 4800 bps zero-interleave burst between 0.25 s
// margins of line (inside the decoder's 0.5 s preamble search), with deterministic noise
// from one seed:
//  - white noise at 17 dB, default options: the gate confirms the single path, and the
//    payload is exact;
//  - a static two-path channel (an equal-power echo 2 ms later) at 30 dB, default
//    options: the gate does not confirm, so the levers decide, and the payload is exact;
//  - the 17 dB line with single_path_gate off: never confirmed. With the levers in
//    charge that burst reads a lower probe residual under the long geometry yet takes a
//    bit error, which is the reason the gate exists; only the flag is checked;
//  - the 17 dB line with single_path_confirm_residual at 0.005, under half the residual
//    the line reads: the burst is still provisional, so the bound alone keeps the gate
//    from confirming. It is decoded twice, with the sequence detector (the default: the
//    gate checks the incumbent and then the plain re-decode against the bound) and
//    without it (the incumbent is the plain decode and its check is the only one). With
//    the detector the levers take the gate-off case's bit error, so only the flags and
//    the incumbent's residual are checked.
// SNR is measured as the conformance tests do, in a 3 kHz band: white noise at 48 kHz
// spreads over 24 kHz, so its total power is 8x the in-band noise. Both SNRs are set
// against the burst as sent (the two paths carry unit total gain). At 17 dB, seed 1
// decodes exactly with a mean probe residual of 0.011, near the 0.0125 that
// serial_burst_decode.hpp quotes for the spec point and under half the gate's 0.025
// bound. In a scratch sweep, seeds 1 to 12 were all exact at 17 dB, and seed 1 stays
// exact down to 16 dB.
// A level case and the turbo payload follow.
// Whole-block receive cases, with the turbo
// payload; the inputs are the same, sample for sample.
// =============================================================================

#include "modem/common/bits.hpp"
#include "modem/m110a/body_waveform.hpp"
#include "modem/m110a/serial_burst_decode.hpp"
#include "modem/m110a/transmitter.hpp"
#include "tests/m110_import/support/impairments.hpp"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <print>
#include <random>
#include <span>
#include <vector>

#if M110_BODY_RECEIVER_CIR_ENGINE

namespace
{

using ::modem::common::BodyInterleave;
using ::modem::common::DataRate;
using ::modem::common::IQSample;
using ::modem::m110a::body_audio_sample_rate_hz;
using ::modem::m110a::BodyMode;
using ::modem::m110a::decode_serial_burst;
using ::modem::m110a::SerialBurstDecodeOptions;
using ::modem::m110a::SerialBurstDecodeResult;
using ::modem_test::apply_static_multipath;
using ::modem_test::DeterministicRng;

constexpr float burst_peak_full_scale = 0.5F;
constexpr std::uint8_t payload_first_octet = 0x21U;
constexpr BodyMode whole_block_mode{DataRate::bps4800, BodyInterleave::zero};
constexpr std::size_t whole_block_payload_octets = 64U;
constexpr std::size_t whole_block_margin_samples = body_audio_sample_rate_hz / 4U;
constexpr std::uint64_t whole_block_noise_seed = 1U;
constexpr float awgn_snr_db = 17.0F;
constexpr float two_path_snr_db = 30.0F;
constexpr float line_to_band_noise_ratio = 8.0F; // 24 kHz of white noise over the 3 kHz band
constexpr std::size_t echo_delay_samples = 96U;  // 2 ms at 48 kHz
constexpr float equal_path_gain = 0.70710678F;   // two equal paths, total power 1

std::vector<std::uint8_t> make_payload(std::size_t octets)
{
    std::vector<std::uint8_t> payload(octets);
    std::ranges::iota(payload, payload_first_octet);
    return payload;
}

// The burst's transmitted audio, scaled so its peak sits at burst_peak_full_scale.
std::vector<float> render_burst(BodyMode mode, std::span<const std::uint8_t> payload)
{
    const auto plan_result = ::modem::m110a::body_transmission_plan(mode, payload.size());
    REQUIRE(plan_result.has_value());
    const auto& plan = plan_result.value();
    std::vector<std::uint8_t> framed(plan.framed_bits);
    std::vector<std::uint8_t> transmitted(plan.transmitted_symbols);
    std::vector<std::uint8_t> coded(plan.block.coded_bits);
    std::vector<std::uint8_t> matrix(plan.block.coded_bits);
    std::vector<std::uint8_t> interleaved(plan.block.coded_bits);
    std::vector<float> audio(plan.audio_samples);
    REQUIRE(::modem::m110a::generate_body_transmission_audio(plan, payload, {framed, transmitted, coded, matrix, interleaved}, audio).is_ok());
    const auto peak = std::ranges::max(audio, {}, [](float sample) { return std::fabs(sample); });
    const float gain = burst_peak_full_scale / std::fabs(peak);
    std::ranges::transform(audio, audio.begin(), [gain](float sample) { return gain * sample; });
    return audio;
}

float root_mean_square(std::span<const float> samples) noexcept
{
    float energy = 0.0F;
    float count = 0.0F;

    for (const float sample : samples)
    {
        energy += sample * sample;
        count += 1.0F;
    }

    return count > 0.0F ? std::sqrt(energy / count) : 0.0F;
}

// The burst between two margins of silent line.
std::vector<float> with_margins(std::span<const float> burst)
{
    std::vector<float> line(whole_block_margin_samples, 0.0F);
    line.insert(line.end(), burst.begin(), burst.end());
    line.insert(line.end(), whole_block_margin_samples, 0.0F);
    return line;
}

// The line through the static two-path channel. The audio is real, so it travels as
// IQ samples with a zero imaginary part and real path gains, and comes back real.
std::vector<float> through_two_paths(std::span<const float> line)
{
    std::vector<IQSample> input(line.size());
    std::vector<IQSample> output(line.size());
    std::ranges::transform(line, input.begin(), [](float sample) { return IQSample{sample, 0.0F}; });
    const std::array<std::size_t, 2U> delays{0U, echo_delay_samples};
    const std::array<IQSample, 2U> gains{IQSample{equal_path_gain, 0.0F}, IQSample{equal_path_gain, 0.0F}};
    REQUIRE(apply_static_multipath(input, output, delays, gains).is_ok());
    std::vector<float> received(line.size());
    std::ranges::transform(output, received.begin(), [](IQSample sample) { return sample.real(); });
    return received;
}

// White Gaussian noise over the whole line, snr_db below the burst's power in a 3 kHz band.
void add_line_noise(std::span<float> line, float burst_rms, float snr_db)
{
    const float sigma = burst_rms * std::sqrt(line_to_band_noise_ratio) * std::pow(10.0F, -snr_db / 20.0F);
    DeterministicRng rng{whole_block_noise_seed};

    for (auto& sample : line)
    {
        sample += sigma * rng.gaussian();
    }
}

// The 17 dB single-path line, shared by the gate-on and gate-off cases.
std::vector<float> awgn_line(std::span<const float> burst)
{
    auto line = with_margins(burst);
    add_line_noise(line, root_mean_square(burst), awgn_snr_db);
    return line;
}

// Bit errors between the decoded and sent payloads; a missing or extra octet counts in full.
std::size_t payload_bit_errors(std::span<const std::uint8_t> decoded, std::span<const std::uint8_t> sent) noexcept
{
    constexpr unsigned bits_per_octet = 8U;
    const std::size_t common = std::min(decoded.size(), sent.size());
    std::size_t errors = bits_per_octet * (std::max(decoded.size(), sent.size()) - common);

    for (std::size_t index = 0U; index < common; ++index)
    {
        errors += ::modem::common::popcount_as<std::size_t>(::modem::common::low_bits<bits_per_octet>(decoded[index] ^ sent[index]));
    }

    return errors;
}

// One whole-block decode, reported; REQUIREs that it decoded.
SerialBurstDecodeResult decode_whole_block(const char* name, std::span<const float> line, std::span<const std::uint8_t> payload, const SerialBurstDecodeOptions& options)
{
    auto decoded = decode_serial_burst(line, options);
    REQUIRE(decoded.has_value());
    const auto& result = decoded.value();
    std::println("whole-block {}: {} bit error(s), single path {}, provisional {}, delay spread {}, geometry {}, mean probe residual {:.4f}, turbo {}", name,
                 payload_bit_errors(result.payload, payload), result.single_path_confirmed ? "confirmed" : "not confirmed", result.provisional ? "yes" : "no", result.delay_spread_symbols,
                 result.geometry, result.mean_probe_error, result.turbo_decoded ? "yes" : "no");
    return result;
}

} // namespace

TEST_CASE("White noise at 17 dB: the gate confirms the single path and the payload is exact", "[serial_burst_decode]")
{
    const auto payload = make_payload(whole_block_payload_octets);
    const auto result = decode_whole_block("4800Z AWGN 17 dB", awgn_line(render_burst(whole_block_mode, payload)), payload, SerialBurstDecodeOptions{});
    CHECK(result.payload == payload);
    CHECK(result.eom_found);
    CHECK(result.single_path_confirmed);
}

TEST_CASE("An exact rendered capture needs no appended silence", "[serial_burst_decode][boundary]")
{
    const auto payload = make_payload(whole_block_payload_octets);
    const auto audio = render_burst(whole_block_mode, payload);
    const auto result = decode_serial_burst(audio, {});
    REQUIRE(result);
    CHECK(result.value().eom_found);
    CHECK(result.value().payload == payload);

    // Padding the filter tail must not manufacture a missing body block.
    const auto cut = decode_serial_burst(std::span(audio).first(audio.size() - 4800U), {});
    CHECK_FALSE((cut && cut.value().eom_found && cut.value().payload == payload));
}

TEST_CASE("A burst late in a recording keeps carrier phase precision", "[serial_burst_decode][late_capture]")
{
    // One short burst beyond float's adjacent-integer range, not a traffic soak.
    // The small noise floor also exercises acquisition over the preceding line.
    std::mt19937 random{5U};
    std::vector<std::uint8_t> payload(1200U);
    for (auto& octet : payload)
    {
        octet = ::modem::common::low_bits<8U>(random());
    }
    const auto burst = render_burst(whole_block_mode, payload);
    constexpr std::size_t lead = 900U * body_audio_sample_rate_hz;
    std::vector<float> capture(lead + burst.size() + whole_block_margin_samples);
    std::normal_distribution<float> noise{0.0F, 0.0005F};
    for (auto& sample : capture)
    {
        sample = noise(random);
    }
    for (std::size_t index = 0U; index < burst.size(); ++index)
    {
        capture[lead + index] += burst[index];
    }
    SerialBurstDecodeOptions options{};
    options.acquisition_start_symbols = lead / 20U + 1200U;
    const auto result = decode_serial_burst(capture, options);
    REQUIRE(result);
    CHECK(result.value().eom_found);
    CHECK(result.value().payload == payload);
}

TEST_CASE("A static two-path channel keeps the levers and the payload is exact", "[serial_burst_decode]")
{
    const auto payload = make_payload(whole_block_payload_octets);
    const auto burst = render_burst(whole_block_mode, payload);
    auto line = through_two_paths(with_margins(burst));
    add_line_noise(line, root_mean_square(burst), two_path_snr_db);
    const auto result = decode_whole_block("4800Z two-path 2 ms 30 dB", line, payload, SerialBurstDecodeOptions{});
    CHECK(result.payload == payload);
    CHECK(result.eom_found);
    CHECK(!result.single_path_confirmed);
}

TEST_CASE("With the gate off the single path is never confirmed", "[serial_burst_decode]")
{
    const auto payload = make_payload(whole_block_payload_octets);
    SerialBurstDecodeOptions options{};
    options.single_path_gate = false;
    const auto result = decode_whole_block("4800Z AWGN 17 dB, gate off", awgn_line(render_burst(whole_block_mode, payload)), payload, options);
    CHECK(!result.single_path_confirmed);
}

TEST_CASE("A residual over the confirm bound keeps the gate from confirming, with and without the detector", "[serial_burst_decode]")
{
    constexpr float tight_confirm_residual = 0.005F;
    const auto payload = make_payload(whole_block_payload_octets);
    const auto line = awgn_line(render_burst(whole_block_mode, payload));
    SerialBurstDecodeOptions options{};
    options.single_path_confirm_residual = tight_confirm_residual;

    for (const bool sequence_detector : {true, false})
    {
        options.sequence_detector = sequence_detector;
        const auto result = decode_whole_block(sequence_detector ? "4800Z AWGN 17 dB, bound 0.005" : "4800Z AWGN 17 dB, bound 0.005, no detector", line, payload, options);
        CHECK(result.provisional);
        CHECK(result.original_mean_probe_error > tight_confirm_residual);
        CHECK(!result.single_path_confirmed);
    }
}

// the receive chain must be level-invariant. Before per-burst input
// normalisation (input_normalization.hpp) a 5-6 dB quieter input on a fading channel
// pinned the CIR noise estimate to its absolute floor and froze anchors in every fade,
// so captures that decoded exactly at -22 dBFS collapsed near -26 dBFS. The same line
// 30 dB down must decode exactly like the line at full level, and the decoder reports
// the gain it applied (31.6x apart for 30 dB). The line goes through a two-path channel
// whose 2 ms echo breathes once a second: a deterministic, slowly time-varying
// frequency-selective channel (deep comb notches at the echo's negative peak, a plain
// two-path comb at its positive peak).
TEST_CASE("The whole-block decode is level-invariant: the line 30 dB down decodes like the line at full level", "[serial_burst_decode]")
{
    constexpr BodyMode level_mode{DataRate::bps2400, BodyInterleave::long_block};
    constexpr float level_fade_hz = 1.0F;
    constexpr float level_path_gain = 0.70710678F;
    constexpr float level_quiet_db = -30.0F;
    constexpr float level_two_pi = 6.2831853F;
    const auto payload = make_payload(whole_block_payload_octets);
    const auto burst = render_burst(level_mode, payload);
    const auto margined = with_margins(burst);
    std::vector<float> line(margined.size());

    for (std::size_t index = 0U; index < margined.size(); ++index)
    {
        const auto phase = level_two_pi * level_fade_hz * ::modem::common::as_real(index) / ::modem::common::as_real(body_audio_sample_rate_hz);
        const auto echo = index >= echo_delay_samples ? margined[index - echo_delay_samples] : 0.0F;
        line[index] = level_path_gain * (margined[index] + std::cos(phase) * echo);
    }

    add_line_noise(line, root_mean_square(burst), two_path_snr_db);
    std::vector<float> quiet(line.size());
    const auto attenuation = std::pow(10.0F, level_quiet_db / 20.0F);
    std::ranges::transform(line, quiet.begin(), [attenuation](float sample) { return sample * attenuation; });
    const auto loud = decode_whole_block("2400L breathing two-path 30 dB, full level", line, payload, SerialBurstDecodeOptions{});
    const auto soft = decode_whole_block("2400L breathing two-path 30 dB, 30 dB down", quiet, payload, SerialBurstDecodeOptions{});
    CHECK(loud.payload == payload);
    CHECK(soft.payload == payload);
    CHECK(soft.input_gain > 20.0F * loud.input_gain);
    CHECK(soft.input_gain < 50.0F * loud.input_gain);
}

// the turbo payload is for coded modes only; the uncoded 4800 bps
// burst keeps the walk's decode and says so.
TEST_CASE("The uncoded 4800 burst keeps the walk's decode when the turbo payload is asked for", "[serial_burst_decode]")
{
    const auto payload = make_payload(whole_block_payload_octets);
    SerialBurstDecodeOptions options{};
    options.turbo_payload = true;
    const auto result = decode_whole_block("4800Z AWGN 17 dB, turbo asked", awgn_line(render_burst(whole_block_mode, payload)), payload, options);
    CHECK(result.payload == payload);
    CHECK(!result.turbo_decoded);
}

#endif
