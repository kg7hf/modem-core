// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// receive_stream_anchor_tests.cpp - where the streaming receiver anchors a burst on a
// two-path channel.
// -----------------------------------------------------------------------------
// A weak earlier path is the anchor: the later, stronger path then stays postcursor
// energy the training and the host's seed can carry. Whether any one preamble segment
// of the weak path clears the correlation floor depends on where in the symbol the
// burst arrives, and the anchor must not. At every one of the twenty sample phases of a
// symbol, a burst through two paths anchors where the same burst through the earlier
// path alone does, and a single-path burst is never moved by the precursor search.
// With the second path twelve symbols behind the first (a 5 ms row), a weak first
// path is still the anchor, and a sidelobe of the second path is no phantom earlier path
// for the precursor search to anchor on.
// =============================================================================

#include "modem/common/convert.hpp"
#include "modem/m110a/body_receive_stream.hpp"
#include "tests/m110_import/support/receive_stream_storage.hpp"
#include "tests/m110_import/support/test_waveform.hpp"

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <numbers>
#include <print>
#include <span>
#include <vector>

using ::modem::common::BodyInterleave;
using ::modem::common::DataRate;
using ::modem::common::IQSample;
using ::modem::common::SampleSpan;
using ::modem::common::Status;
using ::modem::common::StreamingViterbiK7;
using ::modem::m110a::BodyMode;
using ::modem::m110a::BodyReceiveAnchorReport;
using ::modem::m110a::BodyReceiveBurstContext;
using ::modem::m110a::BodyReceiveBurstTap;
using ::modem::m110a::BodyReceiveEvent;
using ::modem::m110a::BodyReceiveEventSink;
using ::modem::m110a::BodyReceiveStream;
using ::modem::m110a::BodyReceiveStreamConfig;
using ::modem::m110a::BodyReceiveWorkspace;
using ::modem_test::DiscardingSink;
using ::modem_test::line_noise;
using ::modem_test::make_test_waveform;
using ::modem_test::ReceiveStreamStorage;
using ::modem_test::root_mean_square;
using ::modem_test::WaveformSpec;

namespace
{

constexpr std::size_t audio_block_samples = 240U; // 5 ms at 48 kHz, the terminal's block
constexpr std::size_t samples_per_symbol = 20U;
constexpr std::size_t lead_samples = 24000U; // half a second of line before the burst
constexpr std::size_t tail_samples = 48000U;
constexpr std::size_t path_delay_symbols = 5U;       // about 2 ms, a Table 10.1 two-path row
constexpr std::size_t long_path_delay_symbols = 12U; // 5 ms, the 300/150/75 bps and 2400V rows
constexpr float early_path_amplitude = 0.4F;         // 8 dB under the later path
constexpr float strong_early_path_amplitude = 0.8F;  // 2 dB under the later path
constexpr float snr_db = 20.0F;
constexpr std::size_t payload_bytes = 32U;
constexpr std::uint64_t waveform_seed = 46U;
constexpr std::uint32_t noise_seed = 0x2468ACEU; // plus the phase, so each phase has its own line

// The anchor report as it stood when the first burst began.
struct AnchorTap final : BodyReceiveBurstTap
{
    const BodyReceiveStream* stream{};
    const ReceiveStreamStorage* storage{};
    float on_time_correlation{};
    BodyReceiveAnchorReport first{};
    std::size_t begins{};
    std::uint64_t next_symbol{};
    std::uint64_t commit_next{};
    ::modem::m110a::BodyReceiveTimingAlignment alignment{};

    void on_symbol(std::uint64_t index, IQSample, IQSample) noexcept override { next_symbol = index + 1U; }
    void on_input_gain(std::uint64_t, float) noexcept override { commit_next = next_symbol; }

    void on_burst_begin(const BodyReceiveBurstContext& burst) noexcept override
    {
        if (begins++ == 0U)
        {
            first = stream->last_anchor_report();
            alignment = burst.timing_alignment;
            if (storage != nullptr)
            {
                constexpr auto prefix_size = ::modem::m110a::body_preamble_acquisition_prefix_symbols;
                std::array<IQSample, prefix_size> reference{};
                std::array<IQSample, prefix_size> prefix{};
                ::modem::m110a::make_body_prefix_reference(reference);
                for (std::size_t index = 0U; index < prefix.size(); ++index)
                {
                    prefix[index] = storage->half_symbol_ring[(2U * (first.representative_segment + index) + 1U) % storage->half_symbol_ring.size()];
                }
                const auto frequency = ::modem::m110a::estimate_body_prefix_frequency_radians(prefix, 0U, reference);
                float carrier_phase{};
                on_time_correlation = ::modem::m110a::body_prefix_correlation(prefix, 0U, reference, frequency, carrier_phase);
            }
        }
    }
};

// The burst through the earlier path (gain early, delay 0) and the later one (gain 1,
// later_delay_symbols later; 0: no later path), after lead + phase samples of line.
std::vector<float> received(std::span<const float> burst, float early, std::size_t later_delay_symbols, std::size_t phase, float sigma)
{
    const auto delay = later_delay_symbols * samples_per_symbol;
    const auto start = lead_samples + phase;
    auto audio = line_noise(start + burst.size() + delay + tail_samples, sigma, noise_seed + static_cast<std::uint32_t>(phase));
    for (std::size_t index = 0U; index < burst.size(); ++index)
    {
        audio[start + index] += early * burst[index];
        if (later_delay_symbols != 0U)
        {
            audio[start + index + delay] += burst[index];
        }
    }
    return audio;
}

// The anchor of the burst through both paths lies within a symbol of the anchor of the
// burst through the earlier path alone.
void check_anchored_on_earlier_path(const BodyReceiveAnchorReport& alone, const BodyReceiveAnchorReport& both)
{
    REQUIRE(alone.valid);
    REQUIRE(both.valid);
    const auto difference = static_cast<std::int64_t>(both.first_body_symbol) - static_cast<std::int64_t>(alone.first_body_symbol);
    CHECK(difference >= -1);
    CHECK(difference <= 1);
}

BodyReceiveAnchorReport anchor_of(std::span<const float> audio)
{
    ReceiveStreamStorage storage{};
    auto stream = std::make_unique<BodyReceiveStream>();
    BodyReceiveStreamConfig config{};
    config.anchor_minimum_path_delay_symbols = 3U; // the host turbo profile's window
    REQUIRE(stream->initialize(config, storage.workspace()).is_ok());
    AnchorTap tap{};
    tap.stream = stream.get();
    stream->set_burst_tap(&tap);
    DiscardingSink sink{};

    for (std::size_t offset = 0U; offset < audio.size(); offset += audio_block_samples)
    {
        const SampleSpan block = audio.subspan(offset, std::min(audio_block_samples, audio.size() - offset));
        REQUIRE(stream->process_audio_block(block, sink).is_ok());
    }
    REQUIRE(tap.begins >= 1U);
    return tap.first;
}

std::vector<float> test_burst()
{
    WaveformSpec spec;
    spec.mode = BodyMode{DataRate::bps600, BodyInterleave::short_block};
    spec.random_payload_bytes = payload_bytes;
    spec.seed = waveform_seed;
    const auto made = make_test_waveform(spec);
    REQUIRE(made.error().is_ok());
    return made.value().audio;
}

} // namespace

TEST_CASE("A weak earlier path is the anchor at every arrival phase", "[receive_stream][anchor]")
{
    const auto burst = test_burst();
    const auto sigma = root_mean_square(burst) * std::pow(10.0F, -snr_db / 20.0F);
    std::size_t by_precursor = 0U;

    for (std::size_t phase = 0U; phase < samples_per_symbol; ++phase)
    {
        CAPTURE(phase);
        const auto alone = anchor_of(received(burst, early_path_amplitude, 0U, phase, sigma));
        const auto both = anchor_of(received(burst, early_path_amplitude, path_delay_symbols, phase, sigma));
        // Within a symbol of the earlier path's own boundary, never five symbols late.
        check_anchored_on_earlier_path(alone, both);
        by_precursor += both.anchor.reanchored && !both.consensus_reanchored ? 1U : 0U;
    }

    // Some phases need the precursor search: no segment of the weak path formed a group.
    CHECK(by_precursor > 0U);
}

TEST_CASE("A weak earlier path 5 ms ahead is the anchor at every arrival phase", "[receive_stream][anchor]")
{
    //: real earlier paths twelve symbols ahead at 0.16 to 0.35 of the later one
    // (150S, 300S and 75S seeds) decode only from their own anchor, so removing the
    // later path's sidelobes must not take a real weak path out of the profile.
    const auto burst = test_burst();
    const auto sigma = root_mean_square(burst) * std::pow(10.0F, -snr_db / 20.0F);

    for (std::size_t phase = 0U; phase < samples_per_symbol; ++phase)
    {
        CAPTURE(phase);
        const auto alone = anchor_of(received(burst, early_path_amplitude, 0U, phase, sigma));
        const auto both = anchor_of(received(burst, early_path_amplitude, long_path_delay_symbols, phase, sigma));
        CAPTURE(both.anchor.precursor_lag, both.anchor.precursor_fraction);
        check_anchored_on_earlier_path(alone, both);
    }
}

TEST_CASE("A second path 5 ms behind the first leaves no phantom earlier path to anchor on", "[receive_stream][anchor]")
{
    //: anchored on the first of two paths twelve symbols apart, the precursor
    // profile shows a sidelobe of the second path eleven symbols ahead, where nothing
    // was sent (about 0.15; 2400V seed 61057: 0.136). Moved there, the training sees
    // no signal and the turbo never converges. The burst must anchor where the first
    // path alone does, at every arrival phase.
    const auto burst = test_burst();
    const auto sigma = root_mean_square(burst) * std::pow(10.0F, -snr_db / 20.0F);

    for (std::size_t phase = 0U; phase < samples_per_symbol; ++phase)
    {
        CAPTURE(phase);
        const auto alone = anchor_of(received(burst, strong_early_path_amplitude, 0U, phase, sigma));
        const auto both = anchor_of(received(burst, strong_early_path_amplitude, long_path_delay_symbols, phase, sigma));
        CAPTURE(both.anchor.precursor_lag, both.anchor.precursor_fraction);
        check_anchored_on_earlier_path(alone, both);
    }
}

TEST_CASE("A single-path burst is never moved by the precursor search", "[receive_stream][anchor]")
{
    const auto burst = test_burst();
    const auto sigma = root_mean_square(burst) * std::pow(10.0F, -snr_db / 20.0F);

    for (std::size_t phase = 0U; phase < samples_per_symbol; ++phase)
    {
        CAPTURE(phase);
        const auto alone = anchor_of(received(burst, 1.0F, 0U, phase, sigma));
        REQUIRE(alone.valid);
        CHECK(!alone.anchor.reanchored);
        CHECK(!alone.consensus_reanchored);
        CHECK(alone.anchor.precursor_lag == 0U);
    }
}

static void check_weak_preamble(bool reset_frontend, bool use_abort, unsigned prefix_blocks)
{
    struct PayloadSink final : BodyReceiveEventSink
    {
        std::vector<std::uint8_t> octets;
        Status on_event(const BodyReceiveEvent& event) noexcept override
        {
            if (event.type == ::modem::m110a::BodyReceiveEventType::decoded_data)
            {
                octets.insert(octets.end(), event.payload.begin(), event.payload.begin() + ::modem::common::to_offset(event.size));
            }
            return Status::success();
        }
    };
    WaveformSpec spec;
    spec.mode = {DataRate::bps600, BodyInterleave::long_block};
    spec.random_payload_bytes = 32U;
    spec.seed = 117U;
    const auto waveform = make_test_waveform(spec);
    REQUIRE(waveform);
    const auto& signal = waveform.value();
    const auto preamble_samples = signal.bursts.front().preamble_symbols * samples_per_symbol;
    for (const std::uint32_t fixture_seed : {2U, 22U})
    {
        // Seed 2 leaves only the early prefix above the 0.35 floor. Seed 22 is
        // the on-time control. Keep the designator and body clean so a failure
        // measures acquisition rather than countdown corruption or body FEC.
        const auto noise_factor = fixture_seed == 2U ? 5.7F : 5.0F;
        const auto expected_boundary = fixture_seed == 2U ? 12715U : 12714U;
        auto noisy = line_noise(signal.audio.size(), root_mean_square(signal.audio) * noise_factor, fixture_seed);
        for (std::size_t index = 0U; index < noisy.size(); ++index)
        {
            constexpr auto segment_symbols = ::modem::m110a::body_preamble_segment_symbols;
            constexpr auto designator_symbols = segment_symbols - ::modem::m110a::body_preamble_acquisition_prefix_symbols;
            const auto present = index + segment_symbols * samples_per_symbol >= preamble_samples;
            noisy[index] = (present ? signal.audio[index] : 0.0F) + (index + designator_symbols * samples_per_symbol < preamble_samples ? noisy[index] : 0.0F);
        }
        for (const std::size_t phase : {0U, 10U})
        {
            auto audio = line_noise(lead_samples + phase + noisy.size() + tail_samples, 0.0001F, 119U);
            std::ranges::copy(noisy, audio.begin() + ::modem::common::to_offset(lead_samples + phase));
            ReceiveStreamStorage storage;
            auto stream = std::make_unique<BodyReceiveStream>();
            REQUIRE(stream->initialize({}, storage.workspace()).is_ok());
            AnchorTap tap;
            tap.stream = stream.get();
            tap.storage = &storage;
            stream->set_burst_tap(&tap);
            PayloadSink sink;
            std::array<float, audio_block_samples> silence{};
            for (unsigned block = 0; block < prefix_blocks; ++block)
            {
                REQUIRE(stream->process_audio_block(silence, sink).is_ok());
            }
            const auto prior_symbols = tap.next_symbol;
            if (reset_frontend)
            {
                if (use_abort)
                {
                    REQUIRE(stream->abort_burst(sink, ::modem::m110a::BodyReceiveFault::stream_discontinuity).is_ok());
                }
                else
                {
                    stream->notify_discontinuity();
                }
            }
            for (std::size_t offset = 0U; offset < audio.size(); offset += audio_block_samples)
            {
                REQUIRE(stream->process_audio_block(SampleSpan{audio}.subspan(offset, std::min(audio_block_samples, audio.size() - offset)), sink).is_ok());
            }
            CAPTURE(fixture_seed, phase, tap.first.normalized_correlation);
            CHECK(tap.begins == 1U);
            // Seed 22 (the on-time control) at phase 10 lands one symbol later than at phase 0. Its
            // lead noise (sigma 1e-4, about -80 dBFS) sat below the timing loop's former absolute
            // energy floor (1e-6), which held the loop still there: "noise this quiet is silence".
            // The floor now follows the running mean energy, so the loop acts on that noise as
            // on noise at any level, its phase search moves once instead of three times before the
            // preamble, and the same physical boundary is counted one symbol later. The decode, the
            // seam bookkeeping and the octets are unchanged.
            const auto boundary = expected_boundary + (fixture_seed == 22U && phase == 10U ? 1U : 0U);
            CHECK(tap.first.first_body_symbol == boundary + prior_symbols);
            CHECK(tap.alignment.early_before_seam == (fixture_seed == 2U));
            if (tap.first.early_half)
            {
                // The gain callback observes the absolute next output index at commit,
                // independently of the frontend counter that reset starts over at zero.
                CAPTURE(reset_frontend, use_abort, prefix_blocks, prior_symbols, tap.commit_next);
                CHECK(tap.alignment.seam_symbol == tap.commit_next);
            }
            else
            {
                CHECK(tap.alignment.seam_symbol == 0U);
            }
            CHECK(sink.octets == signal.bursts.front().payload);
            CHECK(tap.first.early_half == (fixture_seed == 2U));
            CHECK(tap.first.phase_search_moves_at_detection == tap.first.phase_search_moves_at_commit);
            if (fixture_seed == 2U)
            {
                CHECK(tap.first.normalized_correlation >= 0.37F);
                CHECK(tap.on_time_correlation <= 0.33F);
            }
            std::println("seed {} phase {} correlation {} early {} boundary {} octets {} phase moves {}/{}", fixture_seed, phase, tap.first.normalized_correlation, tap.first.early_half,
                         tap.first.first_body_symbol, sink.octets.size(), tap.first.phase_search_moves_at_detection, tap.first.phase_search_moves_at_commit);
            std::println("on-time correlation {}", tap.on_time_correlation);
        }
    }
}

TEST_CASE("A weak preamble is acquired on both half-symbol arrival phases", "[receive_stream][acquisition_half]")
{
    check_weak_preamble(false, false, 0U);
}

TEST_CASE("Acquisition seams keep absolute indices after discontinuity and abort", "[receive_stream][acquisition_half][acquisition_reset]")
{
    const auto use_abort = GENERATE(false, true);
    const auto prefix_blocks = GENERATE(0U, 1U, 10U, 30U, 100U, 640U);
    check_weak_preamble(true, use_abort, prefix_blocks);
}
