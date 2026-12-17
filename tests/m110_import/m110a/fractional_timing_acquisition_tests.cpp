// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// fractional_timing_acquisition_tests - the preamble is still acquired after the
// matched filter and the timing loop have worked on a channel whose symbol timing is
// a fraction of a sample off (WBS phase 3), ported to Catch2 from the portable
// suite's test_phase3_fractional_timing_acquisition (the 20% rule's port with the
// delay-spread rule).
// -----------------------------------------------------------------------------
// The 600S preamble is root-raised-cosine shaped at four samples per symbol, delayed by
// a fraction of a sample (linear interpolation), rotated by a carrier phase and a 20 Hz
// offset, and given a little noise. The timing recovery must hand the acquisition a full
// run of symbols, and the acquisition must then find the preamble at symbol 0, measure
// the 20 Hz offset to within half a hertz, and recognise the 600 bps designator.
// =============================================================================

#include "modem/common/convert.hpp"
#include "modem/common/dsp/timing_recovery.hpp"
#include "modem/common/types.hpp"
#include "modem/m110a/body_waveform.hpp"
#include "modem/m110a/synchronization.hpp"
#include "tests/m110_import/support/impairments.hpp"

#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <span>

using ::modem::common::as_real;
using ::modem::common::BodyInterleave;
using ::modem::common::DataRate;
using ::modem::common::floor_to;
using ::modem::common::IQSample;
using ::modem::m110a::BodyDesignatorState;

namespace
{

constexpr std::size_t preamble_symbols = 1440U;
constexpr std::size_t samples_per_symbol = 4U;
constexpr std::size_t tap_count = 33U;
// One preamble segment (fifteen 32-symbol blocks) is what the acquisition is given, as in the
// portable suite's original group; it must fit inside the generated preamble.
constexpr std::size_t acquisition_symbols = ::modem::m110a::body_preamble_segment_symbols;
static_assert(acquisition_symbols <= preamble_symbols, "the acquisition reads only the generated preamble");
constexpr std::size_t sample_count = acquisition_symbols * samples_per_symbol + tap_count * 2U;
constexpr float symbol_rate_hz = 2400.0F;
constexpr float sample_rate_hz = symbol_rate_hz * as_real(samples_per_symbol);
constexpr float rolloff = 0.35F;
constexpr float frequency_offset_hz = 20.0F;
constexpr float frequency_tolerance_hz = 0.5F;
constexpr float carrier_phase_radians = 0.45F;
constexpr float radians_per_sample = 2.0F * std::numbers::pi_v<float> * frequency_offset_hz / sample_rate_hz;
constexpr float noise_sigma = 0.005F;
constexpr std::uint64_t noise_seed = 0x110B4000ULL;
// The timing loop: a 96-symbol phase search, a loop gain of 0.08 and a step correction
// clamped to a fifth of a sample.
constexpr std::size_t phase_search_symbols = 96U;
constexpr float loop_gain = 0.08F;
constexpr float maximum_step_correction = 0.20F;
// The acquisition: the symbol rate, a 0.90 correlation threshold, a +/-60 Hz frequency
// search, and a preamble start no later than symbol 2.
constexpr ::modem::m110a::BodyAcquisitionConfig acquisition_config{symbol_rate_hz, 0.90F, 60.0F, 2U};
constexpr std::array<float, 4U> fractional_delays{0.0F, 0.21F, 0.47F, 0.73F};

} // namespace

TEST_CASE("The preamble is acquired through the timing recovery at fractional sample delays", "[fractional_timing]")
{
    std::array<std::uint8_t, preamble_symbols> preamble{};
    REQUIRE(::modem::m110a::generate_body_preamble({DataRate::bps600, BodyInterleave::short_block}, preamble).is_ok());
    std::array<IQSample, acquisition_symbols> symbols{};
    REQUIRE(::modem::m110a::body_tribits_to_iq(std::span<const std::uint8_t>{preamble}.first(acquisition_symbols), symbols).is_ok());
    std::array<float, tap_count> taps{};
    REQUIRE(::modem::common::make_root_raised_cosine_taps(samples_per_symbol, rolloff, taps).is_ok());
    std::array<IQSample, sample_count> shaped{};
    for (std::size_t symbol = 0U; symbol < symbols.size(); ++symbol)
    {
        for (std::size_t tap = 0U; tap < taps.size(); ++tap)
        {
            shaped[symbol * samples_per_symbol + tap] += taps[tap] * symbols[symbol];
        }
    }

    std::array<IQSample, sample_count> impaired{};
    std::array<IQSample, sample_count> filtered{};
    std::array<IQSample, acquisition_symbols> recovered{};
    for (std::size_t trial = 0U; trial < fractional_delays.size(); ++trial)
    {
        CAPTURE(trial, fractional_delays[trial]);
        impaired.fill({});
        filtered.fill({});
        recovered.fill({});
        for (std::size_t index = 1U; index + 1U < impaired.size(); ++index)
        {
            const auto source_position = as_real(index) - fractional_delays[trial];
            if (source_position >= 0.0F)
            {
                const auto lower = floor_to<std::size_t>(source_position);
                const auto fraction = source_position - as_real(lower);
                impaired[index] = (shaped[lower] + fraction * (shaped[lower + 1U] - shaped[lower])) * std::polar(1.0F, carrier_phase_radians + radians_per_sample * as_real(index));
            }
        }

        ::modem_test::DeterministicRng noise{noise_seed + trial};
        ::modem_test::add_awgn(impaired, noise_sigma, noise);
        const auto timing =
            ::modem::common::matched_filter_and_recover_timing(impaired, taps, {samples_per_symbol, tap_count - 1U, phase_search_symbols, loop_gain, maximum_step_correction}, filtered, recovered);
        REQUIRE(timing);
        REQUIRE(timing.value().symbols_written >= acquisition_symbols);

        const auto acquisition = ::modem::m110a::acquire_body_preamble(recovered, acquisition_config);
        REQUIRE(acquisition);
        CHECK(acquisition.value().first_preamble_symbol == 0U);
        CHECK(std::fabs(acquisition.value().frequency_offset_hz - frequency_offset_hz) <= frequency_tolerance_hz);
        CHECK(acquisition.value().recognition.state == BodyDesignatorState::supported);
        CHECK(acquisition.value().recognition.mode.data_rate == DataRate::bps600);
    }
}
