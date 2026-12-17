// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// body_start_confirmation_tests - the look-ahead that confirms a body start
// =============================================================================
// At 75 bps the stream now and then committed a body start on one supporting segment with
// a countdown read low, so the body began a segment or two early and the burst decoded with
// about a thousand bit errors (nine such commits in the traces, against 777 exact
// bursts). Every preamble segment opens with the same 288-symbol acquisition prefix, so at a
// start claimed too early that prefix still correlates (0.47 to 0.83 on the nine), and at a
// true body start it does not (at most 0.24 on the 777 and on heldout1). The stream's rule:
// while the prefix correlates at the claimed start, move it on by one segment. Here the
// 600S preamble (three segments) is followed by a body of random symbols, rotated by a
// carrier offset and given a little noise: the prefix correlates at every segment start and
// not at the body start, and the rule carried out from a start one or two segments early
// stops at the true one.
// =============================================================================

#include "modem/common/convert.hpp"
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
#include <vector>

using ::modem::common::as_real;
using ::modem::common::BodyInterleave;
using ::modem::common::DataRate;
using ::modem::common::IQSample;
using ::modem::m110a::body_preamble_acquisition_prefix_symbols;
using ::modem::m110a::body_preamble_segment_symbols;
using ::modem::m110a::body_prefix_correlation;
using ::modem::m110a::make_body_prefix_reference;

namespace
{

constexpr std::size_t preamble_segments = 3U; // the 600S preamble
constexpr std::size_t preamble_symbols = preamble_segments * body_preamble_segment_symbols;
constexpr std::size_t body_symbols = 2U * body_preamble_segment_symbols;
constexpr std::size_t total_symbols = preamble_symbols + body_symbols;
constexpr float symbol_rate_hz = 2400.0F;
constexpr float frequency_offset_hz = 7.0F;
constexpr float frequency_radians = 2.0F * std::numbers::pi_v<float> * frequency_offset_hz / symbol_rate_hz;
constexpr float carrier_phase_radians = 0.9F;
constexpr float noise_sigma = 0.1F;
constexpr std::uint64_t noise_seed = 0x107ULL;
constexpr float minimum_correlation = 0.35F; // BodyReceiveStreamConfig's
constexpr std::uint32_t lcg_multiplier = 1664525U;
constexpr std::uint32_t lcg_increment = 1013904223U;

// The 600S preamble's symbols, then a body of random 8-PSK symbols, at the symbol rate
// through a carrier offset and a little noise: what the front end hands the acquisition.
std::vector<IQSample> burst_symbols()
{
    std::array<std::uint8_t, preamble_symbols> preamble{};
    REQUIRE(::modem::m110a::generate_body_preamble({DataRate::bps600, BodyInterleave::short_block}, preamble).is_ok());
    std::array<std::uint8_t, total_symbols> tribits{};
    std::copy(preamble.begin(), preamble.end(), tribits.begin());
    std::uint32_t state = 0x600BU;
    for (std::size_t index = preamble_symbols; index < total_symbols; ++index)
    {
        state = state * lcg_multiplier + lcg_increment;
        tribits[index] = static_cast<std::uint8_t>(state >> 29U); // 0 to 7
    }
    std::vector<IQSample> symbols(total_symbols);
    REQUIRE(::modem::m110a::body_tribits_to_iq(tribits, symbols).is_ok());
    for (std::size_t index = 0U; index < total_symbols; ++index)
    {
        symbols[index] *= std::polar(1.0F, carrier_phase_radians + frequency_radians * as_real(index));
    }
    ::modem_test::DeterministicRng noise{noise_seed};
    ::modem_test::add_awgn(symbols, noise_sigma, noise);
    return symbols;
}

float correlation_at(std::span<const IQSample> symbols, std::span<const IQSample> reference, std::size_t start)
{
    float phase{};
    return body_prefix_correlation(symbols, start, reference, frequency_radians, phase);
}

// The stream's rule, carried out on the symbols: while the prefix correlates at the claimed
// start, move it on by a segment.
std::size_t confirmed_start(std::span<const IQSample> symbols, std::span<const IQSample> reference, std::size_t claimed)
{
    std::size_t start = claimed;
    while (start + body_preamble_acquisition_prefix_symbols <= symbols.size() && correlation_at(symbols, reference, start) >= minimum_correlation)
    {
        start += body_preamble_segment_symbols;
    }
    return start;
}

} // namespace

TEST_CASE("body start: the acquisition prefix correlates at every preamble segment and not at the body", "[body_start]")
{
    const auto symbols = burst_symbols();
    std::array<IQSample, body_preamble_acquisition_prefix_symbols> reference{};
    make_body_prefix_reference(reference);
    for (std::size_t segment = 0U; segment < preamble_segments; ++segment)
    {
        const auto correlation = correlation_at(symbols, reference, segment * body_preamble_segment_symbols);
        CAPTURE(segment, correlation);
        CHECK(correlation >= minimum_correlation);
        CHECK(correlation > 0.7F);
    }
    const auto at_body = correlation_at(symbols, reference, preamble_symbols);
    const auto in_body = correlation_at(symbols, reference, preamble_symbols + body_preamble_segment_symbols);
    CAPTURE(at_body, in_body);
    CHECK(at_body < minimum_correlation);
    CHECK(at_body < 0.25F); // the traces' highest true start was 0.24
    CHECK(in_body < 0.25F);
}

TEST_CASE("body start: a start claimed one or two segments early is moved on to the true one", "[body_start]")
{
    const auto symbols = burst_symbols();
    std::array<IQSample, body_preamble_acquisition_prefix_symbols> reference{};
    make_body_prefix_reference(reference);
    CHECK(confirmed_start(symbols, reference, preamble_symbols) == preamble_symbols);
    CHECK(confirmed_start(symbols, reference, preamble_symbols - body_preamble_segment_symbols) == preamble_symbols);
    CHECK(confirmed_start(symbols, reference, preamble_symbols - 2U * body_preamble_segment_symbols) == preamble_symbols);
}
