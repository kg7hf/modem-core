// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// channel_fit_tests.cpp - channel_fit and burst_reference, the re-encode screen's
// parts, ported from the campaign tools' self-checking program.
// -----------------------------------------------------------------------------
// A known three-path channel with a 1.5 Hz carrier ramp and noise is recovered from
// random 8-PSK symbols within 0.03 per tap; the correlation separates a copy from an
// unrelated sequence; the frame-coherent and tracked agreements follow a hopping phase
// and a walking alignment; the probe mask has the mode's geometry; a wrong decode
// still matches the probes and fails on the data symbols.
// =============================================================================

#include "modem/m110a/burst_reference.hpp"
#include "modem/m110a/channel_fit.hpp"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <numeric>
#include <random>
#include <span>
#include <utility>
#include <vector>

using ::modem::common::BodyInterleave;
using ::modem::common::DataRate;
using ::modem::common::IQSample;
using ::modem::m110a::aggregate_tracked;
using ::modem::m110a::BodyMode;
using ::modem::m110a::ChannelFitOptions;
using ::modem::m110a::chunk_frames_for;
using ::modem::m110a::ChunkAgreement;
using ::modem::m110a::estimate_phase_ramp;
using ::modem::m110a::fit_channel;
using ::modem::m110a::frame_coherent_correlation;
using ::modem::m110a::known_rows;
using ::modem::m110a::make_burst_reference;
using ::modem::m110a::normalized_correlation;
using ::modem::m110a::remove_phase_ramp;
using ::modem::m110a::residual_fraction;
using ::modem::m110a::track_alignment;
using ::modem::m110a::tracked_frame_correlation;

namespace
{

constexpr double pi = 3.14159265358979323846;

std::vector<IQSample> random_psk8(std::size_t count, unsigned seed)
{
    std::mt19937 generator{seed};
    std::uniform_int_distribution<int> tribit{0, 7};
    std::vector<IQSample> symbols(count);

    for (auto& symbol : symbols)
    {
        const auto angle = static_cast<double>(tribit(generator)) * pi / 4.0;
        symbol = IQSample{static_cast<float>(std::cos(angle)), static_cast<float>(std::sin(angle))};
    }

    return symbols;
}

using Paths = std::vector<std::pair<int, std::complex<double>>>;

// y_k = sum_l h_l x_{k - l} rotated by a carrier ramp, plus white noise at the given RMS.
std::vector<IQSample> through_channel(const std::vector<IQSample>& x, const Paths& paths, double ramp_radians, double noise_rms, unsigned seed)
{
    std::mt19937 generator{seed};
    std::normal_distribution<double> noise{0.0, noise_rms / std::sqrt(2.0)};
    std::vector<IQSample> y(x.size());

    for (std::size_t k = 0U; k < x.size(); ++k)
    {
        std::complex<double> sum{};

        for (const auto& [lag, gain] : paths)
        {
            const auto index = static_cast<long long>(k) - lag;

            if (index >= 0LL && index < static_cast<long long>(x.size()))
            {
                const auto& symbol = x[static_cast<std::size_t>(index)];
                sum += gain * std::complex<double>{symbol.real(), symbol.imag()};
            }
        }

        sum *= std::polar(1.0, 0.3 + ramp_radians * static_cast<double>(k));
        sum += std::complex<double>{noise(generator), noise(generator)};
        y[k] = IQSample{static_cast<float>(sum.real()), static_cast<float>(sum.imag())};
    }

    return y;
}

} // namespace

TEST_CASE("A three-path channel with a 1.5 Hz ramp is recovered within 0.03 per tap", "[channel_fit]")
{
    const auto x = random_psk8(3000U, 7U);
    const Paths paths{{-1, {0.2, 0.0}}, {0, {1.0, 0.0}}, {2, std::polar(0.5, 1.0)}};
    const double ramp = 0.004; // about 1.5 Hz at 2400 Bd
    const auto y = through_channel(x, paths, ramp, 0.1, 11U);

    const auto estimated = estimate_phase_ramp(y, x);
    CHECK(std::abs(estimated.radians_per_symbol - ramp) < 2e-4);
    std::vector<IQSample> flat(y.size());
    remove_phase_ramp(y, estimated, flat);

    // Before the ramp is removed the gain-only correlation is spoiled by the rotation; after
    // it the main path dominates.
    CHECK(normalized_correlation(y, x) < 0.5);
    CHECK(normalized_correlation(flat, x) > 0.8);
    CHECK(normalized_correlation(flat, random_psk8(3000U, 99U)) < 0.08);

    const ChannelFitOptions options{-2, 6U};
    const auto fit = fit_channel(flat, x, options);
    REQUIRE(fit.solved);
    CHECK(fit.rows > 2900U);
    CHECK(fit.residual_fraction < 0.02);
    // taps[i] is lag first_lag + i: -2, -1, 0, 1, 2, 3.
    REQUIRE(fit.taps.size() == 6U);
    CHECK(std::abs(fit.taps[0]) < 0.03);
    CHECK(std::abs(fit.taps[1] - std::complex<double>{0.2, 0.0}) < 0.03);
    CHECK(std::abs(fit.taps[2] - std::complex<double>{1.0, 0.0}) < 0.03);
    CHECK(std::abs(fit.taps[3]) < 0.03);
    CHECK(std::abs(fit.taps[4] - std::polar(0.5, 1.0)) < 0.03);
    CHECK(std::abs(fit.taps[5]) < 0.03);

    // The same fit from the first half of the rows explains the second half.
    std::vector<std::uint8_t> first_half(x.size(), 0U);
    std::vector<std::uint8_t> second_half(x.size(), 0U);
    std::fill(first_half.begin(), first_half.begin() + 1500, 1U);
    std::fill(second_half.begin() + 1500, second_half.end(), 1U);
    const auto half_fit = fit_channel(flat, x, options, first_half);
    REQUIRE(half_fit.solved);
    CHECK(residual_fraction(flat, x, half_fit, second_half) < 0.03);
    // Against an unrelated sequence the same channel explains nothing.
    const auto other = random_psk8(3000U, 5U);
    CHECK(residual_fraction(flat, other, half_fit, second_half) > 0.9);

    // Too few rows for the taps: no solution, not a crash.
    std::vector<std::uint8_t> few(x.size(), 0U);
    few[100] = 1U;
    few[101] = 1U;
    CHECK(!fit_channel(flat, x, options, few).solved);
}

TEST_CASE("The frame-coherent agreement survives a hopping phase and the track follows a walking alignment", "[channel_fit]")
{
    const auto x = random_psk8(3000U, 7U);

    // A copy whose phase jumps at every frame keeps its agreement frame by frame while the
    // block-coherent figure collapses; unrelated sequences sit at the 1 / sqrt(frame) floor.
    std::vector<IQSample> hopping(x.size());
    std::mt19937 phase_generator{17U};
    std::uniform_real_distribution<double> phase{-pi, pi};
    double frame_phase = 0.0;

    for (std::size_t k = 0U; k < x.size(); ++k)
    {
        if (k % 40U == 0U)
        {
            frame_phase = phase(phase_generator);
        }

        const auto rotated = std::complex<double>{x[k].real(), x[k].imag()} * std::polar(1.0, frame_phase);
        hopping[k] = IQSample{static_cast<float>(rotated.real()), static_cast<float>(rotated.imag())};
    }

    CHECK(normalized_correlation(hopping, x) < 0.3);
    CHECK(frame_coherent_correlation(hopping, x, 40U) > 0.99);

    // The tracked agreement follows a one-symbol offset and a walk of one symbol per 20 frames,
    // guided by probes in the last 20 of every 40 symbols; the walk shows in the lags.
    std::vector<std::uint8_t> known(x.size(), 0U);

    for (std::size_t k = 0U; k < known.size(); ++k)
    {
        known[k] = (k % 40U) >= 20U ? 1U : 0U;
    }

    std::vector<IQSample> walking(x.size());

    for (std::size_t k = 0U; k < x.size(); ++k)
    {
        // Received symbol k carries expected symbol k - lag(k): lag -1 at the start, one more
        // symbol every 960 symbols (three chunks of eight frames, so a chunk holds one lag).
        const auto lag = -1 + static_cast<int>(k / 960U);
        const auto j = static_cast<long long>(k) - lag;
        walking[k] = j >= 0 && j < static_cast<long long>(x.size()) ? x[static_cast<std::size_t>(j)] : IQSample{};
    }

    const auto tracked = tracked_frame_correlation(walking, x, known, 40U, 8U, 3);
    CHECK(tracked.data > 0.95);
    CHECK(tracked.probe > 0.95);
    CHECK(tracked.lag_first == -1);
    CHECK(tracked.lag_last == 2);
    CHECK(frame_coherent_correlation(walking, x, 40U) < 0.6);
    // The same track read in two halves: the second half starts where the first left off.
    const auto chunks = track_alignment(walking, x, known, 40U, 8U, 3);
    REQUIRE(chunks.size() == 10U); // 3000 symbols / 320 per chunk, the last one partial
    const auto track_first = aggregate_tracked(std::span<const ChunkAgreement>{chunks}.first(5U));
    const auto track_second = aggregate_tracked(std::span<const ChunkAgreement>{chunks}.subspan(5U));
    CHECK(track_first.lag_first == -1);
    CHECK(track_second.lag_first >= 0);
    CHECK(track_second.lag_last == 2);
    CHECK(track_second.data > 0.95);
    // Chunks divide a block: 36 frames (600 bps) -> 12, 30 (2400) -> 15, 45 (75) -> 15.
    CHECK(chunk_frames_for(36U, 16U) == 12U);
    CHECK(chunk_frames_for(30U, 16U) == 15U);
    CHECK(chunk_frames_for(45U, 16U) == 15U);
    CHECK(chunk_frames_for(288U, 16U) == 16U);
    const auto floor = frame_coherent_correlation(random_psk8(3000U, 23U), x, 40U);
    CHECK(floor > 0.1);
    CHECK(floor < 0.25);
}

TEST_CASE("The burst reference has the mode's geometry and probe mask", "[burst_reference]")
{
    const std::vector<std::uint8_t> octets(10U, 0xA5U);
    const auto short_600 = make_burst_reference(BodyMode{DataRate::bps600, BodyInterleave::short_block}, octets);
    REQUIRE(short_600.has_value());

    {
        const auto& reference = short_600.value();
        // 80 payload + 32 EOM + 144 flush bits = 256 of a 360-bit block: one block.
        CHECK(reference.blocks == 1U);
        CHECK(reference.symbols.size() == 1440U);
        CHECK(reference.known.size() == 1440U);
        CHECK(reference.known_symbols == 36U * 20U);
        // Frame 0: 20 data symbols, then 20 probes.
        CHECK(reference.known[19] == 0U);
        CHECK(reference.known[20] == 1U);
        CHECK(reference.known[39] == 1U);
        CHECK(reference.known[40] == 0U);
        bool unit = true;

        for (const auto& symbol : reference.symbols)
        {
            unit = unit && std::abs(std::abs(symbol) - 1.0F) < 1e-5F;
        }

        CHECK(unit);
        // The probe rows a 6-tap fit reaching two symbols ahead can use: symbol k of a 20-probe
        // run needs k + 2 down to k - 3 known, so the first 3 and the last 2 of the run are out.
        const auto rows = known_rows(reference.known, ChannelFitOptions{-2, 6U});
        CHECK(std::accumulate(rows.begin(), rows.end(), 0U) == 36U * 15U);
    }

    const auto long_2400 = make_burst_reference(BodyMode{DataRate::bps2400, BodyInterleave::long_block}, std::vector<std::uint8_t>(2000U, 0x3CU));
    REQUIRE(long_2400.has_value());
    // 16000 + 176 bits over 11520-bit blocks: two blocks of 11520 symbols, 16 probes per 48.
    CHECK(long_2400.value().blocks == 2U);
    CHECK(long_2400.value().symbols.size() == 2U * 11520U);
    CHECK(long_2400.value().known_symbols == 2U * 240U * 16U);

    const auto short_75 = make_burst_reference(BodyMode{DataRate::bps75, BodyInterleave::short_block}, octets);
    REQUIRE(short_75.has_value());
    CHECK(short_75.value().known_symbols == 0U);
    CHECK(short_75.value().symbols.size() == short_75.value().blocks * 1440U);
}

TEST_CASE("A wrong decode matches the probes and fails on the data symbols", "[channel_fit]")
{
    std::vector<std::uint8_t> octets(60U);
    std::mt19937 generator{3U};

    for (auto& octet : octets)
    {
        octet = static_cast<std::uint8_t>(generator() & 0xFFU);
    }

    std::vector<std::uint8_t> wrong(60U);

    for (auto& octet : wrong)
    {
        octet = static_cast<std::uint8_t>(generator() & 0xFFU);
    }

    auto nearly = octets;
    nearly[7] ^= 0x10U;
    nearly[30] ^= 0x01U;
    const BodyMode mode{DataRate::bps600, BodyInterleave::short_block};
    const auto right_reference = make_burst_reference(mode, octets);
    const auto wrong_reference = make_burst_reference(mode, wrong);
    const auto nearly_reference = make_burst_reference(mode, nearly);
    REQUIRE(right_reference.has_value());
    REQUIRE(wrong_reference.has_value());
    REQUIRE(nearly_reference.has_value());

    const auto& right = right_reference.value();
    const auto& wrong_symbols = wrong_reference.value().symbols;
    const auto& nearly_symbols = nearly_reference.value().symbols;
    const auto received = through_channel(right.symbols, Paths{{0, {1.0, 0.0}}, {1, {0.3, 0.0}}}, 0.0, 0.3, 21U);
    std::vector<std::uint8_t> data(right.known.size());

    for (std::size_t k = 0U; k < data.size(); ++k)
    {
        data[k] = right.known[k] != 0U ? 0U : 1U;
    }

    // Block 0 is payload through and through; block 1 holds the last 120 payload bits, the
    // EOM, the flush and the padding, which every payload of this length shares.
    std::vector<std::uint8_t> block0_data(data.begin(), data.begin() + 1440);
    block0_data.resize(data.size(), 0U);
    const auto c_right = normalized_correlation(received, right.symbols, block0_data);
    CHECK(c_right > 0.8);
    // The probes agree whatever the octets; the data symbols of another message do not.
    CHECK(normalized_correlation(received, wrong_symbols, right.known) > 0.8);
    CHECK(normalized_correlation(received, wrong_symbols, block0_data) < 0.2);
    // Two flipped information bits change about 14 coded bits each (the K=7 code is
    // linear), a few symbols of 720: the measure says "right" to within that.
    CHECK(normalized_correlation(received, nearly_symbols, block0_data) > c_right - 0.08);
    const ChannelFitOptions options{-2, 6U};
    const auto probe_fit = fit_channel(received, right.symbols, options, known_rows(right.known, options));
    REQUIRE(probe_fit.solved);
    CHECK(residual_fraction(received, right.symbols, probe_fit, data) < 0.15);
    CHECK(residual_fraction(received, wrong_symbols, probe_fit, data) > 0.8);
}
