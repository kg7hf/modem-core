// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)
#include "modem/common/sequence_detector.hpp"
#include <array>
#include <catch2/catch_test_macros.hpp>
#include <span>

using namespace modem::common;
namespace
{
constexpr std::array<IQSample, 8> points{IQSample{1.0F, 0.0F},  IQSample{0.70710677F, 0.70710677F},   IQSample{0.0F, 1.0F},  IQSample{-0.70710677F, 0.70710677F},
                                         IQSample{-1.0F, 0.0F}, IQSample{-0.70710677F, -0.70710677F}, IQSample{0.0F, -1.0F}, IQSample{0.70710677F, -0.70710677F}};
}

TEST_CASE("Fixed-channel detector uses complete valid newest-first history")
{
    const std::array<IQSample, 1> matched{IQSample{0.25F, 0.0F}};
    const std::array<IQSample, 3> taps{IQSample{2.0F, 0.0F}, IQSample{0.5F, 0.0F}, IQSample{0.125F, 0.0F}};
    const std::array<std::uint8_t, 1> known{sequence_detector_no_symbol};
    const std::array<std::uint8_t, 2> history{0U, 4U};
    const std::array<std::uint8_t, 2> invalid{0U, sequence_detector_no_symbol};
    const std::array<std::uint8_t, 2> outside{0U, 8U};
    const SequenceDetectorGeometry geometry{.block_symbols = 1U, .channel_memory = 2U, .state_symbols = 2U, .constellation_size = 8U};
    const auto check = [&](std::span<const std::uint8_t> previous, std::uint8_t expected)
    {
        std::array<float, 128> metric{};
        std::array<std::uint8_t, 256> survivors{};
        std::array<std::uint8_t, 64> traceback{};
        std::array<std::uint8_t, 1> output{99U};
        FixedCirChannel channel{};
        channel.matched_filter_outputs = matched;
        channel.autocorrelation_taps = taps;
        channel.constellation = points;
        channel.known_index = known;
        channel.initial_history = previous;
        SequenceDetectorScratch scratch{};
        scratch.path_metric = metric;
        scratch.survivors = survivors;
        scratch.traceback = traceback;
        REQUIRE(detect_sequence(channel, geometry, scratch, output).is_ok());
        REQUIRE(output[0] == expected);
    };
    // With no prehistory the positive matched value favors +1. Valid history
    // subtracts .5*(+1) + .125*(-1), making the residual negative and favoring -1.
    // A short or invalid history must fall back completely, not partially seed.
    check({}, 0U);
    check(history, 4U);
    check(std::span<const std::uint8_t>{history}.first(1U), 0U);
    check(invalid, 0U);
    check(outside, 0U);
}

TEST_CASE("Fixed-channel detector keeps the first winner across tied traceback")
{
    std::array<float, 16> metric{};
    std::array<std::uint8_t, 16> survivors{};
    std::array<std::uint8_t, 24> traceback{};
    std::array<std::uint8_t, 3> output{99U, 99U, 99U};
    const std::array<IQSample, 3> matched{};
    const std::array<IQSample, 2> taps{};
    const std::array<std::uint8_t, 3> unknown{sequence_detector_no_symbol, sequence_detector_no_symbol, sequence_detector_no_symbol};
    const SequenceDetectorGeometry geometry{.block_symbols = 3U, .channel_memory = 1U, .state_symbols = 1U, .constellation_size = 8U};
    FixedCirChannel channel{};
    channel.matched_filter_outputs = matched;
    channel.autocorrelation_taps = taps;
    channel.constellation = points;
    channel.known_index = unknown;
    SequenceDetectorScratch scratch{};
    scratch.path_metric = metric;
    scratch.survivors = survivors;
    scratch.traceback = traceback;
    REQUIRE(detect_sequence(channel, geometry, scratch, output).is_ok());
    REQUIRE(output == std::array<std::uint8_t, 3>{0U, 0U, 0U});
}
