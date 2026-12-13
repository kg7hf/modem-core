// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// window_arbiter_tests - the two-receiver judgement (modem/m110a/window_arbiter.hpp).
// =============================================================================
// The quality figure is pinned against the K=7 code itself: a window of soft bits
// that agrees with the transmitted code reads no mismatch, every flipped soft bit
// in the counted span reads one, and one wrong decoded bit reads the ten code bits
// the two generators (171 and 133 octal, five taps each) spread it over. The lane
// choice is pinned case by case: availability, the end of the message, and the
// hysteresis that keeps two near-equal lanes from alternating.
// =============================================================================

#include "modem/m110a/window_arbiter.hpp"

#include "modem/common/fec/convolutional_k7.hpp"

#include <catch2/catch_test_macros.hpp>

#include <cstddef>
#include <cstdint>
#include <vector>

using modem::m110a::choose_window_lane;
using modem::m110a::coded_mismatch;
using modem::m110a::lane_switch_ratio;
using modem::m110a::LaneWindow;
using modem::m110a::ReceiveLane;
using modem::m110a::WindowQuality;

namespace
{

constexpr std::size_t window_bits = 400U;

// A fixed pseudo-random information sequence (a 16-bit Galois LFSR).
std::vector<std::uint8_t> information_bits(std::size_t count)
{
    std::vector<std::uint8_t> bits(count);
    std::uint16_t state = 0xACE1U;

    for (auto& bit : bits)
    {
        const auto out = static_cast<std::uint16_t>(state & 1U);
        state = static_cast<std::uint16_t>(state >> 1U);

        if (out != 0U)
        {
            state = static_cast<std::uint16_t>(state ^ 0xB400U);
        }

        bit = static_cast<std::uint8_t>(out);
    }

    return bits;
}

// The soft bits a perfect channel would give: +1 for a code 0, -1 for a 1.
std::vector<float> clean_soft_bits(const std::vector<std::uint8_t>& bits)
{
    std::vector<float> soft;
    soft.reserve(2U * bits.size());
    ::modem::common::ConvolutionalEncoderK7 encoder{};

    for (const auto bit : bits)
    {
        const auto pair = encoder.push(bit);
        soft.push_back(pair.t1 == 0U ? 1.0F : -1.0F);
        soft.push_back(pair.t2 == 0U ? 1.0F : -1.0F);
    }

    return soft;
}

WindowQuality quality(std::size_t mismatches, std::size_t compared)
{
    return WindowQuality{mismatches, compared};
}

} // namespace

TEST_CASE("A window whose soft bits agree with the code reads no mismatch", "[arbiter]")
{
    const auto bits = information_bits(window_bits);
    const auto soft = clean_soft_bits(bits);
    const auto figure = coded_mismatch(bits, soft, 40U, 360U);
    CHECK(figure.compared == 2U * (360U - 40U));
    CHECK(figure.mismatches == 0U);
    CHECK(figure.fraction() == 0.0F);
}

TEST_CASE("Every flipped soft bit in the counted span reads one mismatch and those before it none", "[arbiter]")
{
    const auto bits = information_bits(window_bits);
    auto soft = clean_soft_bits(bits);
    soft[2U * 100U] = -soft[2U * 100U];
    soft[(2U * 200U) + 1U] = -soft[(2U * 200U) + 1U];
    soft[2U * 300U] = -soft[2U * 300U];
    soft[2U * 10U] = -soft[2U * 10U]; // before first_bit: warms the register, not counted
    const auto figure = coded_mismatch(bits, soft, 40U, 360U);
    CHECK(figure.mismatches == 3U);
    CHECK(figure.compared == 2U * (360U - 40U));
}

TEST_CASE("One wrong decoded bit reads the ten code bits the generators spread it over", "[arbiter]")
{
    const auto bits = information_bits(window_bits);
    const auto soft = clean_soft_bits(bits);
    auto decoded = bits;
    decoded[200U] = static_cast<std::uint8_t>(decoded[200U] ^ 1U);
    const auto figure = coded_mismatch(decoded, soft, 40U, 360U);
    CHECK(figure.mismatches == 10U);
}

TEST_CASE("Soft bits of exactly zero carry no decision and are not compared", "[arbiter]")
{
    const auto bits = information_bits(window_bits);
    auto soft = clean_soft_bits(bits);
    soft[2U * 100U] = 0.0F;
    soft[(2U * 100U) + 1U] = 0.0F;
    const auto figure = coded_mismatch(bits, soft, 40U, 360U);
    CHECK(figure.compared == (2U * (360U - 40U)) - 2U);
    CHECK(figure.mismatches == 0U);
}

TEST_CASE("The count stops at the shorter of the two spans", "[arbiter]")
{
    const auto bits = information_bits(window_bits);
    const auto soft = clean_soft_bits(bits);
    const std::vector<float> short_soft(soft.begin(), soft.begin() + (2 * 300));
    CHECK(coded_mismatch(bits, short_soft, 40U, 360U).compared == 2U * (300U - 40U));
    CHECK(coded_mismatch(bits, soft, 40U, 1000U).compared == 2U * (window_bits - 40U));
    CHECK(!coded_mismatch(bits, soft, 360U, 40U).valid());
}

TEST_CASE("A lane with no decode of the window loses it", "[arbiter]")
{
    const LaneWindow decoded{true, quality(30U, 1000U), false};
    const LaneWindow missing{};
    CHECK(choose_window_lane(ReceiveLane::primary, missing, decoded) == ReceiveLane::shadow);
    CHECK(choose_window_lane(ReceiveLane::shadow, decoded, missing) == ReceiveLane::primary);
    CHECK(choose_window_lane(ReceiveLane::shadow, missing, missing) == ReceiveLane::shadow);
}

TEST_CASE("The lane that read the end of the message takes its window", "[arbiter]")
{
    const LaneWindow with_eom{true, quality(90U, 1000U), true};
    const LaneWindow without_eom{true, quality(10U, 1000U), false};
    CHECK(choose_window_lane(ReceiveLane::primary, without_eom, with_eom) == ReceiveLane::shadow);
    CHECK(choose_window_lane(ReceiveLane::shadow, with_eom, without_eom) == ReceiveLane::primary);
}

TEST_CASE("The incumbent keeps a window unless the other lane beats it by the switch ratio", "[arbiter]")
{
    REQUIRE(lane_switch_ratio == 0.8F);
    const LaneWindow at_ten{true, quality(100U, 1000U), false};
    const LaneWindow at_nine{true, quality(90U, 1000U), false};
    const LaneWindow at_seven{true, quality(70U, 1000U), false};
    CHECK(choose_window_lane(ReceiveLane::primary, at_ten, at_nine) == ReceiveLane::primary);
    CHECK(choose_window_lane(ReceiveLane::primary, at_ten, at_seven) == ReceiveLane::shadow);
    CHECK(choose_window_lane(ReceiveLane::shadow, at_nine, at_ten) == ReceiveLane::shadow);
    CHECK(choose_window_lane(ReceiveLane::shadow, at_seven, at_ten) == ReceiveLane::primary);
}

TEST_CASE("A lane with no comparable bits neither takes nor holds a window against one that has them", "[arbiter]")
{
    const LaneWindow empty{true, quality(0U, 0U), false};
    const LaneWindow measured{true, quality(50U, 1000U), false};
    CHECK(choose_window_lane(ReceiveLane::primary, measured, empty) == ReceiveLane::primary);
    CHECK(choose_window_lane(ReceiveLane::primary, empty, measured) == ReceiveLane::shadow);
    const LaneWindow perfect{true, quality(0U, 1000U), false};
    CHECK(choose_window_lane(ReceiveLane::primary, perfect, perfect) == ReceiveLane::primary);
}
