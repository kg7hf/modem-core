// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

#include "modem/common/bits.hpp"
#include "modem/common/convert.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <utility>

// =============================================================================
// aqc_de.hpp - the AQC-ALE 4-bit Data Exchange field codec (A.5.8.1.5, tables A-XXXVIII..A-XLII)
// =============================================================================
// Every AQC word carries a 4-bit Data Exchange (DE) nibble whose meaning is set by the word's
// position in the frame (A.5.8.1.5, table A-XXXVIII): DE(1) no-data, DE(2) TO-countdown, DE(3)
// inlink resource, DE(4) local-noise index, DE(5) BER estimate, DE(6) LQA index, DE(7) sound
// countdown, DE(8)/DE(9) the inlink transaction control. This header is the pure, constexpr,
// allocation-free codec for those nibbles - the vocabulary the frame/link layers consume. Each
// value is checked cell-by-cell to the standard's tables (verified against the rendered pages).
// =============================================================================

namespace modem::m141
{

inline constexpr std::uint8_t aqc_de_field_mask = 0x0FU;

// DE(1): "No Data Available" - all four bits set (table A-XXXVIII, A.5.8.1.5.1).
inline constexpr std::uint8_t aqc_de1_no_data = 0x0FU;

// The DE(2)/DE(7) countdown of address words still to come (A.5.8.1.5.2/.7): the true count,
// saturating at 15 and held there until it can decrement.
[[nodiscard]] constexpr std::uint32_t aqc_de_countdown(std::size_t words_left) noexcept
{
    return ::modem::common::bits<4U>(std::min<std::size_t>(words_left, 15U)); // saturated first: the mask never truncates
}

// -----------------------------------------------------------------------------
// DE(3): inlink resource list (table A-XXXIX). Values not listed are reserved.
// -----------------------------------------------------------------------------
enum class Ale2GAqcResource : std::uint8_t
{
    clear_voice = 0U,
    digital_voice = 1U,
    hfd_voice = 2U,
    secure_digital_voice = 4U,
    secure_hfd_voice = 5U,
    ale_messaging = 8U,
    psk_messaging = 9U,
    tone39_messaging = 10U,
    hf_email = 11U,
    ky100_data_security = 12U,
    undeclared = 15U // "undeclared traffic, usually a mixture" - always acceptable
};

[[nodiscard]] constexpr std::uint32_t aqc_de3_resource(Ale2GAqcResource resource) noexcept
{
    return std::to_underlying(resource) & aqc_de_field_mask;
}

// The nibble mapped back to a known resource, or `undeclared` for a reserved value.
[[nodiscard]] constexpr Ale2GAqcResource aqc_de3_to_resource(std::uint32_t nibble) noexcept
{
    switch (nibble & aqc_de_field_mask)
    {
    case 0U:
        return Ale2GAqcResource::clear_voice;
    case 1U:
        return Ale2GAqcResource::digital_voice;
    case 2U:
        return Ale2GAqcResource::hfd_voice;
    case 4U:
        return Ale2GAqcResource::secure_digital_voice;
    case 5U:
        return Ale2GAqcResource::secure_hfd_voice;
    case 8U:
        return Ale2GAqcResource::ale_messaging;
    case 9U:
        return Ale2GAqcResource::psk_messaging;
    case 10U:
        return Ale2GAqcResource::tone39_messaging;
    case 11U:
        return Ale2GAqcResource::hf_email;
    case 12U:
        return Ale2GAqcResource::ky100_data_security;
    default:
        return Ale2GAqcResource::undeclared; // 3,6,7,13,14 reserved; 15 undeclared
    }
}

// -----------------------------------------------------------------------------
// DE(4): local-noise index (table A-XL). A 16-value grid of the max-from-mean delta band against
// the mean-noise band, both in dB relative to 0.1 uV 3 kHz noise (A.5.8.1.5.4). 15 = no data.
// -----------------------------------------------------------------------------
inline constexpr std::uint8_t aqc_de4_no_data = 15U;

[[nodiscard]] constexpr std::uint32_t aqc_de4_local_noise(int mean_db, int delta_max_db) noexcept
{
    // The delta sub-band index within a mean band: 0-6 dB -> 0, 6-12 dB -> 1, >=12 dB -> 2.
    const std::uint32_t delta = (delta_max_db < 6) ? 0U : ((delta_max_db < 12) ? 1U : 2U);

    if (mean_db <= 6)
    {
        return delta; // 0..2
    }
    if (mean_db <= 15)
    {
        return 3U + delta; // 3..5
    }
    if (mean_db <= 40)
    {
        return 6U + delta; // 6..8
    }
    if (mean_db <= 60)
    {
        return 9U + delta; // 9..11
    }
    if (mean_db <= 80)
    {
        return 12U;
    }
    if (mean_db <= 100)
    {
        return 13U;
    }

    return 14U; // mean > 100 dB
}

// -----------------------------------------------------------------------------
// DE(5): BER estimate (tables A-XXXVIII/A-XLI). Bit 3 = 0 (spare); bits 2-0 = the BER range for the
// average number of non-unanimous 2/3 votes (A.5.4.1.1). The nibble IS the range (bit 3 already 0).
// -----------------------------------------------------------------------------
[[nodiscard]] constexpr std::uint32_t aqc_de5_ber_range(std::uint32_t average_nonunanimous_votes) noexcept
{
    if (average_nonunanimous_votes == 0U)
    {
        return 0U;
    }
    if (average_nonunanimous_votes == 1U)
    {
        return 1U;
    }
    if (average_nonunanimous_votes <= 3U)
    {
        return 2U;
    }
    if (average_nonunanimous_votes <= 8U)
    {
        return 3U;
    }
    if (average_nonunanimous_votes <= 13U)
    {
        return 4U;
    }
    if (average_nonunanimous_votes <= 19U)
    {
        return 5U;
    }
    if (average_nonunanimous_votes <= 25U)
    {
        return 6U;
    }

    return 7U; // > 25
}

// The full DE(5) nibble (bit 3 = 0).
[[nodiscard]] constexpr std::uint32_t aqc_de5(std::uint32_t average_nonunanimous_votes) noexcept
{
    return aqc_de5_ber_range(average_nonunanimous_votes) & 0x07U;
}

// The BER range (0..7) carried by a DE(5) nibble.
[[nodiscard]] constexpr std::uint32_t aqc_de5_range_of(std::uint32_t nibble) noexcept
{
    return nibble & 0x07U;
}

// -----------------------------------------------------------------------------
// DE(6): LQA measurement index (table A-XLII). The measured mean SNR mapped to 0..14 in 3 dB steps
// from a floor of -6 dB; 15 = no measurement (and DE(5) is then ignored).
// -----------------------------------------------------------------------------
inline constexpr std::uint8_t aqc_de6_no_measurement = 15U;

[[nodiscard]] constexpr std::uint8_t aqc_de6_lqa_from_snr(int snr_db) noexcept
{
    if (snr_db <= -6)
    {
        return 0U;
    }
    if (snr_db > 33)
    {
        return 14U;
    }

    // Bands are 3 dB wide from -6: (-6+3(v-1), -6+3v] -> value v, i.e. v = ceil((snr+6)/3).
    return ::modem::common::narrow<std::uint8_t>((snr_db + 8) / 3); // 0..13 inside the guards above
}

// The lower SNR bound (exclusive, in dB) of a DE(6) value's band; value 0 has no lower bound and
// value 15 is "no measurement".
[[nodiscard]] constexpr int aqc_de6_floor_snr(std::uint8_t value) noexcept
{
    if (value == 0U)
    {
        return -6; // SNR <= -6
    }
    if (value >= 14U)
    {
        return 33; // 14: SNR > 33; 15: no measurement
    }

    return -6 + (3 * (value - 1));
}

// -----------------------------------------------------------------------------
// DE(8) / DE(9): the inlink transaction control (table A-XXXVIII). DE(8): bit 3 = "Ack This",
// bits 2-1 = number of command preambles (0..3), bit 0 = the MSB of the 4-bit transaction code.
// DE(9): bit 3 = "I'm Inlink", bits 2-0 = the low 3 bits of the transaction code.
// -----------------------------------------------------------------------------
struct Ale2GAqcInlinkControl
{
    bool ack_this{};
    std::uint32_t command_sections{}; // 0..3
    bool im_inlink{};
    std::uint32_t transaction_code{}; // 0..15
};

[[nodiscard]] constexpr std::uint32_t aqc_de8(bool ack_this, std::uint32_t command_sections, std::uint32_t transaction_code) noexcept
{
    return (ack_this ? 0x8U : 0U) | ((command_sections & 0x3U) << 1U) | ((transaction_code >> 3U) & 0x1U);
}

[[nodiscard]] constexpr std::uint32_t aqc_de9(bool im_inlink, std::uint32_t transaction_code) noexcept
{
    return (im_inlink ? 0x8U : 0U) | (transaction_code & 0x7U);
}

// Recover the inlink control from a DE(8)/DE(9) nibble pair.
[[nodiscard]] constexpr Ale2GAqcInlinkControl aqc_inlink_control(std::uint32_t de8, std::uint32_t de9) noexcept
{
    Ale2GAqcInlinkControl control{};
    control.ack_this = (de8 & 0x8U) != 0U;
    control.command_sections = (de8 >> 1U) & 0x3U;
    control.im_inlink = (de9 & 0x8U) != 0U;
    control.transaction_code = ((de8 & 0x1U) << 3U) | (de9 & 0x7U);
    return control;
}

// Table checks (verified against the rendered A-XXXVIII..A-XLII pages).
static_assert(aqc_de1_no_data == 0x0FU, "DE(1) is all ones");
static_assert(aqc_de3_resource(Ale2GAqcResource::clear_voice) == 0U, "A-XXXIX: clear voice = 0");
static_assert(aqc_de3_resource(Ale2GAqcResource::ky100_data_security) == 12U, "A-XXXIX: KY-100 = 12");
static_assert(aqc_de3_resource(Ale2GAqcResource::undeclared) == 15U, "A-XXXIX: undeclared = 15");
static_assert(aqc_de5(0U) == 0U && aqc_de5(1U) == 1U && aqc_de5(3U) == 2U, "A-XLI: 0/1/2-3 -> 0/1/2");
static_assert(aqc_de5(8U) == 3U && aqc_de5(13U) == 4U && aqc_de5(19U) == 5U, "A-XLI: 4-8/9-13/14-19 -> 3/4/5");
static_assert(aqc_de5(25U) == 6U && aqc_de5(26U) == 7U, "A-XLI: 20-25 -> 6, >25 -> 7");
static_assert(aqc_de6_lqa_from_snr(-6) == 0U && aqc_de6_lqa_from_snr(-3) == 1U, "A-XLII: <=-6 -> 0, -3 -> 1");
static_assert(aqc_de6_lqa_from_snr(0) == 2U && aqc_de6_lqa_from_snr(13) == 7U, "A-XLII: 0 -> 2, 13 -> 7");
static_assert(aqc_de6_lqa_from_snr(33) == 13U && aqc_de6_lqa_from_snr(34) == 14U, "A-XLII: 33 -> 13, >33 -> 14");
static_assert(aqc_de4_local_noise(6, 0) == 0U && aqc_de4_local_noise(10, 7) == 4U, "A-XL: (mean<=6,d<6)=0, (6-15,6-12)=4");
static_assert(aqc_de4_local_noise(70, 0) == 12U && aqc_de4_local_noise(200, 0) == 14U, "A-XL: 60-80 -> 12, >100 -> 14");
static_assert(aqc_inlink_control(aqc_de8(true, 2U, 13U), aqc_de9(true, 13U)).transaction_code == 13U, "DE(8)/DE(9) carry the 4-bit transaction code");

} // namespace modem::m141
