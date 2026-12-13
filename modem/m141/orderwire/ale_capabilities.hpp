// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

#include "modem/common/status.hpp"
#include "modem/common/types.hpp"

#include "modem/m141/words/ale_word.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

// =============================================================================
// ale_capabilities.hpp - the Version CMD and the Capabilities function (A.5.6.6)
// =============================================================================
// Table A-XVI makes two CMD functions mandatory besides AMD and LQA, and both belong to the 'v'
// family: "the version CMD function is used to request ALE controller version identification"
// (A.5.6.6.1) and "the capabilities function is used to obtain a compact representation of the
// features available in a remote ALE controller" (A.5.6.6.2).
//
// THE VERSION CMD (figure A-43), 'v' 's' then KVC(3) and KVF(4):
//   W1-W3   preamble, CMD (110)
//   W4-W10  C1 = 'v' (1110110)
//   W11-W17 C2 = 's' (1110011), "select a summary report"
//   W18-W20 KVC3..KVC1, the components whose version is wanted (table A-XXV)
//   W21-W24 KVF4..KVF1, the formats the requester accepts for the answer (table A-XXVI)
// The answer is "a printable ASCII message in manufacturer-specific format" in the AMD, DTM or DBM
// format the KVF bits ask for. This library answers in AMD.
//
// THE CAPABILITIES QUERY (figure A-44) is one CMD word: 'v' 'c' 'q'.
//
// THE CAPABILITIES REPORT (figure A-45) is a CMD word 'v' 'c' 'r' and five DATA words, whose
// layout "is constant, regardless of the capabilities reported" (A.5.6.6.2.3). The preambles of
// the second and fourth DATA word are REP, as for every run of continuation words:
//
//   DATA 1   SR5-1 scan rate | CS8-1 channels scanned | TT8-1 max tune time
//   DATA 2   TTA4-1 turnaround | TWA4-1 activity timeout | TWT3-1 listen | PP5-1 polling | LPL5-1 LP levels
//   DATA 3   LPT6-1 time exchange | VAP7-1 ALE protocols | ALQA8-1
//   DATA 4   OW8-1 orderwire | 13 reserved bits, zero
//   DATA 5   SCH21-1 scheduling (bit 21 reserved, bits 2-1 reserved, always 0)
//
// Fields read most-significant bit first, left to right, as the figure draws them. Tables A-XXVII
// to A-XXIX give each field's meaning and unit; the named masks below carry the bit positions.
//
// WHAT THE LIBRARY DOES NOT DECIDE. The values describe "the timing or functions currently
// programmed" in the controller, which only the application can state, so Ale2GCapabilities holds raw
// field values and the application fills it. ale_capabilities_twa_code and the mask constants are
// the helpers it needs.
//
// INTERPRETATION: table A-XXVII gives the activity timeout as log2 of the number of
// seconds, so a 30 s Twa is log2(30) = 4.9, and a 4-bit field holds an integer. This encodes the
// nearest integer (5, which stands for 32 s). A timer that is disabled has no code in the table;
// ale_capabilities_twa_code reports the largest (15) for it.
// =============================================================================

namespace modem::m141
{

// -----------------------------------------------------------------------------
// Characters and sizes
// -----------------------------------------------------------------------------
inline constexpr std::uint32_t ale_version_identifier = 0x76U;            // 'v' (1110110)
inline constexpr std::uint32_t ale_version_summary_selector = 0x73U;      // 's' (1110011)
inline constexpr std::uint32_t ale_capabilities_selector = 0x63U;         // 'c' (1100011)
inline constexpr std::uint32_t ale_capabilities_query_character = 0x71U;  // 'q' (1110001)
inline constexpr std::uint32_t ale_capabilities_report_character = 0x72U; // 'r' (1110010)
static_assert(ale_version_identifier == 'v' && ale_version_summary_selector == 's' && ale_capabilities_selector == 'c');
static_assert(ale_capabilities_query_character == 'q' && ale_capabilities_report_character == 'r');

// A capabilities report is the CMD word and five DATA words.
inline constexpr std::size_t ale_capabilities_report_data_words = 5U;
inline constexpr std::size_t ale_capabilities_report_words = 1U + ale_capabilities_report_data_words;

// -----------------------------------------------------------------------------
// The Version CMD (figure A-43, tables A-XXV and A-XXVI)
// -----------------------------------------------------------------------------
// Table A-XXV: the component whose version is requested when the bit is 1.
inline constexpr std::uint32_t ale_version_component_hardware = 0x4U; // KVC3 (MSB)
inline constexpr std::uint32_t ale_version_component_firmware = 0x2U; // KVC2
inline constexpr std::uint32_t ale_version_component_hnmp = 0x1U;     // KVC1 (LSB), network management firmware

// Table A-XXVI: the reporting format the requester accepts when the bit is 1. KVF4 is reserved and
// always 0.
inline constexpr std::uint32_t ale_version_format_dbm = 0x4U; // KVF3
inline constexpr std::uint32_t ale_version_format_dtm = 0x2U; // KVF2
inline constexpr std::uint32_t ale_version_format_amd = 0x1U; // KVF1 (LSB)

struct Ale2GVersionQuery
{
    std::uint32_t components{}; // KVC3..KVC1, ale_version_component_*
    std::uint32_t formats{};    // KVF4..KVF1, ale_version_format_*
};

[[nodiscard]] constexpr std::uint32_t ale_build_version_query_word(const Ale2GVersionQuery& query) noexcept
{
    const std::uint32_t data21 = (ale_version_identifier << 14U) | (ale_version_summary_selector << 7U) | ((query.components & 0x7U) << 4U) | (query.formats & 0x7U);
    return ale_pack_word_raw(Ale2GWordType::cmd, data21);
}

// True when `word24` is a CMD 'v' 's' word, the version request.
[[nodiscard]] constexpr bool ale_is_version_query_word(std::uint32_t word24) noexcept
{
    return (ale_word_type(word24) == Ale2GWordType::cmd) && (((word24 >> 14U) & ale_character_mask) == ale_version_identifier) &&
           (((word24 >> 7U) & ale_character_mask) == ale_version_summary_selector);
}

// The components and formats a version request carries. KVF4 is reserved and is not returned.
[[nodiscard]] constexpr Ale2GVersionQuery ale_version_query_of_word(std::uint32_t word24) noexcept
{
    return Ale2GVersionQuery{(word24 >> 4U) & 0x7U, word24 & 0x7U};
}

// -----------------------------------------------------------------------------
// The capabilities query (figure A-44)
// -----------------------------------------------------------------------------
[[nodiscard]] constexpr std::uint32_t ale_build_capabilities_query_word() noexcept
{
    return ale_pack_word(Ale2GWordType::cmd, 'v', 'c', 'q');
}

// True when `word24` is a CMD 'v' 'c' 'q' word.
[[nodiscard]] constexpr bool ale_is_capabilities_query_word(std::uint32_t word24) noexcept
{
    return word24 == ale_build_capabilities_query_word();
}

// -----------------------------------------------------------------------------
// The capabilities report (figure A-45, tables A-XXVII to A-XXIX)
// -----------------------------------------------------------------------------
// Table A-XXVIII, ALE protocols (VAP7..VAP1): set to 1 if and only if the controller does it.
inline constexpr std::uint32_t ale_vap_accepting_allcalls = 0x40U; // VAP7
inline constexpr std::uint32_t ale_vap_accepting_anycalls = 0x20U; // VAP6
inline constexpr std::uint32_t ale_vap_accepting_amd = 0x10U;      // VAP5
inline constexpr std::uint32_t ale_vap_accepting_dtm = 0x08U;      // VAP4
inline constexpr std::uint32_t ale_vap_accepting_dbm = 0x04U;      // VAP3
inline constexpr std::uint32_t ale_vap_dtm_capable = 0x02U;        // VAP2
inline constexpr std::uint32_t ale_vap_dbm_capable = 0x01U;        // VAP1

// Table A-XXVIII, LP levels (LPL5..LPL1).
inline constexpr std::uint32_t ale_lpl_other = 0x10U; // LPL5
inline constexpr std::uint32_t ale_lpl_al4 = 0x08U;
inline constexpr std::uint32_t ale_lpl_al3 = 0x04U;
inline constexpr std::uint32_t ale_lpl_al2 = 0x02U;
inline constexpr std::uint32_t ale_lpl_al1 = 0x01U;

// Table A-XXVIII, time exchange (LPT6..LPT1).
inline constexpr std::uint32_t ale_lpt_time_server = 0x20U;        // LPT6
inline constexpr std::uint32_t ale_lpt_active_acquisition = 0x10U; // LPT5
inline constexpr std::uint32_t ale_lpt_passive_acquisition = 0x08U;
inline constexpr std::uint32_t ale_lpt_time_broadcasts = 0x04U;
inline constexpr std::uint32_t ale_lpt_time_iteration = 0x02U;
inline constexpr std::uint32_t ale_lpt_precision_time = 0x01U;

// Table A-XXIX, polling (PP5..PP1).
inline constexpr std::uint32_t ale_pp_full_net_poll = 0x10U; // PP5
inline constexpr std::uint32_t ale_pp_full_group_poll = 0x08U;
inline constexpr std::uint32_t ale_pp_channel_scan_cmd = 0x04U;
inline constexpr std::uint32_t ale_pp_lqa_report = 0x02U;
inline constexpr std::uint32_t ale_pp_local_noise_report = 0x01U; // PP1

// Table A-XXIX, ALQA (ALQA8 is reserved and always 0).
inline constexpr std::uint32_t ale_alqa_sinad = 0x40U; // ALQA7
inline constexpr std::uint32_t ale_alqa_pber = 0x20U;
inline constexpr std::uint32_t ale_alqa_ai = 0x10U;
inline constexpr std::uint32_t ale_alqa_sd = 0x08U;
inline constexpr std::uint32_t ale_alqa_efi = 0x04U;
inline constexpr std::uint32_t ale_alqa_avq = 0x02U;
inline constexpr std::uint32_t ale_alqa_adc = 0x01U; // ALQA1

// Table A-XXIX, orderwire (OW8..OW1).
inline constexpr std::uint32_t ale_ow_frequency_select_cmd = 0x80U; // OW8
inline constexpr std::uint32_t ale_ow_channel_select_cmd = 0x40U;
inline constexpr std::uint32_t ale_ow_modem_negotiation = 0x20U;
inline constexpr std::uint32_t ale_ow_crypto_negotiation = 0x10U;
inline constexpr std::uint32_t ale_ow_analog_port_selection = 0x08U;
inline constexpr std::uint32_t ale_ow_data_port_selection = 0x04U;
inline constexpr std::uint32_t ale_ow_digital_squelch = 0x02U;
inline constexpr std::uint32_t ale_ow_power_control = 0x01U; // OW1

// Table A-XXIX, scheduling (SCH21..SCH1). SCH21, SCH2 and SCH1 are reserved and always 0; SCH3 is the
// only one with a standardized function, Do Not Respond (A.5.6.7).
inline constexpr std::uint32_t ale_sch_do_not_respond = 0x04U; // SCH3

inline constexpr std::uint32_t ale_scheduling_mask = 0x0FFFFCU; // SCH20-SCH3: the 21-bit field without the reserved SCH21, SCH2 and SCH1
inline constexpr std::uint32_t ale_activity_timeout_disabled_code = 15U;

// The fields of the report, as raw values in the units of table A-XXVII.
struct Ale2GCapabilities
{
    std::uint32_t scan_rate{};        // SR5-1, channels per second (1/Td)
    std::uint32_t channels_scanned{}; // CS8-1 (C)
    std::uint32_t max_tune_time{};    // TT8-1, 100 ms units (Tt)
    std::uint32_t turnaround_time{};  // TTA4-1, 100 ms units (Tta)
    std::uint32_t activity_timeout{}; // TWA4-1, log2 of seconds (Twa)
    std::uint32_t listen_time{};      // TWT3-1, seconds (Twt)
    std::uint32_t polling{};          // PP5-1, ale_pp_*
    std::uint32_t lp_levels{};        // LPL5-1, ale_lpl_*
    std::uint32_t time_exchange{};    // LPT6-1, ale_lpt_*
    std::uint32_t protocols{};        // VAP7-1, ale_vap_*
    std::uint32_t alqa{};             // ALQA8-1, ale_alqa_*
    std::uint32_t orderwire{};        // OW8-1, ale_ow_*
    std::uint32_t scheduling{};       // SCH21-1, ale_sch_*
    friend constexpr bool operator==(const Ale2GCapabilities&, const Ale2GCapabilities&) noexcept = default;
};

// The code for an activity timeout of `seconds` (table A-XXVII): log2 of the seconds, rounded to the
// nearest integer and limited to the 4-bit field. 0 means the timer is disabled and reports the
// largest code. See the encoding interpretation in the header comment.
[[nodiscard]] constexpr std::uint32_t ale_capabilities_twa_code(std::uint32_t seconds) noexcept
{
    if (seconds == 0U)
    {
        return ale_activity_timeout_disabled_code;
    }

    // The nearest integer to log2(seconds) is the count of doublings from 1 s to the nearest power of
    // two; seconds lies between 2^k and 2^(k+1), and the geometric mean is 2^(k+0.5), so round up when
    // seconds^2 >= 2^(2k+1).
    std::uint32_t code = 0U;
    std::uint64_t power = 1U;

    while ((power * 2U) <= seconds)
    {
        power *= 2U;
        ++code;
    }

    const std::uint64_t wide{seconds};

    if ((wide * wide) >= (power * power * 2U))
    {
        ++code;
    }

    return (code > ale_activity_timeout_disabled_code) ? ale_activity_timeout_disabled_code : code;
}

// Pack a capabilities report: the CMD 'v' 'c' 'r' word then the five DATA words, the second and
// fourth carrying the REP preamble. Values wider than their field are cut to it, and the reserved
// bits are written as zero.
[[nodiscard]] constexpr std::array<std::uint32_t, ale_capabilities_report_words> ale_encode_capabilities_report(const Ale2GCapabilities& capabilities) noexcept
{
    const std::uint32_t data1 = ((capabilities.scan_rate & 0x1FU) << 16U) | ((capabilities.channels_scanned & 0xFFU) << 8U) | (capabilities.max_tune_time & 0xFFU);
    const std::uint32_t data2 = ((capabilities.turnaround_time & 0xFU) << 17U) | ((capabilities.activity_timeout & 0xFU) << 13U) | ((capabilities.listen_time & 0x7U) << 10U) |
                                ((capabilities.polling & 0x1FU) << 5U) | (capabilities.lp_levels & 0x1FU);
    const std::uint32_t data3 = ((capabilities.time_exchange & 0x3FU) << 15U) | ((capabilities.protocols & 0x7FU) << 8U) | (capabilities.alqa & 0x7FU); // ALQA8 reserved
    const std::uint32_t data4 = (capabilities.orderwire & 0xFFU) << 13U;
    const std::uint32_t data5 = capabilities.scheduling & ale_scheduling_mask;

    return {ale_pack_word(Ale2GWordType::cmd, 'v', 'c', 'r'), ale_pack_word_raw(Ale2GWordType::data, data1), ale_pack_word_raw(Ale2GWordType::rep, data2),
            ale_pack_word_raw(Ale2GWordType::data, data3),    ale_pack_word_raw(Ale2GWordType::rep, data4),  ale_pack_word_raw(Ale2GWordType::data, data5)};
}

// True when `word24` is the CMD 'v' 'c' 'r' word that opens a capabilities report.
[[nodiscard]] constexpr bool ale_is_capabilities_report_word(std::uint32_t word24) noexcept
{
    return word24 == ale_pack_word(Ale2GWordType::cmd, 'v', 'c', 'r');
}

// Read the five 21-bit DATA fields of a capabilities report back into the structure. The caller has
// matched the CMD word; reserved bits are ignored.
[[nodiscard]] constexpr Ale2GCapabilities ale_decode_capabilities_fields(const std::array<std::uint32_t, ale_capabilities_report_data_words>& data21) noexcept
{
    Ale2GCapabilities capabilities{};
    capabilities.scan_rate = (data21[0] >> 16U) & 0x1FU;
    capabilities.channels_scanned = (data21[0] >> 8U) & 0xFFU;
    capabilities.max_tune_time = data21[0] & 0xFFU;
    capabilities.turnaround_time = (data21[1] >> 17U) & 0xFU;
    capabilities.activity_timeout = (data21[1] >> 13U) & 0xFU;
    capabilities.listen_time = (data21[1] >> 10U) & 0x7U;
    capabilities.polling = (data21[1] >> 5U) & 0x1FU;
    capabilities.lp_levels = data21[1] & 0x1FU;
    capabilities.time_exchange = (data21[2] >> 15U) & 0x3FU;
    capabilities.protocols = (data21[2] >> 8U) & 0x7FU;
    capabilities.alqa = data21[2] & 0x7FU;
    capabilities.orderwire = (data21[3] >> 13U) & 0xFFU;
    capabilities.scheduling = data21[4] & ale_scheduling_mask;
    return capabilities;
}

// Decode a capabilities report from its six words. Fails when the first is not the CMD 'v' 'c' 'r' word
// or a continuation is not a DATA or REP word.
[[nodiscard]] constexpr ::modem::common::Result<Ale2GCapabilities> ale_decode_capabilities_report(std::span<const std::uint32_t> words) noexcept
{
    if (words.size() != ale_capabilities_report_words)
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_decode_capabilities_report: a report is six words"};
    }

    if (!ale_is_capabilities_report_word(words[0]))
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_decode_capabilities_report: not a CMD 'v' 'c' 'r' word"};
    }

    std::array<std::uint32_t, ale_capabilities_report_data_words> data21{};

    for (std::size_t index = 0U; index < ale_capabilities_report_data_words; ++index)
    {
        const std::uint32_t word = words[index + 1U];
        const Ale2GWordType type = ale_word_type(word);

        if ((type != Ale2GWordType::data) && (type != Ale2GWordType::rep))
        {
            return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_decode_capabilities_report: a continuation must be DATA or REP"};
        }

        data21[index] = word & 0x1FFFFFU;
    }

    return ale_decode_capabilities_fields(data21);
}

} // namespace modem::m141
