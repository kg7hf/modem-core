// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

#include "modem/m141/words/ale_word.hpp"

#include <cstddef>
#include <cstdint>

// =============================================================================
// ale_lqa.hpp - the CMD LQA word (A.5.4.2, table A-XIV)
// =============================================================================
// "This MANDATORY function is designed to support the exchange of current LQA information
// among ALE stations" (A.5.4.2). A station asks for a report by setting KA1 to 1, and
// "the receiving station shall respond with an LQA report in the handshake".
//
// A request can legitimately contain no local measurement. For example, word
// 0xD87FFF sets KA1 and all no-measurement fields: it requests the peer's report
// without claiming a BER, SINAD or multipath measurement at the caller.
//
// THE WORD, bit for bit (W1 is the most significant of the 24):
//
//   W1-W3    preamble, CMD (110)
//   W4-W10   C1 = 'a' (1100001), "which shall identify the LQA function analysis"
//   W11      KA1 - 1 means the receiver SHALL respond with a report in the handshake
//   W12-W14  MP3-MP1, multipath in ms rounded to the nearest integer; >6 ms reports 6
//            (110), and NOT MEASURED reports 7 (111) (A.5.4.2.3, optional)
//   W15-W19  SN5-SN1, SINAD 0 to 30 dB in 1 dB steps; 00000 is "0 dB or less" and 11111
//            is NO MEASUREMENT (A.5.4.2.2)
//   W20-W24  BE5-BE1, BER, "refer to table A-XIII for the assigned values" (A.5.4.2.1)
//
// Measurement definition. A.5.4.1.1 defines the BER estimate as the count
// of non-unanimous (2/3) votes out of 48 in the majority-vote decoder, range 0 to 48,
// averaged linearly over every word of a frame after word sync - and a word with an
// uncorrectable Golay half contributes the maximum 48 rather than its vote count. That is
// exactly what the receive path accumulates for the scan engine's LQA.
//
// Table A-XIII, "Approximate BER values" (printed page 105):
//
//   average 2/3 votes counted | BE5..BE1 | approximate BER
//   0                         | 00000    | 0.0
//   1                         | 00001    | 0.006993
//   3                         | 00011    | 0.02129
//   29                        | 11101    | 0.2795
//   30 (or more)              | 11110    | 0.3 (or more)
//   - -                       | 11111    | no value available
//
// So the code IS the integer vote average for 0..29, saturates at 30, and 11111 means no
// value available - the last is SPECIFIED, not inferred from the SINAD and MP sentinels.
// Confirms the direction too: on the RF field LOWER IS BETTER, 0 votes being BER 0.0.
//
// What the table does NOT say is how to round a fractional average, so that choice stays
// with the caller: ale_lqa_ber_code_for_votes takes an integer.
// =============================================================================

namespace modem::m141
{

// CMD LQA first character 'a' (A.5.4.2), as the 7-bit code the word carries.
inline constexpr std::uint32_t ale_lqa_identifier = 0x61U;
static_assert(ale_lqa_identifier == 'a', "the LQA identifier is the character 'a'");

// SINAD is 0..30 dB in 1 dB steps; 11111 is no measurement (A.5.4.2.2).
inline constexpr std::uint32_t ale_lqa_sinad_max_db = 30U;
inline constexpr std::uint32_t ale_lqa_sinad_no_measurement = 31U;

// MP is milliseconds rounded; >6 ms reports 6 and not-measured reports 7 (A.5.4.2.3).
inline constexpr std::uint32_t ale_lqa_mp_max_ms = 6U;
inline constexpr std::uint32_t ale_lqa_mp_not_measured = 7U;

// Table A-XIII's last row: "no value available".
inline constexpr std::uint32_t ale_lqa_ber_no_measurement = 31U;

// Table A-XIII's "30 (or more)" row: the largest code that still reports a measurement.
inline constexpr std::uint32_t ale_lqa_ber_saturated = 30U;

// The coarse BER measure of A.5.4.1.1: non-unanimous votes out of 48, so 0..48.
inline constexpr std::size_t ale_lqa_vote_maximum = 48U;

// Table A-XIII: the integer average of non-unanimous votes becomes the identical code up
// to 29, and 30 or more saturates at 30. A caller with no measurement sends
// ale_lqa_ber_no_measurement instead of calling this.
[[nodiscard]] constexpr std::uint32_t ale_lqa_ber_code_for_votes(std::size_t average_votes) noexcept
{
    return (average_votes >= ale_lqa_ber_saturated) ? ale_lqa_ber_saturated : static_cast<std::uint32_t>(average_votes);
}

struct Ale2GLqaReport
{
    // KA1. True in a request ("send me a report"); a station that cannot itself use LQA
    // information must send false when answering one (A.5.4.1).
    bool report_requested{};
    // BE5-BE1, a table A-XIII code and not a vote count. Defaults to no measurement.
    std::uint32_t ber{ale_lqa_ber_no_measurement};
    // SN5-SN1, dB, or ale_lqa_sinad_no_measurement.
    std::uint32_t sinad{ale_lqa_sinad_no_measurement};
    // MP3-MP1, ms, or ale_lqa_mp_not_measured.
    std::uint32_t multipath{ale_lqa_mp_not_measured};
};

// Build the CMD LQA word (table A-XIV). Fields are masked to their width rather than
// rejected: every five-bit and three-bit value has a defined meaning, and the
// no-measurement codes are the saturating ones, so a caller that over-reports saturates
// into "no measurement" instead of corrupting a neighbouring field.
[[nodiscard]] constexpr std::uint32_t ale_build_lqa_word(const Ale2GLqaReport& report) noexcept
{
    const std::uint32_t ka1 = report.report_requested ? 1U : 0U;
    const std::uint32_t mp = (report.multipath > ale_lqa_mp_not_measured) ? ale_lqa_mp_not_measured : report.multipath;
    const std::uint32_t sinad = (report.sinad > ale_lqa_sinad_no_measurement) ? ale_lqa_sinad_no_measurement : report.sinad;
    const std::uint32_t ber = (report.ber > ale_lqa_ber_no_measurement) ? ale_lqa_ber_no_measurement : report.ber;
    const std::uint32_t data21 = (ale_lqa_identifier << 14U) | (ka1 << 13U) | ((mp & 0x7U) << 10U) | ((sinad & 0x1FU) << 5U) | (ber & 0x1FU);
    return ale_pack_word_raw(Ale2GWordType::cmd, data21);
}

// True when `word24` is a CMD LQA word: CMD preamble and first character 'a'.
[[nodiscard]] constexpr bool ale_is_lqa_word(std::uint32_t word24) noexcept
{
    return (ale_word_type(word24) == Ale2GWordType::cmd) && (((word24 >> 14U) & ale_character_mask) == ale_lqa_identifier);
}

// The report a CMD LQA word carries. Only meaningful when ale_is_lqa_word is true.
[[nodiscard]] constexpr Ale2GLqaReport ale_lqa_word_report(std::uint32_t word24) noexcept
{
    return Ale2GLqaReport{((word24 >> 13U) & 0x1U) != 0U, word24 & 0x1FU, (word24 >> 5U) & 0x1FU, (word24 >> 10U) & 0x7U};
}

// True when the field holds a measurement rather than its no-measurement code, so a caller
// does not have to remember which sentinel belongs to which field.
[[nodiscard]] constexpr bool ale_lqa_has_ber(const Ale2GLqaReport& report) noexcept
{
    return report.ber != ale_lqa_ber_no_measurement;
}

[[nodiscard]] constexpr bool ale_lqa_has_sinad(const Ale2GLqaReport& report) noexcept
{
    return report.sinad != ale_lqa_sinad_no_measurement;
}

[[nodiscard]] constexpr bool ale_lqa_has_multipath(const Ale2GLqaReport& report) noexcept
{
    return report.multipath != ale_lqa_mp_not_measured;
}

} // namespace modem::m141
