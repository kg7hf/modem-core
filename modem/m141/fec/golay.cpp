// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#include "modem/m141/fec/golay.hpp"

// =============================================================================
// golay.cpp - the extended Golay(24,12) syndrome decoder
// =============================================================================
// Decoding is by a syndrome -> minimum-weight-error table. Because d_min = 8, every
// error pattern of weight 0..3 has a distinct 12-bit syndrome, so the table is an
// exact bounded-distance decoder: it corrects up to 3 errors and flags 4+ as
// detected-uncorrectable (the extended parity bit is what lets weight-4 patterns be
// distinguished from weight-<=3 ones). The table is built ONCE at compile time from
// golay_encode(), so it is correct by construction against the encoder, needs no
// runtime initialization, and lives in read-only storage (embedded-safe).
//
// syndrome(received) = received_check XOR encode_check(received_data). By linearity
// this equals the syndrome of the error alone, so enumerating every weight-<=3 error
// and recording its syndrome gives the full correction map.
// =============================================================================

namespace modem::m141
{
namespace
{

inline constexpr std::size_t syndrome_count = 4096U;        // 12-bit check width
inline constexpr std::uint8_t uncorrectable_weight = 0xFFU; // sentinel: no weight<=3 error

struct SyndromeEntry
{
    std::uint32_t error{}; // 24-bit error pattern to XOR out
    std::uint8_t weight{}; // its Hamming weight (== corrected error count)
};

// Syndrome of a 24-bit pattern: recompute the check from its data bits and XOR the
// carried check bits. Zero for a valid codeword.
[[nodiscard]] constexpr std::uint32_t syndrome_of(std::uint32_t codeword24) noexcept
{
    const std::uint32_t data = (codeword24 >> 12U) & golay_data_mask;
    const std::uint32_t recomputed_check = golay_encode(data) & 0x0FFFU;
    return (codeword24 & 0x0FFFU) ^ recomputed_check;
}

// The correction table: for each syndrome, the lowest-weight error (<= 3) that
// produces it, or the sentinel when none does (weight >= 4, detected-uncorrectable).
[[nodiscard]] constexpr std::array<SyndromeEntry, syndrome_count> build_syndrome_table() noexcept
{
    std::array<SyndromeEntry, syndrome_count> table{};

    for (auto& entry : table)
    {
        entry = SyndromeEntry{0U, uncorrectable_weight};
    }

    const auto record = [&table](std::uint32_t error, std::uint8_t weight) noexcept
    {
        const std::uint32_t syndrome = syndrome_of(error);

        if (weight < table[syndrome].weight)
        {
            table[syndrome] = SyndromeEntry{error, weight};
        }
    };
    record(0U, 0U); // no error -> syndrome 0

    for (std::uint32_t i = 0U; i < 24U; ++i)
    {
        const std::uint32_t e1 = (1U << i);
        record(e1, 1U);

        for (std::uint32_t j = i + 1U; j < 24U; ++j)
        {
            const std::uint32_t e2 = e1 | (1U << j);
            record(e2, 2U);

            for (std::uint32_t k = j + 1U; k < 24U; ++k)
            {
                record(e2 | (1U << k), 3U);
            }
        }
    }

    return table;
}

inline constexpr std::array<SyndromeEntry, syndrome_count> syndrome_table = build_syndrome_table();

} // namespace

GolayDecode golay_decode(std::uint32_t codeword24) noexcept
{
    codeword24 &= golay_codeword_mask;
    const std::uint32_t syndrome = syndrome_of(codeword24);
    const SyndromeEntry entry = syndrome_table[syndrome];

    if (entry.weight <= golay_max_correctable)
    {
        const std::uint32_t corrected = codeword24 ^ entry.error;
        return GolayDecode{(corrected >> 12U) & golay_data_mask, entry.weight, true};
    }

    // >= 4 errors: report the raw data and a saturated count; not correctable.
    return GolayDecode{(codeword24 >> 12U) & golay_data_mask, golay_max_correctable + 1U, false};
}

} // namespace modem::m141
