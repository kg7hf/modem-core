// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#include "modem/m141/fec/golay_soft.hpp"

#include "modem/common/bits.hpp"
#include "modem/m141/fec/golay.hpp"

#include <array>
#include <bit>
#include <limits>

// =============================================================================
// golay_soft.cpp - the 4096-codeword ML search
// =============================================================================
// For a codeword c and LLR vector L, the log-likelihood of c is
//
//     metric(c) = sum_i L[i] * (1 - 2*c_i)
//               = sum_i L[i]  -  2 * sum_{i : c_i = 1} L[i]
//
// The first term is common to every codeword, so only the sum of LLRs at the SET bits
// varies. That halves the work and keeps the inner loop to one conditional add.
//
// The codeword table is generated at compile time from the (independently verified)
// hard encoder, so the soft and hard decoders can never disagree about what the code
// is - a whole class of bug removed by construction.
// =============================================================================

namespace modem::m141
{
namespace
{

[[nodiscard]] constexpr std::array<std::uint32_t, golay_codeword_count> build_codeword_table() noexcept
{
    std::array<std::uint32_t, golay_codeword_count> table{};

    for (std::uint32_t data = 0U; data < golay_codeword_count; ++data)
    {
        table[data] = golay_encode(data);
    }

    return table;
}

inline constexpr std::array<std::uint32_t, golay_codeword_count> codewords = build_codeword_table();

} // namespace

GolaySoftDecode ale_golay_soft_decode(std::span<const float, golay_soft_bit_count> llr) noexcept
{
    // Hard decision from the LLR signs, for the distance diagnostic. Positive = 0.
    std::uint32_t hard = 0U;

    for (std::size_t index = 0U; index < golay_soft_bit_count; ++index)
    {
        hard <<= 1U;

        if (llr[index] < 0.0F)
        {
            hard |= 1U;
        }
    }

    float best_metric = -std::numeric_limits<float>::infinity();
    float runner_up_metric = -std::numeric_limits<float>::infinity();
    std::uint32_t best_codeword = 0U;
    std::uint32_t best_data = 0U;

    for (std::uint32_t data = 0U; data < golay_codeword_count; ++data)
    {
        const std::uint32_t codeword = codewords[data];
        // Sum the LLRs at the set bits; smaller is better (see the header comment),
        // so negate to keep "larger metric wins".
        float set_sum = 0.0F;
        std::uint32_t remaining = codeword;

        while (remaining != 0U)
        {
            const std::uint32_t bit = remaining & (~remaining + 1U); // lowest set bit
            const auto position = ::modem::common::countr_zero_as<std::size_t>(bit);
            set_sum += llr[golay_soft_bit_count - 1U - position];
            remaining ^= bit;
        }

        const float metric = -set_sum;

        if (metric > best_metric)
        {
            runner_up_metric = best_metric;
            best_metric = metric;
            best_codeword = codeword;
            best_data = data;
        }
        else if (metric > runner_up_metric)
        {
            runner_up_metric = metric;
        }
    }

    const auto distance = ::modem::common::popcount_as<std::uint8_t>(hard ^ best_codeword);
    const float margin = (runner_up_metric == -std::numeric_limits<float>::infinity()) ? 0.0F : (best_metric - runner_up_metric);
    return GolaySoftDecode{best_data, distance, margin};
}

} // namespace modem::m141
