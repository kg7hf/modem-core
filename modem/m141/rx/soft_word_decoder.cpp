// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#include "modem/m141/rx/soft_word_decoder.hpp"

#include "modem/m141/fec/golay_soft.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <iterator>

// =============================================================================
// soft_word_decoder.cpp
// =============================================================================
// Index arithmetic worth stating once, because the three structures do not line up:
//
//   - the on-air stream is 147 bits: the 49-bit frame sent three times;
//   - symbols carry 3 bits each, MSB first, so stream bit s lives in symbol s/3 at
//     bit position s%3;
//   - copy c contributes stream bits [49c, 49c+48], so stream bit s is frame bit
//     s mod 49.
//
// 49 is not a multiple of 3, so a copy boundary falls INSIDE a symbol - which is
// exactly why the combining has to be done on the flattened stream rather than
// symbol-wise.
// =============================================================================

namespace modem::m141
{

void ale_word_frame_llrs(std::span<const Ale2GToneEnergies, ale_symbols_per_word> symbols, std::span<float, ale_frame_bit_count> llrs, std::uint8_t& vote_disagreements) noexcept
{
    vote_disagreements = 0U;
    // One noise scale for the whole word, so LLRs from different symbols are on a
    // comparable footing and a strong symbol genuinely outweighs a faded one. This is
    // what makes the combining below worth more than a vote.
    //
    // A few impulsive symbols can inflate a mean noise scale and shrink the clean
    // symbols' LLRs while the impulses still reach the confidence clamp. A median
    // limits that influence when fewer than half the estimates are contaminated.
    // Its effect on Gaussian noise and recovery remains a channel-dependent tradeoff.
    std::array<float, ale_symbols_per_word> noise_estimates{};

    for (std::size_t index = 0U; index < ale_symbols_per_word; ++index)
    {
        noise_estimates[index] = ale_symbol_noise_estimate(symbols[index]);
    }

    constexpr std::ptrdiff_t middle_offset{ale_symbols_per_word / 2U};
    const auto noise_middle = std::next(noise_estimates.begin(), middle_offset);
    std::nth_element(noise_estimates.begin(), noise_middle, noise_estimates.end());
    const float noise_scale = *noise_middle;
    std::array<std::array<float, ale_llr_per_symbol>, ale_symbols_per_word> symbol_llrs{};

    for (std::size_t symbol = 0U; symbol < ale_symbols_per_word; ++symbol)
    {
        ale_symbol_llrs(symbols[symbol], noise_scale, std::span<float, ale_llr_per_symbol>{symbol_llrs[symbol]});
    }

    // Soft combining of the three copies: add the LLRs for each frame bit. Also count
    // sign disagreements, so the LQA figure stays comparable with the hard path.
    for (std::size_t frame_bit = 0U; frame_bit < ale_frame_bit_count; ++frame_bit)
    {
        float sum = 0.0F;
        std::size_t negative = 0U;

        for (std::size_t copy = 0U; copy < ale_redundancy; ++copy)
        {
            const std::size_t stream_index = frame_bit + (copy * ale_frame_bit_count);
            const float llr = symbol_llrs[stream_index / ale_bits_per_symbol][stream_index % ale_bits_per_symbol];
            sum += llr;

            if (llr < 0.0F)
            {
                ++negative;
            }
        }

        llrs[frame_bit] = sum;
        const bool unanimous = (negative == 0U) || (negative == ale_redundancy);

        if (!unanimous && (frame_bit < ale_coded_bit_count))
        {
            ++vote_disagreements;
        }
    }
}

Ale2GDecodedWord ale_decode_frame_llrs(std::span<const float, ale_frame_bit_count> llrs, std::uint8_t vote_disagreements) noexcept
{
    Ale2GDecodedWord decoded{};
    decoded.vote_disagreements = vote_disagreements;
    // De-interleave: even frame bits are word A, odd are word B, MSB first. Word B's
    // 12 check bits were inverted on transmit, so negate their LLRs (negating an LLR is
    // exactly "this bit was sent inverted").
    std::array<float, golay_soft_bit_count> llr_a{};
    std::array<float, golay_soft_bit_count> llr_b{};

    for (std::size_t index = 0U; index < golay_soft_bit_count; ++index)
    {
        llr_a[index] = llrs[index * 2U];
        const float b = llrs[(index * 2U) + 1U];
        llr_b[index] = (index >= (golay_soft_bit_count / 2U)) ? -b : b;
    }

    const GolaySoftDecode decoded_a = ale_golay_soft_decode(std::span<const float, golay_soft_bit_count>{llr_a});
    const GolaySoftDecode decoded_b = ale_golay_soft_decode(std::span<const float, golay_soft_bit_count>{llr_b});
    decoded.errors_a = decoded_a.distance;
    decoded.errors_b = decoded_b.distance;
    decoded.valid = true; // ML always returns a codeword; the receiver's residual judges it
    decoded.word = ((decoded_a.data & 0x0FFFU) << 12U) | (decoded_b.data & 0x0FFFU);
    return decoded;
}

Ale2GDecodedWord ale_decode_word_soft(std::span<const Ale2GToneEnergies, ale_symbols_per_word> symbols) noexcept
{
    std::array<float, ale_frame_bit_count> llrs{};
    std::uint8_t vote_disagreements = 0U;
    ale_word_frame_llrs(symbols, std::span<float, ale_frame_bit_count>{llrs}, vote_disagreements);
    return ale_decode_frame_llrs(std::span<const float, ale_frame_bit_count>{llrs}, vote_disagreements);
}

} // namespace modem::m141
