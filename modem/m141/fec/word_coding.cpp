// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#include "modem/m141/fec/word_coding.hpp"

#include "modem/common/bits.hpp"
#include "modem/m141/fec/golay.hpp"

// =============================================================================
// word_coding.cpp - the 2G ALE word coding chain
// =============================================================================
// See word_coding.hpp for the stage list and the standard's clauses. Two details
// are worth stating where the code lives:
//
//  1. B's check-bit inversion (A.5.2.2.3). Only the 12 CHECK bits of word B are
//     inverted, never its data bits: wordB = (B << 12) | (check(B) ^ 0xFFF). The
//     receiver re-inverts before Golay decoding. This is what keeps a run of
//     identical words from producing a long constant tone pattern.
//
//  2. The vote-disagreement count is taken over the 48 CODED bits, not all 49.
//     CONFIRMED by A.5.4.1.1 (printed p.103): "the coarse BER is the count of
//     non-unanimous (2/3) votes out of 48". S49 is a constant 0 in all three copies
//     and carries no channel information, so counting it would bias the estimate.
//     This count is the modem-level LQA input the standard specifies.
// =============================================================================

namespace modem::m141
{
namespace
{

inline constexpr std::uint32_t half_word_mask = 0x0FFFU;
inline constexpr std::uint32_t golay_check_mask = 0x0FFFU;
inline constexpr std::size_t codeword_bit_count = 24U;

// Bit k of a 24-bit codeword counted from the air order: k = 0 is A1/B1, the MSB.
[[nodiscard]] constexpr std::uint8_t codeword_bit(std::uint32_t codeword, std::size_t index) noexcept
{
    const std::size_t shift = codeword_bit_count - 1U - index;
    return (codeword >> shift) & 1U;
}

} // namespace

Ale2GEncodedWord ale_encode_word(std::uint32_t word24) noexcept
{
    Ale2GEncodedWord encoded{};
    // 1. Split the basic word into its two 12-bit halves (A.5.2.2.3).
    const std::uint32_t half_a = (word24 >> 12U) & half_word_mask;
    const std::uint32_t half_b = word24 & half_word_mask;
    // 2. Golay-encode each half; invert word B's check bits before transmission.
    encoded.word_a = golay_encode(half_a);
    encoded.word_b = golay_encode(half_b) ^ golay_check_mask;

    // 3. Interleave A1 B1 A2 B2 ... A24 B24, then 4. append the S49 stuff bit.
    for (std::size_t index = 0U; index < codeword_bit_count; ++index)
    {
        encoded.frame[index * 2U] = codeword_bit(encoded.word_a, index);
        encoded.frame[(index * 2U) + 1U] = codeword_bit(encoded.word_b, index);
    }

    encoded.frame[ale_coded_bit_count] = ale_stuff_bit_value;

    // 5. Triple redundancy: the 49-bit frame three times is 147 bits = 49 tribits,
    //    each symbol MSB-first.
    for (std::size_t symbol = 0U; symbol < ale_symbols_per_word; ++symbol)
    {
        std::uint8_t value = 0U;

        for (std::size_t bit = 0U; bit < ale_bits_per_symbol; ++bit)
        {
            const std::size_t stream_index = (symbol * ale_bits_per_symbol) + bit;
            const std::uint8_t frame_bit = encoded.frame[stream_index % ale_frame_bit_count];
            value = ::modem::common::shift_in_bit(value, frame_bit != 0U); // frame bits are 0/1
        }

        encoded.symbols[symbol] = value;
    }

    return encoded;
}

Ale2GDecodedWord ale_decode_word(std::span<const std::uint8_t, ale_symbols_per_word> symbols) noexcept
{
    Ale2GDecodedWord decoded{};
    // 1. Expand the 49 tribits back into the 147-bit received stream (MSB first).
    std::array<std::uint8_t, ale_redundancy * ale_frame_bit_count> stream{};

    for (std::size_t symbol = 0U; symbol < ale_symbols_per_word; ++symbol)
    {
        for (std::size_t bit = 0U; bit < ale_bits_per_symbol; ++bit)
        {
            const std::size_t shift = ale_bits_per_symbol - 1U - bit;
            stream[(symbol * ale_bits_per_symbol) + bit] = (symbols[symbol] >> shift) & 1U;
        }
    }

    // 2. Bit-by-bit 2/3 majority vote across the three copies; count the
    //    non-unanimous votes over the 48 coded bits as the coarse BER for LQA.
    std::array<std::uint8_t, ale_frame_bit_count> frame{};

    for (std::size_t index = 0U; index < ale_frame_bit_count; ++index)
    {
        std::uint32_t ones = stream[index];
        ones += stream[index + ale_frame_bit_count];
        ones += stream[index + (2U * ale_frame_bit_count)];
        frame[index] = (ones >= 2U) ? 1U : 0U;

        if ((ones != 0U) && (ones != ale_redundancy) && (index < ale_coded_bit_count))
        {
            ++decoded.vote_disagreements;
        }
    }

    // 3. De-interleave: even positions rebuild word A, odd positions word B.
    std::uint32_t word_a = 0U;
    std::uint32_t word_b = 0U;

    for (std::size_t index = 0U; index < codeword_bit_count; ++index)
    {
        word_a = (word_a << 1U) | frame[index * 2U];
        word_b = (word_b << 1U) | frame[(index * 2U) + 1U];
    }

    // 4. Re-invert word B's check bits, then Golay-decode both halves.
    const GolayDecode decoded_a = golay_decode(word_a);
    const GolayDecode decoded_b = golay_decode(word_b ^ golay_check_mask);
    decoded.errors_a = decoded_a.errors;
    decoded.errors_b = decoded_b.errors;
    decoded.valid = decoded_a.corrected && decoded_b.corrected;
    decoded.word = ((decoded_a.data & half_word_mask) << 12U) | (decoded_b.data & half_word_mask);
    return decoded;
}

} // namespace modem::m141
