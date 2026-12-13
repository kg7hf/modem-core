// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once
#include "modem/common/status.hpp"
#include "modem/common/types.hpp"

#include <array>
#include <bit>
#include <cstdint>

// =============================================================================
// golay.hpp - MIL-STD-188-141D Appendix A / FED-STD-1045A extended Golay(24,12)
// =============================================================================
// The 2G ALE forward-error-correction primitive: a systematic extended
// Golay(24,12) code, t = 3 correctable, minimum distance d_min = 8. One 12-bit
// ALE half-word in, one 24-bit codeword out; and the inverse with a corrected-
// error count that the LQA layer reads.
//
// The representation follows MIL-STD-188-141D A.5.2.2.2:
//   - generator g(x) = x^11 + x^9 + x^7 + x^6 + x^5 + x + 1  == 0xAE3   (A.5.2.2.2)
//   - systematic layout: codeword = (data << 12) | check, W1 = bit 23, G12 = bit 0
//   - check = (11-bit remainder of data*x^11 mod g) << 1, LSB = overall even parity
//   - family fingerprint: encode(0x800)=0x800AE3, encode(0x555)=0x5559E8 (NOT the
//     bit-reversed 0xC75 family: encode(0x800) is never 0x800C75)
//
// Implemented from the standard; its worked example is 0xD15 -> 0xD15566.
// LinuxALE, PC-ALE and ale_modulator tables were compared for agreement during
// development, not copied into this implementation.
//
// Bounded and allocation-free: encode is a pure 12-iteration bit routine usable at
// compile time; decode reads a 4096-entry constexpr syndrome table that lives in
// read-only storage (no runtime construction, no heap), so neither allocates during encoding or decoding.
// =============================================================================

namespace modem::m141
{

// g(x) as a 12-bit value (bit 11 = x^11). Kept for documentation and the family
// fingerprint check; the encoder uses only the low 11 bits (the feedback mask).
inline constexpr std::uint16_t golay_generator = 0x0AE3U;

// g(x) without its x^11 leading term - the 11-bit LFSR feedback mask.
inline constexpr std::uint16_t golay_feedback_mask = 0x02E3U;

inline constexpr std::uint16_t golay_data_bits = 12U;
inline constexpr std::uint16_t golay_data_mask = 0x0FFFU;         // W1..W12
inline constexpr std::uint32_t golay_codeword_mask = 0x00FFFFFFU; // 24 bits
inline constexpr std::uint8_t golay_max_correctable = 3U;         // t

// Systematic extended Golay(24,12) encode: 12-bit ALE half-word -> 24-bit codeword
// (data in bits 23..12, check in bits 11..0). `constexpr` so the profile-table
// invariants and the syndrome table below can call it at compile time.
[[nodiscard]] constexpr std::uint32_t golay_encode(std::uint32_t data12) noexcept
{
    const std::uint32_t data = data12 & golay_data_mask;
    // (data * x^11) mod g(x): shift the 12 data bits through an 11-bit remainder
    // register MSB-first (W1 first ... W12 last), the 0xAE3 orientation.
    std::uint32_t remainder = 0U;

    for (std::uint32_t remaining = golay_data_bits; remaining > 0U; --remaining)
    {
        const std::uint32_t input_bit = (data >> (remaining - 1U)) & 1U;
        const std::uint32_t feedback = input_bit ^ ((remainder >> 10U) & 1U);
        remainder = (remainder << 1U) & 0x07FFU;

        if (feedback != 0U)
        {
            remainder ^= golay_feedback_mask;
        }
    }

    // The 24th (extension) bit is overall even parity, carried as the check LSB.
    const std::uint32_t parity = (((std::popcount(data) + std::popcount(remainder)) % 2) != 0) ? 1U : 0U;
    const std::uint32_t check = (remainder << 1U) | parity;
    return (data << 12U) | check;
}

// Result of a decode: the corrected 12-bit half-word, the number of bit errors
// corrected (0..3), and whether the codeword was correctable. When `corrected`
// is false the pattern carried >= 4 errors (detected but uncorrectable); `data`
// then holds the raw received data bits and `errors` reads 4. The error count is
// the per-half-word input to the LQA BER estimate (A.5.2.2: retained error counts).
struct GolayDecode
{
    std::uint32_t data{};
    std::uint8_t errors{};
    bool corrected{};
};

[[nodiscard]] GolayDecode golay_decode(std::uint32_t codeword24) noexcept;

} // namespace modem::m141
