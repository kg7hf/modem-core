// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

// =============================================================================
// golay_soft.hpp - maximum-likelihood soft-decision extended Golay(24,12)
// =============================================================================
// 50K view: Preserve bit confidence when choosing a Golay codeword. Hard decisions
// retain only the sign of each bit; the soft metric also uses its magnitude.
//
// Detailed view: Score all 4096 codewords against 24 input log-likelihood ratios.
// The result maximizes this supplied additive metric; its statistical quality
// still depends on the input LLR model. The inner scoring work is bounded and
// reads a constexpr table in read-only storage, with no runtime allocation.
//
// Ale2GWordTracker examines candidate word phases while acquiring. This can call
// the decoder for every symbol rather than only once per accepted word; cross-word
// combining adds another candidate. Budget acquisition separately from locked
// reception and measure it on the intended target. No MCU throughput or SNR gain
// is implied by the fixed table and loop bounds.
//
// 5th-grade view: A weak bit has less influence than a strong one. The decoder
// chooses the codeword that fits those confidence values best, but always returns
// a candidate. The caller must still check distance, margin and frame structure.
//
// LLR convention: positive favors 0, negative favors 1. Index 0 is the MSB of the
// codeword (bit 23, W1), matching golay.hpp. Calls are allocation-free and reentrant.
// =============================================================================

namespace modem::m141
{

inline constexpr std::size_t golay_codeword_count = 4096U;
inline constexpr std::size_t golay_soft_bit_count = 24U;

struct GolaySoftDecode
{
    std::uint32_t data{};    // the 12 information bits of the winning codeword
    std::uint8_t distance{}; // Hamming distance from the hard decision (0..24), the hard-decoder's "errors" analogue
    float margin{};          // winning metric minus runner-up: a soft confidence, >= 0
};

// Maximum-likelihood decode of one 24-bit codeword from its per-bit LLRs.
// `llr[0]` is the codeword MSB (W1). Always returns a codeword - ML decoding never
// "fails"; use `distance` and `margin` to judge the result.
[[nodiscard]] GolaySoftDecode ale_golay_soft_decode(std::span<const float, golay_soft_bit_count> llr) noexcept;

} // namespace modem::m141
