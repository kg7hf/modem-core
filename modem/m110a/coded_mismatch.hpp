// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// coded_mismatch - the FEC's own figure of a decode: how many rate-1/2 code bits its
// decisions re-encode to disagree with what the receiver heard.
// =============================================================================
// One counter for the core's two uses: the per-window
// figure the receiver arbiter compares (window_arbiter.hpp) and the per-block figure
// the whole-burst decode reports (serial_burst_decode, block_coded_mismatch).
// =============================================================================
#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

namespace modem::m110a
{

// The FEC's own view of a decoded window: how many of the rate-1/2 code bits the
// decoded information re-encodes to disagree with the hard decisions of the
// soft bits the decoder was given. A window whose symbols the receiver misread
// wholesale (a slipped timing loop, a garbled block) still fits a Viterbi path,
// but far worse than one decoded through the channel's own errors; the probes
// cannot show the difference, since the equalizer re-aligns on them.
struct WindowQuality
{
    std::size_t mismatches{};
    std::size_t compared{};

    [[nodiscard]] bool valid() const noexcept { return compared != 0U; }

    // Counts one code bit against the sign of its soft value (positive favours 0). A
    // soft value of exactly zero carries no decision and is not counted.
    void add(std::uint8_t coded, float soft) noexcept
    {
        if (soft != 0.0F)
        {
            ++compared;
            mismatches += coded != (soft < 0.0F ? 1U : 0U) ? 1U : 0U;
        }
    }

    // The mismatch fraction, 0 for an empty comparison (check valid()).
    [[nodiscard]] float fraction() const noexcept;
};

// Re-encodes decoded_bits from the K=7 encoder's zero state and compares each
// information bit's code pair (T1, T2) with the signs of rate_half_soft[2i] and
// rate_half_soft[2i + 1] (positive favours 0, the core's convention), counting
// over information bits [first_bit, last_bit). The bits before first_bit only
// warm the encoder register: a window's emitted blocks follow at least one run-in
// block, so the register holds decoded bits by then. A soft value of exactly zero
// carries no decision and is not compared. Bits past either span are not
// compared.
[[nodiscard]] WindowQuality coded_mismatch(std::span<const std::uint8_t> decoded_bits, std::span<const float> rate_half_soft, std::size_t first_bit, std::size_t last_bit) noexcept;

} // namespace modem::m110a
