// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once
#include "modem/common/status.hpp"
#include "modem/common/types.hpp"

#include "modem/m141/profiles/ale_2g_profile.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

// =============================================================================
// tone_detector.hpp - non-coherent 8-ary FSK tone detection (2G ALE receive)
// =============================================================================
// The receive front end: one 8 ms symbol of 48 kHz audio in, the energy of each of
// the eight ALE tones out. Non-coherent - there is no carrier phase to track in FSK,
// only which tone was present - so this is a bank of eight Goertzel resonators, one
// per tone, evaluated over the symbol's 384 samples.
//
// Why Goertzel is EXACT here rather than approximate. Every ALE tone closes a whole
// number of cycles in one symbol at 48 kHz (a static_assert in the profile header),
// so each tone falls precisely on a DFT bin of the 384-sample window. The eight tones
// are therefore mutually orthogonal over a symbol: a clean symbol puts all of its
// energy in one bin and exactly zero in the other seven. That is what makes a
// dominance ratio a trustworthy timing and quality metric.
//
// SOFT OUTPUT ON PURPOSE. This returns all eight energies, never just the winner.
// Collapsing to the winning tone here would throw away the confidence information
// that soft redundancy combining and soft-decision Golay need downstream - the
// receiver's main margin against noise and fading. hard_symbol() exists for the
// hard-decision baseline the soft paths must beat, not as the primary output.
//
// Allocation-free and stateless: caller-owned spans, no heap, safe on the embedded
// targets and re-entrant.
// =============================================================================

namespace modem::m141
{

// Goertzel resonator coefficient per tribit: 2*cos(2*pi*cycles/384), in TRIBIT order to
// match ale_tone_table.
//
// Written as literals rather than computed into a function-local static: a static with
// dynamic initialization would emit a thread-safe-init guard and give the first call
// non-deterministic timing, neither of which belongs on an embedded target. std::cos is
// not constexpr in C++23, so the values are defined here and `profile_tests` re-derives
// every one of them from std::cos - the check lives in the test, not the flight path.
inline constexpr std::array<float, ale_tone_count> ale_goertzel_coefficients{{
    1.990369453F, // tribit 0 ->  750 Hz,  6 cycles/symbol
    1.982889723F, // tribit 1 -> 1000 Hz,  8 cycles/symbol
    1.961570561F, // tribit 2 -> 1500 Hz, 12 cycles/symbol
    1.973286664F, // tribit 3 -> 1250 Hz, 10 cycles/symbol
    1.893860259F, // tribit 4 -> 2500 Hz, 20 cycles/symbol
    1.913880671F, // tribit 5 -> 2250 Hz, 18 cycles/symbol
    1.947753959F, // tribit 6 -> 1750 Hz, 14 cycles/symbol
    1.931851653F, // tribit 7 -> 2000 Hz, 16 cycles/symbol
}};

// The eight tone energies for one symbol, in TRIBIT order (index 0 = tribit 0 =
// 750 Hz, matching ale_tone_table), so the index IS the symbol value.
struct Ale2GToneEnergies
{
    std::array<float, ale_tone_count> energy{};

    // The hard decision: the strongest tone. Baseline only - prefer the energies.
    [[nodiscard]] std::uint8_t hard_symbol() const noexcept;

    // Strongest tone energy divided by the total. 1.0 for a perfect isolated tone,
    // 1/8 for equal energy everywhere. Used as the symbol-timing metric (it peaks
    // when the analysis window is aligned to the symbol) and as a quality figure.
    [[nodiscard]] float dominance() const noexcept;

    // Strongest divided by second strongest - how clear the winner is. Large on a
    // clean symbol, near 1 when two tones are competing.
    [[nodiscard]] float margin() const noexcept;
};

// Detect the tone energies of one symbol. `symbol_audio` must be exactly
// ale_samples_per_symbol long.
[[nodiscard]] ::modem::common::Status ale_detect_tones(std::span<const float> symbol_audio, Ale2GToneEnergies& energies) noexcept;

// ---- soft output -------------------------------------------------------------

inline constexpr std::size_t ale_llr_per_symbol = 3U; // one per tribit bit

// LLRs are clamped to this magnitude. A perfectly clean symbol would otherwise
// produce an unbounded value (its noise estimate approaches zero) and could dominate
// the combined metric on its own; the cap keeps one symbol from outvoting the rest.
inline constexpr float ale_llr_limit = 32.0F;

// This symbol's own noise estimate: the mean energy of the seven losing bins. They
// are orthogonal to the transmitted tone, so on a clean symbol they carry noise only.
// Averaged across a word this is the window's noise level.
[[nodiscard]] float ale_symbol_noise_estimate(const Ale2GToneEnergies& energies) noexcept;

// Per-bit LLRs for one symbol, against a COMMON noise scale.
//
// Metric: square-law (the low-SNR optimum for non-coherent FSK), then a max-log
// reduction over the Gray tribit map - the best supporting tone against the best
// opposing one. (Max-log by default is the same choice the 110 SISO decoder makes.)
//
// `noise_scale` MUST be shared by every symbol being combined, which is why it is a
// parameter rather than computed here. Normalizing each symbol by its own noise would
// give a faded symbol the same apparent confidence as a strong one - destroying
// exactly the relative reliability that makes soft combining worth doing, and
// quietly reducing the soft path to the hard one.
//
// `llr[0]` is the tribit MSB, matching the transmit bit order (a symbol is built
// MSB-first from the frame bit stream). Positive means the bit is more likely 0.
void ale_symbol_llrs(const Ale2GToneEnergies& energies, float noise_scale, std::span<float, ale_llr_per_symbol> llr) noexcept;

} // namespace modem::m141
