// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

/*
Tone background removal

50K view
---------
Estimate persistent excess power in individual ALE tone bins before timing and
word decoding use those bins. A stationary interferer can dominate one bin at
every symbol boundary, biasing both the timing score and the detected tribits.

Detailed view
-------------
For each bin, take its median over the supplied history; then take the median
of those bin medians as a common floor. Retain only per-bin excess above the
configured ratio to that floor. Subtract that excess from subsequent energies
and clamp at zero. The median is less sensitive than a minimum to occasional
cancellation when data and an interferer occupy the same tone with opposite phase.

This estimate relies on data occupying each tone for a minority of the window.
It is not a universal noise estimator: persistent or unusually repetitive data
can violate that assumption. A common floor is preserved because the soft metric
still needs the noise scale; subtracting it from every bin would distort confidence.
The excess-ratio guard limits changes caused by ordinary finite-window variation.

Frequency-selective channel gain and front-end response affect per-bin power too.
Subtracting a scalar cannot recover phase-dependent cancellation in the jammed bin.
The intended benefit is to reduce that bin's influence on the other symbol choices,
not to reconstruct a signal that has been lost. Validate recovery and false locks
with the intended channel, signal level and interferer configuration.

The timing search and word tracker share this estimator so their energy scales
remain consistent. The caller provides the raw history; already corrected history
must not be fed back into the estimator. Computation and local workspaces are bounded
by the declared maximum history size. No transmission-length buffer is required.

5th-grade view
--------------
A tone that remains strong even when other data tones change is likely to include
interference. Estimate only its excess over the common background and remove that
excess before comparing tones. Keep the ordinary background noise in the measurement.

*/

#include "modem/m141/profiles/ale_2g_profile.hpp"
#include "modem/m141/rx/tone_detector.hpp"

#include <array>
#include <cstddef>
#include <span>

namespace modem::m141
{

// Longest history one estimate is formed over. The demodulator has exactly this much
// already - its 49-symbol word ring - so estimation costs it no extra storage.
inline constexpr std::size_t ale_background_maximum_symbols = ale_symbols_per_word;

// Shortest history that yields a trustworthy median. A tone is used about 1 symbol in
// 8, so 12 symbols carry ~1.5 occupied samples: the median sits well clear of them.
// Below this the estimate is declined rather than guessed, and no excision happens.
inline constexpr std::size_t ale_background_minimum_symbols = 12U;

// How far above the common floor a tone's own floor must sit before any of it is
// called interference, as a power ratio. 4.0 is 6 dB.
//
// Removing the full median would also subtract common noise and distort the LLR
// scale. Remove only a bin-specific excess sufficiently above that common floor.
// Finite-window variation can still exceed the guard; it is a policy threshold,
// not a guarantee that every noise-only input is unchanged.
inline constexpr float ale_background_excess_ratio = 4.0F;

// How often the per-tone background is re-estimated, in symbols. The interferers it
// targets are steady, so tracking them every symbol buys nothing; every eighth symbol
// (64 ms) reduces selection work compared with a per-symbol update while still
// following a carrier that drifts or switches on mid-transmission.
inline constexpr std::size_t ale_background_update_symbols = 8U;

// One estimated background level per tone, in TRIBIT order to match Ale2GToneEnergies.
struct Ale2GToneBackground
{
    std::array<float, ale_tone_count> level{};

    // Subtract the estimate from each bin, clamped at zero.
    //
    // Clamping is not a nicety: energies are powers and a negative one would be
    // meaningless to every consumer downstream (dominance, argmax, the square-law
    // LLR metric). A bin driven to zero is the appropriate result - that bin holds no
    // more than its own background, so it carries no evidence.
    void remove(Ale2GToneEnergies& energies) const noexcept;
};

// Per-tone interference level estimated from `history`:
//
//   1. the median energy of each tone over the window - that tone's own floor;
//   2. the median of those eight, taken as the floor COMMON to all tones (robust to
//      fewer than half the bins must be dominated by interference for this estimate);
//   3. per tone, the excess of (1) over (2), and zero unless it clears
//      `ale_background_excess_ratio`.
//
// Uses the most recent `ale_background_maximum_symbols` entries when given more, and
// returns an all-zero background (i.e. no excision) when given fewer than
// `ale_background_minimum_symbols`.
[[nodiscard]] Ale2GToneBackground ale_estimate_tone_background(std::span<const Ale2GToneEnergies> history) noexcept;

} // namespace modem::m141
