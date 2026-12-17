// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

#include "modem/m141/profiles/ale_2g_profile.hpp"

#include <cstddef>
#include <span>

// =============================================================================
// symbol_timing.hpp - where a symbol starts (2G ALE receive)
// =============================================================================
// The tone bank is only orthogonal when its 384-sample window lines up with a
// transmitted symbol; straddle a boundary and the energy smears across several tones.
// So dominance() (peak energy / total energy) peaks sharply at the correct alignment,
// and the timing search is a plain maximization: score each candidate offset over a few
// symbols and keep the best. Coarse (every 4 samples) then a fine sweep around the
// winner. The coarse pass reduces search work; the fine pass resolves the local peak.
//
// Both batch and stream receivers share this stateless calculation. The caller owns
// the audio and the policy for repeating a search as clock drift or a new transmitter
// changes the best phase. A dropped or inserted sample is a discontinuity; it must
// not be described as ordinary clock drift or silently joined to the old timeline.
// =============================================================================

namespace modem::m141
{

// Symbols used to score a candidate symbol alignment during the timing search.
inline constexpr std::size_t ale_timing_search_symbols = 16U;

struct Ale2GTimingEstimate
{
    std::size_t offset{}; // sample alignment within a symbol, 0..383
    float dominance{};    // mean peak/total tone energy at that alignment
};

// Best symbol alignment for `audio`.
//
// The search is ANCHORED where the energy is, but only its PHASE is returned: symbol
// alignment repeats every 384 samples, so the result is always reduced modulo one
// symbol. Starting demodulation at the anchor itself would throw away everything before
// it - the leading word or two of the transmission, because the energy gate lands
// inside the signal rather than at its first sample. Returning phase instead of
// the anchor preserves earlier samples when the caller decodes the recording.
//
// `remove_background` scores whitened energies. It matters more here than anywhere
// else: dominance is peak/total, so a carrier parked on one tone reports a confidently
// dominant bin at EVERY candidate offset and flattens the peak being searched for.
[[nodiscard]] Ale2GTimingEstimate ale_search_symbol_timing(std::span<const float> audio, bool remove_background) noexcept;

// Best symbol alignment for a WHOLE recording, for the batch receiver.
//
// Scores every window of `audio` by its offset within a symbol and sums them. The live
// search above sees 16 symbols from an energy anchor, which is all a stream can afford
// and which it repeats as audio arrives; a recording is searched once, so it uses all
// of it. Noise adds about the same dominance at every offset and the signal adds it
// only at its own, so the sum finds a signal well below where the energy anchor lands
// in the noise ahead of it. Where a recording holds several
// transmissions at different phases, the one with the most evidence wins.
// The score storage is fixed: one double total per sample phase. Window counts
// come from the span length, without a recording-sized buffer or heap allocation.
[[nodiscard]] Ale2GTimingEstimate ale_search_recording_timing(std::span<const float> audio, bool remove_background) noexcept;

// Score ONE candidate alignment over the same budget the search uses.
//
// Exposed so a live receiver can ask "is the alignment I hold still the best one for
// the audio I am hearing now?" - which is a RELATIVE question and therefore a sound
// one. Compare offsets on the same window so that they share the channel and noise
// conditions. A high alignment score alone is not proof of an ALE signal; a fixed
// threshold can reject weak signals or accept interference. Word acceptance remains
// the decoder's responsibility.
[[nodiscard]] float ale_score_alignment(std::span<const float> audio, std::size_t offset, bool remove_background) noexcept;

} // namespace modem::m141
