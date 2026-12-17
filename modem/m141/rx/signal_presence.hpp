// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

#include "modem/m141/profiles/ale_2g_profile.hpp"
#include "modem/m141/rx/symbol_timing.hpp"

#include <cstddef>
#include <span>

// =============================================================================
// signal_presence.hpp - preliminary 2G ALE scan detection
// =============================================================================
// 50K view: Decide whether a scan visit contains enough ALE-like structure to
// continue listening. This is a preliminary signal test, not a decoded address or
// proof that the channel contains ALE.
//
// Detailed view: Search symbol alignment, then combine four statistics:
//   - dominance: peak tone energy divided by total tone energy;
//   - transition rate: the fraction of adjacent symbols with different winning tones;
//   - envelope variation: symbol power relative to the mean on its winning tone;
//   - tone share: the largest fraction of symbols assigned to one tone.
//
// A stationary carrier can be dominant but has few tone transitions. Noise can
// change winning tones frequently without a strong aligned tone. Keyed carriers
// and voice can pass both tests, so envelope variation and tone share provide
// additional checks. Normalizing envelope power per tone reduces the effect of
// frequency-selective channel gain, but it can also separate key-down samples from
// noise gaps. The tone-share limit helps reject that case.
//
// Thresholds are detector policy, not universal separation bounds. Fast fading,
// weak signals, interference and voice can overlap these statistics. Changing a
// threshold requires a controlled comparison with known ALE and non-ALE inputs;
// the default values do not establish receiver sensitivity or conformance.
//
// Measurement length is separate from the alignment-search window. At 48 kHz,
// 16 measured symbols plus candidate-offset space require 136 ms; the default
// 32-symbol measurement requires 264 ms. The default therefore does not complete
// inside the 200 ms Tds reference. A scanner must explicitly allow that longer
// visit if it uses this detector, and must not equate an undecided result with
// an empty channel. The static assertion below applies only to the shortest window.
//
// Dominance is computed on the alignment window. It can reject early when that
// window is available; the remaining statistics need the full configured window.
// peak_to_mean is diagnostic and is not part of the final decision.
//
// 5th-grade view: Keep listening when the sound has the expected tone changes and
// power pattern, then let the decoder establish whether it is an ALE message.
// If too little sound has arrived, return undecided instead of guessing quiet.
//
// The calculation is stateless and allocation-free. The caller owns the input
// window and must budget its storage and processing time for the chosen length.
// =============================================================================

namespace modem::m141
{

// Alignment scoring and presence statistics use separate window lengths. More
// measured symbols reduce sensitivity to a short transient but delay the verdict.
// The default is a detector policy; ale_presence_samples_for() gives the exact
// sample requirement for the selected window.
inline constexpr std::size_t ale_presence_measure_symbols_default = 32U;
inline constexpr std::size_t ale_presence_measure_symbols_max = 64U;

// Audio for one verdict at the longest measurement, plus one symbol of candidate offsets:
// 65 x 384 = 24960 samples = 520 ms. A SHORTER measurement needs proportionally less, and
// ale_presence_samples_for() says how much.
inline constexpr std::size_t ale_presence_window_samples = (ale_presence_measure_symbols_max + 1U) * ale_samples_per_symbol;

// Audio needed to measure over `symbols`, which is never less than the alignment search
// needs however short the measurement is.
[[nodiscard]] constexpr std::size_t ale_presence_samples_for(std::size_t symbols) noexcept
{
    const std::size_t longest = (symbols > ale_timing_search_symbols) ? symbols : ale_timing_search_symbols;
    return (longest + 1U) * ale_samples_per_symbol;
}

static_assert(ale_presence_samples_for(ale_timing_search_symbols) * 1000U / ale_audio_sample_rate_hz.hertz() < 200U, "the SHORTEST verdict must still fit inside Tds <= Td(5) = 200 ms");

// Candidate offsets are stepped this far apart, matching the timing search's coarse
// pass: 4 samples in 384 is ~1 % of a symbol and the peak is far wider than that.
inline constexpr std::size_t ale_presence_offset_step = 4U;

struct Ale2GPresenceConfig
{
    // Minimum aligned peak-to-total tone energy ratio. A larger value rejects more
    // noise but can also reject weak ALE; it is not an RF SNR threshold.
    float min_dominance{0.50F};
    // Maximum per-tone-normalized coefficient of variation of symbol power.
    // Lower values reject more keyed or syllabic inputs but also tolerate less fading.
    float max_envelope_cv{0.45F};
    // Maximum fraction of measured symbols won by one tone. This complements
    // the envelope test when key-down samples and noise gaps fall in different bins.
    float max_tone_share{0.45F};
    // Symbols the envelope and transition statistics are measured over - NOT the alignment
    // search, which is fixed at ale_timing_search_symbols. More symbols means a tighter
    // estimate and a wider margin, at the cost of a later verdict: 16 symbols require
    // 136 ms and 32 require 264 ms. Clamped to ale_presence_measure_symbols_max.
    std::size_t measure_symbols{ale_presence_measure_symbols_default};
    // Minimum fraction of neighboring symbols with different winning tones.
    // A steady carrier fails this test; noise can pass, so other checks remain required.
    float min_transition_rate{0.50F};
};

struct Ale2GPresenceResult
{
    bool present{};
    float peak_to_mean{}; // peak / mean alignment score
    float peak{};         // best alignment score (mean dominance at that alignment)
    float mean{};         // mean alignment score over the candidate offsets
    // Fraction of adjacent symbol pairs whose winning TONE differs, measured at the best
    // alignment. 8-FSK data moves between tones every symbol; a parked carrier never
    // does, whatever its dominance. This is what an occupancy test cannot see.
    float transition_rate{};
    // Coefficient of variation of per-symbol TOTAL energy at the best alignment, each
    // symbol taken relative to the mean of the symbols on the same winning tone, so it
    // carries no absolute level and no per-tone channel gain. Near zero for 8-FSK on any
    // channel that holds still for a window, large for anything keyed or syllabic.
    // Infinite when too few symbols repeat a tone to say.
    float envelope_cv{};
    // Largest fraction of the measured symbols won by any one tone: about 1/4 for data
    // over 32 symbols, a half or more for keyed CW, 1 for a parked carrier.
    float tone_share{};
    std::size_t best_offset{}; // where the peak was, 0..383
    std::size_t offsets{};     // candidate offsets scored
    std::size_t measured{};    // symbols the statistics were measured over
    // The verdict is FINAL: the full measurement ran, or dominance already failed on the
    // alignment search's 16 symbols, which more audio cannot change. False means keep
    // listening - `present` false then says nothing about the channel.
    bool decided{};
};

// One verdict over `audio`.
//
// With ale_presence_samples_for(measure_symbols) or more, the full four-statistic verdict.
// With at least ale_presence_samples_for(ale_timing_search_symbols) (136 ms) but less, an
// EARLY one: `decided` and absent when dominance is below the floor - the same verdict
// the full window would reach, since dominance comes from those 16 symbols either way
// - and otherwise undecided. Shorter still is no decision at all.
// A caller must not read an undecided result as a vacant channel.
[[nodiscard]] Ale2GPresenceResult ale_detect_signal_presence(std::span<const float> audio, const Ale2GPresenceConfig& config = {}) noexcept;

} // namespace modem::m141
