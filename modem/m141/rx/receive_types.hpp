// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once
#include "modem/common/status.hpp"
#include "modem/common/types.hpp"

#include "modem/m141/profiles/ale_2g_profile.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>

// =============================================================================
// receive_types.hpp - the vocabulary the whole receive chain shares
// =============================================================================
// The engine selector, one accepted word, the acceptance thresholds, and the options
// struct that carries them. Nothing here does any work; it exists so that the modules
// BELOW the receiver do not have to include the receiver to speak to it.
//
// WHY THIS FILE EXISTS. These declarations began in `receiver.hpp`, which meant
// `word_tracker`, `symbol_timing`, `frame_assembler` and `receive_stream` - every one
// of them a component the receiver is built OUT OF - had to include the receiver to
// compile. `symbol_timing.cpp` was pulling in the entire receive path to read a single
// std::size_t. That is an inverted dependency: a part should not need the whole.
//
// Constants that belong to ONE module stayed with that module rather than moving here -
// the timing-search budget lives in `symbol_timing.hpp`, the background cadence in
// `tone_background.hpp`. Only what genuinely crosses module boundaries is here, and the
// geometry authority remains `profiles/ale_2g_profile.hpp`.
// =============================================================================

namespace modem::m141
{

// Decoder alternatives share acquisition, tracking and acceptance checks.
//
// soft (default): combine tone-derived LLRs across the three copies and perform
// maximum-likelihood Golay decoding. This retains confidence discarded by hard bits.
// soft_cross_word: also accumulate compatible repeated words. Repetition can preserve
// information across a fade longer than one word; clean contradictory words reset
// the accumulator so a new address or message does not inherit the old word.
// hard: choose each tone, apply the 2/3 vote and bounded-distance Golay decoding.
// This provides a lower-cost reference. Compare recovery and target execution time
// under the same channel, SNR and acceptance settings before selecting an engine.
enum class Ale2GEngine : std::uint8_t
{
    hard,
    soft,
    soft_cross_word
};

// Cross-word combining: a different word this clean resets the accumulator
// outright. A noisier change must beat the accumulated word on this slot's
// tones and fit within the tracking residual limit.
inline constexpr std::uint8_t ale_cross_word_reset_mismatches = 8U;

// How many words must have accumulated before the combined hypothesis is preferred to
// the single-word one. Two is the minimum at which combining can add anything.
inline constexpr std::size_t ale_cross_word_minimum = 2U;

// The ESTIMATED SNR of one accepted word: the mean 8-tone-bank power of its 49
// aligned symbols against a quiet-channel baseline of the same bands learned
// just before the burst (rx/tone_snr.hpp holds the policy). An APPROXIMATE
// received-power SNR - never SINAD, never the A.5.4.2.2 LQA register - and
// valid only when the gain state matches on both sides: AGC or compression
// between baseline and burst is unmeasured here and limits the estimate.
// Both powers are mean LINEAR per-384-sample-window values on one scale.
// Combine words with weighted linear sums before a single log:
//   snr_db = 10*log10((sum s_i*n_i - sum b_i*n_i) / (sum b_i*n_i)),
// s_i = signal_plus_noise_power, b_i = noise_power, n_i = signal_symbols.
struct Ale2GToneSnr
{
    double signal_plus_noise_power{};
    double noise_power{};
    std::size_t signal_symbols{};
    std::size_t baseline_symbols{};
    std::uint64_t baseline_end_sample{}; // raw input position the baseline ended at
    std::uint64_t first_signal_sample{}; // the word's first raw input sample
    // True when the baseline came from an IMPORTED prior-visit seed rather
    // than this stream's own learned quiet. baseline_end_sample is then 0 and
    // MEANINGLESS by contract - no position is ever fabricated on a new
    // stream or after a reset; the importing host holds the seed's true
    // observation identity in its own cache record.
    bool baseline_external{};
};

// One accepted word, with the diagnostics the LQA layer consumes.
struct Ale2GReceivedWord
{
    std::uint32_t word{};              // the recovered 24-bit basic word
    std::uint8_t errors_a{};           // Golay-corrected errors, high half (0..3)
    std::uint8_t errors_b{};           // Golay-corrected errors, low half (0..3)
    std::uint8_t vote_disagreements{}; // non-unanimous 2/3 votes out of 48 - the A.5.4.1.1 coarse BER
    std::uint8_t symbol_mismatches{};  // re-encode residual: demodulated symbols differing from the decoded word (0..49)
    std::size_t symbol_index{};        // index of the LAST symbol of the accepted window
    // Set only by the live stream, only when the quiet-baseline policy holds;
    // absent means NO MEASUREMENT, never zero. The batch receiver never sets it.
    std::optional<Ale2GToneSnr> tone_snr{};
};

// Grace given to word-phase acquisition after symbol timing is acquired, before the
// alignment is judged wrong and the search runs again.
//
// SIZED FROM THE WORST CASE, not chosen. Word-phase acquisition cannot emit until the
// 49-symbol ring has filled (49), the first acceptable candidate may not appear until
// the end of the following word period (+49), and a nonzero residual can need
// another 48 symbols of ranking. A clear match can finish early. Size the
// grace for the roughly 147 symbols in the slower case. A two-period grace
// could expire before that decision and restart acquisition.
//
// AFTER a lock has been held, this does not apply - loss of lock is the trigger. See
// receive_stream.cpp: a fixed idle count longer than a transmitter turnaround (Tt, one
// second) cannot re-acquire between two legs of a handshake.
inline constexpr std::size_t ale_stream_acquire_symbols = 4U * ale_symbols_per_word;

// Consecutive failed words at the locked phase before word sync is dropped and the
// receiver re-acquires. Small enough to follow a new transmission quickly, large
// enough that a couple of badly faded words do not throw away a good lock.
inline constexpr std::size_t ale_sync_loss_words = 3U;

// Default acceptance threshold: the total Golay corrections across both halves that
// a word may need and still be believed. 0 demands a perfect decode; 6 accepts the
// most either half can correct. Three is a middle setting for a clean channel.
inline constexpr std::uint8_t ale_default_maximum_errors = 3U;

// Second acceptance discriminator: how many of the 48 non-unanimous 2/3 votes a word
// may show and still be believed (the A.5.4.1.1 coarse BER, 0..48).
//
// Golay corrections alone do not distinguish all wrong phases or noise. The vote
// gate rejects inconsistent repeated copies. Independent random copies disagree
// at a bit with probability 3/4, but their finite-window counts overlap real noisy
// receptions, so this gate must be used with the re-encode residual below.
// The default is receiver policy; lowering it may reject correctly decoded words.
inline constexpr std::uint8_t ale_default_maximum_vote_disagreements = 32U;

// Third and strongest acceptance discriminator: the re-encode residual - how many of
// the 49 received symbols the decoded word fails to explain.
//
// The vote count alone has a blind spot. When a transmission repeats the SAME word (a
// sounding does exactly this), the 49-symbol stream is 49-bit periodic, so all three
// copies inside ANY window are identical and the vote is unanimous at every wrong
// phase too - the discriminator goes blind precisely when it is needed. The residual
// does not: a correct word explains nearly every symbol, while a wrong word phase is
// essentially random against the received tribits and can have a large residual.
// The tracking limit allows noise while rejecting poorly explained candidates.
// It is a policy limit, not a sensitivity guarantee or a BER measurement.
inline constexpr std::uint8_t ale_default_maximum_symbol_mismatches = 24U;

// Ordinary acquisition limit and the live receiver's clean-word timing threshold.
// Above it, only a soft candidate with additional support from the combined
// bit signs can compete for phase (supports_soft_acquisition in word_tracker.cpp).
// That exception does not qualify a word as clean for timing.
inline constexpr std::uint8_t ale_acquisition_maximum_mismatches = 10U;

// Everything the receive path can be told, in one place.
//
// A struct rather than a row of defaulted parameters: six positional arguments of
// which four were bare integers made call sites unreadable and mis-ordering silent.
// Designated initializers make each setting name itself at the point of use, and a
// default-constructed value is the tuned configuration.
struct Ale2GReceiveOptions
{
    // Total Golay corrections a word may need and still be believed (hard path).
    std::uint8_t maximum_errors{ale_default_maximum_errors};

    // Non-unanimous 2/3 votes a word may show and still be believed, out of 48.
    std::uint8_t maximum_vote_disagreements{ale_default_maximum_vote_disagreements};

    // Ceiling on re-encode residual, out of 49. Acquisition also applies stricter limits.
    std::uint8_t maximum_symbol_mismatches{ale_default_maximum_symbol_mismatches};

    // Which decoder runs. See Ale2GEngine.
    Ale2GEngine engine{Ale2GEngine::soft};

    // Estimate and subtract a per-tone background before any tone energy is used, for
    // both symbol timing and demodulation. See tone_background.hpp: this is what makes
    // a carrier parked on one of the eight ALE tones survivable rather than fatal.
    // Enabled by default; the excess-power guard limits changes when no bin carries
    // persistent interference. This does not guarantee recovery under arbitrary CW.
    bool remove_tone_background{true};
};

} // namespace modem::m141
