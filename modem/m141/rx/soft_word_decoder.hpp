// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

#include "modem/m141/fec/word_coding.hpp"
#include "modem/m141/profiles/ale_2g_profile.hpp"
#include "modem/m141/rx/tone_detector.hpp"

#include <cstdint>
#include <span>

// =============================================================================
// soft_word_decoder.hpp - the soft-decision 2G ALE word receive path
// =============================================================================
// The soft mirror of ale_decode_word(). Same chain, but carrying confidence instead
// of decisions all the way to the code:
//
//   49 symbols of per-bit LLRs
//     -> SOFT COMBINING of the three copies  (add the LLRs; do not vote)
//     -> de-interleave (even -> word A, odd -> word B)
//     -> re-invert word B's check-bit LLRs (negate them)
//     -> maximum-likelihood Golay decode of each half
//
// Where the margin comes from. The hard path's 2/3 majority vote is the lossiest step
// in the whole receiver: three graded observations of a bit collapse to one bit, and
// all the magnitude is discarded. Two weak-but-agreeing copies outvote one strong,
// correct one. Adding LLRs is the optimal combination of independent observations of
// the same bit, so a confident copy can overrule two doubtful ones - and the result
// feeds an ML decoder that is itself not limited to Golay's hard t = 3 radius.
// Recovery depends on the channel and LLR model; measure gain under the intended conditions.
//
// THE CHAIN IS SPLIT IN TWO on purpose. `ale_word_frame_llrs` stops at the 49 combined
// frame-bit LLRs, and `ale_decode_frame_llrs` takes it from there. That seam is what
// lets the receiver ACCUMULATE evidence across repeated words before decoding - a
// sounding can repeat a word across a fade longer than one word. Combining compatible
// repetitions makes those later observations available to the same Golay decoder.
//
// Allocation-free: fixed-extent spans and small local arrays only.
// =============================================================================

namespace modem::m141
{

// Stage 1: 49 received symbols -> the 49 combined frame-bit LLRs.
//
// Does the intra-word work: one noise scale for the whole word (so LLRs from different
// symbols are comparable), per-symbol bit LLRs, then addition of the three copies.
// `vote_disagreements` reports the sign disagreements over the 48 coded bits, the
// A.5.4.1.1 coarse BER, so the LQA figure stays comparable with the hard path.
void ale_word_frame_llrs(std::span<const Ale2GToneEnergies, ale_symbols_per_word> symbols, std::span<float, ale_frame_bit_count> llrs, std::uint8_t& vote_disagreements) noexcept;

// Stage 2: frame-bit LLRs -> the decoded word.
//
// De-interleaves, re-inverts word B's check-bit LLRs and ML-decodes both halves. Takes
// LLRs from ONE word or from several accumulated ones - it cannot tell the difference,
// which is exactly why cross-word combining costs nothing here.
//
// `errors_a`/`errors_b` report the Hamming distance from the hard decision to the
// chosen codeword (the analogue of the hard decoder's corrected-error count; it may
// legitimately exceed 3, which is the point). `valid` is always true: ML decoding
// always yields a codeword, so the receiver's residual and vote discriminators judge it.
[[nodiscard]] Ale2GDecodedWord ale_decode_frame_llrs(std::span<const float, ale_frame_bit_count> llrs, std::uint8_t vote_disagreements) noexcept;

// The two stages together: soft-decision decode of one received word.
[[nodiscard]] Ale2GDecodedWord ale_decode_word_soft(std::span<const Ale2GToneEnergies, ale_symbols_per_word> symbols) noexcept;

} // namespace modem::m141
