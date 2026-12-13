// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

#include "modem/common/status.hpp"
#include "modem/common/types.hpp"

#include <cstddef>
#include <cstdint>
#include <span>

// =============================================================================
// siso_decoder.hpp - soft-in/soft-out max-log-MAP decoder (turbo FEC engine)
// =============================================================================
// The soft twin of fec.hpp's Viterbi: outputs a per-bit reliability (LLR) and
// accepts a-priori LLRs, so it can serve as the outer decoder of the turbo
// equalizer. The full interface contract is documented on siso_decode_rate_half
// below. Teaching walkthrough: modem/common/fec/fec-and-siso-decoder-explainer.md
// =============================================================================

namespace modem::common
{

// Output saturation: a bit whose value is pinned by the trellis boundary (for
// example the tail under terminate_zero) has one hypothesis unreachable, and
// its posterior is reported as +-siso_llr_limit instead of the sentinel gap.
constexpr float siso_llr_limit = 1.0e6F;

// Workspace sizing helper for siso_decode_rate_half: one 64-float forward
// row per trellis step plus the initial row.
[[nodiscard]] constexpr std::size_t siso_alpha_scratch_size(std::size_t steps) noexcept
{
    return (steps + 1U) * 64U;
}

// Max-log-MAP (max-log BCJR) soft-input/soft-output decoder for the K=7
// rate-1/2 code of ConvolutionalEncoderK7 (generators 133/171 octal, T1
// emitted before T2, newest input bit in state bit 0). It is a drop-in
// replacement for the whole-transmission viterbi_decode_rate_half pass and
// the outer decoder of a turbo equalizer: it accepts a-priori LLRs on the
// CODED bits and emits EXTRINSIC LLRs on the coded bits. The reductions are
// max-log by default (byte-exact with the shipped goldens); the use_log_map
// option below switches them to exact log-MAP (the Jacobian max*), a default-off
// caller opt-in whose effect is mode-dependent and never boundary-moving.
//
// Every soft value is a log-likelihood ratio L = log P(c = 0) / P(c = 1) in
// the fec.hpp sign convention: POSITIVE favors bit 0, NEGATIVE favors bit 1.
// The branch metric is gamma = 0.5 * sum over the two coded bits of
// (c == 0 ? +L : -L) with L = channel + a-priori, so every output is on the
// same LLR scale as the inputs (the 0.5 is what makes the metric log P up to
// a constant). Each coded bit's half term is shifted by a per-step constant
// so that its maximum is zero (an agreeing bit contributes 0, a disagreeing
// one -|L|); the constant cancels exactly in every LLR difference and keeps
// the forward and backward rows within a few LLR units of zero however large
// the inputs are, so a saturated a-priori does not cost its neighbours float
// resolution. Forward and backward metrics are max-combined and each row is
// normalized to a maximum of zero. Unreachable states carry a large negative
// finite sentinel rather than -infinity so no NaN can arise from infinity
// arithmetic; a bit whose value is pinned by the trellis boundary (for
// example the tail under terminate_zero) reports +-siso_llr_limit.
//
// The hard decisions are the maximum-likelihood path's bits wherever no
// exact tie exists, so they agree with viterbi_decode_rate_half on any vector
// without ties. viterbi_decode_rate_half accumulates unnormalized float path
// metrics, so on long low-SNR transmissions its rounding can leave the ML
// path where this decoder (normalized every step) does not; the two engines
// are not guaranteed byte-identical there.
//
// channel_llr:     2 * steps values, T1 then T2 per step.
// apriori_coded:   empty, or 2 * steps a-priori LLRs on the coded bits (same
//                  convention), added to the channel LLRs in the branch
//                  metric.
// extrinsic_coded: empty, or 2 * steps outputs
//                  L_posterior(c) - channel_llr(c) - apriori_coded(c). In
//                  max-log arithmetic that difference equals the same max
//                  taken with the bit's own +-L/2 term removed from the
//                  branch metric, which is how it is computed here, so an
//                  extrinsic is bit-exactly independent of its own input.
// decoded:         steps hard information bits (u_k = 1 when
//                  L_posterior(u_k) < 0).
// info_llr:        empty, or steps outputs: the posterior LLR of each
//                  information bit.
// alpha_scratch:   at least siso_alpha_scratch_size(steps) floats; the
//                  forward metrics are kept for the backward pass, which
//                  itself needs only two 64-float rows on the stack.
// initial_state:   the encoder state at the first step (hard-pinned, like
//                  viterbi_decode_rate_half).
// terminate_zero:  when true the trellis must end in state 0; otherwise the
//                  final state is free (uniform backward initialization).
// use_log_map:     false (default) keeps the max-log reductions above, so every
//                  existing caller and golden vector is byte-for-byte unchanged.
//                  true replaces each state/transition max with the exact
//                  Jacobian max*(a, b) = max(a, b) + log(1 + exp(-|a - b|)) in
//                  the forward, backward, posterior and extrinsic reductions,
//                  i.e. true log-MAP (BCJR). The per-step half-term shift and
//                  per-row normalization factor through max* unchanged, and the
//                  removed-own-half-term extrinsic identity (each coded extrinsic
//                  stays bit-exactly independent of its own input) is preserved.
//                  The turbo engine passes TurboEqualizerOptions::log_map (turbo
//                  lever "log_map", CLI --turbo-log-map, default off) into this
//                  parameter. Development comparisons found that the effect is
//                  mode-dependent and never boundary-moving; it helps the
//                  repetition modes 300/150 and fast fades but hurts the
//                  non-repetition slow-fade modes 600/1200 (whose demapper LLRs
//                  are overconfident, so the max* correction amplifies the
//                  miscalibration). It is a default-off caller opt-in, not an
//                  on-by-default improvement.
//
// Returns invalid_argument for an odd channel_llr count (a malformed input,
// where viterbi_decode_rate_half reports buffer_too_small; the two engines
// deliberately differ on that code), a non-empty apriori_coded whose size
// differs from channel_llr, or a terminated trellis with no valid path;
// buffer_too_small when decoded, alpha_scratch or a non-empty
// extrinsic_coded / info_llr is too small.
[[nodiscard]] Status siso_decode_rate_half(std::span<const float> channel_llr, std::span<const float> apriori_coded, std::span<float> extrinsic_coded, MutableBitSpan decoded,
                                           std::span<float> info_llr, std::span<float> alpha_scratch, std::uint8_t initial_state = 0U, bool terminate_zero = false, bool use_log_map = false) noexcept;

} // namespace modem::common
