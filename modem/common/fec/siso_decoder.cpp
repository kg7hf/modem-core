// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

/*
================================================================================
siso_decoder.cpp - soft-in/soft-out (max-log-MAP / BCJR) decoder
================================================================================

WHAT THIS FILE IS
-----------------
The SOFT decoder for the same K=7 rate-1/2 code as fec.cpp. Where Viterbi outputs
hard bits, this outputs a RELIABILITY (an LLR) for every bit and accepts a-priori
reliabilities as input. That two-way soft interface is what makes turbo iteration
possible: it is the outer decoder of the turbo equalizer.

  INPUT  : channel LLRs (T1 before T2, + favors 0) + optional a-priori LLRs on the
           coded bits.
  OUTPUT : hard information bits, + optional posterior info LLRs and EXTRINSIC coded
           LLRs (each independent of its own input).
  DEPENDS: fec.hpp (builds its branch table from ConvolutionalEncoderK7 so the soft
           and hard engines share one code definition).

ALGORITHM (max-log-MAP)
-----------------------
  gamma = 0.5 * sum_c (c==0 ? +L : -L), L = channel + a-priori, half-terms shifted so
  the max is 0. Forward alpha (max over predecessors), backward beta (max over
  successors), fused output pass. Posterior LLR = max_{bit=0} - max_{bit=1} of
  alpha+gamma+beta; the coded EXTRINSIC removes that bit's own +-L/2 term so it is
  bit-exactly independent of its own input (the turbo "don't echo yourself" rule).
  Rows normalized to max 0 each step; unreachable states use a large FINITE negative
  sentinel (never -inf) so no NaN can arise.

  MAX-LOG vs EXACT LOG-MAP: the reductions above are max-log by default. Passing
  use_log_map=true swaps every max for the exact-MAP Jacobian
  max*(a,b) = max(a,b) + log(1 + exp(-|a-b|)); the per-step half-term shift and the
  per-row max->0 normalization are additive constants that pass through max* unchanged,
  and the removed-own-half-term extrinsic identity still holds. Shipped default is
  max-log (byte-exact goldens). The log-MAP effect is a default-off, opt-in turbo lever
  (TurboEqualizerOptions::log_map): mode-dependent and never boundary-moving; it helps
  the repetition modes 300/150 and fast fades but slightly regresses 600/1200 at slow
  fade. See the header's use_log_map contract.

  The full interface contract is documented in siso_decoder.hpp.

WORKED EXAMPLE / DEEP DIVE
--------------------------
    modem/common/fec/fec-and-siso-decoder-explainer.md
================================================================================
*/

#include "modem/common/fec/siso_decoder.hpp"

#include "modem/common/fec/convolutional_k7.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>

namespace modem::common
{
constexpr std::size_t state_count = 64U;
constexpr std::size_t register_count = 2U * state_count;
// Unreachable-state sentinel. Every alpha and beta row is renormalized to a
// maximum of zero, so reachable metrics stay within a few branch magnitudes
// of zero; a float this large absorbs any such addition exactly, so a
// sentinel plus a branch metric is still the sentinel, and no -infinity
// arithmetic (and therefore no NaN) ever happens. Anything below the
// threshold is unreachable.
constexpr float unreachable_metric = -1.0e30F;
constexpr float unreachable_threshold = 0.5F * unreachable_metric;

struct StepMetrics
{
    // half_t1[t] is the log-domain contribution of coded bit T1 taking value
    // t (likewise half_t2): the +-L/2 pair shifted by -|L|/2 so that its
    // maximum is zero, i.e. 0 for the value the LLR favors and -|L| for the
    // other. The shift is a per-step constant that cancels exactly in every
    // LLR difference; it keeps the forward and backward rows within a few
    // LLR units of zero however large the inputs are, so a saturated
    // a-priori (+-siso_llr_limit) does not round its neighbours' metrics at
    // the float resolution of 1e6 (0.0625) before the row normalization.
    // gamma[pair] is the sum of the two half terms for the branch whose
    // expected pair is t1 | (t2 << 1).
    std::array<float, 2> half_t1{};
    std::array<float, 2> half_t2{};
    std::array<float, 4> gamma{};
};

// -----------------------------------------------------------------------------
// step_metrics  (branch metric with the max-log half-term shift)
// -----------------------------------------------------------------------------
// 50K view: Turn the two coded-bit LLRs of one step into the four branch metrics.
// Detailed view: half_t[c] = min(+-L, 0) is the +-L/2 pair shifted so its max is 0
//   (0 for the value the LLR favors, -|L| for the other). gamma[pair] = half_t1 +
//   half_t2. The per-step shift cancels exactly in every LLR difference but keeps the
//   alpha/beta rows within a few LLR units of zero, so a saturated a-priori (+-1e6)
//   does not round its neighbours before row normalization.
// 5th-grade view: Score each possible pair of check-sounds; give the favored value a
//   0 and the other a penalty, on a scale that never blows up.
// -----------------------------------------------------------------------------
static StepMetrics step_metrics(float llr_t1, float llr_t2) noexcept
{
    StepMetrics metrics;
    metrics.half_t1 = {std::min(llr_t1, 0.0F), std::min(-llr_t1, 0.0F)};
    metrics.half_t2 = {std::min(llr_t2, 0.0F), std::min(-llr_t2, 0.0F)};

    for (std::size_t pair = 0U; pair < metrics.gamma.size(); ++pair)
    {
        metrics.gamma[pair] = metrics.half_t1[pair & 1U] + metrics.half_t2[(pair >> 1U) & 1U];
    }

    return metrics;
}

static void normalize_row(std::span<float> row) noexcept
{
    const auto maximum = *std::ranges::max_element(row);

    for (auto& metric : row)
    {
        metric -= maximum;
    }
}

static float clamp_llr(float value) noexcept
{
    return std::clamp(value, -siso_llr_limit, siso_llr_limit);
}

// -----------------------------------------------------------------------------
// siso_decode_rate_half  (max-log-MAP, or exact log-MAP when use_log_map)
// -----------------------------------------------------------------------------
// 50K view: The soft engine. Outputs a per-bit posterior LLR + coded extrinsics and
//   accepts a-priori LLRs - the turbo interface. Full contract in siso_decoder.hpp.
// Detailed view: Build the branch table from ConvolutionalEncoderK7. FORWARD pass:
//   alpha_{k+1}(s') = max over predecessors of alpha_k(s) + gamma, every row kept,
//   normalized to max 0. BACKWARD pass fused with OUTPUT: beta_k(s) = max over
//   successors of gamma + beta_{k+1}; posterior(u) = max_{bit=0}(alpha+gamma+beta) -
//   max_{bit=1}(...); coded extrinsic = the same max with that bit's own +-L/2 term
//   REMOVED (bit-exactly independent of its own input). Finite sentinel, no -inf.
// 5th-grade view: Walk the maze forwards and backwards; for each digit compare the
//   best route where it's 0 vs. 1 - and when reporting a check-sound's confidence,
//   leave out that sound's own incoming hint.
// -----------------------------------------------------------------------------
Status siso_decode_rate_half(std::span<const float> channel_llr, std::span<const float> apriori_coded, std::span<float> extrinsic_coded, MutableBitSpan decoded, std::span<float> info_llr,
                             std::span<float> alpha_scratch, std::uint8_t initial_state, bool terminate_zero, bool use_log_map) noexcept
{
    if ((channel_llr.size() & 1U) != 0U)
    {
        return {StatusCode::invalid_argument, "SISO channel LLR count must be even"};
    }

    // Reduction combiner. max-log uses a plain max; log-MAP (BCJR) adds the
    // Jacobian correction log(1 + exp(-|a - b|)), negligible beyond a few LLR
    // units (skipped past 30 to spare the exp and to leave the -1e30
    // unreachable sentinel exactly at max). The per-step shift and per-row
    // normalization are additive constants, which max* passes through
    // unchanged, so both stay valid.
    const auto combine = [use_log_map](float a, float b) noexcept -> float
    {
        const auto high = std::max(a, b);

        if (!use_log_map)
        {
            return high;
        }

        const auto delta = high - std::min(a, b);
        return delta > 30.0F ? high : high + std::log1p(std::exp(-delta));
    };

    if (!apriori_coded.empty() && apriori_coded.size() != channel_llr.size())
    {
        return {StatusCode::invalid_argument, "SISO a-priori LLR count does not match the channel LLRs"};
    }

    const auto steps = channel_llr.size() / 2U;

    if (decoded.size() != steps || alpha_scratch.size() < siso_alpha_scratch_size(steps) || (!extrinsic_coded.empty() && extrinsic_coded.size() < channel_llr.size()) ||
        (!info_llr.empty() && info_llr.size() < steps))
    {
        return {StatusCode::buffer_too_small, "SISO buffers do not match trellis length"};
    }

    // Branch table from the encoder itself: register value (previous << 1) |
    // input maps to the expected pair t1 | (t2 << 1); the next state is the
    // low six bits of the register.
    std::array<std::uint8_t, register_count> branch_pairs{};

    for (std::size_t register_value = 0U; register_value < register_count; ++register_value)
    {
        ConvolutionalEncoderK7 encoder(static_cast<std::uint8_t>(register_value >> 1U));
        const auto pair = encoder.push(static_cast<std::uint8_t>(register_value & 1U));
        branch_pairs[register_value] = static_cast<std::uint8_t>(pair.t1 | (pair.t2 << 1U));
    }

    const auto metrics_for = [&](std::size_t step) noexcept
    {
        const auto t1 = step * 2U;
        const auto t2 = t1 + 1U;
        return apriori_coded.empty() ? step_metrics(channel_llr[t1], channel_llr[t2]) : step_metrics(channel_llr[t1] + apriori_coded[t1], channel_llr[t2] + apriori_coded[t2]);
    };
    const auto alpha_row = [&](std::size_t step) noexcept { return alpha_scratch.subspan(step * state_count, state_count); };
    // Forward pass: alpha_{k+1}(s') = max over the two predecessors of
    // alpha_k(s) + gamma_k(s -> s'), every row kept for the backward pass.
    auto first_row = alpha_row(0U);
    std::ranges::fill(first_row, unreachable_metric);
    first_row[initial_state & 0x3FU] = 0.0F;

    for (std::size_t step = 0U; step < steps; ++step)
    {
        const auto metrics = metrics_for(step);
        const auto current = alpha_row(step);
        auto next = alpha_row(step + 1U);
        std::ranges::fill(next, unreachable_metric);

        for (std::size_t previous = 0U; previous < state_count; ++previous)
        {
            if (current[previous] <= unreachable_threshold)
            {
                continue;
            }

            for (std::size_t bit = 0U; bit < 2U; ++bit)
            {
                const auto register_value = (previous << 1U) | bit;
                const auto next_state = register_value & 0x3FU;
                next[next_state] = combine(next[next_state], current[previous] + metrics.gamma[branch_pairs[register_value]]);
            }
        }

        normalize_row(next);
    }

    if (terminate_zero && alpha_row(steps)[0] <= unreachable_threshold)
    {
        return {StatusCode::invalid_argument, "no valid SISO path"};
    }

    // Backward pass fused with the output pass: beta_k(s) = max over the two
    // successors of gamma_k(s -> s') + beta_{k+1}(s'), and every posterior is
    // the max over transitions with the bit at 0 of alpha + gamma + beta minus
    // the same max with the bit at 1. The coded-bit extrinsics use the branch
    // metric with the bit's own +-L/2 term removed (see the header).
    std::array<float, state_count> beta_next{};
    std::array<float, state_count> beta_current{};

    if (terminate_zero)
    {
        beta_next.fill(unreachable_metric);
        beta_next[0] = 0.0F;
    }

    for (std::size_t step = steps; step > 0U; --step)
    {
        const auto index = step - 1U;
        const auto metrics = metrics_for(index);
        const auto alpha = alpha_row(index);
        std::array<float, 2> max_info{unreachable_metric, unreachable_metric};
        std::array<float, 2> max_extrinsic_t1{unreachable_metric, unreachable_metric};
        std::array<float, 2> max_extrinsic_t2{unreachable_metric, unreachable_metric};
        beta_current.fill(unreachable_metric);

        for (std::size_t previous = 0U; previous < state_count; ++previous)
        {
            for (std::size_t bit = 0U; bit < 2U; ++bit)
            {
                const auto register_value = (previous << 1U) | bit;
                const auto pair = branch_pairs[register_value];
                const auto t1 = static_cast<std::size_t>(pair & 1U);
                const auto t2 = static_cast<std::size_t>((pair >> 1U) & 1U);
                const auto gamma = metrics.gamma[pair];
                const auto beta = beta_next[register_value & 0x3FU];
                beta_current[previous] = combine(beta_current[previous], gamma + beta);
                const auto base = alpha[previous] + beta;
                max_info[bit] = combine(max_info[bit], base + gamma);
                max_extrinsic_t1[t1] = combine(max_extrinsic_t1[t1], base + metrics.half_t2[t2]);
                max_extrinsic_t2[t2] = combine(max_extrinsic_t2[t2], base + metrics.half_t1[t1]);
            }
        }

        const auto posterior = clamp_llr(max_info[0] - max_info[1]);
        decoded[index] = posterior < 0.0F ? 1U : 0U;

        if (!info_llr.empty())
        {
            info_llr[index] = posterior;
        }

        if (!extrinsic_coded.empty())
        {
            extrinsic_coded[index * 2U] = clamp_llr(max_extrinsic_t1[0] - max_extrinsic_t1[1]);
            extrinsic_coded[index * 2U + 1U] = clamp_llr(max_extrinsic_t2[0] - max_extrinsic_t2[1]);
        }

        normalize_row(beta_current);
        beta_next = beta_current;
    }

    return Status::success();
}

} // namespace modem::common
