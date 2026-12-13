// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

#include "modem/common/convert.hpp"
#include "modem/common/status.hpp"
#include "modem/common/types.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <numeric>

// =============================================================================
// cir_equalizer.hpp - model-based equalizer (estimate the CIR, SOLVE the MMSE-DFE)
// =============================================================================
// Measure the T/2 channel impulse response from probes by regularized least squares
// (two polyphase problems), then SOLVE the finite-length MMSE-DFE from it - the
// data-symbol filter is computed, not adapted (stronger than gradient adaptation on
// fast-fading dispersive HF: a short probe overdetermines the channel but not the
// equalizer). cir_cholesky_solve / make_cir_layout / cir_tap_index are also the
// numerical core of turbo_equalizer's per-symbol LMMSE solve.
//
// Build gating: the solvers in this file compile in EVERY target, but the engines
// that call them - the receiver's runtime-selectable cir_mmse (model-based) body
// equalizer and the whole-burst turbo engine - are host-only, gated by the
// M110_BODY_RECEIVER_CIR_ENGINE build option (default ON for the native/host
// target, OFF for embedded targets, which omit the ~14 KiB workspace). See
// core/CMakeLists.txt and core/receiver.hpp. On an embedded build these helpers
// are therefore reachable only through code that is itself compiled out.
//
// Teaching walkthrough: modem/m110a/receiver-core-equalizer-explainer.md
// Turbo engine (the whole-burst caller, its per-frame anchor noise scalar, and the
// opt-in tuning levers): modem/m110a/turbo-equalizer-and-burst-decoder-explainer.md.
// The detailed design rationale continues in the block comment below.
// =============================================================================

namespace modem::common
{

// Channel-estimate equalization. The probe-trained
// gradient DFE fails on fast-fading dispersive channels for a structural
// reason: a 20-symbol probe cannot converge a 46-tap equalizer, but it
// overdetermines the ~13-tap T-spaced channel. These helpers estimate the
// composite T/2 channel impulse response from known symbols by regularized
// least squares (split into two independent T-spaced polyphase problems)
// and compute the finite-length MMSE decision-feedback equalizer from the
// estimate, so the data-symbol filter is solved, not adapted.

// Composite T/2 CIR support: taps c[q], q in [-Qpre, Qpost], relative to
// each symbol's cursor sample. Qpre covers the raised-cosine precursor
// tails; Qpost covers the delayed path plus its tails and is bounded by the
// feedforward geometry.
inline constexpr std::size_t cir_precursor_taps = 4U;
inline constexpr std::size_t cir_maximum_taps = 32U;
inline constexpr std::size_t cir_polyphase_taps = cir_maximum_taps / 2U;
// Rows per polyphase: the preamble seed span (48 symbols) bounds it.
inline constexpr std::size_t cir_maximum_rows = 48U;
inline constexpr std::size_t cir_preamble_seed_symbols = 48U;

// One polyphase weighted least-squares problem: observation x_s against a
// row of known (or decided) unit-modulus symbols, weighted by decision
// reliability. The caller owns row construction because it owns the
// framing, the scrambler walk, and the decision history.
template <std::size_t TapsPerPolyphase, std::size_t Rows> struct CirPolyphaseProblemT
{
    static constexpr std::size_t taps_capacity = TapsPerPolyphase;
    static constexpr std::size_t rows_capacity = Rows;
    std::array<IQSample, Rows> observations{};
    std::array<std::array<IQSample, TapsPerPolyphase>, Rows> regressors{};
    std::array<float, Rows> weights{};
    std::size_t rows{};
    std::size_t taps{};
};

// The Rev B geometry (unchanged type, unchanged solver below).
using CirPolyphaseProblem = CirPolyphaseProblemT<cir_polyphase_taps, cir_maximum_rows>;

// Scratch for the Hermitian solves (the largest is Nf x Nf complex).
template <std::size_t Capacity> struct CirSolveScratchT
{
    static_assert(Capacity > 0U);
    std::array<IQSample, Capacity * Capacity> matrix{};
    std::array<IQSample, Capacity> vector{};
};

using CirSolveScratch = CirSolveScratchT<cir_maximum_taps>;
static_assert(sizeof(CirSolveScratch) == (cir_maximum_taps * cir_maximum_taps + cir_maximum_taps) * sizeof(IQSample));

// Polyphase lag layout for a feedforward geometry: CIR support
// [-precursor, postcursor] around the cursor sample, split into the two
// T-spaced sub-channels. Shared by the receiver's preamble channel-fit
// search, the cir_mmse block walk and the turbo engine so all
// three index one T/2 CIR the same way (integer arithmetic only).
struct CirLayout
{
    std::ptrdiff_t even_first_lag{};
    std::ptrdiff_t odd_first_lag{};
    std::size_t even_taps{};
    std::size_t odd_taps{};
    std::size_t precursor{};
    std::size_t postcursor{};
    std::size_t support{};

    // The even sub-channel's advance in T/2 taps: half the precursor. Named so the
    // psp_channel and frame_sequence_detector walks share the one derivation instead
    // of repeating precursor / 2U.
    [[nodiscard]] constexpr std::size_t even_advance() const noexcept { return precursor / 2U; }
};

[[nodiscard]] CirLayout make_cir_layout(std::size_t feedforward_taps, std::size_t precursor) noexcept;

// WP-shared CIR-fit scalars, so the six-plus receiver/turbo/frame-equalizer sites share
// one derivation each instead of repeating the formula with a hand cast of the support.
//
// Residual degrees of freedom: rows minus the (exact) support count, floored at 6 so the
// noise estimate never divides by a tiny or negative number. retention defaults to 1 (the
// shipped sites); a caller that retains only part of the support scales it. Byte-exact with
// the shipped `std::max(rows - static_cast<float>(support), 6.0F)` at retention 1.
inline constexpr float cir_minimum_residual_dof = 6.0F;

[[nodiscard]] constexpr float cir_residual_dof(float rows, std::size_t support, float retention = 1.0F) noexcept
{
    return std::max(rows - as_real(support) * retention, cir_minimum_residual_dof);
}

// Noise inflation from finite support: 1 + support / denominator. The denominator is the
// caller's (e.g. 2 * mean_rows), so the operation order matches the shipped expression
// `1.0F + static_cast<float>(support) / denominator` exactly.
[[nodiscard]] constexpr float cir_noise_inflation(std::size_t support, float denominator) noexcept
{
    return 1.0F + as_real(support) / denominator;
}

// Scatter/gather between one polyphase tap vector (indexed by lag order)
// and the assembled T/2 CIR (indexed q + precursor).
[[nodiscard]] std::size_t cir_tap_index(const CirLayout& layout, bool even, std::size_t lag_index) noexcept;

// In-place lower Cholesky factorization and solve of the Hermitian system
// held row-major in matrix (dimension x dimension active); the solution
// overwrites rhs. Returns a not-positive-definite Status when a pivot collapses
// (not above pivot_floor), so the caller can raise its diagonal jitter and rebuild;
// Status, not a bare bool, so a failed solve rides the same error channel as the
// rest of the library. Exposed for the turbo engine's per-symbol LMMSE solve; the
// polyphase and MMSE-DFE solvers above keep their private call path.
[[nodiscard]] Status cir_cholesky_solve(std::span<IQSample> matrix, std::span<IQSample> rhs, std::size_t dimension, float pivot_floor) noexcept;

// Weighted ridge solve of one polyphase problem:
//   minimize sum_s w_s |x_s - r_s^T g|^2 + lambda |g - prior|^2 + epsilon |g|^2
// Writes the solved taps and the post-solve weighted residual energy.
// diagonal_augment (optional; empty = unchanged): a non-negative term added to
// each normal-matrix diagonal entry, one per tap. The turbo engine's
// errors-in-variables channel estimate passes the accumulated soft-regressor
// covariance sum_s w_s v_{s,i} here, so the normal matrix becomes the correct
// expected form E[X^H X] = E[X]^H E[X] + Cov rather than E[X]^H E[X] on the soft
// means alone (which attenuates taps estimated from uncertain symbols).
[[nodiscard]] Status cir_polyphase_solve(const CirPolyphaseProblem& problem, float lambda, float epsilon, std::span<const IQSample> prior, CirSolveScratch& scratch, std::span<IQSample> taps,
                                         float& residual_energy, std::span<const float> diagonal_augment = {}) noexcept;

// Equalizer geometry plus channel support for the MMSE computation.
struct CirMmseGeometry
{
    std::size_t feedforward_taps{};
    std::size_t cursor{};
    std::size_t feedback_taps{};
    std::size_t precursor_taps{};
    std::size_t postcursor_taps{};
};

// Finite-length MMSE-DFE from the T/2 CIR estimate (c indexed q+precursor,
// length precursor+postcursor+1). Conventions match ProbeDfe::output
// exactly: z = sum_t w[t]*window[t] - sum_j b[j]*d[k-j] with plain complex
// products, window cursor-centered and derotated by the carrier ramp. The
// interference term keeps the cursor lag (MMSE, not zero-forcing) and every
// lag the feedback register cannot cancel; the noise term uses the banded
// raised-cosine autocorrelation of the matched-filtered noise, not white
// noise, because the T/2 stream is band-limited. Mandatory diagonal jitter:
// with 25% excess bandwidth roughly a third of the T/2 band carries no
// signal or modeled noise, so the matrix is structurally near-singular.
// noise_variance_effective is supplied by the caller (its N0 term scales the
// coloured-noise covariance and therefore the MMSE/zero-forcing balance). In the
// turbo path this per-frame anchor noise scalar is seeded from the preamble and,
// optionally, tracked upward from the per-frame probe residual when the default-off
// probe_noise_tracking lever is enabled - see the turbo reference linked at the top
// (this and the other tuning levers do NOT change the shipped decode;
// their defaults preserve existing receiver behavior).

// This package compiles the 32-tap solver used by M110A.
// Storage remains caller-owned and fixed at compile time. Channel support is
// bounded by twice the feedforward capacity, as in the original 32-tap solver.
template <std::size_t Capacity>
[[nodiscard]] Status cir_mmse_dfe_solve(std::span<const IQSample> cir, const CirMmseGeometry& geometry, float noise_variance_effective, CirSolveScratchT<Capacity>& scratch,
                                        std::span<IQSample> feedforward, std::span<IQSample> feedback) noexcept;

// Raised-cosine autocorrelation (RRC * RRC, rolloff 0.25) at a half-symbol
// lag; zero at every nonzero even lag (Nyquist), which is why each
// polyphase least-squares problem legitimately sees white noise.
[[nodiscard]] float raised_cosine_autocorrelation_half_lag(std::size_t half_symbol_lag) noexcept;

} // namespace modem::common
