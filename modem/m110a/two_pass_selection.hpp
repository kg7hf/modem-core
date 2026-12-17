// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// two_pass_selection - rule C: the product's decode or pass 2's, with no payload knowledge.
// =============================================================================
// The two-pass receiver compares the original and clock-corrected decodes.
// Two candidates for one burst: the product's decode (pass 1,
// today's receiver) and the second pass, decoded from the capture re-sampled onto the
// measured clock. Each brings the receiver's own checks and nothing else:
//  1. an exact EOM beats none;
//  2. then the decoder's re-encode agreement (the fraction TurboIterationReport::
//     decoder_agreement reports, counted over the blocks a decode delivers: AgreementCount
//     in turbo_equalizer.hpp; the FEC's own figure);
//  3. the product wins only on a STRICTLY higher agreement; every other case, a tie
//     included, goes to pass 2.
// Agreements are compared at the thousandth, the resolution the decoder reports them with
// (decoder_agreement=%.3f) and the one the harness compared: each is rounded to the nearest
// thousandth and the rounded values are compared, so a tie is two agreements that round to
// the same thousandth. It is not a band: two agreements less than 0.001 apart can round apart.
// At 75 bps the decoder reports no agreement, so a tie there carries no evidence for either
// copy, and pass 2 goes first only when it did what the first pass could not: read the burst
// on a clock it measured away from nominal (choose_two_pass_without_agreement). A fit of
// the rebuilt burst to the audio was tried as a tie-break and rejected: on the harness's
// first battery (clocks of 250 to 1000 ppm, and clock-free bursts) it chose the product's
// wrong decode in six of six 75 bps misses. Rule C was chosen on that battery, then
// confirmed on two later ones (clocks out to +-6000 ppm, and realistic clocks), where it
// equals the oracle with no miss and no harm. The companion of burst_selection.hpp, which
// chooses the windowed or the whole-burst decode of pass 1. A tie is an unresolved choice, so
// both copies are delivered when they differ, the chosen one first (two_pass_tie_alternate).
//
// Header-only and without a build guard, but its callers (burst_completion.cpp and
// lane_selection.cpp) compile only under M110_BODY_RECEIVER_CIR_ENGINE, so nothing of it
// reaches the embedded build. Explainer: modem/m110a/two-pass-receiver-explainer.md.
// =============================================================================
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <span>

namespace modem::m110a
{

// The agreement's reported resolution: rule C and the threshold compare agreements rounded to it.
inline constexpr float agreement_resolution = 0.001F;

// What a pass's decode says of itself.
struct PassFigure
{
    bool exact_eom{};  // the EOM word read with no bit error
    float agreement{}; // the decoder's re-encode agreement; 0 where it reports none (75 bps)
};

enum class TwoPassChoice : std::uint8_t
{
    product,
    second_pass
};

// -----------------------------------------------------------------------------
// reported_agreement  (an agreement at the resolution the decoder reports it with)
// -----------------------------------------------------------------------------
// 50K view: The agreement at its reported resolution, rounded to the nearest thousandth,
//   the value rule C compares.
// Detailed view: round(agreement / 0.001) * 0.001 in float, std::round taking halves away
//   from zero. Two agreements that round to the same thousandth give the same float and
//   distinct thousandths keep their order, so rule C's strict > on these values compares
//   thousandths: 0.9924 against 0.9921 is a tie (the harness compared the printed %.3f).
// 5th-grade view: Round each score to three decimal places before comparing, the way the
//   scoreboard shows them.
// -----------------------------------------------------------------------------
[[nodiscard]] inline float reported_agreement(float agreement) noexcept
{
    return std::round(agreement / agreement_resolution) * agreement_resolution;
}

// The agreement in thousandths at its reported resolution, for exact comparisons: the same
// rounding as reported_agreement (std::lround, halves away from zero), as an integer.
[[nodiscard]] inline long reported_thousandths(float agreement) noexcept
{
    return std::lround(agreement / agreement_resolution);
}

// The second pass runs only on a weak product: no
// exact EOM, or a re-encode agreement below 0.995 at the reported resolution. Replayed on
// the harness's records (pathsim renders) outside 75 bps, the gate keeps every gain of
// running pass 2 on every burst (exact either way: 1083 of 1100 on the realistic-clock
// battery, 915 of 948 on the first clocked one, 197 of 200 on the large-clock one) and
// spares it 60% of the realistic-clock battery's bursts and 66% of the first's. The wrong
// products that read an exact EOM there reach 0.982, 0.990 and 0.925, so the margin is
// 0.005 (design 9.9). A threshold too low only misses a gain, never a burst; a held-out
// set judges it.
inline constexpr long second_pass_agreement_threshold_thousandths = 995;

// -----------------------------------------------------------------------------
// second_pass_wanted  (the gate: whether the product is weak enough for pass 2)
// -----------------------------------------------------------------------------
// 50K view: True when the product's own checks leave room for pass 2 to gain, so a strong
//   product keeps its output and its timing.
// Detailed view: True when the product read no exact EOM, or when its agreement in
//   thousandths (reported_thousandths) is below second_pass_agreement_threshold_thousandths
//   (995): 0.995 is strong, 0.994 is weak. A figure with no agreement reads 0 and is weak;
//   BurstCompletion skips such a product before this gate (SecondPassSkip::no_agreement).
//   The integers make the comparison exact at the reported resolution.
// 5th-grade view: Only read the letter a second time when the first reading had no proper
//   ending, or its score was below 995 out of 1000.
// -----------------------------------------------------------------------------
[[nodiscard]] inline bool second_pass_wanted(const PassFigure& product) noexcept
{
    return !product.exact_eom || reported_thousandths(product.agreement) < second_pass_agreement_threshold_thousandths;
}

// -----------------------------------------------------------------------------
// choose_two_pass  (rule C)
// -----------------------------------------------------------------------------
// 50K view: Chooses between the product's decode and pass 2's from their own checks alone,
//   with no knowledge of the payload.
// Detailed view: When exactly one of the two read an exact EOM, that one is chosen.
//   Otherwise (both exact, or neither) the product is chosen only when its agreement
//   rounded to the thousandth (reported_agreement) is strictly greater than pass 2's
//   rounded agreement; equal rounded agreements, a higher pass-2 agreement and two zero
//   agreements (75 bps) all choose pass 2.
// 5th-grade view: A reading that ends with the proper sign-off beats one that does not. If
//   both or neither do, the first reading stays only when its score is higher at three
//   decimal places; a tie goes to the second reading.
// -----------------------------------------------------------------------------
[[nodiscard]] inline TwoPassChoice choose_two_pass(const PassFigure& product, const PassFigure& second) noexcept
{
    if (product.exact_eom != second.exact_eom)
    {
        return product.exact_eom ? TwoPassChoice::product : TwoPassChoice::second_pass;
    }
    return reported_agreement(product.agreement) > reported_agreement(second.agreement) ? TwoPassChoice::product : TwoPassChoice::second_pass;
}

// -----------------------------------------------------------------------------
// two_pass_tie  (rule C's unresolved case)
// -----------------------------------------------------------------------------
// 50K view: Whether rule C chose with nothing to choose on: the two candidates' own checks
//   are equal, and its choice of pass 2 is the tie rule, not a preference.
// Detailed view: A tie is the same EOM tier (both exact, or neither) and agreements that round
//   to the same thousandth (reported_thousandths). Every 75 bps case with the EOM tiers equal
//   is one, since neither pass reports an agreement there. choose_two_pass gives a tie to
//   pass 2; at 75 bps choose_two_pass_without_agreement gives it to the product unless pass 2
//   read the burst on a clock of its own.
// 5th-grade view: Both readings scored the same, so picking one was a coin toss.
// -----------------------------------------------------------------------------
[[nodiscard]] inline bool two_pass_tie(const PassFigure& product, const PassFigure& second) noexcept
{
    return product.exact_eom == second.exact_eom && reported_thousandths(product.agreement) == reported_thousandths(second.agreement);
}

// Half the transmit clock search's finest step (0.1 ppm, transmit_clock.cpp). The search moves
// the ratio in whole steps from its start, and the nominal clock is the start it reads a
// clock-free burst from, so a reading this far from nominal is at least one step off it.
inline constexpr double clock_moved_bound_ppm = 0.05;

// -----------------------------------------------------------------------------
// second_pass_moved_clock  (whether pass 2 read the burst on a clock of its own)
// -----------------------------------------------------------------------------
// 50K view: True when pass 2's measured transmit clock is off the nominal clock, so the audio
//   it decoded was re-sampled onto a clock the first pass never ran on.
// Detailed view: |clock_error_ppm| >= clock_moved_bound_ppm (0.05, half the search's 0.1 ppm
//   step). A clock-free burst reads exactly 0 (the 19 Table 10.1 75L ties of gate); the
//   drifting P29b mod75 ties read 250 to 500 ppm. A reading that did not converge never gets
//   this far: pass 2 does not run on it (prepare_second_pass).
// 5th-grade view: Did the second reading play the recording at a different speed?
// -----------------------------------------------------------------------------
[[nodiscard]] inline bool second_pass_moved_clock(double clock_error_ppm) noexcept
{
    return std::abs(clock_error_ppm) >= clock_moved_bound_ppm;
}

// -----------------------------------------------------------------------------
// choose_two_pass_without_agreement  (rule C where the decoder reports no agreement: 75 bps)
// -----------------------------------------------------------------------------
// 50K view: Rule C at 75 bps, where every case with the EOM tiers equal is a tie (two_pass_tie)
//   with no figure to settle it. A tie carries no evidence, so pass 2 goes first only when it
//   did what the first pass could not (second_pass_moved_clock: it re-sampled the burst onto a
//   clock it measured off nominal); otherwise the product goes first. An exact EOM against
//   none is choose_two_pass's.
// Detailed view: On a tie with second_moved_clock false, the product; else choose_two_pass. In
//   gate the ties whose copies differed split by clock: at nominal (Table 10.1 75L, the development capture set's
//   rows_75L_moderate) the product was right in 19 of 21, off nominal (P29b mod75, 250 to
//   500 ppm) pass 2 in 11 of 11. The other copy still follows as an alternate
//   (two_pass_tie_alternate), so only the order changes.
// 5th-grade view: When two readings at the slow speed tie, trust the first; when the second
//   reading corrected the speed, trust it.
// -----------------------------------------------------------------------------
[[nodiscard]] inline TwoPassChoice choose_two_pass_without_agreement(const PassFigure& product, const PassFigure& second, bool second_moved_clock) noexcept
{
    if (two_pass_tie(product, second) && !second_moved_clock)
    {
        return TwoPassChoice::product;
    }
    return choose_two_pass(product, second);
}

// -----------------------------------------------------------------------------
// two_pass_tie_alternate  (whether rule C's other copy is delivered too)
// -----------------------------------------------------------------------------
// 50K view: The delivery rule for an unresolved choice: every
//   distinct candidate goes out, the preferred one first. On a rule C tie the copy not chosen
//   follows the chosen one as an alternate when its octets differ; anywhere else only the
//   chosen copy goes out, as before.
// Detailed view: True on a tie (two_pass_tie) whose two payloads differ in any octet or in
//   length. Equal payloads are one message: a second copy would add nothing downstream.
// 5th-grade view: When the coin toss decided it, mail both versions, the toss's winner first,
//   unless they say the same thing.
// -----------------------------------------------------------------------------
[[nodiscard]] inline bool two_pass_tie_alternate(const PassFigure& product, std::span<const std::uint8_t> product_octets, const PassFigure& second,
                                                 std::span<const std::uint8_t> second_octets) noexcept
{
    return two_pass_tie(product, second) && !std::ranges::equal(product_octets, second_octets);
}

} // namespace modem::m110a
