// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// lane_selection - the two-lane receiver's choice between the lanes' burst products
// Lane A tracks
// the symbol clock, lane B holds it; each keeps its own windowed product while the burst
// is held, and at the burst's end: identical products deliver once; products that differ
// are judged, with the second pass run from each lane's product as further candidates
// (D5), by the re-encode screen with every candidate scored on every lane's received
// symbols (a correct candidate scored on the worse lane's stream reads lower than a
// wrong one on the better stream, and with equal-power multipath the walking lane's
// symbols are the degraded ones by construction). The candidate today's single-lane
// receiver delivers (the arbitrated windows, or the whole-burst decode, or its second
// pass) is preferred: a strong one (an exact EOM and an agreement at or over 0.995, the
// single lane's own pass-2 line) is delivered as it is and nothing is judged; a
// consistent one (over the screen's line) is delivered first, the screen's tie group
// after it; only a suspect one yields the first delivery to a candidate the screen
// separates past its measured repeatability (lane_screen_tie_margin). Within the margin
// candidates tie, and a tie delivers every tied candidate, the preferred first (the
// no-harm rule: a burst whose single-lane result the downstream check verifies is never
// delivered worse), the rest ordered by the pooled agreement where the screen calls one
// of them consistent, then by the EOM state, the last tie-break because an exact EOM is
// not evidence of an exact payload (231942Z: five variants, 68 octets, a 0-error EOM,
// four different payloads). The downstream check keeps the good one (per-message
// digests; "ties downstream", two-pass-receiver.md).
// =============================================================================
#pragma once

#if M110_BODY_RECEIVER_CIR_ENGINE

#include "modem/common/types.hpp"
#include "modem/m110a/body_waveform.hpp"
#include "modem/m110a/reencode_screen.hpp"
#include "modem/m110a/turbo_equalizer.hpp"
#include "modem/m110a/window_arbiter.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace modem::m110a
{

enum class LaneRule : std::uint8_t
{
    none,         // the selection did not run (one lane, or no complete product)
    single,       // one candidate is complete and the others are not: it is the product
    identical,    // the lanes' products are the same octets
    strong,       // the single lane's product is strong (an exact EOM, an agreement at or over 0.995): delivered as it is, nothing judged
    consistent,   // the single lane's product reads consistent on the screen: delivered first, the screen's tie group after it
    screen,       // the single lane's product is suspect, and the screen separated the winner from the rest by more than the margin
    agreement,    // a tie, with a consistent candidate: the pooled agreement orders it
    eom,          // a tie the agreement did not order: the EOM state did
    both_suspect, // a tie with no candidate over the screen's consistency line: all delivered, whatever the agreement says
    unresolved,   // a tie nothing ordered: every tied candidate is delivered
};

// Where a candidate came from: a lane's windowed product, the selection's whole-burst
// decode, or the second pass run from one of those as its reference (D5).
enum class LaneSource : std::uint8_t
{
    primary,             // lane A's windowed product
    second,              // lane B's
    mixed,               // the arbitrated windows: the single lane's windowed product
    whole_burst,         // the selection's whole-burst decode of the capture (short-interleave bursts)
    primary_whole,       // one whole turbo decode over lane A's buffered symbols (the offline path, in the class)
    second_whole,        // the same over lane B's
    second_stream,       // lane B's stream's own decoded payload (its DFE and Viterbi path, decode_payload)
    best_pass,           // the second pass from the best candidate of the burst's end
    product_pass,        // the second pass from today's product (what the single lane runs)
    product_stream_pass, // the same reference decoded the offline way: a held stream feeding one turbo window (lane_stream_pass)
};

// Which stream's score is a candidate's figure: its best across the lanes' streams, or
// its score on the stream whose probes the channel fit explains better. Both are
// measured; the plan picks the one that separates 231942Z and the 3a set better.
enum class LaneScreenFigure : std::uint8_t
{
    best_stream,
    probe_fit_stream,
    // The score on the lanes' stream pass's symbols (the clock-corrected stream, the one
    // that does not walk) whenever that stream ran, else the best of the lanes' streams.
    pass_stream,
};

// The most candidates one burst puts through the selection: the two lanes' products, the
// arbitrated windows, the whole decode over each lane's symbols, lane B's stream's own
// payload, the whole-burst decode, and the second pass from the best candidate and from
// today's product.
inline constexpr std::size_t lane_candidate_limit = 10U;

// The screen's tie margin. The same candidate scored on the two lanes' streams moved by
// a median 0.013 and a 95th percentile 0.086 over the day-one bank's 100 screened pairs
// in development tests; a 0.02 margin sat inside that noise (16 of 42 judged bursts,
// one wrong pick at 0.054). A difference under the 95th percentile is a tie.
inline constexpr float lane_screen_tie_margin = 0.09F;

struct LaneSelectionOptions
{
    LaneScreenFigure figure{LaneScreenFigure::best_stream};
    float screen_margin{lane_screen_tie_margin};
    ReencodeScreenOptions screen{};
    // The gate's switch: every judged candidate follows the order (after the ones the
    // rules deliver), so a replay can judge the candidates the rules withheld.
    bool deliver_all{};
};

// One product as a candidate.
struct LaneCandidate
{
    std::span<const std::uint8_t> octets{};
    bool complete{}; // this lane decoded every emitted window
    bool exact_eom{};
    AgreementCount agreement{};
    LaneSource source{LaneSource::primary};
};

// One lane's received symbols for the screen.
struct LaneSymbols
{
    std::span<const ::modem::common::IQSample> on_time_body{}; // from the lane's first body symbol, one per symbol
    float training_frequency_hz{};
    std::size_t delay_spread_symbols{};
};

// A candidate's screen figures: on its own lane's stream, on the other's, the best of
// the two, the one on the stream the probes fit better, and the one the options pick.
// A candidate the second pass made has no stream of its own: on_own is its score on the
// stream of the lane it was rebuilt from.
struct LaneScore
{
    bool measured{}; // on at least one stream (the primary's stream ends at its loss of lock)
    double on_own{};
    double on_other{};
    double best{};
    double on_probe_fit_stream{};
    // The score on the third stream, the lanes' stream pass's clock-corrected symbols
    // (streams[2], when the host gave one): recorded for every judged candidate.
    bool pass_stream_measured{};
    double on_pass_stream{};
    double figure{};
};

// Blocks [first, last) where the candidates differ.
struct BlockRange
{
    std::size_t first{};
    std::size_t last{};
};

struct LaneSelection
{
    static constexpr std::size_t range_limit = 8U;
    bool ran{};
    LaneRule rule{LaneRule::none};
    ReceiveLane winner{ReceiveLane::primary}; // the lane the winner was decoded or rebuilt from
    bool deliver_both{};                      // more than the winner is delivered (a tie)
    std::size_t candidates{};                 // how many were given
    std::size_t judged{};                     // how many the screen judged: the complete, distinct ones
    // By candidate index as given (0 the primary lane's product, 1 the second lane's).
    std::array<LaneScore, lane_candidate_limit> scores{};
    std::array<LaneSource, lane_candidate_limit> sources{};
    std::array<std::size_t, lane_candidate_limit> octets{};
    std::array<std::uint64_t, lane_candidate_limit> hashes{};
    std::array<bool, lane_candidate_limit> duplicate{}; // the same octets as an earlier candidate: judged once
    std::array<bool, lane_candidate_limit> exact_eom{};
    // Strong by main's own definition (an exact EOM and an agreement at or over 0.995), counted
    // over every copy of the same octets: inside a tie a strong candidate leads over any
    // non-strong one, main included; between strong ones the
    // no-harm order stands.
    std::array<bool, lane_candidate_limit> strong{};
    std::array<float, lane_candidate_limit> agreement{}; // each candidate's pooled agreement ratio
    std::size_t delivered_by_rule{};                     // how many of order[] the rules delivered; the rest is deliver_all's
    // The delivery order: the winner first, then every other tied candidate.
    std::array<std::size_t, lane_candidate_limit> order{};
    std::size_t order_count{};
    std::array<double, 2> probe_fit{};            // each stream's probe agreement (the channel fit's support)
    bool exact_eom_both{};                        // the two lanes' products both carry an exact EOM and differ: the gate's count
    std::size_t differing_blocks{};               // between the two lanes' products
    std::array<BlockRange, range_limit> ranges{}; // the first differing block ranges, for the operator who splices
    std::size_t range_count{};

    [[nodiscard]] std::size_t winner_index() const noexcept { return order_count != 0U ? order[0] : 0U; }
};

// A candidate from the second pass, or not.
[[nodiscard]] constexpr bool lane_source_is_pass(LaneSource source) noexcept
{
    return source == LaneSource::best_pass || source == LaneSource::product_pass || source == LaneSource::product_stream_pass;
}

// The choice among a burst's candidates (at most lane_candidate_limit; the first two are
// the lanes' products, in lane order). `preferred` is the candidate today's single-lane
// receiver would deliver: delivered first while the screen reads it consistent or ties
// it, and after the winner when it is suspect and beaten. `streams` are the lanes'
// received symbols, in lane order; a candidate from the second pass or the arbitrated
// windows is scored on both. octets_per_block is the plan's information bits per block
// over eight; the workspace is the screen's scratch, reused across bursts.
[[nodiscard]] LaneSelection select_lane_candidates(std::span<const LaneCandidate> candidates, std::size_t preferred, std::span<const LaneSymbols> streams, BodyMode mode, std::size_t octets_per_block,
                                                   const LaneSelectionOptions& options, ReencodeScreenWorkspace& workspace) noexcept;

// The two lanes' products alone, the primary preferred.
[[nodiscard]] LaneSelection select_lane_product(const LaneCandidate& primary, const LaneCandidate& second, const LaneSymbols& primary_symbols, const LaneSymbols& second_symbols, BodyMode mode,
                                                std::size_t octets_per_block, const LaneSelectionOptions& options, ReencodeScreenWorkspace& workspace) noexcept;

[[nodiscard]] const char* lane_rule_name(LaneRule rule) noexcept;
[[nodiscard]] const char* lane_source_name(LaneSource source) noexcept;

} // namespace modem::m110a

#endif // M110_BODY_RECEIVER_CIR_ENGINE
