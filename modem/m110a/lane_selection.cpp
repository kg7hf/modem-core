// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#include "modem/m110a/lane_selection.hpp"

#if M110_BODY_RECEIVER_CIR_ENGINE

#include "modem/common/convert.hpp"
#include "modem/m110a/receive_prefix_fingerprint.hpp"
#include "modem/m110a/two_pass_selection.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace modem::m110a
{

namespace
{

using ::modem::common::at;
using ::modem::common::to_offset;

// The candidates' differing blocks: compared octet by octet in blocks, a length
// difference counting as blocks that differ to the longer one's end.
void differing_ranges(std::span<const std::uint8_t> a, std::span<const std::uint8_t> b, std::size_t octets_per_block, LaneSelection& selection) noexcept
{
    const auto per_block = std::max<std::size_t>(octets_per_block, 1U);
    const auto longer = std::max(a.size(), b.size());
    const auto blocks = (longer + per_block - 1U) / per_block;
    bool open = false;
    for (std::size_t block = 0U; block < blocks; ++block)
    {
        const auto first = block * per_block;
        const auto last = std::min(first + per_block, longer);
        bool differs = false;
        for (auto index = first; index < last && !differs; ++index)
        {
            differs = index >= a.size() || index >= b.size() || a[index] != b[index];
        }
        if (differs)
        {
            ++selection.differing_blocks;
            if (!open && selection.range_count < LaneSelection::range_limit)
            {
                at(selection.ranges, to_offset(selection.range_count)) = BlockRange{block, block + 1U};
                ++selection.range_count;
            }
            else if (open && selection.range_count != 0U)
            {
                at(selection.ranges, to_offset(selection.range_count - 1U)).last = block + 1U;
            }
            open = true;
        }
        else
        {
            open = false;
        }
    }
}

// The lane a candidate was decoded or rebuilt from, for its own-stream score and the winner's lane.
[[nodiscard]] std::size_t source_lane(LaneSource source) noexcept
{
    return source == LaneSource::second || source == LaneSource::second_whole || source == LaneSource::second_stream ? 1U : 0U;
}

// deliver_all: every judged candidate the rules withheld follows the order.
void append_withheld(std::span<const std::size_t> judged, LaneSelection& selection) noexcept
{
    selection.delivered_by_rule = selection.order_count;
    for (const auto index : judged)
    {
        const std::span<const std::size_t> delivered{selection.order.data(), selection.order_count};
        if (selection.order_count < lane_candidate_limit && std::ranges::find(delivered, index) == delivered.end())
        {
            at(selection.order, to_offset(selection.order_count)) = index;
            ++selection.order_count;
        }
    }
    selection.deliver_both = selection.order_count > 1U;
}

// The tie group: with the screen measured, the candidates within the margin of the top
// figure; unmeasured, every judged candidate (the agreement and the EOM order them).
std::size_t tie_group(std::span<const std::size_t> judged, const LaneSelection& selection, const LaneSelectionOptions& options, bool measured,
                      std::array<std::size_t, lane_candidate_limit>& tied) noexcept
{
    double top = 0.0;
    for (const auto index : judged)
    {
        top = std::max(top, at(selection.scores, to_offset(index)).figure);
    }
    std::size_t count = 0U;
    for (const auto index : judged)
    {
        if (!measured || at(selection.scores, to_offset(index)).figure >= top - static_cast<double>(options.screen_margin))
        {
            at(tied, to_offset(count)) = index;
            ++count;
        }
    }
    return count;
}

// A candidate scored on both streams.
void score_candidate(const LaneCandidate& candidate, std::size_t index, std::span<const LaneSymbols> streams, BodyMode mode, const LaneSelectionOptions& options, ReencodeScreenWorkspace& workspace,
                     LaneSelection& selection) noexcept
{
    // The lanes' two streams, and the stream pass's clock-corrected symbols as a third
    // (streams[2]) when the host gave one: scored and recorded, the lanes' probe fit untouched.
    std::array<double, 3> on_stream{};
    std::array<bool, 3> measured{};
    for (std::size_t stream = 0U; stream < 3U && stream < streams.size(); ++stream)
    {
        const auto& lane_symbols = streams[stream];
        if (lane_symbols.on_time_body.empty())
        {
            continue;
        }
        const auto result = screen_reencoded(lane_symbols.on_time_body, mode, candidate.octets, lane_symbols.training_frequency_hz, lane_symbols.delay_spread_symbols, options.screen, workspace);
        at(measured, to_offset(stream)) = result.measured && result.blocks != 0U;
        at(on_stream, to_offset(stream)) = at(measured, to_offset(stream)) ? result.c_frames_min : 0.0;
        if (at(measured, to_offset(stream)) && stream < 2U)
        {
            at(selection.probe_fit, to_offset(stream)) = std::max(at(selection.probe_fit, to_offset(stream)), result.c_probe_frames_min);
        }
    }
    // Measured on either stream: after the primary's loss of lock its stream is short of
    // the burst (rule single), and the held lane's stream alone judges the candidates.
    const auto own = source_lane(candidate.source);
    auto& score = at(selection.scores, to_offset(index));
    score.measured = measured[0] || measured[1];
    score.on_own = at(on_stream, to_offset(own));
    score.on_other = at(on_stream, to_offset(1U - own));
    score.best = std::max(on_stream[0], on_stream[1]);
    score.pass_stream_measured = measured[2];
    score.on_pass_stream = on_stream[2];
}

void finish_scores(LaneSelection& selection, const LaneSelectionOptions& options) noexcept
{
    const std::size_t fit_stream = selection.probe_fit[1] > selection.probe_fit[0] ? 1U : 0U;
    for (std::size_t index = 0U; index < selection.candidates; ++index)
    {
        auto& score = at(selection.scores, to_offset(index));
        const auto own = source_lane(at(selection.sources, to_offset(index)));
        score.on_probe_fit_stream = fit_stream == own ? score.on_own : score.on_other;
        switch (options.figure)
        {
        case LaneScreenFigure::probe_fit_stream:
            score.figure = score.on_probe_fit_stream;
            break;
        case LaneScreenFigure::pass_stream:
            score.figure = score.pass_stream_measured ? score.on_pass_stream : score.best;
            break;
        case LaneScreenFigure::best_stream:
        default:
            score.figure = score.best;
            break;
        }
    }
}

// The candidates the screen judges: complete, with octets, and not the same octets as an
// earlier one. Returns their indices in `judged`; the count.
std::size_t judged_candidates(std::span<const LaneCandidate> candidates, LaneSelection& selection, std::array<std::size_t, lane_candidate_limit>& judged) noexcept
{
    std::size_t longest = 0U;
    for (const auto& candidate : candidates)
    {
        longest = candidate.complete ? std::max(longest, candidate.octets.size()) : longest;
    }
    std::size_t count = 0U;
    for (std::size_t index = 0U; index < candidates.size(); ++index)
    {
        const auto& candidate = candidates[index];
        if (!candidate.complete || candidate.octets.empty())
        {
            continue;
        }
        // A whole decode or a pass that read no EOM and stopped short of the longest
        // candidate is a partial copy: a short clean prefix reads better on the screen than
        // the whole message (224600Z: 720 octets at 0.597 against 1620 at 0.32).
        const bool rebuilt = lane_source_is_pass(candidate.source) || candidate.source == LaneSource::primary_whole || candidate.source == LaneSource::second_whole;
        if (rebuilt && !candidate.exact_eom && candidate.octets.size() < longest)
        {
            continue;
        }
        bool duplicate = false;
        for (std::size_t earlier = 0U; earlier < count && !duplicate; ++earlier)
        {
            duplicate = std::ranges::equal(candidates[at(judged, to_offset(earlier))].octets, candidate.octets);
        }
        at(selection.duplicate, to_offset(index)) = duplicate;
        if (!duplicate)
        {
            at(judged, to_offset(count)) = index;
            ++count;
        }
    }
    return count;
}

// The tie's order: the preferred candidate first, then by the pooled agreement at its
// reported resolution, then the exact EOM, then the figure, then the source in
// LaneSource's order (the lanes' products, the mixed windows, the whole decodes, the
// stream, the passes), so the order is the same however the candidates come. The
// agreement orders the tie only when every tied candidate reports one (a stream's own
// payload has none): read pair by pair, it would order A over B by the agreement, B with C
// by nothing, and C over A by the EOM, which is no order for the sort.
void order_tie(std::span<const LaneCandidate> candidates, std::size_t preferred, std::span<std::size_t> tied, const LaneSelection& selection) noexcept
{
    const bool counted = std::ranges::all_of(tied, [&](std::size_t index) { return candidates[index].agreement.counted != 0U; });
    std::ranges::stable_sort(tied,
                             [&](std::size_t a, std::size_t b)
                             {
                                 // A strong candidate (an exact EOM and an agreement at or over 0.995 on any copy of
                                 // its octets) leads the tie, main included; among strong ones main leads.
                                 const bool strong_a = at(selection.strong, to_offset(a));
                                 const bool strong_b = at(selection.strong, to_offset(b));
                                 if (strong_a != strong_b)
                                 {
                                     return strong_a;
                                 }
                                 if ((a == preferred) != (b == preferred))
                                 {
                                     return a == preferred;
                                 }
                                 const auto agreement_a = reported_thousandths(candidates[a].agreement.ratio());
                                 const auto agreement_b = reported_thousandths(candidates[b].agreement.ratio());
                                 if (counted && agreement_a != agreement_b)
                                 {
                                     return agreement_a > agreement_b;
                                 }
                                 if (candidates[a].exact_eom != candidates[b].exact_eom)
                                 {
                                     return candidates[a].exact_eom;
                                 }
                                 const auto figure_a = at(selection.scores, to_offset(a)).figure;
                                 const auto figure_b = at(selection.scores, to_offset(b)).figure;
                                 if (figure_a > figure_b || figure_b > figure_a)
                                 {
                                     return figure_a > figure_b;
                                 }
                                 return std::to_underlying(candidates[a].source) < std::to_underlying(candidates[b].source);
                             });
}

// What ordered a tie, for the record: the agreement where the screen calls one candidate
// consistent and the agreements differ, else the EOM state, else nothing.
[[nodiscard]] LaneRule tie_rule(std::span<const LaneCandidate> candidates, std::span<const std::size_t> tied, const LaneSelection& selection, const LaneSelectionOptions& options,
                                bool measured) noexcept
{
    const auto line = static_cast<double>(options.screen.threshold);
    bool consistent = !measured; // unmeasured candidates are not called suspect
    bool agreements_differ = false;
    bool eom_differs = false;
    bool counted = true;
    for (const auto index : tied)
    {
        consistent = consistent || at(selection.scores, to_offset(index)).figure >= line;
        counted = counted && candidates[index].agreement.counted != 0U;
        agreements_differ = agreements_differ || reported_thousandths(candidates[index].agreement.ratio()) != reported_thousandths(candidates[tied[0]].agreement.ratio());
        eom_differs = eom_differs || candidates[index].exact_eom != candidates[tied[0]].exact_eom;
    }
    if (!consistent)
    {
        return LaneRule::both_suspect;
    }
    if (counted && agreements_differ)
    {
        return LaneRule::agreement;
    }
    return eom_differs ? LaneRule::eom : LaneRule::unresolved;
}

void deliver(LaneSelection& selection, std::span<const std::size_t> order) noexcept
{
    selection.order_count = std::min(order.size(), lane_candidate_limit);
    for (std::size_t index = 0U; index < selection.order_count; ++index)
    {
        at(selection.order, to_offset(index)) = order[index];
    }
    selection.deliver_both = selection.order_count > 1U;
    selection.winner = source_lane(at(selection.sources, to_offset(selection.winner_index()))) == 1U ? ReceiveLane::shadow : ReceiveLane::primary;
}

// The two lanes' products as given: the gate's counts of exact-and-different and of the
// differing blocks, whatever else was judged.
void record_lane_pair(std::span<const LaneCandidate> candidates, std::size_t octets_per_block, LaneSelection& selection) noexcept
{
    if (candidates.size() < 2U || !candidates[0].complete || !candidates[1].complete || std::ranges::equal(candidates[0].octets, candidates[1].octets))
    {
        return;
    }
    differing_ranges(candidates[0].octets, candidates[1].octets, octets_per_block, selection);
    selection.exact_eom_both = candidates[0].exact_eom && candidates[1].exact_eom;
}

// The judged candidate that stands for the preferred one: itself, or the earlier
// candidate with the same octets.
[[nodiscard]] std::size_t stands_for(std::span<const LaneCandidate> candidates, std::size_t preferred, std::span<const std::size_t> judged, const LaneSelection& selection) noexcept
{
    if (preferred >= candidates.size() || !at(selection.duplicate, to_offset(preferred)))
    {
        return preferred;
    }
    for (const auto index : judged)
    {
        if (std::ranges::equal(candidates[index].octets, candidates[preferred].octets))
        {
            return index;
        }
    }
    return preferred;
}

// A strong preferred candidate (the single lane's own pass-2 line) is delivered as it is:
// the lanes change nothing where nothing failed.
[[nodiscard]] bool deliver_strong_preferred(std::span<const LaneCandidate> candidates, std::size_t preferred, std::span<const std::size_t> judged, LaneSelection& selection) noexcept
{
    if (preferred >= candidates.size() || std::ranges::find(judged, preferred) == judged.end() ||
        second_pass_wanted(PassFigure{candidates[preferred].exact_eom, candidates[preferred].agreement.ratio()}))
    {
        return false;
    }
    selection.rule = LaneRule::strong;
    const std::array<std::size_t, 1> order{preferred};
    deliver(selection, order);
    return true;
}

// The one judged candidate: the lanes' identical products, or the one complete product.
void deliver_single(std::span<const LaneCandidate> candidates, std::size_t judged, LaneSelection& selection) noexcept
{
    const bool lanes_identical = candidates.size() >= 2U && candidates[0].complete && candidates[1].complete && at(selection.duplicate, to_offset(1U));
    selection.rule = lanes_identical ? LaneRule::identical : LaneRule::single;
    const std::array<std::size_t, 1> order{judged};
    deliver(selection, order);
}

// The screen's verdict over the judged candidates: the preferred candidate first while
// it reads consistent, the tie group after it; else one winner past the margin, or a tie.
// An outright winner past the margin. Consistent, it leads and the suspect preferred
// candidate follows it; suspect too, nothing beat today's product and the product leads.
void deliver_outright(std::size_t winner, std::size_t preferred, bool preferred_judged, LaneSelection& selection, const LaneSelectionOptions& options) noexcept
{
    const bool winner_consistent = at(selection.scores, to_offset(winner)).figure >= static_cast<double>(options.screen.threshold);
    const bool two = preferred_judged && preferred != winner;
    std::array<std::size_t, 2> order{winner, winner};
    if (two)
    {
        order = winner_consistent ? std::array<std::size_t, 2>{winner, preferred} : std::array<std::size_t, 2>{preferred, winner};
    }
    selection.rule = winner == preferred ? LaneRule::consistent : winner_consistent ? LaneRule::screen : LaneRule::both_suspect;
    deliver(selection, std::span<const std::size_t>{order}.first(two ? 2U : 1U));
}

// Today's product sits under the tie group: it still goes out, first where no tied
// candidate is consistent (nothing beat it), after them where one is.
void deliver_tie_over_preferred(std::span<const std::size_t> tied, std::size_t preferred, LaneSelection& selection) noexcept
{
    std::array<std::size_t, lane_candidate_limit> order_storage{};
    const bool strong_tied = !tied.empty() && at(selection.strong, to_offset(tied[0])); // the tie is ordered strong-first
    const bool leads = selection.rule == LaneRule::both_suspect && (!strong_tied || at(selection.strong, to_offset(preferred)));
    at(order_storage, to_offset(leads ? 0U : tied.size())) = preferred;
    std::ranges::copy(tied, order_storage.begin() + (leads ? 1 : 0));
    deliver(selection, std::span<const std::size_t>{order_storage.data(), tied.size() + 1U});
}

// The screen's verdict over the judged candidates: the preferred candidate first while
// it reads consistent, the tie group after it; else one winner past the margin, or a tie.
void deliver_judged(std::span<const LaneCandidate> candidates, std::size_t preferred, std::span<const std::size_t> judged, LaneSelection& selection, const LaneSelectionOptions& options) noexcept
{
    bool measured = true;
    for (const auto index : judged)
    {
        measured = measured && at(selection.scores, to_offset(index)).measured;
    }
    std::array<std::size_t, lane_candidate_limit> tied_storage{};
    const auto tied_count = tie_group(judged, selection, options, measured, tied_storage);
    const std::span<std::size_t> tied{tied_storage.data(), tied_count};
    const bool preferred_judged = std::ranges::find(judged, preferred) != judged.end();
    const bool preferred_tied = std::ranges::find(tied, preferred) != tied.end();
    const bool preferred_consistent = preferred_judged && measured && at(selection.scores, to_offset(preferred)).figure >= static_cast<double>(options.screen.threshold);
    if (preferred_consistent && !preferred_tied)
    {
        // Consistent but under the tie group: first all the same (the no-harm rule), the group after it.
        std::array<std::size_t, lane_candidate_limit> order_storage{};
        order_storage[0] = preferred;
        std::ranges::copy(tied, order_storage.begin() + 1);
        order_tie(candidates, preferred, std::span<std::size_t>{order_storage.data() + 1, tied_count}, selection);
        selection.rule = LaneRule::consistent;
        deliver(selection, std::span<const std::size_t>{order_storage.data(), tied_count + 1U});
        return;
    }
    if (measured && tied_count == 1U)
    {
        deliver_outright(tied[0], preferred, preferred_judged, selection, options);
        return;
    }
    order_tie(candidates, preferred, tied, selection);
    selection.rule = preferred_consistent ? LaneRule::consistent : tie_rule(candidates, tied, selection, options, measured);
    if (preferred_judged && !preferred_tied)
    {
        deliver_tie_over_preferred(tied, preferred, selection);
        return;
    }
    deliver(selection, tied);
}

} // namespace

const char* lane_rule_name(LaneRule rule) noexcept
{
    switch (rule)
    {
    case LaneRule::single:
        return "single";
    case LaneRule::identical:
        return "identical";
    case LaneRule::strong:
        return "strong";
    case LaneRule::consistent:
        return "consistent";
    case LaneRule::screen:
        return "screen";
    case LaneRule::agreement:
        return "agreement";
    case LaneRule::eom:
        return "eom";
    case LaneRule::both_suspect:
        return "both_suspect";
    case LaneRule::unresolved:
        return "unresolved";
    case LaneRule::none:
    default:
        return "none";
    }
}

const char* lane_source_name(LaneSource source) noexcept
{
    switch (source)
    {
    case LaneSource::second:
        return "second";
    case LaneSource::mixed:
        return "mixed";
    case LaneSource::whole_burst:
        return "whole_burst";
    case LaneSource::primary_whole:
        return "primary_whole";
    case LaneSource::second_whole:
        return "second_whole";
    case LaneSource::second_stream:
        return "second_stream";
    case LaneSource::best_pass:
        return "best_pass";
    case LaneSource::product_pass:
        return "product_pass";
    case LaneSource::product_stream_pass:
        return "product_stream_pass";
    case LaneSource::primary:
    default:
        return "primary";
    }
}

namespace
{

// The rules over the candidates: what is delivered, in what order, and why.
void judge_candidates(std::span<const LaneCandidate> candidates, std::size_t preferred, std::span<const LaneSymbols> streams, BodyMode mode, std::size_t octets_per_block,
                      const LaneSelectionOptions& options, ReencodeScreenWorkspace& workspace, std::span<const std::size_t> judged, LaneSelection& selection) noexcept
{
    selection.ran = true;
    record_lane_pair(candidates, octets_per_block, selection);
    if (judged.size() == 1U)
    {
        deliver_single(candidates, judged[0], selection);
        return;
    }
    preferred = stands_for(candidates, preferred, judged, selection);
    if (deliver_strong_preferred(candidates, preferred, judged, selection))
    {
        return;
    }
    for (const auto index : judged)
    {
        score_candidate(candidates[index], index, streams, mode, options, workspace, selection);
    }
    finish_scores(selection, options);
    deliver_judged(candidates, preferred, judged, selection, options);
}

} // namespace

LaneSelection select_lane_candidates(std::span<const LaneCandidate> candidates, std::size_t preferred, std::span<const LaneSymbols> streams, BodyMode mode, std::size_t octets_per_block,
                                     const LaneSelectionOptions& options, ReencodeScreenWorkspace& workspace) noexcept
{
    LaneSelection selection{};
    candidates = candidates.first(std::min(candidates.size(), lane_candidate_limit));
    selection.candidates = candidates.size();
    for (std::size_t index = 0U; index < candidates.size(); ++index)
    {
        at(selection.sources, to_offset(index)) = candidates[index].source;
        at(selection.octets, to_offset(index)) = candidates[index].octets.size();
        at(selection.hashes, to_offset(index)) = receive_prefix_fingerprint(candidates[index].octets);
        at(selection.exact_eom, to_offset(index)) = candidates[index].exact_eom;
        at(selection.agreement, to_offset(index)) = candidates[index].agreement.ratio();
    }
    // Strong, counted over every copy of the same octets (a pass's copy of lane B's whole
    // decode may read the agreement the whole decode did not).
    for (std::size_t index = 0U; index < candidates.size(); ++index)
    {
        const auto& candidate = candidates[index];
        const bool strong = candidate.exact_eom && candidate.agreement.counted != 0U && !second_pass_wanted(PassFigure{candidate.exact_eom, candidate.agreement.ratio()});
        if (!strong)
        {
            continue;
        }
        for (std::size_t other = 0U; other < candidates.size(); ++other)
        {
            if (at(selection.hashes, to_offset(other)) == at(selection.hashes, to_offset(index)))
            {
                at(selection.strong, to_offset(other)) = true;
            }
        }
    }
    std::array<std::size_t, lane_candidate_limit> judged_storage{};
    const auto judged_count = judged_candidates(candidates, selection, judged_storage);
    selection.judged = judged_count;
    if (judged_count == 0U)
    {
        return selection;
    }
    const std::span<const std::size_t> judged{judged_storage.data(), judged_count};
    judge_candidates(candidates, preferred, streams, mode, octets_per_block, options, workspace, judged, selection);
    selection.delivered_by_rule = selection.order_count;
    if (options.deliver_all)
    {
        append_withheld(judged, selection);
    }
    return selection;
}

LaneSelection select_lane_product(const LaneCandidate& primary, const LaneCandidate& second, const LaneSymbols& primary_symbols, const LaneSymbols& second_symbols, BodyMode mode,
                                  std::size_t octets_per_block, const LaneSelectionOptions& options, ReencodeScreenWorkspace& workspace) noexcept
{
    std::array<LaneCandidate, 2> candidates{primary, second};
    candidates[0].source = LaneSource::primary;
    candidates[1].source = LaneSource::second;
    const std::array<LaneSymbols, 2> streams{primary_symbols, second_symbols};
    return select_lane_candidates(candidates, 0U, streams, mode, octets_per_block, options, workspace);
}

} // namespace modem::m110a

#endif // M110_BODY_RECEIVER_CIR_ENGINE
