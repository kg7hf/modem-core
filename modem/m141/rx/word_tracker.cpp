// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#include "modem/m141/rx/word_tracker.hpp"

#include "modem/m141/fec/golay.hpp"
#include "modem/m141/fec/word_coding.hpp"
#include "modem/m141/rx/soft_word_decoder.hpp"
#include "modem/m141/words/ale_address.hpp"
#include "modem/m141/words/ale_word.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <iterator>
#include <span>

// =============================================================================
// word_tracker.cpp
// =============================================================================
// WORD SYNCHRONIZATION. There is no unique sync word in 2G ALE (A.5.2.5): a receiver
// self-synchronizes on valid word phase and may begin reading anywhere after the start
// of a transmission. Trying every phase forever is nevertheless wrong: a repeated word
// makes the symbol stream 49-bit periodic, and some ROTATIONS of it decode to valid
// codeword pairs with a small residual. A residual threshold alone cannot always
// separate such a rotation from a noisy word at the correct phase.
//
// So the tracker ACQUIRES a phase and then keeps it. Acquisition allows up to
// 49 phases. A fade can make an alias in a later, stronger window score
// better than a real word in an earlier window. Check for a better alignment on the
// SAME symbols before ranking the surviving candidates by residual.
// Tracking then decodes only on the locked phase, and unlocks after a run of failures
// so a new transmission, or a re-tune, can be picked up.
// =============================================================================

namespace modem::m141
{
namespace
{

using HardWindow = std::array<std::uint8_t, ale_symbols_per_word>;
constexpr auto soft_acquisition_limit = ale_symbols_per_word / 3U;

// Count the received tones the candidate fails to explain, for any decoder.
[[nodiscard]] std::uint8_t residual_of(const HardWindow& received, const HardWindow& reference) noexcept
{
    std::uint8_t count = 0U;

    for (std::size_t index = 0U; index < ale_symbols_per_word; ++index)
    {
        if (reference[index] != received[index])
        {
            ++count;
        }
    }

    return count;
}

[[nodiscard]] std::uint8_t residual_of(const HardWindow& received, std::uint32_t value) noexcept
{
    return residual_of(received, ale_encode_word(value).symbols);
}

using EnergyWindow = std::array<Ale2GToneEnergies, ale_symbols_per_word>;
using SlotLlrs = std::array<float, ale_frame_bit_count>;

// 50K view: compare two predictions on the same 49 symbols.
// Detailed view: a left rotation starts at shift in the received window.
// Put each prediction back at its original time, including the wrapped
// symbols. Express the required gain in units of the mean peak energy.
// 5th-grade view: for each sound, compare both guesses with what I heard.
[[nodiscard]] bool beats_margin(const EnergyWindow& window, const HardWindow& tones, const HardWindow& reference, const HardWindow& other, std::size_t shift, float margin) noexcept
{
    float gain = 0.0F;
    float peaks = 0.0F;
    for (std::size_t i = 0U; i < window.size(); ++i)
    {
        const auto& energy = window[i].energy;
        const auto index = (i + ale_symbols_per_word - shift) % ale_symbols_per_word;
        gain += energy[other[index]] - energy[reference[i]];
        peaks += energy[tones[i]];
    }
    return gain > margin * (peaks / ale_symbols_per_word);
}

// Count close competitors even on a winning tone. These are receiver
// policy limits, independent of the residuals allowed during tracking.
constexpr auto early_lock_limit = ale_acquisition_maximum_mismatches / 2U;
constexpr float close_tone_fraction = 0.75F;

enum class PhaseDecision : std::uint8_t
{
    reject,
    rank,
    lock
};

// 50K view: identify which bits of a tone could change a vote.
// Detailed view: a tone is a three-bit value. A competing bin at three
// quarters of the predicted energy puts only the differing bits in doubt.
// Combine competitors at the same position before counting copies.
// 5th-grade view: two close tones can still agree on part of what I heard.
[[nodiscard]] unsigned disputed_bits(const Ale2GToneEnergies& tones, unsigned predicted) noexcept
{
    const auto threshold = close_tone_fraction * tones.energy[predicted];
    unsigned mask = 0U;
    for (unsigned bin = 0U; bin < ale_tone_count; ++bin)
    {
        if (tones.energy[bin] >= threshold)
        {
            mask |= bin ^ predicted;
        }
    }
    return mask;
}

// Each bit occurs three times, 49 bits apart. The copies straddle tone
// boundaries. Fold bit positions, not tone indices, back onto one frame.
struct WeakVotes
{
    std::uint64_t disputed{};
    std::size_t count{};
    float power{};
    std::uint64_t overlap{};

    void add(std::size_t symbol, unsigned mask, float peak) noexcept
    {
        ++count;
        power += peak;
        for (std::size_t bit = 0U; bit < ale_bits_per_symbol; ++bit)
        {
            if ((mask & (1U << (ale_bits_per_symbol - 1U - bit))) != 0U)
            {
                const auto index = (symbol * ale_bits_per_symbol + bit) % ale_frame_bit_count;
                const auto flag = std::uint64_t{1U} << index;
                overlap |= disputed & flag;
                disputed |= flag;
            }
        }
    }
};

// 50K view: can the one clear copy carry a bit through two fades?
// Detailed view: visit the three copies in transmission order. A bin
// disputes this bit only if its tribit differs at this position. Charge
// the full peak of each disputed copy against the predicted bin's lead
// over the strongest opposite bit in the remaining copy. A tie waits.
// With all three copies in doubt there is no lead to spend.
// 5th-grade view: one clear sound must outweigh both uncertain ones.
[[nodiscard]] bool clear_copy_dominates(std::size_t bit, const HardWindow& tones, const EnergyWindow& window, const HardWindow& reference) noexcept
{
    float lead = 0.0F;
    float cost = 0.0F;
    for (std::size_t copy = 0U; copy < ale_redundancy; ++copy)
    {
        const auto position = copy * ale_frame_bit_count + bit;
        const auto symbol = position / ale_bits_per_symbol;
        const auto mask = 1U << (ale_bits_per_symbol - 1U - position % ale_bits_per_symbol);
        const auto& energy = window[symbol].energy;
        const auto predicted = reference[symbol];
        float opposite = 0.0F;
        for (unsigned bin = 0U; bin < ale_tone_count; ++bin)
        {
            if (((bin ^ predicted) & mask) != 0U)
            {
                opposite = std::max(opposite, energy[bin]);
            }
        }
        if (opposite >= close_tone_fraction * energy[predicted])
        {
            cost += energy[tones[symbol]];
        }
        else
        {
            lead = energy[predicted] - opposite;
        }
    }
    return lead > cost;
}

// Only revisit bits disputed in more than one copy. Remove one set
// bit per pass, so the work is bounded by the 49-bit frame.
[[nodiscard]] bool resolve_overlaps(std::uint64_t overlap, const HardWindow& tones, const EnergyWindow& window, const HardWindow& reference) noexcept
{
    while (overlap != 0U)
    {
        const auto bit = static_cast<std::size_t>(std::countr_zero(overlap));
        if (!clear_copy_dominates(bit, tones, window, reference))
        {
            return false;
        }
        overlap &= overlap - 1U;
    }
    return true;
}

// 50K view: can the part of the rival already on hand rule it out?
// Detailed view: a cut at shift starts with the suffix of this window.
// Rotating wraps the prefix around to stand in for symbols still to come.
// Check every difference for a clear winner, but count support only in
// the suffix. Three clear differences there already put the rival two
// misses behind a one-miss leader. Require the full energy lead there too.
// 5th-grade view: don't count the beginning of a word twice.
[[nodiscard]] bool clear_overlap(const EnergyWindow& window, const HardWindow& received, const HardWindow& reference, const HardWindow& rival, std::size_t shift, float margin) noexcept
{
    float peaks = 0.0F;
    float lead = 0.0F;
    std::size_t support = 0U;
    for (std::size_t i = 0U; i < window.size(); ++i)
    {
        const auto& bins = window[i];
        peaks += bins.energy[received[i]];
        const auto other = rival[(i + ale_symbols_per_word - shift) % ale_symbols_per_word];
        if (other == reference[i])
        {
            continue;
        }
        if (disputed_bits(bins, reference[i]) != 0U)
        {
            return false;
        }
        if (i >= shift)
        {
            ++support;
            lead += bins.energy[reference[i]] - bins.energy[other];
        }
    }
    return (support >= 3U) && (lead > margin * (peaks / ale_symbols_per_word));
}

// A rotation can also resemble a FROM or a non-address payload.
// Only expedite an ordinary TO, including short addresses with trailing
// fill. Other preambles and special calls retain their normal ranking.
[[nodiscard]] bool ordinary_to(std::uint32_t word) noexcept
{
    if (ale_word_type(word) != Ale2GWordType::to || !ale_is_basic38_alnum(ale_word_character(word, 0U)))
    {
        return false;
    }
    const auto middle = ale_word_character(word, 1U);
    const auto last = ale_word_character(word, 2U);
    if (middle == ale_address_stuff)
    {
        return last == ale_address_stuff;
    }
    return ale_is_basic38_alnum(middle) && (ale_is_basic38_alnum(last) || last == ale_address_stuff);
}

struct PhaseMargin
{
    std::size_t tones{};
    float mean_peaks{};

    // Only the ordinary five-tone budget, one miss against six.
    [[nodiscard]] bool can_check_overlap(std::uint8_t residual, std::uint8_t errors) const noexcept { return (tones == early_lock_limit) && (residual == 1U) && (errors == early_lock_limit + 1U); }
};

// 50K view: set the minimum separation from other cuts of a faded word.
// Detailed view: an empty margin means wait. Keep the five-tone rule. Up to ten
// uncertain positions can also qualify when together they carry less
// than five mean peaks and any repeated doubts pass the bit check.
// Charge every uncertain position against the separation required
// from a rotation. The total deficit must stay below one mean peak.
// 5th-grade view: check the quiet part of the word before deciding.
[[nodiscard]] PhaseMargin early_lock_margin(const HardWindow& tones, const EnergyWindow& window, const Ale2GReceivedWord& candidate, const HardWindow& reference) noexcept
{
    if ((candidate.symbol_mismatches > ale_acquisition_maximum_mismatches) || (candidate.errors_a != 0U) || (candidate.errors_b != 0U))
    {
        return {};
    }

    float loss = 0.0F;
    float peaks = 0.0F;
    WeakVotes weak{};
    for (std::size_t i = 0U; i < window.size(); ++i)
    {
        const float peak = window[i].energy[tones[i]];
        if (peak <= 0.0F)
        {
            return {};
        }
        const auto mask = disputed_bits(window[i], reference[i]);
        if (mask != 0U)
        {
            weak.add(i, mask, peak);
        }
        loss += peak - window[i].energy[reference[i]];
        peaks += peak;
    }
    const auto mean = peaks / ale_symbols_per_word;
    if (!(loss < mean) || (weak.count > ale_acquisition_maximum_mismatches))
    {
        return {};
    }
    if (weak.count <= early_lock_limit)
    {
        return {early_lock_limit, 2.0F};
    }
    if ((weak.power < early_lock_limit * mean) && resolve_overlaps(weak.overlap, tones, window, reference))
    {
        return {weak.count, 4.0F};
    }
    return {};
}

// 50K view: compare a prospective leader with other cuts of these 49 tones.
// Detailed view: keep the original rejection rules. For early delivery
// normally require two extra misses beyond the budget and a lead
// of two mean peaks, doubled when using the additional faded positions.
// Only one close rival can qualify for the overlap check above. Give
// the next boundary time to arrive if fading hides the differences.
// 5th-grade view: wait when another starting mark fits almost as well.
[[nodiscard]] PhaseDecision compare_phases(const HardWindow& received, const EnergyWindow& window, const Ale2GReceivedWord& candidate, bool within_grace) noexcept
{
    const auto residual = candidate.symbol_mismatches;
    if (residual == 0U)
    {
        return PhaseDecision::lock;
    }

    const auto reference = ale_encode_word(candidate.word).symbols;
    const auto margin = within_grace ? early_lock_margin(received, window, candidate, reference) : PhaseMargin{};
    bool early = margin.tones != 0U;
    bool used_overlap = false;
    std::size_t close_cuts = 0U;
    constexpr std::uint8_t minimum_gain = 2U;
    if (!early && residual < minimum_gain)
    {
        return PhaseDecision::rank;
    }

    HardWindow rotated = received;
    for (std::size_t shift = 1U; shift < ale_symbols_per_word; ++shift)
    {
        std::ranges::rotate(rotated, std::next(rotated.begin()));
        const Ale2GDecodedWord other = ale_decode_word(rotated);
        if (!other.valid)
        {
            continue;
        }
        const auto rival = ale_encode_word(other.word).symbols;
        const auto errors = residual_of(rotated, rival);
        if (errors + minimum_gain <= residual)
        {
            return PhaseDecision::reject;
        }
        if ((residual >= minimum_gain) && (errors + 1U == residual) && beats_margin(window, received, reference, rival, shift, 1.0F))
        {
            return PhaseDecision::reject;
        }
        // The exception needs an isolated rival. Count cuts right on
        // the normal boundary too, regardless of which one came first.
        close_cuts += (errors <= early_lock_limit + minimum_gain) ? 1U : 0U;
        if (early && (errors < margin.tones + minimum_gain))
        {
            used_overlap = true;
            early = margin.can_check_overlap(residual, errors) && ordinary_to(candidate.word) && clear_overlap(window, received, reference, rival, shift, margin.mean_peaks);
        }
        else if (early && beats_margin(window, received, reference, rival, shift, -margin.mean_peaks))
        {
            early = false;
        }
    }

    const bool separated = !used_overlap || (close_cuts == 1U);
    return (early && separated) ? PhaseDecision::lock : PhaseDecision::rank;
}

// 50K view: confirm a corrected TO with fresh tones before ranking ends.
// Detailed view: 16 tribits cover both Golay halves but miss the stuff bit.
// On the 17th new tone compare the whole prefix with a repeat of the
// leader. All 51 bits must match, including S49 and the first two bits
// of the next copy. Even one close bin leaves the original deadline in
// force. The leader can change, so measure from its own final symbol.
// 5th-grade view: if I had to fix a word, listen for it a second time.
[[nodiscard]] bool repeat_confirms(const Ale2GReceivedWord& leader, const EnergyWindow& window, std::size_t symbols, bool within_grace) noexcept
{
    // A terminator starts the framer's short silence clock. Advancing
    // it can split one repeated sounding into two reception records.
    constexpr auto prefix = (ale_frame_bit_count + ale_bits_per_symbol - 1U) / ale_bits_per_symbol;
    const auto leader_end = leader.symbol_index + 1U;
    if (!within_grace || (symbols - leader_end != prefix) || (leader.errors_a + leader.errors_b == 0U) || (ale_word_type(leader.word) != Ale2GWordType::to))
    {
        return false;
    }

    const auto expected = ale_encode_word(leader.word).symbols;
    for (std::size_t i = 0U; i < prefix; ++i)
    {
        const auto& fresh = window[ale_symbols_per_word - prefix + i];
        if (!(fresh.energy[expected[i]] > 0.0F) || disputed_bits(fresh, expected[i]) != 0U)
        {
            return false;
        }
    }
    return true;
}

// 50K view: a weak tone can lose the eight-way decision while the three copies
// of each bit still agree with the transmitted code.
// Detailed view: beyond the ordinary acquisition limit, require both sets of
// combined bit signs to be exact Golay words before correction. A zero LLR
// would otherwise count as a zero bit, so exclude ties and check S49 too.
// 5th-grade view: accept more close calls only when every bit checks out.
[[nodiscard]] bool supports_soft_acquisition(const Ale2GDecodedWord& decoded, const std::array<float, ale_frame_bit_count>& llrs, std::uint8_t mismatches) noexcept
{
    return (mismatches <= soft_acquisition_limit) && (decoded.errors_a == 0U) && (decoded.errors_b == 0U) && (llrs.back() > 0.0F) &&
           std::ranges::none_of(llrs, [](float value) { return value == 0.0F; });
}

// Check one bit while holding the other Golay half and S49 fixed. In a
// tribit the two outside bits can belong to the same half. Let that other
// bit take either value, except where the tribit straddles S49.
[[nodiscard]] float flip_advantage(const EnergyWindow& window, const HardWindow& reference, std::size_t bit, std::size_t copy) noexcept
{
    const auto offset = bit + (copy * ale_frame_bit_count);
    const auto symbol = offset / ale_bits_per_symbol;
    const auto position = offset % ale_bits_per_symbol;
    const auto& energy = window[symbol].energy;
    const std::size_t current = reference[symbol];
    const auto flipped = current ^ (4U >> position);
    std::size_t other = 0U;
    if (position == 0U && bit + 2U < ale_coded_bit_count)
    {
        other = 1U;
    }
    else if (position == 2U && bit >= 2U)
    {
        other = 4U;
    }
    return std::max(energy[flipped], energy[flipped ^ other]) - std::max(energy[current], energy[current ^ other]);
}

// Golay is linear. Decode the differences from the proposed half, so
// the inverted B check bits cancel. A tied vote leaves the bit alone.
[[nodiscard]] std::uint32_t conditional_changes(const EnergyWindow& window, const HardWindow& reference, std::size_t half) noexcept
{
    std::uint32_t difference = 0U;
    for (std::size_t bit = half; bit < ale_coded_bit_count; bit += 2U)
    {
        float advantage = 0.0F;
        for (std::size_t copy = 0U; copy < ale_redundancy; ++copy)
        {
            advantage += flip_advantage(window, reference, bit, copy);
        }
        difference = (difference << 1U) | (advantage > 0.0F ? 1U : 0U);
    }
    return difference;
}

// A weight-four syndrome has six equally near codewords. Each accounts
// for four different error positions: any overlap would put two codewords
// less than eight bits apart. Flip one unvisited bit to enter the radius-3
// sphere, then skip all four positions that lead to the same neighbor.
template <typename Check> [[nodiscard]] bool stronger_neighbor(std::uint32_t difference, const Check& stronger) noexcept
{
    const auto nearest = golay_decode(difference);
    if (nearest.corrected)
    {
        return stronger(nearest.data);
    }

    std::uint32_t remaining = golay_codeword_mask;
    constexpr auto neighbors = ale_coded_bit_count / 2U / (golay_max_correctable + 1U);
    for (std::size_t i = 0U; i < neighbors; ++i)
    {
        const auto bit = remaining & (~remaining + 1U);
        const auto alternative = golay_decode(difference ^ bit);
        if (!alternative.corrected)
        {
            return false;
        }
        if (stronger(alternative.data))
        {
            return true;
        }
        remaining &= ~(difference ^ golay_encode(alternative.data));
    }
    return false;
}

// Six weak positions per half give 64 assignments.
constexpr auto weak_positions = 2U * golay_max_correctable;
static_assert(weak_positions == 6U);

// 50K view: find the six least certain bits of one Golay half.
// Detailed view: take the smallest remaining absolute LLR on each pass.
// Equal magnitudes keep the first bit in transmit order. S49 is outside
// both halves. The mask runs from the most significant bit to the least.
// 5th-grade view: mark the places where a small change could flip the bit.
[[nodiscard]] std::uint32_t weakest_signs(const SlotLlrs& llrs, std::size_t half) noexcept
{
    std::uint32_t erased = 0U;
    for (std::size_t i = 0U; i < weak_positions; ++i)
    {
        std::uint32_t next = 0U;
        float least = 0.0F;
        for (std::size_t bit = half; bit < ale_coded_bit_count; bit += 2U)
        {
            const auto mask = 1U << (ale_golay_codeword_bits - 1U - bit / 2U);
            if ((erased & mask) == 0U && (next == 0U || std::abs(llrs[bit]) < least))
            {
                least = std::abs(llrs[bit]);
                next = mask;
            }
        }
        erased |= next;
    }

    return erased;
}

// 50K view: look for a rival where the soft decisions are least certain.
// Detailed view: form differences from the transmitted bit pattern of the
// proposed word. This also cancels the inversion in half B. Try every
// assignment of the six weakest signs. A competitor may disagree in up to
// three of the remaining 18 positions. Score it only under its own assignment,
// so a correction inside the six cannot cause duplicate comparisons.
// 5th-grade view: cover the bits that are hard to hear. Check whether the
// bits left over could belong to a different word.
template <typename Check> [[nodiscard]] bool close_soft_neighbor(const SlotLlrs& llrs, const Ale2GEncodedWord& reference, std::size_t half, const Check& veto) noexcept
{
    std::uint32_t delta = 0U;
    for (std::size_t bit = half; bit < ale_coded_bit_count; bit += 2U)
    {
        const bool differs = (llrs[bit] < 0.0F) != (reference.frame[bit] != 0U);
        delta = (delta << 1U) | (differs ? 1U : 0U);
    }

    const auto erased = weakest_signs(llrs, half);
    auto subset = erased;
    for (std::size_t i = 0U; i < (1U << weak_positions); ++i)
    {
        const auto trial = delta ^ subset;
        const auto decoded = golay_decode(trial);
        if (decoded.corrected && decoded.data != 0U && ((golay_encode(decoded.data) ^ trial) & erased) == 0U && veto(decoded.data))
        {
            return true;
        }
        // Subtract one and clear the bits outside the mask. This visits
        // every subset in descending order, with zero as the last trial.
        if (subset != 0U)
        {
            subset = (subset - 1U) & erased;
        }
    }
    return false;
}

// 50K view: require extra separation when the current word has little support.
// Detailed view: challenge each half independently, with the other held fixed.
// Normally the rival must gain more than one mean peak. In the uncertain
// soft slots the proposed word itself must lead by at least that much.
// Compare the same 49 tones in either case. A rival can only veto, never
// supply received text or a quality measurement.
// 5th-grade view: if the sounds fit a different word much better, skip this one.
[[nodiscard]] bool has_competing_word(const EnergyWindow& window, const HardWindow& tones, std::uint32_t word, const SlotLlrs* signs) noexcept
{
    const auto reference = ale_encode_word(word);
    for (std::size_t half = 0U; half < 2U; ++half)
    {
        const auto veto = [&](std::uint32_t delta) noexcept
        {
            if (delta == 0U)
            {
                return false;
            }
            const auto other = ale_encode_word(word ^ (half == 0U ? delta << golay_data_bits : delta)).symbols;
            return beats_margin(window, tones, reference.symbols, other, 0U, signs != nullptr ? -1.0F : 1.0F);
        };
        if (stronger_neighbor(conditional_changes(window, reference.symbols, half), veto))
        {
            return true;
        }
        if (signs != nullptr && close_soft_neighbor(*signs, reference, half, veto))
        {
            return true;
        }
    }
    return false;
}

// 50K view: after a miss, check the strength of the tones a weak word predicts.
// Detailed view: compare the predicted bin with the peak in each symbol, using
// the same background-corrected energies as the decoder. Require three quarters
// of the sum of the peaks. This is a receiver policy, not a calibrated SNR.
// 5th-grade view: many close seconds can still support the word. A string of
// distant seconds after a gap is a poor reason to resume reading.
[[nodiscard]] bool supported_after_gap(const std::array<Ale2GToneEnergies, ale_symbols_per_word>& window, std::uint32_t word) noexcept
{
    const auto reference = ale_encode_word(word);
    float predicted = 0.0F;
    float peaks = 0.0F;
    for (std::size_t i = 0U; i < window.size(); ++i)
    {
        predicted += window[i].energy[reference.symbols[i]];
        peaks += std::ranges::max(window[i].energy);
    }
    return (peaks > 0.0F) && (predicted >= 0.75F * peaks);
}

[[nodiscard]] bool passes_word_checks(const Ale2GDecodedWord& decoded, const Ale2GReceiveOptions& options, std::size_t silent_symbols) noexcept
{
    const std::uint32_t corrections = decoded.errors_a + decoded.errors_b;
    // The corrections cap is a HARD-path discriminator: it expresses Golay's
    // bounded-distance radius. The ML decoder is deliberately not limited to that
    // radius, so applying the cap to it would throw away the very gain it exists for.
    // In soft mode the residual is the discriminator that matters.
    // A slot that is mostly digital silence (a muted or stalled input: every bin exactly
    // zero) carries no evidence, yet its decode can land inside the locked tracker's
    // tolerant residual limit. Reject it rather than extending a frame with a
    // decoded hypothesis that has too little nonzero input support.
    return decoded.valid && (decoded.vote_disagreements <= options.maximum_vote_disagreements) && ((options.engine != Ale2GEngine::hard) || (corrections <= options.maximum_errors)) &&
           ((2U * silent_symbols) <= ale_symbols_per_word);
}

// 50K view: screen only the extra windows spanning two timing estimates.
// Detailed view: allow half the usual acquisition mismatch budget when joining
// old and replayed tones. Reject noise before paying for two soft Golay searches.
// A soft engine must confirm the same word. At 49 fresh symbols the usual
// engine runs alone. This extra margin is receiver policy.
// 5th-grade view: when joining two readings, check that they fit together.
[[nodiscard]] Ale2GDecodedWord decode_slot(std::span<const Ale2GToneEnergies, ale_symbols_per_word> window, const HardWindow& tones, std::span<float, ale_frame_bit_count> llrs, bool soft,
                                           bool mixed) noexcept
{
    Ale2GDecodedWord hard{};
    if (mixed || !soft)
    {
        hard = ale_decode_word(tones);
        constexpr auto mixed_limit = ale_acquisition_maximum_mismatches / 2U;
        if (mixed && (!hard.valid || (residual_of(tones, hard.word) > mixed_limit)))
        {
            return {};
        }
        if (!soft)
        {
            return hard;
        }
    }

    std::uint8_t votes = 0U;
    ale_word_frame_llrs(window, llrs, votes);
    const Ale2GDecodedWord decoded = ale_decode_frame_llrs(llrs, votes);
    return (mixed && (decoded.word != hard.word)) ? Ale2GDecodedWord{} : decoded;
}

} // namespace

void Ale2GWordTracker::configure(const Ale2GReceiveOptions& options) noexcept
{
    mOptions = options;
    reset();
}

void Ale2GWordTracker::reset() noexcept
{
    mRing = {};
    mHead = 0U;
    mFilled = 0U;
    mSymbols = 0U;
    mPhaseStart = 0U;
    mLocked = false;
    mLockedPhase = 0U;
    mConsecutiveMisses = 0U;
    mHaveCandidate = false;
    mCandidate = Ale2GReceivedWord{};
    mRankingRemaining = 0U;
    mAccumulatedLlrs = {};
    mAccumulatedWords = 0U;
    mBackground = Ale2GToneBackground{};
}

// 50K view: keep the start of the first word when timing improves mid-word.
// Detailed view: a full ring starts at mHead. Put it in receive order before
// shortening it so the background estimator still sees a contiguous prefix.
// Reuse the same ordinals for the replacement observations and their SNR data.
// 5th-grade view: keep the part we cannot hear again and redo the rest.
bool Ale2GWordTracker::rewind_uncommitted(std::size_t replay_symbols) noexcept
{
    if (mLocked || mHaveCandidate || (replay_symbols == 0U) || (replay_symbols >= mFilled))
    {
        return false;
    }

    if (mFilled == ale_symbols_per_word)
    {
        std::ranges::rotate(mRing, mRing.begin() + mHead);
    }

    mFilled -= replay_symbols;
    mHead = mFilled;
    mSymbols -= replay_symbols;
    mPhaseStart = mSymbols;
    mBackground = {};
    return true;
}

// 50K view: update raw history before decoding a complete symbol window.
// Detailed view: advance the ring and symbol counter, then refresh background
// from raw energies on the existing cadence. Decoding waits until the ring is full.
// 5th-grade view: keep the incoming measurements in order before comparing them.
bool Ale2GWordTracker::append_symbol(const Ale2GToneEnergies& energies, std::size_t symbol, bool excise) noexcept
{
    // Keep the raw tone energies, not just the decision: the hard engine takes their
    // argmax, the soft engine derives calibrated LLRs from them. Raw is also what the
    // background estimate must see - whitening the history with a previous estimate
    // would drive it toward zero over successive passes.
    mRing[mHead] = energies;
    mHead = (mHead + 1U) % ale_symbols_per_word;

    if (mFilled < ale_symbols_per_word)
    {
        ++mFilled;
    }

    ++mSymbols;
    if (mRankingRemaining != 0U)
    {
        --mRankingRemaining;
    }

    // `mRing` holds `mFilled` valid entries: the leading ones while filling, all of
    // them once wrapped. Steady interference does not need per-symbol tracking, so the
    // estimate is refreshed on a coarse cadence and held in between.
    if (excise && (((symbol - mPhaseStart) % ale_background_update_symbols) == 0U))
    {
        mBackground = ale_estimate_tone_background(std::span<const Ale2GToneEnergies>{mRing.data(), mFilled});
    }

    return mFilled >= ale_symbols_per_word;
}

// 50K view: accumulate evidence while the word repeats.
// Detailed view: a changed word can follow a strong address even in a fade. Keep
// the clean-slot override. For a noisier change, require the single word to fit
// this slot better than the sum and to meet the tracking residual limit.
// 5th-grade view: stop adding old votes when they hide the new word.
Ale2GDecodedWord Ale2GWordTracker::combine_slot(const Ale2GDecodedWord& slot, const std::array<float, ale_frame_bit_count>& llrs, const HardWindow& tones) noexcept
{
    std::array<float, ale_frame_bit_count> combined{};
    for (std::size_t index = 0U; index < ale_frame_bit_count; ++index)
    {
        combined[index] = mAccumulatedLlrs[index] + llrs[index];
    }

    const Ale2GDecodedWord repeated = ale_decode_frame_llrs(combined, slot.vote_disagreements);
    if ((mAccumulatedWords > 0U) && (slot.word != repeated.word))
    {
        const auto residual = residual_of(tones, slot.word);
        if ((residual <= ale_cross_word_reset_mismatches) || ((residual <= mOptions.maximum_symbol_mismatches) && (residual < residual_of(tones, repeated.word))))
        {
            mAccumulatedLlrs = llrs;
            mAccumulatedWords = 1U;
            return slot;
        }
    }

    mAccumulatedLlrs = combined;
    ++mAccumulatedWords;
    return (mAccumulatedWords >= ale_cross_word_minimum) ? repeated : slot;
}

bool Ale2GWordTracker::accepts_residual(const Ale2GDecodedWord& decoded, std::uint8_t mismatches, const std::array<float, ale_frame_bit_count>& llrs, const EnergyWindow& window,
                                        const HardWindow& tones) const noexcept
{
    if (mismatches > mOptions.maximum_symbol_mismatches)
    {
        return false;
    }

    const bool soft = mOptions.engine != Ale2GEngine::hard;
    if (!mLocked)
    {
        return (mismatches <= ale_acquisition_maximum_mismatches) || (soft && supports_soft_acquisition(decoded, llrs, mismatches));
    }

    if (mismatches <= soft_acquisition_limit)
    {
        return true;
    }
    const bool after_gap = soft && mConsecutiveMisses != 0U;
    if (after_gap && !supported_after_gap(window, decoded.word))
    {
        return false;
    }

    // Continuity cannot support the first word back. At 24 wrong tones,
    // even uninterrupted tracking has barely half the hard decisions.
    // Use only this slot's signs, including in cross-word mode.
    const bool uncertain = after_gap || (soft && mismatches >= ale_symbols_per_word / 2U);
    return !has_competing_word(window, tones, decoded.word, uncertain ? &llrs : nullptr);
}

// 50K view: apply phase acquisition or locked-phase tracking to one decoded slot.
// Detailed view: a locked miss counts toward loss of synchronization. Acquisition
// ranks candidates until a clear leader or the deadline, then resets accumulated
// evidence on commitment. No decoder or acceptance threshold is changed here.
// 5th-grade view: keep a working alignment through a short fade, but search again
// after repeated misses. While searching, compare the candidates before choosing.
bool Ale2GWordTracker::accept_candidate(const Ale2GReceivedWord& candidate_word, bool accepted, const HardWindow& tones, const EnergyWindow& window, Ale2GReceivedWord& word) noexcept
{
    if (mLocked)
    {
        if (accepted)
        {
            word = candidate_word;
            mConsecutiveMisses = 0U;
            return true;
        }

        ++mConsecutiveMisses;

        if (mConsecutiveMisses >= ale_sync_loss_words)
        {
            mLocked = false;
            mHaveCandidate = false;
            mAccumulatedLlrs = {};
            mAccumulatedWords = 0U;
        }

        return false;
    }

    // Only a potential new leader needs the rotation check. Rejecting a candidate
    // never delays an existing deadline, even on the last symbol of the search.
    const bool leads = !mHaveCandidate || (candidate_word.symbol_mismatches < mCandidate.symbol_mismatches);
    // A weak leader must not rescue an alignment due to expire before
    // normal ranking finishes. Replaying a new timing starts a fresh grace
    // period at mPhaseStart. Exact words still lock at any age.
    const auto remaining = mHaveCandidate ? mRankingRemaining : ale_symbols_per_word - 1U;
    const bool within_grace = (mSymbols - mPhaseStart) <= (ale_stream_acquire_symbols - remaining);
    const auto decision = (accepted && leads) ? compare_phases(tones, window, candidate_word, within_grace) : PhaseDecision::reject;
    if (decision != PhaseDecision::reject)
    {
        if (!mHaveCandidate)
        {
            mHaveCandidate = true;
            mRankingRemaining = remaining;
        }
        mCandidate = candidate_word;
    }

    // Early delivery does not move the stream's timing deadline.
    const bool decided = (decision == PhaseDecision::lock) || (mRankingRemaining == 0U);
    if (mHaveCandidate && (decided || repeat_confirms(mCandidate, window, mSymbols, within_grace)))
    {
        word = mCandidate;
        mLocked = true;
        mLockedPhase = mCandidate.symbol_index % ale_symbols_per_word;
        mConsecutiveMisses = 0U;
        mHaveCandidate = false;
        mAccumulatedLlrs = {};
        mAccumulatedWords = 0U;
        return true;
    }

    return false;
}

bool Ale2GWordTracker::push(const Ale2GToneEnergies& energies, Ale2GReceivedWord& word) noexcept
{
    const bool excise = mOptions.remove_tone_background;
    const Ale2GEngine engine = mOptions.engine;
    // Index of THIS symbol. Everything below is expressed against it, so the tracker
    // behaves identically whether the symbols arrive one block at a time or all at once.
    const std::size_t symbol = mSymbols;
    if (!append_symbol(energies, symbol, excise))
    {
        return false;
    }

    const std::size_t phase = symbol % ale_symbols_per_word;

    // While locked, only the locked phase is examined - that is what makes an alias at
    // another phase unreachable rather than merely improbable.
    if (mLocked && (phase != mLockedPhase))
    {
        return false;
    }

    // Oldest-first view of the ring: the trailing 49 symbols in transmit order,
    // whitened by the current background so that every decision below - argmax, vote,
    // LLR and residual alike - is made on excess energy over each tone's own persistent
    // level rather than on raw energy.
    std::array<Ale2GToneEnergies, ale_symbols_per_word> window{};
    HardWindow hard_window{};
    std::size_t silent_symbols = 0U; // digital zeros: no energy in any bin

    for (std::size_t index = 0U; index < ale_symbols_per_word; ++index)
    {
        window[index] = mRing[(mHead + index) % ale_symbols_per_word];
        silent_symbols += (window[index].dominance() == 0.0F) ? 1U : 0U;

        if (excise)
        {
            mBackground.remove(window[index]);
        }

        hard_window[index] = window[index].hard_symbol();
    }

    const bool soft_engine = (engine != Ale2GEngine::hard);
    const bool mixed = (mPhaseStart != 0U) && ((mSymbols - mPhaseStart) < ale_symbols_per_word);
    std::array<float, ale_frame_bit_count> slot_llrs{};
    Ale2GDecodedWord decoded = decode_slot(window, hard_window, slot_llrs, soft_engine, mixed);

    if ((engine == Ale2GEngine::soft_cross_word) && mLocked)
    {
        decoded = combine_slot(decoded, slot_llrs, hard_window);
    }

    bool accepted = passes_word_checks(decoded, mOptions, silent_symbols);
    std::uint8_t mismatches = 0U;

    if (accepted)
    {
        // Re-encode residual: how many of the 49 received symbols the decoded word
        // fails to explain. FEC-independent, and the measure acquisition ranks
        // candidate phases by. It also catches the miscorrections extended Golay can
        // produce when the true error weight is >= 5.
        mismatches = residual_of(hard_window, decoded.word);
        accepted = accepts_residual(decoded, mismatches, slot_llrs, window, hard_window);
    }

    const Ale2GReceivedWord candidate_word{decoded.word, decoded.errors_a, decoded.errors_b, decoded.vote_disagreements, mismatches, symbol};

    return accept_candidate(candidate_word, accepted, hard_window, window, word);
}

} // namespace modem::m141
