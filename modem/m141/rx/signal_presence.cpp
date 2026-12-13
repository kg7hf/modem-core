// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#include "modem/m141/rx/signal_presence.hpp"

#include "modem/common/convert.hpp"
#include "modem/m141/rx/symbol_timing.hpp"
#include "modem/m141/rx/tone_detector.hpp"

#include <array>
#include <limits>

// =============================================================================
// signal_presence.cpp - the Tds detect stage
// =============================================================================
// The reasoning, and what rules out the three simpler tests, is in the header. This is
// the mechanical part: score every candidate alignment over the same window, and report
// how much the best one stands out from the average.
// =============================================================================

namespace modem::m141
{

namespace
{

// Fewest symbols the per-tone envelope is estimated from. Below this a window says too
// little to call steady, and the term reports a variation no ceiling admits.
constexpr std::size_t ale_presence_minimum_envelope_symbols = 8U;

// THE ENVELOPE TERM, PER TONE. Each symbol's total energy is
// divided by the mean total of the symbols that carried the SAME winning tone, and the
// coefficient of variation is taken over those ratios. A tone seen only once has nothing
// to be compared with and is left out.
//
// 8-FSK is constant envelope only on a flat channel. Over two paths each tone arrives at
// its own gain, so the plain CV of total energy follows whichever tone was sent and read
// faded ALE as keyed: 15-18 % of landings detected at CCIR Good and Poor in the test
// channel, and 8.6 % of real decoded ALE windows in 14.5 h of the station's own live
// captures. Keying and speech vary in TIME, which a per-tone mean does not remove.
[[nodiscard]] float per_tone_envelope_cv(std::span<const float> totals, std::span<const std::uint8_t> tones) noexcept
{
    std::array<float, ale_tone_count> sum{};
    std::array<std::size_t, ale_tone_count> count{};

    for (std::size_t index = 0U; index < totals.size(); ++index)
    {
        sum[tones[index]] += totals[index];
        ++count[tones[index]];
    }

    float ratio_sum = 0.0F;
    float ratio_square_sum = 0.0F;
    std::size_t ratios = 0U;

    for (std::size_t index = 0U; index < totals.size(); ++index)
    {
        const std::uint8_t tone = tones[index];

        if ((count[tone] < 2U) || (sum[tone] <= 0.0F))
        {
            continue;
        }

        const float ratio = totals[index] / ::modem::common::mean(sum[tone], count[tone]);
        ratio_sum += ratio;
        ratio_square_sum += ratio * ratio;
        ++ratios;
    }

    if (ratios < ale_presence_minimum_envelope_symbols)
    {
        return std::numeric_limits<float>::infinity();
    }

    // The ratios average 1 by construction, so their spread is already relative.
    const float ratio_mean = ::modem::common::mean(ratio_sum, ratios);
    const float variance = ::modem::common::mean(ratio_square_sum, ratios) - (ratio_mean * ratio_mean);
    return ((variance > 0.0F) ? ::modem::common::real_ops<float>::sqrt(variance) : 0.0F) / ratio_mean;
}

// THE LARGEST SHARE OF SYMBOLS ANY ONE TONE WON. 8-FSK data spreads over all eight
// tones; keyed CW and a parked carrier pile onto one. Needed beside the per-tone envelope
// because that term cannot see keying: the gaps between key-downs are won by noise on
// other tones, so grouping symbols by tone puts the gaps in groups of their own.
[[nodiscard]] float largest_tone_share(std::span<const std::uint8_t> tones) noexcept
{
    std::array<std::size_t, ale_tone_count> count{};
    std::size_t largest = 0U;

    for (const std::uint8_t tone : tones)
    {
        ++count[tone];
        largest = (count[tone] > largest) ? count[tone] : largest;
    }

    return ::modem::common::mean(::modem::common::as_real(largest), tones.size());
}

// THE PER-SYMBOL WALK, LIFTED OUT OF THE DETECTOR. Two jobs were sharing one function:
// scoring every candidate alignment and judging the three terms, and then walking the
// symbols at the winner to collect the transition rate and the envelope. Together they
// put ale_detect_signal_presence at CCN 18, over the repository's no-regression gate
// (tests/tools/complexity_gate.py), whose standing instruction is to ratchet that count
// DOWN rather than raise the baseline for a new function. Nothing about the measurement
// changed: this is the same code in the same order, reading result.best_offset and
// writing back the same three fields.
void ale_measure_at_alignment(std::span<const float> audio, std::size_t measure, Ale2GPresenceResult& result) noexcept
{
    std::uint8_t previous = 0U;
    bool have_previous = false;
    std::size_t pairs = 0U;
    std::size_t changes = 0U;
    std::array<float, ale_presence_measure_symbols_max> totals{};
    std::array<std::uint8_t, ale_presence_measure_symbols_max> tones{};
    std::size_t energy_count = 0U;

    for (std::size_t symbol = 0U; symbol < measure; ++symbol)
    {
        const std::size_t start = result.best_offset + (symbol * ale_samples_per_symbol);

        if ((start + ale_samples_per_symbol) > audio.size())
        {
            break;
        }

        Ale2GToneEnergies energies{};

        if (!ale_detect_tones(audio.subspan(start, ale_samples_per_symbol), energies).is_ok())
        {
            break;
        }

        // TOTAL energy this symbol, for the envelope term. 8-FSK moves energy
        // between tones and does not change how much there is.
        float symbol_energy = 0.0F;

        for (const float bin : energies.energy)
        {
            symbol_energy += bin;
        }

        const std::uint8_t winner = energies.hard_symbol();
        totals[energy_count] = symbol_energy;
        tones[energy_count] = winner;
        ++energy_count;

        if (have_previous)
        {
            ++pairs;

            if (winner != previous)
            {
                ++changes;
            }
        }

        previous = winner;
        have_previous = true;
    }

    result.transition_rate = ::modem::common::mean(::modem::common::as_real(changes), pairs);
    result.measured = energy_count;
    result.envelope_cv = per_tone_envelope_cv(std::span<const float>{totals.data(), energy_count}, std::span<const std::uint8_t>{tones.data(), energy_count});
    result.tone_share = largest_tone_share(std::span<const std::uint8_t>{tones.data(), energy_count});
}

// Score every candidate alignment and keep the best: fills best_offset, peak, mean and
// offsets. Each score reads ale_timing_search_symbols symbols from its offset, so this
// needs ale_presence_samples_for(ale_timing_search_symbols) of audio and reads no more,
// however long the span is.
void ale_score_alignments(std::span<const float> audio, Ale2GPresenceResult& result) noexcept
{
    float peak = -1.0F;
    float total = 0.0F;
    std::size_t scored = 0U;

    for (std::size_t offset = 0U; offset < ale_samples_per_symbol; offset += ale_presence_offset_step)
    {
        // Whitened, because an unwhitened carrier is confidently dominant at every
        // offset and flattens the very peak this is measuring (symbol_timing.hpp).
        const float score = ale_score_alignment(audio, offset, true);
        total += score;
        ++scored;

        if (score > peak)
        {
            peak = score;
            result.best_offset = offset;
        }
    }

    if (scored == 0U)
    {
        return;
    }

    const float mean = ::modem::common::mean(total, scored);
    result.peak = peak;
    result.mean = mean;
    result.offsets = scored;

    // Diagnostic only. Measured not to discriminate - a parked carrier beats real ALE on
    // it - and kept because it is free and says something about the alignment curve.
    if (mean > 0.0F)
    {
        result.peak_to_mean = peak / mean;
    }
}

} // namespace

Ale2GPresenceResult ale_detect_signal_presence(std::span<const float> audio, const Ale2GPresenceConfig& config) noexcept
{
    Ale2GPresenceResult result{};

    const std::size_t measure = (config.measure_symbols < 2U) ? 2U : (config.measure_symbols > ale_presence_measure_symbols_max) ? ale_presence_measure_symbols_max : config.measure_symbols;

    if (audio.size() < ale_presence_samples_for(ale_timing_search_symbols))
    {
        // NO DECISION. Deliberately not "absent": a caller that treats a short window as
        // a vacant channel would step off a channel it never actually listened to.
        return result;
    }

    ale_score_alignments(audio, result);

    if (audio.size() < ale_presence_samples_for(measure))
    {
        // EARLY REJECTION. Dominance is settled by the alignment
        // search's 16 symbols whatever `measure` is, so a channel below the floor now is
        // below it on the full window too: the verdict is final and the scanner may step
        // after 136 ms instead of 264. Above the floor nothing is decided yet - the other
        // two terms need the full measurement.
        result.decided = (result.offsets != 0U) && (result.peak < config.min_dominance);
        return result;
    }

    // At the winning alignment, how often does the dominant TONE change between
    // consecutive symbols? Data moves; a carrier does not. And how steady is the total
    // energy, which is what rejects anything keyed.
    ale_measure_at_alignment(audio, measure, result);
    result.decided = (result.offsets != 0U);

    // THREE TERMS. Dominance rejects noise, transitions reject a steady carrier, and the
    // envelope rejects anything keyed - and the third is not optional, because CW
    // satisfies the first two (see the header).
    result.present = (result.peak >= config.min_dominance) && (result.transition_rate >= config.min_transition_rate) && (result.envelope_cv <= config.max_envelope_cv) &&
                     (result.tone_share <= config.max_tone_share);
    return result;
}

} // namespace modem::m141
