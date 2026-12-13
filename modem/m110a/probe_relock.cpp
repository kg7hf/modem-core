// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#include "modem/m110a/probe_relock.hpp"

#include "modem/m110a/demapper.hpp"
#include "modem/m110a/scrambler.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <limits>

namespace modem::m110a
{

ProbeRelockResult search_body_probes(ProbeSampleView half_symbols, std::uint64_t first_body_symbol, const BodyBlockPlan& plan, std::size_t frame_index, int minimum_shift_half_symbols,
                                     int maximum_shift_half_symbols, float carrier_frequency_radians_per_symbol, std::optional<int> preferred_shift_half_symbols) noexcept
{
    ProbeRelockResult result{};
    constexpr std::size_t scored_frames = 2U;
    constexpr std::size_t maximum_probes = 20U;
    const auto frames_per_block = plan.unknown_symbols_per_probe == 0U ? 0U : plan.data_channel_symbols / plan.unknown_symbols_per_probe;
    if (plan.known_symbols_per_probe == 0U || plan.known_symbols_per_probe > maximum_probes || frame_index + scored_frames > frames_per_block ||
        minimum_shift_half_symbols > maximum_shift_half_symbols || maximum_shift_half_symbols - minimum_shift_half_symbols > 1024 || half_symbols.samples.empty() ||
        half_symbols.first_half_symbol > half_symbols.last_half_symbol || (half_symbols.circular && (half_symbols.samples.size() & (half_symbols.samples.size() - 1U)) != 0U) ||
        first_body_symbol > static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max() / 2))
    {
        return result;
    }

    const auto frame_symbols = plan.frame_symbols();
    BodyDataRandomizer randomizer{};
    for (std::size_t symbol = 0U; symbol < frame_index * frame_symbols; ++symbol)
    {
        randomizer.advance();
    }

    std::array<std::array<::modem::common::IQSample, maximum_probes>, scored_frames> references{};
    for (std::size_t frame = 0U; frame < scored_frames; ++frame)
    {
        for (std::size_t symbol = 0U; symbol < plan.unknown_symbols_per_probe; ++symbol)
        {
            randomizer.advance();
        }

        const auto current_frame = frame_index + frame;
        const std::uint8_t known_value = current_frame + 2U == frames_per_block ? plan.designators.d1 : current_frame + 1U == frames_per_block ? plan.designators.d2 : std::uint8_t{0U};
        for (std::size_t symbol = 0U; symbol < plan.known_symbols_per_probe; ++symbol)
        {
            const auto probe_tribit = plan.known_symbols_per_probe == 20U && symbol >= 16U ? 0U : body_channel_symbol_tribit(known_value, symbol);
            references[frame][symbol] = psk8_symbol(tribit_add(probe_tribit, randomizer.next_tribit()));
        }
    }

    // The matched probe and carrier rotation do not depend on the shift.
    // Precompute them once so a wide fault search does no trigonometry per
    // candidate on the audio callback.
    std::array<std::array<::modem::common::IQSample, maximum_probes>, scored_frames> matched{};
    for (std::size_t frame = 0U; frame < scored_frames; ++frame)
    {
        for (std::size_t symbol = 0U; symbol < plan.known_symbols_per_probe; ++symbol)
        {
            const auto phase = -carrier_frequency_radians_per_symbol * static_cast<float>(symbol);
            matched[frame][symbol] = std::polar(1.0F, phase) * std::conj(references[frame][symbol]);
        }
    }

    const auto expected = static_cast<std::int64_t>(2U * (first_body_symbol + frame_index * frame_symbols + plan.unknown_symbols_per_probe)) + 1;
    const auto preferred_shift = preferred_shift_half_symbols.value_or(minimum_shift_half_symbols + (maximum_shift_half_symbols - minimum_shift_half_symbols) / 2);
    int best_shift{};
    float best = -1.0F;
    float second = -1.0F;
    for (int shift = minimum_shift_half_symbols; shift <= maximum_shift_half_symbols; ++shift)
    {
        float total{};
        bool valid = true;
        for (std::size_t frame = 0U; frame < scored_frames; ++frame)
        {
            ::modem::common::IQSample correlation{};
            float energy{};
            const auto frame_first = expected + static_cast<std::int64_t>(shift) + static_cast<std::int64_t>(frame * 2U * frame_symbols);
            for (std::size_t symbol = 0U; symbol < plan.known_symbols_per_probe; ++symbol)
            {
                const auto absolute = frame_first + static_cast<std::int64_t>(2U * symbol);
                if (absolute < 0 || static_cast<std::uint64_t>(absolute) < half_symbols.first_half_symbol || static_cast<std::uint64_t>(absolute) >= half_symbols.last_half_symbol)
                {
                    valid = false;
                    break;
                }
                const auto index = half_symbols.circular ? static_cast<std::size_t>(absolute) & (half_symbols.samples.size() - 1U)
                                                         : static_cast<std::size_t>(static_cast<std::uint64_t>(absolute) - half_symbols.first_half_symbol);
                if (index >= half_symbols.samples.size())
                {
                    valid = false;
                    break;
                }
                const auto sample = half_symbols.samples[index];
                correlation += sample * matched[frame][symbol];
                energy += std::norm(sample);
            }
            if (!valid)
            {
                break;
            }
            total += std::norm(correlation) / (std::max(energy, 1.0e-12F) * static_cast<float>(plan.known_symbols_per_probe));
        }
        if (!valid)
        {
            continue;
        }
        const auto score = total / static_cast<float>(scored_frames);
        // Probes can repeat at a different frame phase. Treat scores within
        // one percent as tied and pick the phase nearest the timing estimate;
        // the ambiguity remains visible to the caller for decoder validation.
        if (score > best + 0.01F || (score > best - 0.01F && std::abs(shift - preferred_shift) < std::abs(best_shift - preferred_shift)))
        {
            if (std::abs(shift - best_shift) > 1)
            {
                second = std::max(second, best);
            }
            best = score;
            best_shift = shift;
        }
        else if (score > second && std::abs(shift - best_shift) > 1)
        {
            second = score;
        }
    }

    if (best >= 0.0F)
    {
        result.found = true;
        result.shift_half_symbols = best_shift;
        result.score = best;
        result.runner_up_score = std::max(second, 0.0F);
        result.ambiguous = result.runner_up_score >= 0.9F * result.score;
    }
    return result;
}

ProbeRelockResult search_75_groups(ProbeSampleView half_symbols, std::uint64_t first_body_symbol, const BodyBlockPlan& plan, std::size_t group_index, int minimum_shift_half_symbols,
                                   int maximum_shift_half_symbols, float carrier_frequency_radians_per_symbol, std::optional<int> preferred_shift_half_symbols) noexcept
{
    ProbeRelockResult result{};
    constexpr std::size_t spread_symbols = 32U;
    constexpr std::size_t scored_groups = 3U;
    if (plan.mode.data_rate != ::modem::common::DataRate::bps75 || group_index + scored_groups > plan.data_channel_symbols || minimum_shift_half_symbols > maximum_shift_half_symbols ||
        maximum_shift_half_symbols - minimum_shift_half_symbols > 1024 || half_symbols.samples.empty() || half_symbols.first_half_symbol > half_symbols.last_half_symbol ||
        (half_symbols.circular && (half_symbols.samples.size() & (half_symbols.samples.size() - 1U)) != 0U) ||
        first_body_symbol > static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max() / 2))
    {
        return result;
    }

    BodyDataRandomizer randomizer{};
    for (std::size_t symbol = 0U; symbol < group_index * spread_symbols; ++symbol)
    {
        randomizer.advance();
    }
    std::array<std::array<std::array<::modem::common::IQSample, spread_symbols>, 4U>, scored_groups> matched{};
    for (std::size_t group = 0U; group < scored_groups; ++group)
    {
        const bool exceptional = group_index + group + 1U == plan.data_channel_symbols;
        for (std::uint8_t dibit = 0U; dibit < 4U; ++dibit)
        {
            auto candidate = randomizer;
            for (std::size_t spread = 0U; spread < spread_symbols; ++spread)
            {
                const auto tribit = tribit_add(body_75_spread_tribit(dibit, exceptional, spread), candidate.next_tribit());
                const auto phase = -carrier_frequency_radians_per_symbol * static_cast<float>(spread);
                matched[group][dibit][spread] = std::polar(1.0F, phase) * std::conj(psk8_symbol(tribit));
            }
        }
        for (std::size_t spread = 0U; spread < spread_symbols; ++spread)
        {
            randomizer.advance();
        }
    }

    const auto first_half = static_cast<std::int64_t>(2U * (first_body_symbol + group_index * spread_symbols)) + 1;
    const auto preferred = preferred_shift_half_symbols.value_or(maximum_shift_half_symbols <= 0 ? maximum_shift_half_symbols : minimum_shift_half_symbols);
    float best = -1.0F;
    float second = -1.0F;
    int best_shift{};
    for (int shift = minimum_shift_half_symbols; shift <= maximum_shift_half_symbols; ++shift)
    {
        float total{};
        bool valid = true;
        for (std::size_t group = 0U; group < scored_groups; ++group)
        {
            std::array<::modem::common::IQSample, 4U> correlation{};
            float energy{};
            const auto group_half = first_half + shift + static_cast<std::int64_t>(2U * group * spread_symbols);
            for (std::size_t spread = 0U; spread < spread_symbols; ++spread)
            {
                const auto absolute = group_half + static_cast<std::int64_t>(2U * spread);
                if (absolute < 0 || static_cast<std::uint64_t>(absolute) < half_symbols.first_half_symbol || static_cast<std::uint64_t>(absolute) >= half_symbols.last_half_symbol)
                {
                    valid = false;
                    break;
                }
                const auto index = half_symbols.circular ? static_cast<std::size_t>(absolute) & (half_symbols.samples.size() - 1U)
                                                         : static_cast<std::size_t>(static_cast<std::uint64_t>(absolute) - half_symbols.first_half_symbol);
                if (index >= half_symbols.samples.size())
                {
                    valid = false;
                    break;
                }
                const auto sample = half_symbols.samples[index];
                energy += std::norm(sample);
                for (std::size_t dibit = 0U; dibit < correlation.size(); ++dibit)
                {
                    correlation[dibit] += sample * matched[group][dibit][spread];
                }
            }
            if (!valid)
            {
                break;
            }
            float group_best{};
            for (const auto value : correlation)
            {
                group_best = std::max(group_best, std::norm(value));
            }
            total += group_best / (std::max(energy, 1.0e-12F) * static_cast<float>(spread_symbols));
        }
        if (!valid)
        {
            continue;
        }
        const auto score = total / static_cast<float>(scored_groups);
        if (score > best + 0.01F || (score > best - 0.01F && std::abs(shift - preferred) < std::abs(best_shift - preferred)))
        {
            if (std::abs(shift - best_shift) > 1)
            {
                second = std::max(second, best);
            }
            best = score;
            best_shift = shift;
        }
        else if (score > second && std::abs(shift - best_shift) > 1)
        {
            second = score;
        }
    }
    if (best >= 0.0F)
    {
        result.found = true;
        result.shift_half_symbols = best_shift;
        result.score = best;
        result.runner_up_score = std::max(second, 0.0F);
        result.ambiguous = result.runner_up_score >= 0.9F * result.score;
    }
    return result;
}

} // namespace modem::m110a
