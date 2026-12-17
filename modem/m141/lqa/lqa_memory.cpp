// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#include "modem/m141/lqa/lqa_memory.hpp"

#include "modem/common/convert.hpp"
#include "modem/m141/profiles/ale_2g_profile.hpp"

#include <limits>

namespace modem::m141
{

namespace
{

// Rank tiers. Ranked channels always precede unranked ones; between the two
// unranked kinds this puts NEVER-HEARD before DECAYED, which is a tie-break
// convention and not a recommendation - see teaching note 4. A caller with an
// exploration policy of its own reads `status` and reorders.
[[nodiscard]] std::uint8_t status_tier(Ale2GChannelStatus status) noexcept
{
    switch (status)
    {
    case Ale2GChannelStatus::ranked:
        return 0U;

    case Ale2GChannelStatus::unobserved:
        return 1U;

    case Ale2GChannelStatus::stale:
        return 2U;
    }

    return 3U;
}

// A total order: tier, then score (higher first), then age (fresher first), then
// index. Total and repeatable, so ranked_channels() never depends on sort
// stability and two runs over the same memory agree.
[[nodiscard]] bool ranks_before(const Ale2GChannelRank& left, const Ale2GChannelRank& right) noexcept
{
    const std::uint8_t left_tier = status_tier(left.status);
    const std::uint8_t right_tier = status_tier(right.status);

    if (left_tier != right_tier)
    {
        return left_tier < right_tier;
    }

    if (left.score != right.score)
    {
        return left.score > right.score;
    }

    if (left.age_ms != right.age_ms)
    {
        return left.age_ms < right.age_ms;
    }

    return left.channel < right.channel;
}

} // namespace

std::uint32_t ale_lqa_elapsed_ms(std::uint32_t then_ms, std::uint32_t now_ms) noexcept
{
    // Unsigned subtraction wraps correctly; the signed view of that difference is
    // the true interval for anything under ~24.8 days in either direction. A stamp
    // in the future (a stepped clock) has its top bit set and reads as age zero
    // rather than as ~49 days.
    const std::uint32_t delta = now_ms - then_ms;
    return (delta < ale_tick_half_range_ms) ? delta : 0U;
}

::modem::common::Status Ale2GLqaMemory::configure(std::size_t channel_count, const Ale2GLqaConfig& config) noexcept
{
    if (channel_count == 0U || channel_count > ale_lqa_max_channels)
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "Ale2GLqaMemory: channel count must be 1..ale_lqa_max_channels"};
    }

    if (config.decay_span_ms == 0U)
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_configuration, "Ale2GLqaMemory: decay span must be non-zero"};
    }

    if (!(config.smoothing > 0.0F) || config.smoothing > 1.0F)
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_configuration, "Ale2GLqaMemory: smoothing must be in (0, 1]"};
    }

    mConfig = config;
    mChannelCount = channel_count;
    clear();
    return ::modem::common::Status::success();
}

void Ale2GLqaMemory::clear() noexcept
{
    mEntries = {};
}

::modem::common::Status Ale2GLqaMemory::observe(std::size_t channel, const Ale2GLqaObservation& observation, std::uint32_t now_ms) noexcept
{
    if (mChannelCount == 0U)
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "Ale2GLqaMemory: configure() first"};
    }

    if (channel >= mChannelCount)
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "Ale2GLqaMemory: channel index out of range"};
    }

    // Rejected, not clamped: A.5.4.1.1's count cannot exceed 48, so a larger value
    // means the caller summed per-word counts where it should have averaged them.
    // Clamping would turn a caller bug into a plausible-looking score.
    if (observation.vote_disagreements > ale_lqa_votes_per_word)
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "Ale2GLqaMemory: vote disagreements must be 0..48"};
    }

    Entry& entry = mEntries[channel];
    const float measured = ale_lqa_score_from_votes(observation.vote_disagreements);

    if (entry.observations == 0U)
    {
        // First observation sets the level outright. Seeding from zero instead would
        // make a perfect first frame read as half-bad purely because it was first.
        entry.smoothed_score = measured;
    }
    else
    {
        entry.smoothed_score = ((1.0F - mConfig.smoothing) * entry.smoothed_score) + (mConfig.smoothing * measured);
    }

    entry.last_ms = now_ms;

    if (entry.observations < std::numeric_limits<std::uint16_t>::max())
    {
        ++entry.observations;
    }

    if (observation.has_sinad)
    {
        entry.sinad = observation.sinad;
        entry.has_sinad = true;
    }

    if (observation.has_multipath)
    {
        entry.multipath = observation.multipath;
        entry.has_multipath = true;
    }

    return ::modem::common::Status::success();
}

Ale2GChannelRank Ale2GLqaMemory::rank_entry(std::size_t channel, std::uint32_t now_ms) const noexcept
{
    const Entry& entry = mEntries[channel];
    Ale2GChannelRank result{};
    result.channel = channel;
    result.observations = entry.observations;

    if (entry.observations == 0U)
    {
        result.status = Ale2GChannelStatus::unobserved;
        return result;
    }

    result.smoothed_score = entry.smoothed_score;
    result.age_ms = ale_lqa_elapsed_ms(entry.last_ms, now_ms);
    result.sinad = entry.sinad;
    result.multipath = entry.multipath;
    result.has_sinad = entry.has_sinad;
    result.has_multipath = entry.has_multipath;

    if (result.age_ms >= mConfig.decay_span_ms)
    {
        result.score = 0.0F;
        result.status = Ale2GChannelStatus::stale;
        return result;
    }

    // The decay span is a configured uint32 of ms and may pass 2^24 (~4.7 h), where a float rounds;
    // the decay fraction tolerates that, so the documented lossy conversion is the intended one.
    const float remaining = 1.0F - (::modem::common::approx_real(result.age_ms) / ::modem::common::approx_real(mConfig.decay_span_ms));
    result.score = entry.smoothed_score * remaining;
    result.status = Ale2GChannelStatus::ranked;
    return result;
}

::modem::common::Result<Ale2GChannelRank> Ale2GLqaMemory::rank(std::size_t channel, std::uint32_t now_ms) const noexcept
{
    if (mChannelCount == 0U)
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "Ale2GLqaMemory: configure() first"};
    }

    if (channel >= mChannelCount)
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "Ale2GLqaMemory: channel index out of range"};
    }

    return rank_entry(channel, now_ms);
}

::modem::common::Result<std::size_t> Ale2GLqaMemory::best_channel(std::uint32_t now_ms) const noexcept
{
    if (mChannelCount == 0U)
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "Ale2GLqaMemory: configure() first"};
    }

    bool have_best = false;
    Ale2GChannelRank best{};

    for (std::size_t channel = 0U; channel < mChannelCount; ++channel)
    {
        const Ale2GChannelRank candidate = rank_entry(channel, now_ms);

        if (candidate.status != Ale2GChannelStatus::ranked)
        {
            continue;
        }

        if (!have_best || ranks_before(candidate, best))
        {
            best = candidate;
            have_best = true;
        }
    }

    if (!have_best)
    {
        // Not an error: a cold start, or everything decayed. The caller's cue to
        // explore rather than to fail.
        return ::modem::common::Status{::modem::common::StatusCode::unavailable, "Ale2GLqaMemory: no channel is currently ranked"};
    }

    return best.channel;
}

::modem::common::Status Ale2GLqaMemory::ranked_channels(std::span<Ale2GChannelRank> out, std::uint32_t now_ms) const noexcept
{
    if (mChannelCount == 0U)
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "Ale2GLqaMemory: configure() first"};
    }

    if (out.size() < mChannelCount)
    {
        return ::modem::common::Status{::modem::common::StatusCode::buffer_too_small, "Ale2GLqaMemory: output span smaller than the channel count"};
    }

    for (std::size_t channel = 0U; channel < mChannelCount; ++channel)
    {
        out[channel] = rank_entry(channel, now_ms);
    }

    // Selection sort: at most ale_lqa_max_channels entries, no scratch buffer, and
    // the order is total (see ranks_before) so stability is not relied on.
    for (std::size_t i = 0U; i + 1U < mChannelCount; ++i)
    {
        std::size_t pick = i;

        for (std::size_t j = i + 1U; j < mChannelCount; ++j)
        {
            if (ranks_before(out[j], out[pick]))
            {
                pick = j;
            }
        }

        if (pick != i)
        {
            const Ale2GChannelRank swap = out[i];
            out[i] = out[pick];
            out[pick] = swap;
        }
    }

    return ::modem::common::Status::success();
}

} // namespace modem::m141
