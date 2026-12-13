// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#include "modem/m141/scan/scan_engine.hpp"

// =============================================================================
// scan_engine.cpp - the scanning/sounding/selection state machine
// =============================================================================
// See scan_engine.hpp for the contract, ownership boundaries and scan policy. Three
// implementation rules are worth restating where they live:
//
//  1. Deadlines are the SIGNED difference of millisecond stamps, never
//     now >= deadline, so a 32-bit counter wrapping mid-dwell does not fire a step
//     immediately (or never) - the same wrap-safety Ale2GLinkStation and
//     Ale2GLqaMemory use.
//
//  2. A sounding is sized to outlast the scan period, not to a guessed repeat
//     count. Unless an explicit length is configured, use the same Ts-derived
//     figure as a scanning call, ale_scanning_call_words_for_channels(C).
//
//  3. A sounding is unilateral (A.5.3) and carries no addressee, which is what
//     keeps every listener silent through it.  This engine concludes its
//     soundings TWAS by default, which rejects a response as well, but the conclusion is
//     not sufficient by itself: a sounder may conclude TIS. The destination
//     check in Ale2GLinkStation keeps that sounding distinct from an addressed
//     call (link/link_station.hpp).
// =============================================================================

namespace modem::m141
{

::modem::common::Status Ale2GScanEngine::configure(std::string_view own_address, std::size_t channel_count, const Ale2GScanConfig& config) noexcept
{
    if (own_address.empty() || (own_address.size() > ale_max_address_characters))
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "Ale2GScanEngine: own address is 1..15 characters"};
    }

    if (config.dwell_ms == 0U)
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_configuration, "Ale2GScanEngine: dwell must be non-zero"};
    }

    // Rejected here rather than at the first sounding, which may be an hour away: a
    // misconfigured conclusion would otherwise look like a working station until the
    // sounding pass came due and then fail where nobody is watching.
    if (!ale_is_conclusion(config.sounding_conclusion))
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_configuration, "Ale2GScanEngine: sounding conclusion must be TIS or TWAS"};
    }

    const ::modem::common::Status configured = mLqa.configure(channel_count, config.lqa);

    if (!configured.is_ok())
    {
        return configured;
    }

    // 50 is the ceiling because the draw spans [period - p%, period + p%]: at 100 a period of
    // zero is drawable, and a zero period means a sounding on every tick.
    if (config.sounding_jitter_percent > ale_max_sounding_jitter_percent)
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "Ale2GScanEngine: sounding_jitter_percent must be <= 50"};
    }

    mOwnLength = own_address.size();

    for (std::size_t index = 0U; index < own_address.size(); ++index)
    {
        mOwn[index] = own_address[index];
    }

    mConfig = config;
    mSoundingEnabled = config.sounding_period_ms != 0U;
    mChannel = 0U;
    mSoundingChannel = 0U;
    mState = Ale2GScanState::idle;
    mConfigured = true;
    return ::modem::common::Status::success();
}

Ale2GScanEvent Ale2GScanEngine::start(std::uint32_t now_ms) noexcept
{
    if (!mConfigured)
    {
        return {};
    }

    mChannel = 0U;
    mState = Ale2GScanState::scanning;

    // DUE NOW, not one period from now. The caller still gets the listen event first, so the
    // radio reaches the channel and settles; the sounding goes out on the first tick after
    // that. Delaying by a full period here would defeat the caller's sound-at-start
    // choice, even though ordinary periodic soundings use that interval.
    if (mConfig.sound_at_start && mSoundingEnabled)
    {
        mSoundingDeadlineMs = now_ms;
    }
    else
    {
        arm_sounding(now_ms);
    }

    return listen_here(now_ms);
}

::modem::common::Status Ale2GScanEngine::observe(const Ale2GLqaObservation& observation, std::uint32_t now_ms) noexcept
{
    // Observing is meaningful only while the caller has confirmed which channel this station is on: scanning, or
    // suspended on the channel a handshake is running on. Not while sounding (this station is
    // transmitting, not listening) and not before start().
    if ((mState != Ale2GScanState::scanning) && (mState != Ale2GScanState::suspended))
    {
        return ::modem::common::Status{::modem::common::StatusCode::unavailable, "Ale2GScanEngine: not listening"};
    }

    return mLqa.observe(mChannel, observation, now_ms);
}

// 50K view: Advance an active scan by returning one bounded radio action.
// Detailed view: Only scanning state evaluates deadlines. A due permitted sounding
// has priority over dwell expiry; sounding enters a separate state until transmit
// completion. Otherwise an expired dwell advances to the next channel and rearms
// listening. The caller supplies the same monotonic timeline and executes the action.
// 5th-grade view: Stay on the current channel until its dwell ends, unless it is
// time for an allowed sounding. Never issue the next scan step while transmitting.
Ale2GScanEvent Ale2GScanEngine::on_tick(std::uint32_t now_ms) noexcept
{
    if (mState != Ale2GScanState::scanning)
    {
        return {};
    }

    // A due sounding pass takes precedence over the next scan step.
    if (sounding_due(now_ms))
    {
        mSoundingChannel = 0U;

        if (build_sounding().is_ok())
        {
            mState = Ale2GScanState::sounding;
            return Ale2GScanEvent{Ale2GScanAction::transmit_sounding, mSoundingChannel};
        }

        // A sounding that will not build (only possible from a misconfiguration) must
        // not wedge the scanner: re-arm the cadence and keep scanning.
        arm_sounding(now_ms);
    }

    if (dwell_expired(now_ms))
    {
        mChannel = (mChannel + 1U) % mLqa.channel_count();
        return listen_here(now_ms);
    }

    return {};
}

Ale2GScanEvent Ale2GScanEngine::on_transmit_complete(std::uint32_t now_ms) noexcept
{
    if (mState != Ale2GScanState::sounding)
    {
        return {};
    }

    ++mSoundingChannel;

    if (mSoundingChannel < mLqa.channel_count())
    {
        if (build_sounding().is_ok())
        {
            return Ale2GScanEvent{Ale2GScanAction::transmit_sounding, mSoundingChannel};
        }
    }

    // Pass complete (or the next frame would not build): re-arm the cadence and go back
    // to listening where the scan left off.
    mState = Ale2GScanState::scanning;
    arm_sounding(now_ms);
    return listen_here(now_ms);
}

void Ale2GScanEngine::suspend() noexcept
{
    if (mConfigured && (mState != Ale2GScanState::idle))
    {
        mState = Ale2GScanState::suspended;
    }
}

Ale2GScanEvent Ale2GScanEngine::resume(std::uint32_t now_ms) noexcept
{
    if (!mConfigured || (mState == Ale2GScanState::idle))
    {
        return {};
    }

    mState = Ale2GScanState::scanning;
    arm_sounding(now_ms);
    return listen_here(now_ms);
}

::modem::common::Result<std::size_t> Ale2GScanEngine::select_call_channel(std::uint32_t now_ms) const noexcept
{
    if (!mConfigured)
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_configuration, "Ale2GScanEngine: not configured"};
    }

    std::array<Ale2GChannelRank, ale_lqa_max_channels> order{};
    const ::modem::common::Status ranked = mLqa.ranked_channels(std::span<Ale2GChannelRank>{order.data(), mLqa.channel_count()}, now_ms);

    if (!ranked.is_ok())
    {
        return ranked;
    }

    // Best first: a ranked channel if any is ranked, otherwise an unobserved one to
    // explore, and a stale one only when nothing better exists (the LQA memory's total
    // order). So the engine always has a channel to call on once configured.
    return order[0].channel;
}

::modem::common::Status Ale2GScanEngine::ranked_channels(std::span<Ale2GChannelRank> out, std::uint32_t now_ms) const noexcept
{
    return mLqa.ranked_channels(out, now_ms);
}

Ale2GScanEvent Ale2GScanEngine::listen_here(std::uint32_t now_ms) noexcept
{
    arm_dwell(now_ms);
    return Ale2GScanEvent{Ale2GScanAction::listen, mChannel};
}

::modem::common::Status Ale2GScanEngine::build_sounding() noexcept
{
    // Outlast the scan period, as a scanning call does:
    // the sounding must still be transmitting when a scanning receiver lands on it.
    // A STATED LENGTH WINS. The derivation below asks how long the local scan takes, which has
    // nothing to do with how long this station must transmit to be heard - see Ale2GScanConfig.
    const std::size_t needed_words = (mConfig.sounding_words != 0U) ? mConfig.sounding_words : ale_scanning_call_words_for_channels(mLqa.channel_count());
    // Each repeat is the whole own-address chain. Round the repeats up so the total
    // word count meets the target, and cap it at the frame capacity so the frame always
    // builds (own <= 15 chars => <= 5 words per repeat => the cap never bites in practice).
    const std::size_t words_per_repeat = (mOwnLength + ale_characters_per_word - 1U) / ale_characters_per_word;
    const std::size_t max_repeats = ale_max_frame_words / words_per_repeat;
    std::size_t repeats = (needed_words + words_per_repeat - 1U) / words_per_repeat;

    if (repeats == 0U)
    {
        repeats = 1U;
    }

    if (repeats > max_repeats)
    {
        repeats = max_repeats;
    }

    return ale_build_sounding(mOutgoing, mConfig.sounding_conclusion, own_address(), repeats);
}

void Ale2GScanEngine::arm_dwell(std::uint32_t now_ms) noexcept
{
    mDwellDeadlineMs = now_ms + mConfig.dwell_ms;
}

void Ale2GScanEngine::seed_random(std::uint32_t seed) noexcept
{
    mRngState = (seed == 0U) ? ale_default_scan_random_seed : seed;
}

std::uint32_t Ale2GScanEngine::next_random() noexcept
{
    // xorshift32, the same generator the link station spreads its slot choices with: tiny,
    // allocation-free and deterministic. Not a cryptographic generator, and it does not need
    // to be - all it has to do is stop successive soundings landing in the same place.
    std::uint32_t value = mRngState;
    value ^= value << 13U;
    value ^= value >> 17U;
    value ^= value << 5U;
    mRngState = value;
    return value;
}

std::uint32_t Ale2GScanEngine::sounding_interval_ms() noexcept
{
    const std::uint32_t period = mConfig.sounding_period_ms;

    if ((mConfig.sounding_jitter_percent == 0U) || (period == 0U))
    {
        return period;
    }

    // 64-bit so the product cannot wrap for a long period, and so the division keeps its
    // precision for a short one.
    const auto span = static_cast<std::uint32_t>((static_cast<std::uint64_t>(period) * static_cast<std::uint64_t>(mConfig.sounding_jitter_percent)) / 100U);

    if (span == 0U)
    {
        return period;
    }

    // Uniform over the whole closed interval, both ends included - hence the + 1.
    return (period - span) + (next_random() % ((2U * span) + 1U));
}

void Ale2GScanEngine::arm_sounding(std::uint32_t now_ms) noexcept
{
    mSoundingDeadlineMs = now_ms + sounding_interval_ms();
}

bool Ale2GScanEngine::sounding_due(std::uint32_t now_ms) const noexcept
{
    return mSoundingEnabled && ale_tick_reached(now_ms, mSoundingDeadlineMs);
}

bool Ale2GScanEngine::dwell_expired(std::uint32_t now_ms) const noexcept
{
    return ale_tick_reached(now_ms, mDwellDeadlineMs);
}

} // namespace modem::m141
