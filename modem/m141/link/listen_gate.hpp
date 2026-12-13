// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

#include "modem/m141/profiles/ale_2g_profile.hpp"

#include <cstdint>

// =============================================================================
// listen_gate.hpp - 2G ALE listen before transmit (A.5.4.7)
// =============================================================================
// "Before initiating a call or a sound on a channel, an ALE controller shall listen for a
// programmable time (Twt) for other traffic, and shall not transmit on that channel if traffic is
// detected. Normally a sound aborted due to detected traffic will be rescheduled, while for a call
// another channel shall be selected." (A.5.4.7)
//
// This is the decision and nothing else. It holds no audio and detects nothing: whatever can say
// "traffic is on the channel" (the ALE presence detector, a squelch or busy line from the radio,
// the application's own detector) feeds it with observe(), and the application asks verdict()
// before it keys the transmitter. A.5.4.7.2 allows exactly that split: "any combination of internal
// signal detection and external devices that provide a channel busy signal".
//
// THREE ANSWERS, because the caller does a different thing for each:
//   clear      the channel has been quiet for Twt: transmit.
//   listening  no traffic so far, but the channel has not been listened to for Twt yet: wait.
//   busy       traffic was heard within the last Twt: do not transmit. A call picks another
//              channel and a sound is rescheduled (A.5.4.7); a gate that is simply asked again
//              later turns clear once the channel has been quiet for Twt.
//
// THE LISTENING ALREADY DONE COUNTS (A.5.4.7.1): "When an ALE controller was already listening on
// the channel selected for a transmission, the time spent listening on the channel may be included
// in the listen-before-transmit time." A station parked on a quiet channel for longer than Twt is
// clear at once. That is why the gate keeps a running quiet period instead of starting a timer when
// a transmission is requested.
//
// EVIDENCE HAS TO KEEP COMING. A quiet period is only evidence if something was looking. If
// observe() is not called for more than `max_evidence_gap_ms` (the detector stalled, the audio
// stopped, the station was busy transmitting) the quiet period starts again at the next
// observation, so a gap in the evidence is never read as a quiet channel.
//
// THE PAUSE (A.5.4.7.1): programmable. On a channel used only for ALE it need be no longer than
// 2 Trw (Tdrw, 784 ms); on any other channel at least 2 seconds. `ale_listen_ale_only_ms` and
// `ale_listen_general_ms` carry those, and listen_ms() never goes below the ALE-only figure.
//
// THE OVERRIDE (A.5.4.7.3): "The operator shall be able to override both the listen-before-transmit
// pause and the transmit lockout (for emergency use)." set_override(true) makes every verdict clear.
//
// Responses are not gated: A.5.4.7 names a call or a sound, and a station answering a call that was
// just addressed to it has by definition heard the channel (LBR belongs to 4G, Appendix G).
// =============================================================================

namespace modem::m141
{

// Twt on a channel used only for ALE or data: Tdrw = 2 Trw (Table A-XV, A.5.4.7.1).
inline constexpr std::uint32_t ale_listen_ale_only_ms = 2U * ale_redundant_word_ms;

// Twt on a voice or general-purpose channel: at least 2 s (Table A-XV, A.5.4.7.1).
inline constexpr std::uint32_t ale_listen_general_ms = 2000U;

// How long the evidence may go silent before a quiet period no longer counts.
inline constexpr std::uint32_t ale_listen_max_evidence_gap_ms = 1000U;

enum class Ale2GListenVerdict : std::uint8_t
{
    clear,     // quiet for Twt: transmit
    listening, // nothing heard, but not for Twt yet: wait
    busy       // traffic heard within the last Twt: do not transmit
};

class Ale2GListenGate
{
public:
    // Twt in milliseconds. Anything under the ALE-only figure (2 Trw) is raised to it.
    void configure(std::uint32_t listen_ms, std::uint32_t max_evidence_gap_ms = ale_listen_max_evidence_gap_ms) noexcept
    {
        mListenMs = (listen_ms < ale_listen_ale_only_ms) ? ale_listen_ale_only_ms : listen_ms;
        mMaxGapMs = max_evidence_gap_ms;
    }

    // The station moved to a new channel at `now_ms`. What was heard elsewhere says nothing about
    // this one, so the quiet period starts over.
    void channel_changed(std::uint32_t now_ms) noexcept
    {
        mHeardTraffic = false;
        mStarted = true;
        mQuietSinceMs = now_ms;
        mLastObservedMs = now_ms;
    }

    // One piece of evidence at `now_ms`: traffic is on the channel, or it is not.
    void observe(std::uint32_t now_ms, bool traffic) noexcept
    {
        if (!mStarted || ((now_ms - mLastObservedMs) > mMaxGapMs))
        {
            // Nobody was looking for a while: that stretch is not a quiet channel, so the quiet
            // period starts again here. This also covers the very first observation.
            mQuietSinceMs = now_ms;
        }

        mStarted = true;
        mLastObservedMs = now_ms;

        if (traffic)
        {
            mHeardTraffic = true;
            mLastTrafficMs = now_ms;
            mQuietSinceMs = now_ms;
        }
    }

    // The operator's override (A.5.4.7.3).
    void set_override(bool override_listen) noexcept { mOverride = override_listen; }

    [[nodiscard]] bool override_active() const noexcept { return mOverride; }
    [[nodiscard]] std::uint32_t listen_ms() const noexcept { return mListenMs; }

    [[nodiscard]] Ale2GListenVerdict verdict(std::uint32_t now_ms) const noexcept
    {
        if (mOverride)
        {
            return Ale2GListenVerdict::clear;
        }

        // Evidence that has stopped arriving cannot clear the channel.
        const bool stale = !mStarted || ((now_ms - mLastObservedMs) > mMaxGapMs);

        if (!stale && ((now_ms - mQuietSinceMs) >= mListenMs))
        {
            return Ale2GListenVerdict::clear;
        }

        // Traffic inside the last Twt is busy; everything else is still listening.
        if (mHeardTraffic && ((now_ms - mLastTrafficMs) < mListenMs))
        {
            return Ale2GListenVerdict::busy;
        }

        return Ale2GListenVerdict::listening;
    }

private:
    std::uint32_t mListenMs{ale_listen_general_ms};
    std::uint32_t mMaxGapMs{ale_listen_max_evidence_gap_ms};
    std::uint32_t mQuietSinceMs{};
    std::uint32_t mLastObservedMs{};
    std::uint32_t mLastTrafficMs{};
    bool mStarted{};
    bool mHeardTraffic{};
    bool mOverride{};
};

} // namespace modem::m141
