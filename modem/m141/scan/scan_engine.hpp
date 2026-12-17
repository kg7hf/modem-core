// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once
#include "modem/common/status.hpp"
#include "modem/common/types.hpp"

/*
Scan scheduling and channel selection

50K view
---------
Ale2GScanEngine schedules channel visits and optional sounding passes, and
ranks channels from local receive-quality observations. The caller performs
radio tuning, receive processing and transmit arbitration.

Detailed view
-------------
The engine owns an Ale2GLqaMemory indexed by caller-assigned channels. start()
returns the first listen action. on_tick() advances an expired dwell or starts
a due sounding pass. A pass visits each channel through successive transmit
completions, then resumes the earlier scan position and rearms the cadence.
A sounding period of zero disables automatic sounding.

A handshake belongs to Ale2GLinkStation. When it requires the current channel,
the caller suspends this scanner, executes the exchange and resumes scanning
when appropriate. This class does not infer radio readiness or decode an incoming
call; suspend() and resume() are explicit arbitration points.

The caller supplies monotonic milliseconds from one timeline. Deadlines use
wrap-safe signed differences, requiring intervals and service gaps shorter than
half the uint32_t counter range. Calls to a single instance must be serialized.
No method sleeps or operates a device; every action is returned to the caller.

Dwell and sounding cadence are configurable network policy. The default dwell
is a search interval, not a guarantee that a complete address can be decoded in
that time. The caller must extend a visit when detection or an exchange requires
more audio. In particular, a detector whose full window exceeds the dwell cannot
be treated as having declared the channel quiet before that window arrives.

Sounding length must cover the intended listener's scan cycle. A zero explicit
word count uses the local channel count in ale_scanning_call_words_for_channels();
that assumption suits a common channel plan but can be too short for a peer with
a larger plan. Configure an explicit length when the listener's plan differs.
Optional period jitter reduces repeated alignment between a fixed sounding
schedule and a fixed scan cycle; it does not guarantee that a listener hears it.

select_call_channel() uses the local ranking and can select an unobserved channel
when none has a usable score. A channel selected this way still needs the caller's
permission and radio checks before transmission. These local rankings describe
reception at this station and must not be confused with a peer's LQA report.

The engine uses fixed-capacity storage and no heap. Channel count, address and
configuration are checked before use. Budget the object and the local ranking
workspace for the target rather than assuming fixed capacity means small stack use.

5th-grade view
--------------
Visit each channel, pause when the station needs it, and return the next radio
action to the application. Sound only when configured to do so. Use past received
quality to choose a call channel while keeping an unknown channel distinct from
one whose old measurement has expired.
*/

#include "modem/m141/lqa/lqa_memory.hpp"
#include "modem/m141/profiles/ale_2g_profile.hpp"
#include "modem/m141/words/ale_frame.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

namespace modem::m141
{

// Per-channel search dwell. This is configurable scan policy; it is not a complete
// receive or conformance budget. See the visit-extension requirement above.
inline constexpr std::uint32_t ale_default_scan_dwell_ms = 200U;

// Sounding cadence (POLICY, A.5.3 network-management decision). Zero means DO NOT
// sound: a station stays silent on a shared channel until its operator opts in.
inline constexpr std::uint32_t ale_default_sounding_period_ms = 0U;

// 200 ms per channel is exactly the 5 channels/second the dwell note names.
static_assert(ale_default_scan_dwell_ms * 5U == 1000U, "200 ms per channel is 5 channels/second");

// A non-zero xorshift32 state, so an unseeded engine still jitters deterministically rather
// than sticking (a zero state is degenerate).
inline constexpr std::uint32_t ale_default_scan_random_seed = 0x5CA7EDU;

// The jitter ceiling. The draw spans [period - p%, period + p%], so 100 would allow a period
// of zero and a sounding on every tick; 50 still halves or doubles the gap, which is far more
// spread than decorrelating from a scan period needs.
inline constexpr std::uint8_t ale_max_sounding_jitter_percent = 50U;

struct Ale2GScanConfig
{
    // How long to listen on a quiet channel before stepping to the next. Must be
    // non-zero. Defaulted to the 5 ch/s search dwell; a deployment may set its own.
    std::uint32_t dwell_ms{ale_default_scan_dwell_ms};

    // How often to begin a sounding pass across the channel list. Zero disables
    // sounding entirely (the default). Network-management policy (A.5.3).
    std::uint32_t sounding_period_ms{ale_default_sounding_period_ms};

    // TIS or TWAS; configure() rejects other conclusions. Both soundings have no
    // destination, so neither is an addressed call. TWAS is the default. Applications
    // can explicitly select TIS when that is their network's sounding practice.
    Ale2GWordType sounding_conclusion{Ale2GWordType::twas};

    // Sounding length in 392 ms words. Zero derives it from the local channel count.
    // The intended listener may scan more channels, so deployments with unequal plans
    // should provide a length based on that listener's cycle. The frame builder still
    // enforces its capacity; this setting does not permit an arbitrarily long frame.
    std::size_t sounding_words{0U};

    // Uniform jitter as a percentage of the sounding period: [period - p%, period + p%].
    // Zero disables jitter. A fixed sounding schedule can repeatedly miss a fixed scan
    // visit; variation reduces that correlation. Values above 50 are rejected.
    std::uint8_t sounding_jitter_percent{0U};

    // Request the first sounding pass on the first tick after start(), rather than
    // after a full period. start() still returns a listen action first. Defaults off.
    bool sound_at_start{false};
    // Aging and smoothing for the owned LQA memory. See Ale2GLqaConfig.
    Ale2GLqaConfig lqa{};
};

enum class Ale2GScanState : std::uint8_t
{
    idle,      // not started
    scanning,  // stepping the channel list, listening
    sounding,  // a sounding pass is on the air
    suspended, // the caller took over (a handshake is in progress)
};

enum class Ale2GScanAction : std::uint8_t
{
    none,              // nothing for the caller to do
    listen,            // tune to channel() and listen for one dwell window
    transmit_sounding, // outgoing() holds a sounding: key up on channel(), send it,
    // then call on_transmit_complete()
};

struct Ale2GScanEvent
{
    Ale2GScanAction action{Ale2GScanAction::none};
    std::size_t channel{}; // the channel the action refers to
};

// One station's scanning, sounding and channel-selection policy.
//
// Drive it with: configure() once; start() to begin scanning; observe() for every
// frame's link quality the receiver produced; on_tick() periodically so the dwell
// and the sounding cadence can fire; on_transmit_complete() when a sounding this
// engine produced has finished going out; suspend()/resume() around a handshake the
// link station is running; select_call_channel() when originating.
class Ale2GScanEngine
{
public:
    // `own_address` is 1..15 characters (A.5.2.3.2); `channel_count` is
    // 1..ale_lqa_max_channels, taken as a separate argument like Ale2GLqaMemory
    // because the channel list is a deployment fact, not a tuning default.
    [[nodiscard]] ::modem::common::Status configure(std::string_view own_address, std::size_t channel_count, const Ale2GScanConfig& config = {}) noexcept;

    // Begin scanning. Returns `listen` on the first channel with the dwell armed.
    [[nodiscard]] Ale2GScanEvent start(std::uint32_t now_ms) noexcept;

    // Record the link quality of a frame the receiver decoded on the current listen
    // channel. Rejects an impossible observation (the LQA memory's own contract);
    // returns `unavailable` if the engine is not currently listening.
    [[nodiscard]] ::modem::common::Status observe(const Ale2GLqaObservation& observation, std::uint32_t now_ms) noexcept;

    // Let time pass. Steps to the next channel when the dwell expires, or begins a
    // sounding pass when the cadence elapses. Cheap; call it as often as convenient.
    [[nodiscard]] Ale2GScanEvent on_tick(std::uint32_t now_ms) noexcept;

    // The sounding in outgoing() has finished transmitting. Advances the pass to the
    // next channel, or returns to scanning when the pass is complete.
    [[nodiscard]] Ale2GScanEvent on_transmit_complete(std::uint32_t now_ms) noexcept;

    // The caller is taking the station off scanning (a handshake is starting). The
    // engine stops stepping and sounding until resume().
    void suspend() noexcept;

    // Resume scanning after a suspension, re-arming both the dwell and the cadence so
    // a sounding does not fire the instant a link drops.
    [[nodiscard]] Ale2GScanEvent resume(std::uint32_t now_ms) noexcept;

    // The channel to originate on: the best-ranked channel, or an unobserved one to
    // explore on a cold start. Never fails once configured.
    [[nodiscard]] ::modem::common::Result<std::size_t> select_call_channel(std::uint32_t now_ms) const noexcept;

    // Every channel, best first, with its status - the caller's hook for its own
    // exploration policy. `out` must hold at least channel_count() entries.
    [[nodiscard]] ::modem::common::Status ranked_channels(std::span<Ale2GChannelRank> out, std::uint32_t now_ms) const noexcept;

    [[nodiscard]] Ale2GScanState state() const noexcept { return mState; }

    // The channel the current action refers to: the one being listened on while
    // scanning, or the one being sounded during a pass.
    [[nodiscard]] std::size_t channel() const noexcept { return mChannel; }

    [[nodiscard]] std::size_t channel_count() const noexcept { return mLqa.channel_count(); }

    [[nodiscard]] const Ale2GFrame& outgoing() const noexcept { return mOutgoing; }

    [[nodiscard]] std::string_view own_address() const noexcept { return std::string_view{mOwn.data(), mOwnLength}; }

    // Read-only access to the LQA memory the engine drives, for diagnostics.
    // Seed the sounding jitter. Entropy is the application's job, exactly as it is for the link
    // station's slot PRNG, so a run stays replayable from one printed number.
    void seed_random(std::uint32_t seed) noexcept;
    [[nodiscard]] const Ale2GLqaMemory& lqa() const noexcept { return mLqa; }

private:
    [[nodiscard]] Ale2GScanEvent listen_here(std::uint32_t now_ms) noexcept;
    // The sounding frame is the same TWAS[own] on every channel - the channel is a
    // radio tuning the caller applies, not part of the frame - so this takes no channel.
    [[nodiscard]] ::modem::common::Status build_sounding() noexcept;
    void arm_dwell(std::uint32_t now_ms) noexcept;
    void arm_sounding(std::uint32_t now_ms) noexcept;
    [[nodiscard]] bool sounding_due(std::uint32_t now_ms) const noexcept;
    [[nodiscard]] bool dwell_expired(std::uint32_t now_ms) const noexcept;
    // The next sounding interval, jitter applied. Not const: it advances the PRNG.
    [[nodiscard]] std::uint32_t sounding_interval_ms() noexcept;
    [[nodiscard]] std::uint32_t next_random() noexcept;

    std::array<char, ale_max_address_characters> mOwn{};
    std::size_t mOwnLength{};

    Ale2GLqaMemory mLqa{};
    Ale2GFrame mOutgoing{};
    Ale2GScanConfig mConfig{};

    Ale2GScanState mState{Ale2GScanState::idle};
    std::size_t mChannel{};         // current listen channel while scanning
    std::size_t mSoundingChannel{}; // channel being sounded during a pass

    std::uint32_t mDwellDeadlineMs{};
    std::uint32_t mSoundingDeadlineMs{};
    std::uint32_t mRngState{ale_default_scan_random_seed};
    bool mSoundingEnabled{false};
    bool mConfigured{false};
};

} // namespace modem::m141
