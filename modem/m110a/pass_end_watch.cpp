// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// pass_end_watch - where a held 75 bps burst's transmission really ended (the header gives
// the method and its bounds).
#include "modem/m110a/pass_end_watch.hpp"

#if M110_BODY_RECEIVER_CIR_ENGINE

#include "modem/m110a/capture_routes.hpp"

#include <algorithm>

namespace modem::m110a
{

namespace
{

// The band energy over a measurement the host copied, when the copy holds at least one
// quarter-second window of it; none otherwise (as the routes' watch measures).
[[nodiscard]] std::optional<float> measured_energy(std::span<const float> audio, const CaptureWindow& window) noexcept
{
    if (audio.size() < end_window_samples || window.last_sample < window.first_sample + end_window_samples)
    {
        return std::nullopt;
    }
    return band_energy(audio);
}

} // namespace

// -----------------------------------------------------------------------------
// PassEndWatch::PassEndWatch  (the watch over one burst, measuring the line first)
// -----------------------------------------------------------------------------
// 50K view: Built at the hand-off of a held 75 bps burst that ended with no EOM. Its first
//   request is the line before the preamble.
// Detailed view: A cap at or before the receiver's end leaves no room to watch: the watch is
//   done at once and the window is the one the pass had before (ended_at = end_sample).
// 5th-grade view: Get ready to listen for where the message really stopped.
// -----------------------------------------------------------------------------
PassEndWatch::PassEndWatch(std::uint64_t preamble_start, std::uint64_t end_sample, std::uint64_t cap_sample) noexcept
    : mPreambleStart(preamble_start), mEndSample(end_sample), mCapSample(cap_sample), mWatchSample(end_sample), mEndedAt(end_sample)
{
    if (mCapSample <= mEndSample)
    {
        finish(mEndSample, false, true);
    }
}

// -----------------------------------------------------------------------------
// PassEndWatch::request  (the audio the next step reads)
// -----------------------------------------------------------------------------
// 50K view: The next step's window as an audio request of kind second_pass_watch, with the
//   sequence the decoder gives it, so the host arms its wait for it.
// Detailed view: The line: up to end_line_samples (a second) before the preamble, already
//   captured (immediate). The burst: up to end_burst_samples (two seconds) before the
//   receiver's end, not before the preamble (immediate). A window: end_window_samples (a
//   quarter second) from the watch position, read once captured, with no wait (a window still
//   to come is never read short). Done: an empty request, never served.
// 5th-grade view: Say which bit of the recording to listen to next.
// -----------------------------------------------------------------------------
AudioRequest PassEndWatch::request(std::uint32_t sequence) const noexcept
{
    AudioRequest request{};
    request.kind = AudioRequestKind::second_pass_watch;
    request.sequence = sequence;
    switch (mPhase)
    {
    case Phase::line:
        request.first_sample = mPreambleStart > end_line_samples ? mPreambleStart - end_line_samples : 0U;
        request.last_sample = mPreambleStart;
        request.immediate = true;
        break;
    case Phase::burst:
        request.first_sample = mEndSample > mPreambleStart + end_burst_samples ? mEndSample - end_burst_samples : mPreambleStart;
        request.last_sample = mEndSample;
        request.immediate = true;
        break;
    case Phase::windows:
        request.first_sample = mWatchSample;
        request.last_sample = mWatchSample + end_window_samples;
        break;
    case Phase::done:
        request.ready = false;
        break;
    }
    return request;
}

// -----------------------------------------------------------------------------
// PassEndWatch::observe  (one step's measurement, and the next step)
// -----------------------------------------------------------------------------
// 50K view: The line's energy, then the burst's, then each window's, read into a
//   TransmissionEnd; the watch ends where the quiet run began, at the cap, or at once when the
//   two measurements cannot separate the burst from the line.
// Detailed view: A line copy shorter than a window leaves the line unknown (TransmissionEnd
//   then takes half the burst's energy as the threshold). A burst copy shorter than a window
//   reads as 0, which no threshold can use: the watch ends at the receiver's end. A window the
//   ring lost (truncated) reads as quiet. With end_quiet_windows (eight) in a row below the
//   threshold the transmission ended at the run's first window: the watch position less those
//   windows. A window reaching the cap ends the watch at the cap.
// 5th-grade view: Listen to the quiet before the message and to the message itself, then
//   listen after it in short bits until it has been quiet for two seconds.
// -----------------------------------------------------------------------------
void PassEndWatch::observe(std::span<const float> audio, const CaptureWindow& window) noexcept
{
    switch (mPhase)
    {
    case Phase::line:
        mLineEnergy = measured_energy(audio, window);
        mPhase = Phase::burst;
        return;
    case Phase::burst:
        mTransmissionEnd.emplace(mLineEnergy, measured_energy(audio, window).value_or(0.0F), end_quiet_windows);
        if (!mTransmissionEnd->usable())
        {
            finish(mEndSample, false, false);
            return;
        }
        mPhase = Phase::windows;
        return;
    case Phase::windows:
    {
        const auto energy = window.truncated ? 0.0F : band_energy(audio);
        mWatchSample += end_window_samples;
        if (mTransmissionEnd && mTransmissionEnd->observe(energy))
        {
            finish(mWatchSample - end_quiet_windows * end_window_samples, true, false);
        }
        else if (mWatchSample + end_window_samples > mCapSample)
        {
            finish(mCapSample, false, true);
        }
        return;
    }
    case Phase::done:
        return;
    }
}

// -----------------------------------------------------------------------------
// PassEndWatch::cap_at  (a later bound: the next burst's preamble)
// -----------------------------------------------------------------------------
// 50K view: The next burst began while this one's watch ran: the window must not take it in,
//   so the watch ends at its preamble if it is still running.
// Detailed view: The cap only comes down. A watch already done keeps its end when that lies
//   before the new cap, else it is pulled back to it. A running watch ends at the cap, or at
//   the receiver's end when the cap lies before it.
// 5th-grade view: When the next message starts, stop listening for the end of this one there.
// -----------------------------------------------------------------------------
void PassEndWatch::cap_at(std::uint64_t sample) noexcept
{
    mCapSample = std::min(mCapSample, sample);
    if (mPhase == Phase::done)
    {
        if (mEndedAt > mCapSample)
        {
            mEndedAt = std::max(mCapSample, mEndSample);
            mCapped = true;
        }
        return;
    }
    finish(std::max(mCapSample, mEndSample), false, true);
}

void PassEndWatch::finish(std::uint64_t ended_at, bool quiet, bool capped) noexcept
{
    mPhase = Phase::done;
    mEndedAt = ended_at;
    mQuietFound = quiet;
    mCapped = capped;
    mTransmissionEnd.reset();
}

} // namespace modem::m110a

#endif // M110_BODY_RECEIVER_CIR_ENGINE
