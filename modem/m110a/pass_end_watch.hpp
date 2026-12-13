// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// pass_end_watch - where a held 75 bps burst's transmission really ended, for pass 2's window
//.
// =============================================================================
// A 75 bps burst the receiver released without an EOM (a loss of lock, or the 75 bps group
// gate of giving up on a stream whose clock it cannot follow) can still be on the air:
// the receiver's end is where pass 1 stopped, not where the transmission did. Pass 2 decodes
// the capture again on the corrected clock and needs the rest of it ( found the same on
// the offline tool: a pass 2 fed only to pass 1's release decoded only those blocks). This
// watch finds the transmission's end on the band energy, as the routes' no-relock watch does
// (capture_routes.cpp, TransmissionEnd): the line over up to a second before the preamble,
// the burst over up to two seconds before the receiver's end, then quarter-second windows
// from that end until eight in a row fall below the threshold between them.
//
// The watch stops early at its cap: the deadline less the pass's cost
// (seventy_five_watch_cap_sample in streaming_burst_decoder.hpp), or the next burst's
// preamble, whichever comes first, so the window never takes in the next burst and the
// deadline stays a backstop. A watch whose measurements cannot separate the burst from the
// line (TransmissionEnd::usable false) ends at once at the receiver's end, which is the window
// the pass had before.
//
// The watch only says which audio to ask for and reads what comes back; the completion job
// owns it (burst_completion.hpp) and the decoder serves its requests
// (AudioRequestKind::second_pass_watch). Single-threaded, no allocation. Host-only, under
// M110_BODY_RECEIVER_CIR_ENGINE.
// =============================================================================
#pragma once

#include "modem/m110a/burst_events.hpp"
#include "modem/m110a/transmission_end.hpp"

#include <cstdint>
#include <optional>
#include <span>

namespace modem::m110a
{

class PassEndWatch
{
public:
    // The watch over one burst: its preamble's first sample, the receiver's end and the cap,
    // all in capture samples. It starts by measuring the line.
    PassEndWatch(std::uint64_t preamble_start, std::uint64_t end_sample, std::uint64_t cap_sample) noexcept;

    // Whether the watch still needs audio; once false, ended_at() is the transmission's end.
    [[nodiscard]] bool active() const noexcept { return mPhase != Phase::done; }
    // The audio its next step reads, as a request with the given sequence.
    [[nodiscard]] AudioRequest request(std::uint32_t sequence) const noexcept;
    // The host's copy of the window request() asked for: the step's measurement, and the next.
    void observe(std::span<const float> audio, const CaptureWindow& window) noexcept;
    // A later bound (the next burst's preamble): the watch ends there if it has not ended.
    void cap_at(std::uint64_t sample) noexcept;

    // Where the transmission ended: the first window of the quiet run, the cap when the watch
    // reached it, or the receiver's end when the watch could not be used.
    [[nodiscard]] std::uint64_t ended_at() const noexcept { return mEndedAt; }
    // How the watch ended, for the burst's record.
    [[nodiscard]] bool quiet_found() const noexcept { return mQuietFound; }
    [[nodiscard]] bool capped() const noexcept { return mCapped; }

private:
    enum class Phase : std::uint8_t
    {
        line,
        burst,
        windows,
        done
    };

    void finish(std::uint64_t ended_at, bool quiet, bool capped) noexcept;

    Phase mPhase{Phase::line};
    std::uint64_t mPreambleStart{};
    std::uint64_t mEndSample{};
    std::uint64_t mCapSample{};
    std::uint64_t mWatchSample{};
    std::uint64_t mEndedAt{};
    std::optional<float> mLineEnergy;
    std::optional<TransmissionEnd> mTransmissionEnd;
    bool mQuietFound{};
    bool mCapped{};
};

} // namespace modem::m110a
