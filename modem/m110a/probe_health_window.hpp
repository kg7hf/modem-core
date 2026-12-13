// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>

namespace modem::m110a
{

// A four-second, mode-sized window of probe-frame decisions. Isolated good
// probes reset a consecutive-bad counter, but cannot conceal a carrier whose
// frame structure is absent almost all the time. The 90% gate leaves the
// measured ~95-frame decodable fade well below the release threshold.
// The 75 bps mode counts its 32-chip groups here over a
// span of two interleaver blocks when that is longer than four seconds: a 75L burst
// at the knee decodes through a stretch of three seconds of near-garbage groups,
// which a four-second window at 90 % would have cut short.
class ProbeHealthWindow
{
public:
    static constexpr std::size_t symbol_span = std::size_t{4} * 2400U; // four seconds of 2400-baud symbols
    static constexpr std::size_t maximum_frames = 720U;                // two 75L blocks of 32-chip groups
    static constexpr std::size_t bad_percent = 90U;

    void reset(std::size_t frame_symbols, std::size_t span_symbols = symbol_span) noexcept
    {
        mWindowFrames = frame_symbols == 0U ? 0U : std::min(maximum_frames, span_symbols / frame_symbols + (span_symbols % frame_symbols != 0U ? 1U : 0U));
        mSeen = 0U;
        mBad = 0U;
        mNext = 0U;
    }

    [[nodiscard]] bool observe(bool bad) noexcept
    {
        if (mWindowFrames == 0U)
        {
            return false;
        }

        if (mSeen == mWindowFrames)
        {
            mBad -= mHistory[mNext];
        }
        else
        {
            ++mSeen;
        }

        mHistory[mNext] = bad ? 1U : 0U;
        mBad += mHistory[mNext];
        mNext = (mNext + 1U) % mWindowFrames;
        return mSeen == mWindowFrames && mBad * 100U >= bad_percent * mWindowFrames;
    }

    [[nodiscard]] std::size_t window_frames() const noexcept { return mWindowFrames; }
    [[nodiscard]] std::size_t bad_frames() const noexcept { return mBad; }

private:
    std::array<std::uint8_t, maximum_frames> mHistory{};
    std::size_t mWindowFrames{};
    std::size_t mSeen{};
    std::size_t mBad{};
    std::size_t mNext{};
};

} // namespace modem::m110a
