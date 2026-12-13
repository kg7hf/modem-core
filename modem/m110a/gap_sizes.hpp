// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// gap_sizes - the fill sizes the streaming worker's capture-gap repair tries
//: which sizes, in audio frames, the core's gap
// search starts from for each gap in a burst. Moved into the core by.
// =============================================================================
#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace modem::m110a
{

// A gap the capture reported, as reported to the worker.
struct GapEvidence
{
    int missing_half_symbols{};               // the probe-inferred step at the relock (0 without one)
    std::uint32_t estimated_missing_frames{}; // the host's own estimate
    bool relocked{};                          // the receiver relocked after it
};

// Frames in a half symbol (48 kHz, 2400 baud); a fill is never longer than 100 ms;
// the probe phase is ambiguous by a whole aliasing step either way; and the host's
// estimate and the probe agree when within a symbol.
inline constexpr std::int64_t frames_per_half_symbol = 10;
inline constexpr std::int64_t maximum_fill_frames = 4800;
inline constexpr std::int64_t probe_alias_frames = 3200;
inline constexpr std::int64_t agreement_frames = 20;

// A set of candidate fill sizes: each positive, at most maximum_fill_frames, once,
// up to Capacity of them in the order added.
template <std::size_t Capacity> class GapSizes
{
public:
    void add(std::int64_t frames) noexcept
    {
        if (frames <= 0 || frames > maximum_fill_frames || mCount == mSizes.size())
        {
            return;
        }
        const auto value = static_cast<std::size_t>(frames);
        const auto used = sizes();
        if (std::ranges::find(used, value) == used.end())
        {
            mSizes[mCount++] = value; // NOLINT(cppcoreguidelines-pro-bounds-constant-array-index): bounded by the check above
        }
    }

    [[nodiscard]] std::span<const std::size_t> sizes() const noexcept { return std::span<const std::size_t>{mSizes}.first(mCount); }
    [[nodiscard]] bool empty() const noexcept { return mCount == 0U; }

private:
    std::array<std::size_t, Capacity> mSizes{};
    std::size_t mCount{};
};

// A burst's only gap: the host's estimate; with a relock, the probe-inferred size and
// its aliases a step either side; without one, a spread over the sizes a fill may
// take, each searched +-600 frames by the core's coarse grid, so together they cover the
// range.
[[nodiscard]] inline GapSizes<8U> single_gap_sizes(const GapEvidence& gap) noexcept
{
    GapSizes<8U> sizes;
    const auto inferred = static_cast<std::int64_t>(gap.missing_half_symbols) * frames_per_half_symbol;
    sizes.add(gap.estimated_missing_frames);
    if (gap.relocked)
    {
        sizes.add(inferred);
        sizes.add(inferred - probe_alias_frames);
        sizes.add(inferred + probe_alias_frames);
    }
    else
    {
        for (const std::int64_t spread : {600, 1800, 3000, 4200})
        {
            sizes.add(spread);
        }
    }
    return sizes;
}

// One gap of several in a burst: when the host's estimate and the probe agree within a
// symbol, that one size, since the core searches every combination of the gaps' sizes and
// a long burst may have many; otherwise the estimate, the inferred size and its aliases.
// With many gaps (`narrow`), only the inferred size and its later alias.
[[nodiscard]] inline GapSizes<4U> gap_sizes_among_several(const GapEvidence& gap, bool narrow) noexcept
{
    GapSizes<4U> sizes;
    const auto inferred = static_cast<std::int64_t>(gap.missing_half_symbols) * frames_per_half_symbol;
    const auto reported = static_cast<std::int64_t>(gap.estimated_missing_frames);
    const auto difference = inferred >= reported ? inferred - reported : reported - inferred;
    if (reported > 0 && difference <= agreement_frames)
    {
        sizes.add(reported);
        return sizes;
    }
    if (!narrow)
    {
        sizes.add(reported);
    }
    sizes.add(inferred);
    if (!narrow)
    {
        sizes.add(inferred - probe_alias_frames);
    }
    sizes.add(inferred + probe_alias_frames);
    return sizes;
}

} // namespace modem::m110a
