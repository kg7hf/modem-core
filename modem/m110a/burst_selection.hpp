// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// burst_selection - which decode of a short-interleave burst is delivered
// The comparison is independent of the host worker.
// -----------------------------------------------------------------------------
// The streaming worker decodes a burst a window at a time as it arrives. On a short
// interleaver a window sees little of the burst past its own blocks, and on the Table
// channel it misreads bursts that one turbo decode of the whole burst, from the
// capture, reads exactly (600S: 84 of 100 windowed, 87 whole-burst, 89 either). So a
// short-interleave burst's windowed output is held until the burst ends, the whole
// burst is decoded once more, and one of the two is delivered.
//
// The figure each decode is judged by is the turbo decoder's own: the fraction of the
// rate-1/2 code bits its decisions re-encode to disagreeing with the received hard
// decisions (WindowQuality per window; SerialBurstDecodeResult::block_coded_mismatch
// per block), averaged over the burst's blocks. The whole-burst decode sees every block
// of the burst where a window sees one block past its own, so it is preferred unless the
// windowed decode is clearly better: on the 100 600S cards every factor from 0.5 to 0.9
// picks the exact decode wherever either one is exact; at 1.0 a tie goes the wrong way.
// =============================================================================
#pragma once

#include <cstddef>
#include <span>

namespace modem::m110a
{

// A decode's mean re-encode mismatch over the burst, and whether it has one.
struct DecodeFigure
{
    bool valid{};
    double mean_mismatch{};
};

enum class BurstChoice : unsigned char
{
    windowed,
    whole_burst,
};

// The windowed decode is kept only when its figure is below this fraction of the
// whole-burst decode's.
inline constexpr double windowed_preference = 0.9;

[[nodiscard]] constexpr BurstChoice choose_burst_decode(DecodeFigure windowed, DecodeFigure whole) noexcept
{
    if (!whole.valid)
    {
        return BurstChoice::windowed;
    }
    if (!windowed.valid)
    {
        return BurstChoice::whole_burst;
    }
    return windowed.mean_mismatch < windowed_preference * whole.mean_mismatch ? BurstChoice::windowed : BurstChoice::whole_burst;
}

// The windowed decode's figure, built a window at a time: each window's mismatch
// fraction weighted by the blocks it emitted. Beside it, the figures rule C and the second
// pass's gate read: the decoder's agreement pooled
// over the windows' emitted blocks (their agreeing and counted coded bits summed), and
// whether the window that read the EOM read it with no bit error.
class WindowedFigure
{
public:
    void add(double fraction, std::size_t blocks) noexcept
    {
        mWeighted += fraction * static_cast<double>(blocks);
        mBlocks += blocks;
    }

    void add_agreement(std::size_t agreeing, std::size_t counted) noexcept
    {
        mAgreeing += agreeing;
        mCounted += counted;
    }

    void set_exact_eom(bool exact) noexcept { mExactEom = exact; }

    [[nodiscard]] DecodeFigure figure() const noexcept { return mBlocks == 0U ? DecodeFigure{} : DecodeFigure{true, mWeighted / static_cast<double>(mBlocks)}; }

    [[nodiscard]] std::size_t agreeing() const noexcept { return mAgreeing; }
    [[nodiscard]] std::size_t counted() const noexcept { return mCounted; }
    [[nodiscard]] bool exact_eom() const noexcept { return mExactEom; }

private:
    double mWeighted{};
    std::size_t mBlocks{};
    std::size_t mAgreeing{};
    std::size_t mCounted{};
    bool mExactEom{};
};

// The whole-burst decode's figure: the mean of its per-block mismatch fractions.
[[nodiscard]] constexpr DecodeFigure whole_burst_figure(std::span<const float> block_mismatch) noexcept
{
    if (block_mismatch.empty())
    {
        return {};
    }
    double sum{};
    for (const auto fraction : block_mismatch)
    {
        sum += static_cast<double>(fraction);
    }
    return {true, sum / static_cast<double>(block_mismatch.size())};
}

} // namespace modem::m110a
