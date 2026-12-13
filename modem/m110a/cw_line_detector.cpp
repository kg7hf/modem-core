// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// cw_line_detector.cpp - line and comb detection; see the header.
// The numerical calculations use double precision. Compiled under
// M110_CW_TONE_CANCELLER (cmake/PublicM110Sources.cmake).
// =============================================================================
#include "modem/m110a/cw_line_detector.hpp"

#include "modem/common/convert.hpp"
#include "modem/common/status.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>

namespace modem::m110a::cw
{

using ::modem::common::as_double;
using ::modem::common::critical_error;
using ::modem::common::fft_size_for;
using ::modem::common::floor_to;
using ::modem::common::Status;
using ::modem::common::StatusCode;

namespace
{

constexpr double decibel = 10.0;
constexpr double power_guard = 1.0e-30; // numpy's guard under the log and the ratio
constexpr std::size_t welch_bins = welch_segment / 2U + 1U;

// numpy.fft.rfftfreq(n, d): k / (n d), in that order, with d = 1 / fs.
[[nodiscard]] double numpy_bin_hz(std::size_t k, std::size_t n) noexcept
{
    const double d = 1.0 / sample_rate_hz;
    return as_double(k) / (as_double(n) * d);
}

// The zero-padded size the prototype used: 1 << (ceil(log2(length)) + 1).
[[nodiscard]] std::size_t padded_size_for(std::size_t length) noexcept
{
    return 2U * fft_size_for(length);
}

} // namespace

// -----------------------------------------------------------------------------
// CwLineDetector::padded_spectrum  (the zero-padded Hann spectrum of the whole window)
// -----------------------------------------------------------------------------
// 50K view: The fine spectrum the refine and the comb both read: the whole window under one
//   Hann window, zero-padded to twice the next power of two, so its bins lie a small fraction
//   of a Welch bin apart.
// Detailed view: The size is 2 fft_size_for(length), the prototype's 1 << (ceil(log2(length))
//   + 1): 2^19 = 524,288 points for the 4 s window of 192,000 samples, bins 48000 / 524288 =
//   0.0916 Hz apart. The window's samples times the Hann window fill the start of the buffer,
//   the rest is zero, and mSpectrum holds |X_k| for k = 0 to size / 2. The plan is prepared up
//   to the largest size seen; the Hann window is rebuilt for the window's length on each call.
// 5th-grade view: Look at the whole four seconds at once against a very fine ruler of pitches,
//   so each tone's exact pitch can be read off.
// -----------------------------------------------------------------------------
void CwLineDetector::padded_spectrum(std::span<const double> window)
{
    const std::size_t length = window.size();
    mPaddedSize = padded_size_for(length);
    if (mPlan.size() < mPaddedSize)
    {
        mPlan.prepare(mPaddedSize);
    }
    mWindow.resize(length);
    hanning_window(mWindow);
    mWork.assign(mPaddedSize, Complex{});
    for (std::size_t i = 0U; i < length; ++i)
    {
        mWork[i] = {window[i] * mWindow[i], 0.0};
    }
    mPlan.forward(mWork);
    const std::size_t bins = mPaddedSize / 2U + 1U;
    mSpectrum.resize(bins);
    for (std::size_t k = 0U; k < bins; ++k)
    {
        mSpectrum[k] = std::abs(mWork[k]);
    }
}

// -----------------------------------------------------------------------------
// CwLineDetector::welch_spectrum  (Welch's averaged periodogram of the window)
// -----------------------------------------------------------------------------
// 50K view: The coarse spectrum the lines are found on: Hann segments every hop, their powers
//   averaged per bin. Averaging over seconds smooths the burst's own fading out of the spectrum,
//   which is why the canceller needs no steadiness test.
//
// Detailed view: Segments of 8192 samples (welch_segment) start every 4096 (welch_hop, half a
//   segment) from the window's start while a whole segment fits: 45 of them in the 4 s window
//   of 192,000 samples. Each is Hann-windowed and transformed, and |X_k|^2 for k = 0 to 4096
//   (4097 bins, 5.859375 Hz apart) is summed; mPsd is the sum over the segment count. Nothing
//   else scales it, since only ratios of mPsd are read.
// 5th-grade view: Listen to many short, overlapping slices and average how loud each pitch is,
//   so a steady whistle stands out and the flicker of everything else evens out.
// -----------------------------------------------------------------------------
void CwLineDetector::welch_spectrum(std::span<const double> window)
{
    if (mPlan.size() < welch_segment)
    {
        mPlan.prepare(welch_segment);
    }
    mWindow.resize(welch_segment);
    hanning_window(mWindow);
    mPsd.assign(welch_bins, 0.0);
    mWork.resize(welch_segment);
    std::size_t frames = 0U;
    for (std::size_t start = 0U; start + welch_segment <= window.size(); start += welch_hop)
    {
        for (std::size_t i = 0U; i < welch_segment; ++i)
        {
            mWork[i] = {window[start + i] * mWindow[i], 0.0};
        }
        mPlan.forward(std::span<Complex>{mWork}.first(welch_segment));
        for (std::size_t k = 0U; k < welch_bins; ++k)
        {
            const double magnitude = std::abs(mWork[k]);
            mPsd[k] += magnitude * magnitude;
        }
        ++frames;
    }
    for (auto& power : mPsd)
    {
        power /= as_double(frames);
    }
}

// -----------------------------------------------------------------------------
// CwLineDetector::excess_over_background  (each bin's excess over its running median, in dB)
// -----------------------------------------------------------------------------
// 50K view: Each Welch bin's excess over the running median of its neighbourhood, so a line
//   stands out against the smooth shape of the 110A signal and the noise, whatever their level.
// Detailed view: The half-width is round(150 / 5.859375) = 26 bins (round_half_even of 25.6), so
//   the median runs over 53 bins, +-152 Hz. Bins past either end repeat the end bin (numpy's edge
//   padding). The median is the middle element by nth_element (53 is odd, so it is exact),
//   floored at 1e-30, and the excess is 10 log10(psd / median). The median of the neighbourhood
//   stays at the background when a line occupies a few of its bins.
// 5th-grade view: For every pitch, compare its loudness with the typical loudness of the pitches
//   around it; a whistle sticks up like one tall kid in a row of average-height kids.
// -----------------------------------------------------------------------------
void CwLineDetector::excess_over_background()
{
    const auto width = static_cast<std::size_t>(round_half_even(background_half_hz / (sample_rate_hz / as_double(welch_segment))));
    mRatioDb.resize(welch_bins);
    mMedianWork.resize(2U * width + 1U);
    for (std::size_t k = 0U; k < welch_bins; ++k)
    {
        for (std::size_t j = 0U; j < mMedianWork.size(); ++j)
        {
            // The padded index k - width + j, clamped to the ends: numpy's edge padding.
            const std::size_t source = k + j < width ? 0U : std::min(k + j - width, welch_bins - 1U);
            mMedianWork[j] = mPsd[source];
        }
        const auto middle = mMedianWork.begin() + static_cast<std::ptrdiff_t>(width);
        std::nth_element(mMedianWork.begin(), middle, mMedianWork.end());
        const double background = std::max(*middle, power_guard);
        mRatioDb[k] = decibel * std::log10(mPsd[k] / background);
    }
}

// -----------------------------------------------------------------------------
// CwLineDetector::is_line  (a local peak, clear of the stronger lines)
// -----------------------------------------------------------------------------
// 50K view: Whether bin k can be a line: a local peak of the excess, 30 Hz or more from every
//   stronger line already taken (a line closer than that is the stronger one's skirt).
// Detailed view: The bin's excess must be at least its neighbours' (k - 1 and k + 1, clamped at
//   the ends; a tie passes). Its frequency, k times 5.859375 Hz, must lie 30 Hz
//   (line_separation_hz, just over five Welch bins) or more from every line taken so far; the
//   lines are taken in order of excess, so each of those is at least as strong.
// 5th-grade view: A whistle counts only if it is louder than the pitches right next to it and
//   is not just the edge of a louder whistle nearby.
// -----------------------------------------------------------------------------
bool CwLineDetector::is_line(std::size_t k, const std::vector<CwLine>& lines) const noexcept
{
    const std::size_t before = k == 0U ? 0U : k - 1U;
    const std::size_t after = std::min(k + 1U, welch_bins - 1U);
    if (mRatioDb[k] < mRatioDb[before] || mRatioDb[k] < mRatioDb[after])
    {
        return false;
    }
    const double coarse_hz = numpy_bin_hz(k, welch_segment);
    return std::ranges::none_of(lines, [coarse_hz](const CwLine& line) { return std::fabs(coarse_hz - line.coarse_hz) < line_separation_hz; });
}

// -----------------------------------------------------------------------------
// CwLineDetector::pick_lines  (up to three lines from the search band, strongest first)
// -----------------------------------------------------------------------------
// 50K view: Takes up to three lines (maximum_lines) from 300 to 3300 Hz, strongest excess first;
//   a line stands at least 10 dB over the background.
// Detailed view: The bins whose frequency lies in 300 to 3300 Hz (bins 52 to 563) are sorted by
//   excess, highest first (stable, so equal excesses keep bin order). Walking that order, the
//   first bin under 10 dB (line_excess_db) ends the search, as does the third line taken; each
//   bin that passes is_line becomes a line at its bin frequency with its excess rounded to a
//   tenth (round_tenth, as the prototype reports and orders it), and refine_line fills in hz
//   afterwards. The bin list allocates on every call.
// 5th-grade view: Sort the pitches from most to least sticking-out and keep the first three
//   real whistles, stopping as soon as the rest are too quiet to matter.
// -----------------------------------------------------------------------------
void CwLineDetector::pick_lines(std::vector<CwLine>& lines)
{
    std::vector<std::size_t> band;
    for (std::size_t k = 0U; k < welch_bins; ++k)
    {
        const double hz = numpy_bin_hz(k, welch_segment);
        if (hz >= search_low_hz && hz <= search_high_hz)
        {
            band.push_back(k);
        }
    }
    std::ranges::stable_sort(band, [this](std::size_t a, std::size_t b) { return mRatioDb[a] > mRatioDb[b]; });
    for (const std::size_t k : band)
    {
        if (mRatioDb[k] < line_excess_db || lines.size() >= maximum_lines)
        {
            break;
        }
        if (is_line(k, lines))
        {
            lines.push_back(CwLine{numpy_bin_hz(k, welch_segment), round_tenth(mRatioDb[k]), 0.0});
        }
    }
}

// -----------------------------------------------------------------------------
// CwLineDetector::refine_line  (the line's frequency to a fraction of a fine bin)
// -----------------------------------------------------------------------------
// 50K view: Refines a line's frequency from its Welch bin to a fraction of a zero-padded bin,
//   the frequency the tracker mixes the line down by.
// Detailed view: On the zero-padded spectrum (0.0916 Hz bins for the 4 s window) the strongest
//   bin within 4 Hz (refine_reach_hz, more than the Welch bin's half-width of 2.93 Hz) of the
//   coarse frequency is taken, the first on a tie; the scan starts a bin below the reach and
//   stops at the first bin 4 Hz or more above. Then the log-parabolic peak: with b the log of
//   the peak's magnitude and a, c those of the bins below and above it (each magnitude + 1e-30),
//   the offset is 0.5 (a - c) / (a - 2 b + c) bins (0 when the curvature is 0), and hz is the
//   peak bin's frequency plus the offset times the bin step.
// 5th-grade view: Zoom in around the rough pitch, find the loudest point, and read between the
//   marks for the exact spot.
// -----------------------------------------------------------------------------
void CwLineDetector::refine_line(CwLine& line) const noexcept
{
    const double fine_step = numpy_bin_hz(1U, mPaddedSize) - numpy_bin_hz(0U, mPaddedSize);
    std::size_t best = 0U;
    double best_magnitude = -1.0;
    const auto low = static_cast<std::size_t>(std::max(0.0, std::floor((line.coarse_hz - refine_reach_hz) / fine_step) - 1.0));
    for (std::size_t j = low; j < mSpectrum.size(); ++j)
    {
        const double hz = numpy_bin_hz(j, mPaddedSize);
        if (hz - line.coarse_hz >= refine_reach_hz)
        {
            break;
        }
        if (std::fabs(hz - line.coarse_hz) < refine_reach_hz && mSpectrum[j] > best_magnitude)
        {
            best = j;
            best_magnitude = mSpectrum[j];
        }
    }
    const double a = std::log(mSpectrum[best - 1U] + power_guard);
    const double b = std::log(mSpectrum[best] + power_guard);
    const double c = std::log(mSpectrum[best + 1U] + power_guard);
    const double curvature = a - 2.0 * b + c;
    const double offset = curvature != 0.0 ? 0.5 * (a - c) / curvature : 0.0;
    line.hz = numpy_bin_hz(best, mPaddedSize) + offset * fine_step;
}

// -----------------------------------------------------------------------------
// CwLineDetector::find_lines  (canceller.find_lines: the lines in one analysis window)
// -----------------------------------------------------------------------------
// 50K view: The detector's entry point: the lines in one analysis window, strongest first, each
//   with its excess and its refined frequency.
// Detailed view: welch_spectrum, excess_over_background and pick_lines give up to three lines at
//   their Welch bins; when there is at least one, padded_spectrum runs once (the 2^19-point
//   transform for a 4 s window) and each line is refined on it. A window shorter than one Welch
//   segment (8192 samples) is a precondition trap (critical_error); the canceller passes at
//   least minimum_analysis_samples (16,384).
// 5th-grade view: Listen to the last four seconds, find up to three steady whistles that stick
//   out of the hiss, and measure each one's exact pitch.
// -----------------------------------------------------------------------------
void CwLineDetector::find_lines(std::span<const double> window, std::vector<CwLine>& lines)
{
    lines.clear();
    if (window.size() < welch_segment)
    {
        critical_error(Status{StatusCode::invalid_argument, "CwLineDetector: the window is shorter than a Welch segment"});
    }
    welch_spectrum(window);
    excess_over_background();
    pick_lines(lines);
    if (lines.empty())
    {
        return;
    }
    padded_spectrum(window);
    for (auto& line : lines)
    {
        refine_line(line);
    }
}

// -----------------------------------------------------------------------------
// CwLineDetector::measure_comb  (cw_fixed_lag.comb_teeth: the teeth table of one analysis)
// -----------------------------------------------------------------------------
// 50K view: Builds the comb table for one analysis: for each of 60 offsets (0 to 14.75 Hz in
//   0.25 Hz steps) and each multiple of 15 Hz from 300 to 3300 Hz, how far the spectrum stands
//   out there, as the vote that tooth gives that offset.
// Detailed view: On the zero-padded spectrum (step = 48000 / size, 0.0916 Hz for the 4 s window),
//   level_bins = round(7 Hz / step) (76 for 4 s) and peak_bins = round(0.5 Hz / step) (5). The
//   bins from 300 Hz less that margin to 3300 Hz plus it (and two more) are taken in dB,
//   10 log10(|X|^2 + 1e-30); each bin's excess over the mean of the dB values within
//   +-level_bins (clipped at the ends) goes in mCombOver, and the largest excess within
//   +-peak_bins (edge-padded) in mCombPeak. For tooth k (k = 20 to 220: 201 teeth) and offset o,
//   the bin nearest (15 k + o) / step gives the vote clamp(peak - 10 dB, 0, 20) (comb_tooth_db,
//   comb_vote_cap_db). It recomputes padded_spectrum, which find_lines has just computed on the
//   same window. comb_vote sums the table.
// 5th-grade view: The burst's own hum has teeth every 15 Hz, like a comb. For every way the comb
//   could be slid along, mark how clearly each tooth shows.
// -----------------------------------------------------------------------------
void CwLineDetector::measure_comb(std::span<const double> window)
{
    padded_spectrum(window);
    const double step = sample_rate_hz / as_double(mPaddedSize);
    const auto level_bins = static_cast<std::size_t>(round_half_even(comb_level_hz / step));
    const auto peak_bins = static_cast<std::size_t>(round_half_even(comb_peak_hz / step));
    const auto search_low_bin = floor_to<std::size_t>(search_low_hz / step);
    const std::size_t margin = level_bins + peak_bins;
    const std::size_t low = search_low_bin > margin ? search_low_bin - margin : 0U;
    const std::size_t high = std::min(floor_to<std::size_t>(search_high_hz / step) + margin + 2U, mSpectrum.size());
    const std::size_t count = high - low;

    // The log power of the band's bins, their running mean within +-level_bins (clipped at the
    // ends), and the strongest excess within +-peak_bins (edge-padded).
    mCombDb.resize(count);
    for (std::size_t i = 0U; i < count; ++i)
    {
        const double magnitude = mSpectrum[low + i];
        mCombDb[i] = decibel * std::log10(magnitude * magnitude + power_guard);
    }
    mCombSums.assign(count + 1U, 0.0);
    for (std::size_t i = 0U; i < count; ++i)
    {
        mCombSums[i + 1U] = mCombSums[i] + mCombDb[i];
    }
    mCombOver.resize(count);
    for (std::size_t i = 0U; i < count; ++i)
    {
        const std::size_t first = i > level_bins ? i - level_bins : 0U;
        const std::size_t last = std::min(i + level_bins + 1U, count);
        mCombOver[i] = mCombDb[i] - (mCombSums[last] - mCombSums[first]) / as_double(last - first);
    }
    mCombPeak.resize(count);
    for (std::size_t i = 0U; i < count; ++i)
    {
        double peak = -std::numeric_limits<double>::infinity();
        for (std::size_t j = 0U; j < 2U * peak_bins + 1U; ++j)
        {
            // The padded index i - peak_bins + j, clamped to the ends.
            const std::size_t source = i + j < peak_bins ? 0U : std::min(i + j - peak_bins, count - 1U);
            peak = std::max(peak, mCombOver[source]);
        }
        mCombPeak[i] = peak;
    }

    // The teeth table: every offset over one spacing, every multiple of the spacing in the band.
    mOffsetCount = static_cast<std::size_t>(std::ceil(comb_spacing_hz / comb_step_hz));
    const auto first_k = static_cast<std::size_t>(std::ceil(search_low_hz / comb_spacing_hz));
    const auto last_k = static_cast<std::size_t>(std::floor(search_high_hz / comb_spacing_hz));
    mToothCount = last_k - first_k + 1U;
    mToothHz.resize(mToothCount);
    for (std::size_t column = 0U; column < mToothCount; ++column)
    {
        mToothHz[column] = as_double(first_k + column) * comb_spacing_hz;
    }
    mTeeth.resize(mOffsetCount * mToothCount);
    for (std::size_t row = 0U; row < mOffsetCount; ++row)
    {
        const double offset = as_double(row) * comb_step_hz; // numpy.arange's start + i step
        for (std::size_t column = 0U; column < mToothCount; ++column)
        {
            const double position = round_half_even((mToothHz[column] + offset) / step) - as_double(low);
            const auto bin = static_cast<std::size_t>(std::clamp(position, 0.0, as_double(count - 1U)));
            mTeeth[row * mToothCount + column] = std::clamp(mCombPeak[bin] - comb_tooth_db, 0.0, comb_vote_cap_db);
        }
    }
}

// -----------------------------------------------------------------------------
// CwLineDetector::comb_vote  (cw_fixed_lag.comb_offset: the comb's verdict on one candidate)
// -----------------------------------------------------------------------------
// 50K view: The offset with the most votes, leaving out the teeth near the candidate, and how
//   far the candidate lies from that offset's nearest tooth.
// Detailed view: For each offset row the votes of every tooth more than 100 Hz (comb_exclude_hz)
//   from hz are summed, so a pulsed tone's own sidebands do not vote for it; the row with the
//   most votes wins, the lowest offset on a tie (strict >). apart_hz is the distance from hz to
//   the nearest tooth of that offset: Python's modulo of (hz - offset) by 15 Hz, in [0, 15), then
//   the smaller of it and 15 less it. With no table (measure_comb not run) it returns zeros. The
//   canceller reads the candidate as on the comb when votes >= 60 and apart_hz <= 1.5 Hz.
// 5th-grade view: Slide the comb until the most teeth line up with the hum, then check whether
//   the new whistle sits right on one of those teeth.
// -----------------------------------------------------------------------------
CombVote CwLineDetector::comb_vote(double hz) const noexcept
{
    CombVote vote{};
    if (mTeeth.empty())
    {
        return vote;
    }
    std::size_t best_row = 0U;
    double best_votes = -1.0;
    for (std::size_t row = 0U; row < mOffsetCount; ++row)
    {
        double votes = 0.0;
        for (std::size_t column = 0U; column < mToothCount; ++column)
        {
            if (std::fabs(mToothHz[column] - hz) > comb_exclude_hz)
            {
                votes += mTeeth[row * mToothCount + column];
            }
        }
        if (votes > best_votes)
        {
            best_votes = votes;
            best_row = row;
        }
    }
    vote.offset_hz = as_double(best_row) * comb_step_hz;
    vote.votes = best_votes;
    // Python's modulo: the remainder takes the divisor's sign, so it lies in [0, spacing).
    double apart = std::fmod(hz - vote.offset_hz, comb_spacing_hz);
    if (apart < 0.0)
    {
        apart += comb_spacing_hz;
    }
    vote.apart_hz = std::min(apart, comb_spacing_hz - apart);
    return vote;
}

} // namespace modem::m110a::cw
