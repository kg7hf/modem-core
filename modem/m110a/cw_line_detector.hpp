// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

// =============================================================================
// cw_line_detector.hpp - the lines in an analysis window, and the burst's own comb
// =============================================================================
// The tracking canceller detects persistent narrow lines and comb components.
// Line and comb detection operate on the averaged spectrum.
// The implementation uses double-precision numerical helpers
// Module explainer:
// modem/m110a/cw-canceller-and-input-stage-explainer.md.
//
// Lines. A Welch spectrum of the window (8192-point Hann segments, hop 4096) is compared
// with its own running median over +-150 Hz, the smooth shape of the 110A signal and the
// noise. A bin in 300 to 3300 Hz that stands 10 dB over that background, is a local peak and
// lies 30 Hz or more from a stronger line is a line, at most three, strongest first. Each
// line's frequency is then refined on a zero-padded spectrum of the whole window to a
// fraction of a bin (the log-parabolic offset).
//
// The comb. The burst's own lines fall every 15 Hz (the data randomizer's 160-symbol period
// at 2400 Bd) at the burst's frequency offset. At a candidate's birth the window votes for
// that offset: each tooth position (a multiple of 15 Hz plus the offset, 0.25 Hz steps over
// one spacing) votes by how far the zero-padded spectrum's peak within 0.5 Hz of it stands
// over the mean level within 7 Hz, beyond 10 dB and at most 20 dB; teeth within 100 Hz of the
// candidate do not vote for it (a pulsed tone's own sidebands). The comb is there when the
// winning offset has 60 votes, and the candidate is on it when it lies within 1.5 Hz of a
// tooth; the canceller then requires a larger share of the band's power for its birth.
//
// Everything runs in double so the port lands on the prototype's values. Host-only: compiled
// under M110_CW_TONE_CANCELLER (cmake/PublicM110Sources.cmake). The buffers grow to the 4 s window's
// sizes on the first full analysis and are reused after it.
// =============================================================================

#include "modem/common/dsp/fft.hpp"
#include "modem/m110a/cw_numeric.hpp"

#include <cstddef>
#include <span>
#include <vector>

namespace modem::m110a::cw
{

// The lines: Welch segments of 8192 points (bins 48000 / 8192 = 5.859375 Hz apart) every 4096
// samples (half a segment), looked for in 300 to 3300 Hz, at most three per analysis.
inline constexpr double sample_rate_hz = 48000.0;
inline constexpr std::size_t welch_segment = 8192U;
inline constexpr std::size_t welch_hop = 4096U;
inline constexpr double line_excess_db = 10.0;      // a line stands this far over the running median
inline constexpr double background_half_hz = 150.0; // the running median's half-width
inline constexpr double search_low_hz = 300.0;
inline constexpr double search_high_hz = 3300.0;
inline constexpr std::size_t maximum_lines = 3U;
inline constexpr double line_separation_hz = 30.0; // a line this close to a stronger one is its skirt
inline constexpr double refine_reach_hz = 4.0;     // the refine looks this far around the coarse bin

// The comb: the burst's own lines every 15 Hz (2400 Bd over the data randomizer's 160-symbol
// period), present when the winning offset's votes reach comb_present_votes (each tooth votes
// its peak's excess beyond comb_tooth_db, at most comb_vote_cap_db).
inline constexpr double comb_spacing_hz = 15.0;
inline constexpr double comb_tolerance_hz = 1.5; // a line this close to a tooth is on the comb
inline constexpr double comb_peak_hz = 0.5;      // a tooth is the strongest bin this close to its position
inline constexpr double comb_level_hz = 7.0;     // a tooth stands over the mean log power within this
inline constexpr double comb_tooth_db = 10.0;    // a position votes by its excess beyond this ...
inline constexpr double comb_vote_cap_db = 20.0; // ... up to this much
inline constexpr double comb_exclude_hz = 100.0; // teeth this close to the line do not vote for it
inline constexpr double comb_present_votes = 60.0;
inline constexpr double comb_step_hz = 0.25; // the offsets the teeth are measured at

// One line the detector found: its Welch bin, its excess over the background (dB, to a
// tenth, as the prototype reports and orders it) and its refined frequency.
struct CwLine
{
    double coarse_hz{};
    double excess_db{};
    double hz{};
};

// The comb's verdict on one candidate: the winning offset, its votes, and how far the
// candidate lies from the nearest tooth of that offset.
struct CombVote
{
    double offset_hz{};
    double votes{};
    double apart_hz{};
};

class CwLineDetector
{
public:
    // canceller.find_lines on the window: `lines` is cleared and filled strongest first, at
    // most maximum_lines. The window holds at least one Welch segment.
    void find_lines(std::span<const double> window, std::vector<CwLine>& lines);

    // cw_fixed_lag.comb_teeth on the window: the teeth table the votes below read. Run once
    // per analysis that has a candidate to test.
    void measure_comb(std::span<const double> window);

    // cw_fixed_lag.comb_offset for a candidate at hz, on the last measure_comb.
    [[nodiscard]] CombVote comb_vote(double hz) const noexcept;

private:
    // find_lines in its steps: the Welch spectrum into mPsd, each bin's excess over the running
    // median into mRatioDb, the lines picked strongest first, and each refined.
    void welch_spectrum(std::span<const double> window);
    void excess_over_background();
    [[nodiscard]] bool is_line(std::size_t k, const std::vector<CwLine>& lines) const noexcept;
    void pick_lines(std::vector<CwLine>& lines);
    void refine_line(CwLine& line) const noexcept;

    // The zero-padded Hann spectrum of the window the refine and the comb both read: the
    // first fft size at or past twice the window, magnitudes in mSpectrum.
    void padded_spectrum(std::span<const double> window);

    ::modem::common::FftPlanDouble mPlan;
    std::vector<Complex> mWork;
    std::vector<double> mWindow;   // the Hann window of the current length
    std::vector<double> mSpectrum; // |X_k| of the zero-padded transform, k <= size / 2
    std::size_t mPaddedSize{};
    std::vector<double> mPsd;     // Welch mean power per bin
    std::vector<double> mRatioDb; // excess over the running median
    std::vector<double> mMedianWork;

    // The comb table: teeth[offset][k] for the 60 offsets and the multiples k of 15 Hz in the band.
    std::vector<double> mTeeth;
    std::vector<double> mToothHz; // k * 15 Hz for each column
    std::size_t mOffsetCount{};
    std::size_t mToothCount{};
    std::vector<double> mCombDb;
    std::vector<double> mCombSums;
    std::vector<double> mCombOver;
    std::vector<double> mCombPeak;
};

} // namespace modem::m110a::cw
