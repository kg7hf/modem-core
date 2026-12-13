// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

// =============================================================================
// cw_tone_canceller.hpp - the tracking CW canceller in its fixed-lag form
// =============================================================================
// Keyed, pulsed and faded CW on the band (a Morse station, a pulsed carrier) takes 600S and
// 1200S bursts away from acquisition at C/I 0 dB, and the one-bin canceller this class
// replaced engaged only on a steady tone: on the keyed, pulsed and faded CW set of the
// moderate channel (1 ms, 0.5 Hz) at 0 to 30 dB SNR the receiver decoded 24.5% of the bursts
// exactly. Fixed-lag processing improved recovery on that selected development set
// with the same downstream receiver.
// These observations are development results,
// not channel-conformance results. Its place in the receive chain is
// the raw 48 kHz audio, ahead of the 1800 Hz mix and of
// acquisition (ReceiveInputStage runs it once per audio source, after the band-limiting
// pre-filter). Module explainer: modem/m110a/cw-canceller-and-input-stage-explainer.md.
//
// The stream in blocks of 0.25 s. Every block, once the input has reached the block's end
// plus the look-ahead L = 0.5 s (the edge):
//   1. lines: the detector reads the last 4 s of audio up to the edge (CwLineDetector);
//   2. tracks: a line within 5 Hz of a track updates it; a new line seen in two consecutive
//      analyses is a candidate for birth and is born if its tone carries enough of the band's
//      power, -16 dB, or -6 dB when the burst's own comb is on the band and the line sits on
//      one of its teeth (the comb rule; a line of the burst's own fails it, and the event is a
//      refusal); a track not seen for 3 s dies, and between it coasts, key-up being a missed
//      detection;
//   3. every live line is tracked over the last 2 s up to the edge, strongest first, each on
//      the audio minus the other lines' reconstructions (three rounds of successive
//      cancellation when there is more than one), by CwLineTracker;
//   4. the lines' reconstructions are subtracted from the block's samples, each of which has
//      at least L of audio after it in the tracker, and the residual power each subtraction
//      is expected to leave is summed per sample for the decoder's weighting later.
//
// Latency. The first sample of a block has L plus a block of look-ahead and the last exactly
// L, so as a stream with a constant delay the output is the input delayed by
// delay_samples = L + block = 36,000 samples (0.75 s), zeros first (ReceiveInputStage leaves
// those zeros out, so the conditioned stream keeps the raw capture's positions): ADDED RECEIVE
// LATENCY of 0.75 s when enabled, and in the stage, with the pre-filter's 1,000 samples and the
// padding to whole host blocks, 37,200 samples at a 240-sample block (acquisition, the DCD and
// the EOM all move that much later; the decoded payload is unchanged). A smaller block is a
// later measured change. Disabled, the stage leaves the canceller out; it passes the
// audio through untouched, byte for byte, only where the band-limiting pre-filter is not
// compiled in either.
//
// Units and precision. The prototype worked in the WAV's integer units on float64; this
// port runs in double on the same units (the stage scales a full-scale float by 32768), so
// its constants mean the same thing and its output follows the prototype to rounding. The
// Catch2 reference tests (tests/m110a/cw_tone_canceller_tests.cpp) check that: the same births,
// refusals and deaths, and the cleaned audio within 1e-6 of the input's RMS.
//
// Footprint (PC profile), by the buffer sizes in the code, in double: the 4 s history, its
// analysis copy and the output and residual rings, about 4 MB; the detector's 2^19-point
// zero-padded transform (work buffer, plan, magnitudes, window) and the comb's tables, about
// 17 MB; the share test's Bluestein transform at 2^18 points, about 12 MB with one window
// length cached and up to about 6 MB more for each other length; the tracker's zero-phase
// filters at 2^17 points, about 5 MB for each band in use; and the 2 s segment buffers, about
// 10 MB plus 1.5 MB per live track. Compute per block: the Welch spectrum, one 2^19-point
// transform when a line is found and a second when a candidate is judged, and the tracker per
// live line. The cost is reported, never a gate (best decoder first). Host-only: compiled under
// M110_CW_TONE_CANCELLER (cmake/PublicM110Sources.cmake); the M33 build does not compile it.
// =============================================================================

#include "modem/m110a/cw_line_detector.hpp"
#include "modem/m110a/cw_line_tracker.hpp"

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace modem::m110a
{

// One of the canceller's track events, as the prototype reports them (its `events`): a birth,
// a refusal (a candidate judged and not born, reported once per line) or a death. hz is the
// line's refined frequency and excess_db its excess over the background; the comb fields are
// comb_vote's verdict at the judgement (comb_db holds the votes, the prototype's name) with
// on_comb the comb rule's reading of it, and share_db is the share test's figure. A death
// carries its time and frequency only.
struct CwTrackEvent
{
    enum class Kind : std::uint8_t
    {
        birth,
        refused,
        death
    };

    Kind kind{};
    std::uint64_t edge_sample{}; // the input count at the analysis that produced it
    double t_s{};                // edge_sample / 48000, as the prototype's t_s
    double hz{};
    double excess_db{};
    double comb_offset_hz{};
    double comb_db{};
    double comb_apart_hz{};
    bool on_comb{};
    double share_db{};
};

class CwToneCanceller
{
public:
    static constexpr std::uint32_t sample_rate_hz = 48000U;
    static constexpr std::size_t lag_samples = 24000U;                        // L = 0.5 s of look-ahead
    static constexpr std::size_t block_samples = 12000U;                      // lines looked for and tracks run every 0.25 s
    static constexpr std::size_t analysis_samples = 192000U;                  // the detector's 4 s window, up to the edge
    static constexpr std::size_t track_window_samples = 96000U;               // the tracker's 2 s window, up to the edge
    static constexpr std::size_t minimum_analysis_samples = 16384U;           // two Welch segments
    static constexpr std::size_t delay_samples = lag_samples + block_samples; // the stream's constant delay, 0.75 s
    static constexpr std::uint32_t birth_analyses = 2U;                       // a line is a track once seen in this many consecutive analyses
    static constexpr double death_seconds = 3.0;                              // a track not seen for this long dies (longer than any Morse gap)
    static constexpr double track_match_hz = 5.0;                             // a line within this of a track is that track
    static constexpr double comb_share_db = -6.0;                             // a line on the burst's comb is born only with this share of the band
    static constexpr double share_floor_db = -16.0;                           // every other line needs this share
    static constexpr std::size_t sic_rounds = 3U;
    // A run of exact zeros this long (100 ms) inside the analysis window is digital silence: a
    // muted or idle input, a source switch, the file mock after its file. No capture has one.
    // The window's statistics are then not a line's (the burst's own comb lines stand over a
    // background that is vanishing, and the share test sees a band with no power), so the
    // analysis looks for nothing in it; the tracks age as usual.
    static constexpr std::size_t silence_run_samples = 4800U;
    static constexpr double sample_unit = 32768.0; // one full-scale float is this many of the canceller's units

    CwToneCanceller();

    // Enable or disable, and clear all state. The configuration is the one setting the design
    // leaves (no knob restores the old gate). process() runs whatever the flag holds; the
    // stage calls it only when the canceller is enabled.
    void configure(bool enabled) noexcept;
    [[nodiscard]] bool enabled() const noexcept { return mEnabled; }

    // Clear the per-run state (history, tracks, candidates, events, delay line); the setting persists.
    void reset() noexcept;

    // Consume input samples in the canceller's units (a full-scale float times sample_unit);
    // `out` receives the same count: the input delayed by delay_samples (zeros for the first
    // delay_samples of a run), with every live line's reconstruction subtracted. `residual`
    // (the same count) receives the residual power expected at each output sample, in units
    // squared. Allocates as it runs (the detector's and tracker's lists and sorted copies, the
    // transform tables for each new window length): host-only, with no allocation bound.
    void process(std::span<const double> in, std::span<double> out, std::span<double> residual);

    // End of input: the remaining blocks run with the edge at the input's end, as the prototype
    // does at the end of a file, and the delay line drains. Writes at most delay_samples
    // samples (fewer when the run was shorter) and returns the count. Both spans hold at
    // least delay_samples. The canceller is then at its end; reset() starts another run.
    [[nodiscard]] std::size_t flush(std::span<double> out, std::span<double> residual);

    // Diagnostics (the prototype's report).
    [[nodiscard]] std::uint64_t input_samples() const noexcept { return mInputCount; }
    [[nodiscard]] std::uint64_t output_samples() const noexcept { return mOutputCount; }
    [[nodiscard]] const std::vector<CwTrackEvent>& events() const noexcept { return mEvents; }
    [[nodiscard]] const std::vector<cw::CwTrack>& tracks() const noexcept { return mTracks; }
    [[nodiscard]] std::uint32_t births() const noexcept { return mBirths; }
    [[nodiscard]] std::uint32_t refusals() const noexcept { return mRefusals; }
    [[nodiscard]] std::uint64_t first_birth_sample() const noexcept { return mFirstBirthSample; }
    // Output samples with at least one live track (the ones a reconstruction was subtracted from).
    [[nodiscard]] std::uint64_t cancelled_samples() const noexcept { return mCancelledSamples; }

private:
    struct Candidate
    {
        double hz{};
        std::uint32_t count{};
    };

    // The block [first, first + block_samples) computed with the input up to `edge` (edge >=
    // first + block_samples): lines, births and deaths, the tracks run, the block's output into
    // the ring.
    void run_block(std::size_t first, std::size_t edge);
    // Whether the history over [first, edge) holds a run of silence_run_samples exact zeros.
    [[nodiscard]] bool digital_silence(std::size_t first, std::size_t edge) const noexcept;
    // One analysis: the lines in [analysis_first, edge) matched to tracks, candidates counted
    // and judged, and the deaths.
    void associate(std::size_t analysis_first, std::size_t edge);
    // The birth test for a candidate seen in birth_analyses consecutive analyses.
    void judge_candidate(const cw::CwLine& line, std::uint32_t count, std::size_t edge, double now_s);
    // The deaths: tracks not seen for death_seconds.
    void retire_tracks(std::size_t edge, double now_s);
    // A candidate's tone power over the search band's power, in dB to a tenth.
    [[nodiscard]] double share_db(double hz, std::size_t edge);
    // x[first, last) out of the history ring.
    void copy_history(std::size_t first, std::size_t last, std::span<double> out) const noexcept;

    bool mEnabled{};
    std::uint64_t mInputCount{};
    std::uint64_t mOutputCount{};
    std::size_t mNextBlockFirst{}; // the first sample of the next block to run

    // The input history (the last analysis_samples), and the cleaned output ring.
    std::vector<double> mHistory;
    static constexpr std::size_t output_ring_blocks = 6U;
    static constexpr std::size_t output_ring_samples = output_ring_blocks * block_samples;
    std::vector<double> mOutputRing;
    std::vector<double> mResidualRing;

    // Work buffers: the analysis window, the track segment, and per track its reconstruction
    // and residual over the segment.
    std::vector<double> mAnalysis;
    std::vector<double> mSegment;
    std::vector<double> mSegmentLessOthers;
    std::vector<std::vector<double>> mReconstructions;
    std::vector<std::vector<double>> mResiduals;
    std::vector<double> mTrialReconstruction;
    std::vector<double> mTrialResidual;
    std::vector<cw::Complex> mSegmentSpectrumIn;
    std::vector<cw::Complex> mSegmentSpectrum;
    std::vector<std::size_t> mOrder;

    cw::CwLineDetector mDetector;
    cw::CwLineTracker mTracker;
    cw::AnyLengthDft mDft;
    std::vector<cw::CwLine> mLines;
    std::vector<cw::CwTrack> mTracks;
    std::vector<Candidate> mCandidates;
    std::vector<Candidate> mSeenCandidates;
    bool mCombMeasured{}; // the comb measured once per analysis, at the first candidate judged
    std::vector<double> mRefused;
    std::vector<CwTrackEvent> mEvents;

    std::uint32_t mBirths{};
    std::uint32_t mRefusals{};
    std::uint64_t mFirstBirthSample{};
    std::uint64_t mCancelledSamples{};
};

} // namespace modem::m110a
