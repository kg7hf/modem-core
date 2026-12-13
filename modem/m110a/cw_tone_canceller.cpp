// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// cw_tone_canceller.cpp - fixed-lag streaming cancellation; see the header.
// Analysis proceeds through blocks, edges and windows, with the
// output held in a ring until each sample's delay has passed. Host-only: compiled under
// M110_CW_TONE_CANCELLER (cmake/PublicM110Sources.cmake).
// =============================================================================
#include "modem/m110a/cw_tone_canceller.hpp"

#include "modem/common/convert.hpp"
#include "modem/common/status.hpp"

#include <algorithm>
#include <cmath>

namespace modem::m110a
{

using ::modem::common::as_double;
using ::modem::common::critical_error;
using ::modem::common::Status;
using ::modem::common::StatusCode;

namespace
{

constexpr double sample_rate = 48000.0;
constexpr double decibel = 10.0;
constexpr double power_floor = 1.0e-30;

} // namespace

// -----------------------------------------------------------------------------
// CwToneCanceller::CwToneCanceller  (the stream's buffers)
// -----------------------------------------------------------------------------
// 50K view: Allocates the history, the output and residual rings and the work buffers' first
//   capacity, so a run starts with its large buffers in place.
// Detailed view: The history holds analysis_samples (192,000, the 4 s window); the output and
//   residual rings hold output_ring_blocks (6) blocks of 12,000, more than the 36,000 samples
//   waiting out the delay plus the block being written; the analysis copy and the 2 s segment
//   buffers are reserved at full size. The detector's and tracker's transform buffers grow on
//   first use.
// 5th-grade view: Set up the shelves before the first box arrives.
// -----------------------------------------------------------------------------
CwToneCanceller::CwToneCanceller()
{
    mHistory.assign(analysis_samples, 0.0);
    mOutputRing.assign(output_ring_samples, 0.0);
    mResidualRing.assign(output_ring_samples, 0.0);
    mAnalysis.reserve(analysis_samples);
    mSegment.reserve(track_window_samples);
    mSegmentLessOthers.reserve(track_window_samples);
    mTrialReconstruction.reserve(track_window_samples);
    mTrialResidual.reserve(track_window_samples);
    mSegmentSpectrumIn.reserve(track_window_samples);
    mSegmentSpectrum.reserve(track_window_samples);
    mLines.reserve(cw::maximum_lines);
}

// The flag (read by the caller through enabled()), then a clean run.
void CwToneCanceller::configure(bool enabled) noexcept
{
    mEnabled = enabled;
    reset();
}

// -----------------------------------------------------------------------------
// CwToneCanceller::reset  (a clean run; the setting and the buffers stay)
// -----------------------------------------------------------------------------
// 50K view: Clears everything a run accumulates, so the next input sample is sample 0 of a new
//   run with no history, tracks, candidates or events.
// Detailed view: The input and output counts and the next block go to 0, which restarts the
//   delay (the first delay_samples outputs are zeros again); the history and both rings are
//   zeroed; the tracks, candidates, refusal list, events and counters are cleared. The enabled
//   flag stays, and so do the buffers' capacity and the transform caches, which depend only on
//   the window lengths.
// 5th-grade view: Wipe the board for a new recording, keeping the chalk.
// -----------------------------------------------------------------------------
void CwToneCanceller::reset() noexcept
{
    mInputCount = 0U;
    mOutputCount = 0U;
    mNextBlockFirst = 0U;
    std::ranges::fill(mHistory, 0.0);
    std::ranges::fill(mOutputRing, 0.0);
    std::ranges::fill(mResidualRing, 0.0);
    mTracks.clear();
    mCandidates.clear();
    mRefused.clear();
    mEvents.clear();
    mBirths = 0U;
    mRefusals = 0U;
    mFirstBirthSample = 0U;
    mCancelledSamples = 0U;
}

// -----------------------------------------------------------------------------
// CwToneCanceller::copy_history  (x[first, last) out of the history ring)
// -----------------------------------------------------------------------------
// 50K view: Copies a stretch of the input, by absolute sample index, out of the history ring,
//   which holds the last analysis_samples of input.
// Detailed view: Sample i sits at i mod analysis_samples (192,000). Every caller reads at most
//   the 4 s up to an edge at or below the input count, so each index read is still in the ring.
// 5th-grade view: Read a stretch of a tape loop back by its position on the tape.
// -----------------------------------------------------------------------------
void CwToneCanceller::copy_history(std::size_t first, std::size_t last, std::span<double> out) const noexcept
{
    for (std::size_t i = first; i < last; ++i)
    {
        out[i - first] = mHistory[i % analysis_samples];
    }
}

// -----------------------------------------------------------------------------
// CwToneCanceller::share_db  (cw_fixed_lag._share_db: a candidate's share of the band's power)
// -----------------------------------------------------------------------------
// 50K view: How much of the 300 to 3300 Hz band's power the candidate's tone carries, in dB to a
//   tenth: the birth test's figure.
// Detailed view: The tracker runs once on a trial track at the candidate's frequency (the
//   initial dwells, so the +-400 Hz band) over the track window up to the edge (the last 2 s, or
//   from sample 0 early in a run). The trial touches no shared state, so a refused line leaves
//   the tracks and the output as they were. Its tone_power (2 mean |P(down) c|^2, the tone's mean
//   power at 48 kHz, a keyed tone's scaled by its duty) is divided by the band's power from
//   numpy.fft.rfft of the same segment: the bins k <= length / 2 at k / (length d) within 300 to
//   3300 Hz, twice their summed |X_k|^2 over length^2. Both are floored at 1e-30 and the ratio is
//   rounded to a tenth of a dB (round_tenth), as the prototype compares it.
// 5th-grade view: Before letting a new whistle in, measure what part of all the sound in the
//   band it makes up.
// -----------------------------------------------------------------------------
double CwToneCanceller::share_db(double hz, std::size_t edge)
{
    const std::size_t start = edge > track_window_samples ? edge - track_window_samples : 0U;
    const std::size_t length = edge - start;
    mSegment.resize(length);
    copy_history(start, edge, mSegment);
    cw::CwTrack trial{};
    trial.hz = hz;
    mTrialReconstruction.resize(length);
    mTrialResidual.resize(length);
    mTracker.track(mSegment, start, trial, mTrialReconstruction, mTrialResidual);

    // numpy.fft.rfft(segment): bins k <= length / 2 at k / (length d); the band's power is twice
    // their sum over the segment's length squared.
    mSegmentSpectrumIn.resize(length);
    for (std::size_t i = 0U; i < length; ++i)
    {
        mSegmentSpectrumIn[i] = {mSegment[i], 0.0};
    }
    mSegmentSpectrum.resize(length);
    mDft.forward(mSegmentSpectrumIn, mSegmentSpectrum);
    const double d = 1.0 / sample_rate;
    const double unit = 1.0 / (as_double(length) * d);
    double sum = 0.0;
    for (std::size_t k = 0U; k <= length / 2U; ++k)
    {
        const double bin_hz = as_double(k) * unit;
        if (bin_hz >= cw::search_low_hz && bin_hz <= cw::search_high_hz)
        {
            const double magnitude = std::abs(mSegmentSpectrum[k]);
            sum += magnitude * magnitude;
        }
    }
    const double band = 2.0 * sum / (as_double(length) * as_double(length));
    return cw::round_tenth(decibel * std::log10(std::max(trial.tone_power, power_floor) / std::max(band, power_floor)));
}

// -----------------------------------------------------------------------------
// CwToneCanceller::judge_candidate  (the birth test: the comb's verdict, then the share)
// -----------------------------------------------------------------------------
// 50K view: Tests a candidate seen in enough consecutive analyses: the comb's verdict on it,
//   then its share of the band's power against the floor that verdict sets. Born, it becomes a
//   track; refused, it stays a candidate and is tested again at the next analysis.
// Detailed view: The comb is measured once per analysis, at the first candidate judged
//   (mCombMeasured). The candidate is on the comb when the winning offset has 60 votes or more
//   (comb_present_votes) and the line lies within 1.5 Hz (comb_tolerance_hz) of one of its teeth;
//   on the comb it needs a share of -6 dB (comb_share_db), anywhere else -16 dB (share_floor_db).
//   The design's reason: the burst's own lines lie on its 15 Hz comb and reach the excess and
//   the share of a keyed or pulsed CW at its first birth, so neither figure alone separates them; in
//   the prototype's measurements on the moderate channel (1 ms, 0.5 Hz) at 0 to 30 dB SNR the
//   burst's own lines carried -8.5 dB or less on the comb and -18.4 dB or less off it, and a
//   CW's first birth -13.2 dB or more. A birth
//   appends a track at the line's frequency and excess, born and last seen now, with the
//   initial dwells, and records the event (and the first birth's edge). A refusal keeps the
//   line a candidate with its count; mRefused holds the frequencies already reported, so a line
//   within 5 Hz of one of them adds no second refused event.
// 5th-grade view: A new whistle gets in only if it is loud enough; if it sits exactly where the
//   modem's own hum would be, it has to be much louder.
// -----------------------------------------------------------------------------
void CwToneCanceller::judge_candidate(const cw::CwLine& line, std::uint32_t count, std::size_t edge, double now_s)
{
    if (!mCombMeasured)
    {
        mDetector.measure_comb(mAnalysis);
        mCombMeasured = true;
    }
    const cw::CombVote vote = mDetector.comb_vote(line.hz);
    const bool on_comb = vote.votes >= cw::comb_present_votes && vote.apart_hz <= cw::comb_tolerance_hz;
    CwTrackEvent event{};
    event.edge_sample = edge;
    event.t_s = now_s;
    event.hz = line.hz;
    event.excess_db = line.excess_db;
    event.comb_offset_hz = vote.offset_hz;
    event.comb_db = vote.votes;
    event.comb_apart_hz = vote.apart_hz;
    event.on_comb = on_comb;
    event.share_db = share_db(line.hz, edge);
    if (event.share_db >= (on_comb ? comb_share_db : share_floor_db))
    {
        cw::CwTrack born{};
        born.hz = line.hz;
        born.born_s = now_s;
        born.last_seen_s = now_s;
        born.excess_db = line.excess_db;
        mTracks.push_back(born);
        event.kind = CwTrackEvent::Kind::birth;
        mEvents.push_back(event);
        ++mBirths;
        if (mFirstBirthSample == 0U)
        {
            mFirstBirthSample = edge;
        }
        return;
    }
    // Refused (a line of the burst's own, or too weak to matter): it stays a candidate, tested
    // again at each analysis; the report lists each refused line once.
    mSeenCandidates.push_back(Candidate{line.hz, count});
    const bool listed = std::ranges::any_of(mRefused, [&line](double hz) { return std::fabs(hz - line.hz) < track_match_hz; });
    if (!listed)
    {
        mRefused.push_back(line.hz);
        event.kind = CwTrackEvent::Kind::refused;
        mEvents.push_back(event);
        ++mRefusals;
    }
}

// -----------------------------------------------------------------------------
// CwToneCanceller::retire_tracks  (the deaths)
// -----------------------------------------------------------------------------
// 50K view: Removes every track not seen for more than 3 s (death_seconds), longer than any
//   Morse gap, and records a death event for each.
// Detailed view: A track's last_seen_s is the time of the last analysis that matched a line to
//   it; now_s - last_seen_s > 3.0 ends it. Until then a track coasts through its key-up time and
//   between words without a new birth: a key-up counts as a missed detection.
//   It runs after each association and in an analysis of digital silence, where the tracks age
//   as usual.
// 5th-grade view: If a whistle has not been heard for three seconds, stop listening for it.
// -----------------------------------------------------------------------------
void CwToneCanceller::retire_tracks(std::size_t edge, double now_s)
{
    for (std::size_t i = 0U; i < mTracks.size();)
    {
        if (now_s - mTracks[i].last_seen_s > death_seconds)
        {
            CwTrackEvent death{};
            death.kind = CwTrackEvent::Kind::death;
            death.edge_sample = edge;
            death.t_s = now_s;
            death.hz = mTracks[i].hz;
            mEvents.push_back(death);
            mTracks.erase(mTracks.begin() + static_cast<std::ptrdiff_t>(i));
            continue;
        }
        ++i;
    }
}

// -----------------------------------------------------------------------------
// CwToneCanceller::associate  (cw_fixed_lag._associate: lines to tracks, candidates, births)
// -----------------------------------------------------------------------------
// 50K view: One analysis: the lines in the 4 s window up to the edge, matched to the tracks; the
//   rest count up as candidates and are tested for birth; then the deaths.
// Detailed view: The window [analysis_first, edge) is copied out of the history and the detector
//   returns up to three lines, strongest first. A line within 5 Hz (track_match_hz) of a track
//   (the first in track order) updates that track's frequency, last-seen time and excess.
//   Otherwise its count is the matching candidate's (within 5 Hz) plus one, or one; below 2
//   (birth_analyses) it is carried as a candidate, and at 2 or more judge_candidate tests it.
//   Candidates not seen in this analysis are dropped (the new list replaces the old), so a birth
//   needs consecutive analyses. Then retire_tracks.
// 5th-grade view: Every quarter second, list the whistles heard; match each to one already
//   followed, and give a new one a second hearing before it is let in.
// -----------------------------------------------------------------------------
void CwToneCanceller::associate(std::size_t analysis_first, std::size_t edge)
{
    const double now_s = as_double(edge) / sample_rate;
    mAnalysis.resize(edge - analysis_first);
    copy_history(analysis_first, edge, mAnalysis);
    mDetector.find_lines(mAnalysis, mLines);

    mSeenCandidates.clear();
    mCombMeasured = false;
    for (const auto& line : mLines)
    {
        // A line within reach of a track is that track, seen again.
        auto track = std::ranges::find_if(mTracks, [&line](const cw::CwTrack& t) { return std::fabs(t.hz - line.hz) < track_match_hz; });
        if (track != mTracks.end())
        {
            track->hz = line.hz;
            track->last_seen_s = now_s;
            track->excess_db = line.excess_db;
            continue;
        }
        // Otherwise a candidate: counted up while it is seen in consecutive analyses.
        const auto known = std::ranges::find_if(mCandidates, [&line](const Candidate& c) { return std::fabs(c.hz - line.hz) < track_match_hz; });
        const std::uint32_t count = (known != mCandidates.end() ? known->count : 0U) + 1U;
        if (count < birth_analyses)
        {
            mSeenCandidates.push_back(Candidate{line.hz, count});
            continue;
        }
        judge_candidate(line, count, edge, now_s);
    }
    std::swap(mCandidates, mSeenCandidates);
    retire_tracks(edge, now_s);
}

// -----------------------------------------------------------------------------
// CwToneCanceller::digital_silence  (a run of exact zeros in the window)
// -----------------------------------------------------------------------------
// 50K view: Whether the analysis window holds 100 ms (silence_run_samples, 4800) of exact zeros
//   in a row: digital silence, which no capture holds.
// Detailed view: One pass over the history from first to edge, counting consecutive samples
//   equal to 0.0; true at the first run of 4800. A muted or idle input, a source switch or the
//   file mock after its file feed exact zeros. A window holding a burst's end and then zeros has
//   a running median that falls with the signal's share while the end-of-burst pattern's comb
//   lines do not, and a band with no power for the share test, so the burst's own lines were
//   born there and a tone refused on the comb while the burst was present was born once it was
//   gone. run_block skips the analysis for such a window.
// 5th-grade view: If the recording has gone completely silent, as if switched off, do not go
//   looking for whistles in it.
// -----------------------------------------------------------------------------
bool CwToneCanceller::digital_silence(std::size_t first, std::size_t edge) const noexcept
{
    std::size_t run = 0U;
    for (std::size_t i = first; i < edge; ++i)
    {
        run = mHistory[i % analysis_samples] == 0.0 ? run + 1U : 0U;
        if (run >= silence_run_samples)
        {
            return true;
        }
    }
    return false;
}

// -----------------------------------------------------------------------------
// CwToneCanceller::run_block  (one block of the stream, computed at its edge)
// -----------------------------------------------------------------------------
// 50K view: The canceller's step: the analysis at the edge (lines, births, deaths), then every
//   live track over the 2 s up to the edge, and the block's samples cleaned into the output ring.
// Detailed view:
//   - The block is [first, min(first + 12000, edge)); the analysis window is the 4 s up to the
//     edge, or from 0 early in a run. An analysis needs 16,384 samples (two Welch segments),
//     which only the flush of a short run lacks; a window of digital silence only ages the tracks.
//   - The block's output starts as its input, with zero residual; with no track that is the
//     output, an exact copy.
//   - Otherwise the segment [edge - 96000, edge) (from 0 early in a run) is copied, the tracks
//     are ordered by excess, strongest first (stable), and each is tracked on the segment minus
//     the sum of the other tracks' current reconstructions (zero before their first run in this
//     block). One track runs once; two or more run three rounds (sic_rounds), each line
//     re-estimated on the audio cleaned of the others: the successive cancellation of the
//     tracks accounts for nearby stations, including tones 50 Hz apart.
//
//   - The block's samples get the sum of the reconstructions subtracted and the residual powers
//     added, both summed in track order; cancelled_samples counts the block, and each track's
//     block count goes up.
//   Each sample of the block has at least lag_samples (L) of input after it in the segment.
// 5th-grade view: Every quarter second, look half a second ahead, work out a copy of every
//   whistle, and erase those copies from the oldest quarter second still waiting to go out.
// -----------------------------------------------------------------------------
void CwToneCanceller::run_block(std::size_t first, std::size_t edge)
{
    const std::size_t last = std::min(first + block_samples, edge);
    const std::size_t analysis_first = edge > analysis_samples ? edge - analysis_samples : 0U;
    if (edge - analysis_first >= minimum_analysis_samples)
    {
        if (digital_silence(analysis_first, edge))
        {
            // Digital silence in the window (silence_run_samples): no line is looked for, no
            // candidate counts up, and the tracks age towards their deaths as they would.
            retire_tracks(edge, as_double(edge) / sample_rate);
        }
        else
        {
            associate(analysis_first, edge);
        }
    }

    // The block's output starts as the input itself.
    for (std::size_t i = first; i < last; ++i)
    {
        mOutputRing[i % output_ring_samples] = mHistory[i % analysis_samples];
        mResidualRing[i % output_ring_samples] = 0.0;
    }
    if (mTracks.empty())
    {
        return;
    }

    // Every live line over the track window up to the edge, strongest first, each on the
    // segment minus the other lines' reconstructions; three rounds when there is more than one.
    const std::size_t start = edge > track_window_samples ? edge - track_window_samples : 0U;
    const std::size_t length = edge - start;
    mSegment.resize(length);
    copy_history(start, edge, mSegment);
    const std::size_t count = mTracks.size();
    mOrder.resize(count);
    for (std::size_t i = 0U; i < count; ++i)
    {
        mOrder[i] = i;
    }
    std::ranges::stable_sort(mOrder, [this](std::size_t a, std::size_t b) { return mTracks[a].excess_db > mTracks[b].excess_db; });
    mReconstructions.resize(count);
    mResiduals.resize(count);
    for (std::size_t i = 0U; i < count; ++i)
    {
        mReconstructions[i].assign(length, 0.0);
        mResiduals[i].assign(length, 0.0);
    }
    mSegmentLessOthers.resize(length);
    const std::size_t rounds = count > 1U ? sic_rounds : 1U;
    for (std::size_t round = 0U; round < rounds; ++round)
    {
        for (const std::size_t index : mOrder)
        {
            // segment minus the sum of the others, the sum taken in the ordered sequence from zero.
            std::ranges::fill(mSegmentLessOthers, 0.0);
            for (const std::size_t other : mOrder)
            {
                if (other == index)
                {
                    continue;
                }
                const auto& reconstruction = mReconstructions[other];
                for (std::size_t i = 0U; i < length; ++i)
                {
                    mSegmentLessOthers[i] += reconstruction[i];
                }
            }
            for (std::size_t i = 0U; i < length; ++i)
            {
                mSegmentLessOthers[i] = mSegment[i] - mSegmentLessOthers[i];
            }
            mTracker.track(mSegmentLessOthers, start, mTracks[index], mReconstructions[index], mResiduals[index]);
        }
    }

    // The block's samples: the input less the sum of the reconstructions, in the ordered sequence.
    for (std::size_t i = first; i < last; ++i)
    {
        double reconstruction = 0.0;
        double residual = 0.0;
        for (const std::size_t index : mOrder)
        {
            reconstruction += mReconstructions[index][i - start];
            residual += mResiduals[index][i - start];
        }
        mOutputRing[i % output_ring_samples] -= reconstruction;
        mResidualRing[i % output_ring_samples] += residual;
    }
    mCancelledSamples += last - first;
    for (auto& track : mTracks)
    {
        ++track.blocks;
    }
}

// -----------------------------------------------------------------------------
// CwToneCanceller::process  (the stream: one sample in, one sample out)
// -----------------------------------------------------------------------------
// 50K view: Takes input samples in the canceller's units and hands out as many: each output
//   sample is the input delay_samples (36,000, 0.75 s) earlier, cleaned, with its expected
//   residual power; the first 36,000 outputs of a run are zeros.
// Detailed view: Each sample goes into the history ring. When the input count reaches a block's
//   first sample plus 12,000 plus 24,000 (the block's end plus L: its edge), that block runs and
//   the next block's first moves on 12,000. Once more than 36,000 samples are in, each input
//   hands out the output ring's next slot, the sample delay_samples behind, whose block ran when
//   the input reached its edge; so a block's first sample has L plus a block of look-ahead and
//   its last exactly L. A block runs inside the call that completes its edge, so a call that
//   crosses an edge carries the block's whole cost. The spans must match in size (critical_error
//   otherwise).
// 5th-grade view: A conveyor belt: a box goes on at one end every tick, and the box put on three
//   quarters of a second ago comes off the other end, cleaned.
// -----------------------------------------------------------------------------
void CwToneCanceller::process(std::span<const double> in, std::span<double> out, std::span<double> residual)
{
    if (out.size() != in.size() || residual.size() != in.size())
    {
        critical_error(Status{StatusCode::invalid_argument, "CwToneCanceller: the spans do not match"});
    }
    for (std::size_t i = 0U; i < in.size(); ++i)
    {
        mHistory[mInputCount % analysis_samples] = in[i];
        ++mInputCount;
        // A block runs once the input reaches its end plus the look-ahead: the edge.
        if (mInputCount >= mNextBlockFirst + block_samples + lag_samples)
        {
            run_block(mNextBlockFirst, mNextBlockFirst + block_samples + lag_samples);
            mNextBlockFirst += block_samples;
        }
        // The output: the sample delay_samples behind the input, zeros until the first one.
        if (mInputCount > delay_samples)
        {
            const std::size_t slot = mOutputCount % output_ring_samples;
            out[i] = mOutputRing[slot];
            residual[i] = mResidualRing[slot];
            ++mOutputCount;
        }
        else
        {
            out[i] = 0.0;
            residual[i] = 0.0;
        }
    }
}

// -----------------------------------------------------------------------------
// CwToneCanceller::flush  (end of input: the last blocks and the delay line)
// -----------------------------------------------------------------------------
// 50K view: Runs the blocks still waiting for their edge with the edge at the input's end, as
//   the prototype does at the end of a file, and hands out every sample not yet out.
// Detailed view: Blocks from mNextBlockFirst run with edge = the input count, each block's end
//   clipped to it, so the last blocks have less than L of look-ahead and all of them analyse the
//   same window (a new line can reach its second consecutive analysis there). Then the output
//   ring drains: input_samples() - output_samples() samples, delay_samples after a run longer
//   than the delay and the whole input after a shorter one (whose process() calls handed out
//   only zeros). Both spans need room for delay_samples (critical_error otherwise). The history
//   holds the last 192,000 samples and the blocks still to run start within delay_samples of the
//   end, so every sample they read is still there. The canceller is then at its end; reset()
//   starts another run.
// 5th-grade view: When the recording stops, finish the last boxes with whatever look-ahead is
//   left and push everything off the belt.
// -----------------------------------------------------------------------------
std::size_t CwToneCanceller::flush(std::span<double> out, std::span<double> residual)
{
    if (out.size() < delay_samples || residual.size() < delay_samples)
    {
        critical_error(Status{StatusCode::invalid_argument, "CwToneCanceller: flush needs delay_samples of room"});
    }
    if (mInputCount > analysis_samples + output_ring_samples)
    {
        // The history ring holds the last analysis_samples only, and the blocks still to run start
        // within delay_samples of the end, so every sample they read is there.
    }
    const auto total = static_cast<std::size_t>(mInputCount);
    // The remaining blocks, each with the edge at the input's end (the prototype's end of file).
    while (mNextBlockFirst < total)
    {
        run_block(mNextBlockFirst, total);
        mNextBlockFirst += block_samples;
    }
    std::size_t written = 0U;
    while (mOutputCount < mInputCount)
    {
        const std::size_t slot = mOutputCount % output_ring_samples;
        out[written] = mOutputRing[slot];
        residual[written] = mResidualRing[slot];
        ++mOutputCount;
        ++written;
    }
    return written;
}

} // namespace modem::m110a
