// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// receive_input_stage.cpp - see the header. Compiled into modem_m110a unconditionally; its
// members (the band-limiting pre-filter and the CW canceller) are host-only, under
// M110_RECEIVE_BAND_LIMIT and M110_CW_TONE_CANCELLER (cmake/PublicM110Sources.cmake), and without them
// the stage is the pass-through.
// =============================================================================
#include "modem/m110a/receive_input_stage.hpp"

#include "modem/common/convert.hpp"

#include <algorithm>
#include <array>

namespace modem::m110a
{

using ::modem::common::critical_error;
using ::modem::common::Status;
using ::modem::common::StatusCode;

// -----------------------------------------------------------------------------
// ReceiveInputStage::configure  (the settings, the host's block, the buffers)
// -----------------------------------------------------------------------------
// 50K view: Sets the stage up for one host: which members run and the block size the host
//   feeds, the stage's buffers sized for that, and a clean stream.
// Detailed view: block_samples must be 1 to 480 (maximum_block_samples; critical_error
//   otherwise); it sets the padding of delay_samples(). The pre-filter, where compiled, is
//   prepared (its taps and their spectrum) and given a 480-sample output buffer; the canceller,
//   where compiled, is configured with cw_cancel (which clears it), and when enabled the double
//   buffers are sized: 480 samples in, and the larger of 480 and 36,000 out, since flush() takes
//   up to delay_samples at once. mOutput and mResidual hold 480 samples plus delay_samples()
//   (all that is held back comes out at the end); the ready queues reserve as much. Then reset().
// 5th-grade view: Before the music starts, set which filters are in the line and how big a scoop
//   of sound arrives each time, and set out bowls of the right size.
// -----------------------------------------------------------------------------
void ReceiveInputStage::configure(const ReceiveInputSettings& settings, std::size_t block_samples)
{
    if (block_samples == 0U || block_samples > maximum_block_samples)
    {
        critical_error(Status{StatusCode::invalid_argument, "ReceiveInputStage: the host's block is not within 1 to maximum_block_samples"});
    }
    mSettings = settings;
    mBlockSamples = block_samples;
#if M110_RECEIVE_BAND_LIMIT
    mBandLimit.prepare();
    mFiltered.resize(maximum_block_samples);
#endif
#if M110_CW_TONE_CANCELLER
    mCanceller.configure(settings.cw_cancel);
    if (settings.cw_cancel)
    {
        mUnitsIn.resize(maximum_block_samples);
        mUnitsOut.resize(std::max<std::size_t>(maximum_block_samples, CwToneCanceller::delay_samples));
        mUnitsResidual.resize(mUnitsOut.size());
    }
#endif
    // A block's output, or at the end everything held back, before hold_back() trims it.
    mOutput.resize(maximum_block_samples + delay_samples());
    mResidual.resize(mOutput.size());
    mReady.reserve(mOutput.size());
    mReadyResidual.reserve(mOutput.size());
    reset();
}

// -----------------------------------------------------------------------------
// ReceiveInputStage::reset  (a new stream; the settings and the host's block stay)
// -----------------------------------------------------------------------------
// 50K view: Clears the stream (the counts, the pending and due events, the ready queue and each
//   member's history), so the next block is raw sample 0 of a new run.
// Detailed view: The raw, output and member counts go to 0, which restarts the hold-back of the
//   pre-filter's group delay and of the canceller's start-up zeros; the pre-filter's history and
//   the canceller's run (CwToneCanceller::reset) are cleared. The settings, the block size and
//   the buffers stay.
// 5th-grade view: Empty the pipes before the next song, keeping the same pipes.
// -----------------------------------------------------------------------------
void ReceiveInputStage::reset() noexcept
{
    mRawCount = 0U;
    mOutputCount = 0U;
    mRealCount = 0U;
    mLastCount = 0U;
    mPending.clear();
    mDue.clear();
    mReady.clear();
    mReadyResidual.clear();
#if M110_RECEIVE_BAND_LIMIT
    mBandLimit.reset();
#endif
#if M110_CW_TONE_CANCELLER
    mCanceller.reset();
#endif
}

// -----------------------------------------------------------------------------
// ReceiveInputStage::conditioning  (whether any member runs)
// -----------------------------------------------------------------------------
// 50K view: True when a member alters the audio, so process() cannot hand the host its own span.
// Detailed view: The band-limiting pre-filter, where compiled (M110_RECEIVE_BAND_LIMIT), always
//   runs, so the answer is then true whatever the settings; with the canceller alone compiled it
//   is cw_cancel; with neither it is false and process() is the identity.
// 5th-grade view: Is anything in the pipe, or does the sound go straight through?
// -----------------------------------------------------------------------------
bool ReceiveInputStage::conditioning() const noexcept
{
#if M110_RECEIVE_BAND_LIMIT
    return true;
#elif M110_CW_TONE_CANCELLER
    return mSettings.cw_cancel;
#else
    return false;
#endif
}

// -----------------------------------------------------------------------------
// ReceiveInputStage::delay_samples  (the conditioned stream's delay, in whole host blocks)
// -----------------------------------------------------------------------------
// 50K view: How far the conditioned stream runs behind the device: the members' delay padded up
//   to whole host blocks, the one offset a host subtracts from a stamp against the device clock.
// Detailed view: ceil(member_delay_samples() / block) blocks. At a 240-sample block: 0 with
//   nothing running, 1,200 for the pre-filter's 1,000 alone (5 blocks), 36,000 for the canceller
//   alone (150 blocks) and 37,200 for both (155 blocks, against 37,000). The stream's first block
//   comes out once a whole block past that delay is ready, so the host's block boundaries, where
//   it stamps a burst's begin and its DCD, stay on the raw capture's ( records moved 200
//   samples without the padding); it costs at most one block of latency.
// 5th-grade view: Round the waiting time up to a whole number of scoops, so each scoop still
//   starts where it did.
// -----------------------------------------------------------------------------
std::size_t ReceiveInputStage::delay_samples() const noexcept
{
    const std::size_t members = member_delay_samples();
    const std::size_t blocks = (members + mBlockSamples - 1U) / mBlockSamples;
    return blocks * mBlockSamples;
}

// -----------------------------------------------------------------------------
// ReceiveInputStage::member_delay_samples  (the members' own delay)
// -----------------------------------------------------------------------------
// 50K view: The sum of the delays of the members that run, before the padding to whole blocks.
// Detailed view: ReceiveBandLimit::group_delay_samples (1,000, the 2001 taps' centre) where the
//   pre-filter is compiled, plus CwToneCanceller::delay_samples (36,000: L plus a block) where the
//   canceller is compiled and enabled: 0, 1,000, 36,000 or 37,000.
// 5th-grade view: Add up how long each filter keeps the sound before passing it on.
// -----------------------------------------------------------------------------
std::size_t ReceiveInputStage::member_delay_samples() const noexcept
{
    std::size_t delay = 0U;
#if M110_RECEIVE_BAND_LIMIT
    delay += ReceiveBandLimit::group_delay_samples;
#endif
#if M110_CW_TONE_CANCELLER
    if (mSettings.cw_cancel)
    {
        delay += CwToneCanceller::delay_samples;
    }
#endif
    return delay;
}

// -----------------------------------------------------------------------------
// ReceiveInputStage::collect_due  (the announced events the output has reached)
// -----------------------------------------------------------------------------
// 50K view: Moves every pending device event whose raw position falls in the block just handed
//   out (at the end of input, every pending event) into the due list, with its offset there.
// Detailed view: An event announced at raw position p is due when the conditioned stream reaches
//   p: in this block when first <= p < last, last being the output count after it. Its offset is
//   p - first, and the receivers are told before the sample at that offset. When the input is
//   over every pending event is due, at its position or at the end of what came out, whichever is
//   first (an offset equal to the block's size means after it). The others stay pending, in
//   order. With nothing running the output count is the raw count, so an event comes due in the
//   next block at offset 0, the order the hosts had before the stage.
// 5th-grade view: A note saying "the tape skipped here" is held until the cleaned tape reaches
//   that spot, then handed over with it.
// -----------------------------------------------------------------------------
void ReceiveInputStage::collect_due(std::uint64_t output_first, std::uint64_t output_last, bool at_end)
{
    mDue.clear();
    std::size_t kept = 0U;
    for (const auto& pending : mPending)
    {
        const std::uint64_t position = pending.raw_position;
        const bool due = at_end || (position >= output_first && position < output_last);
        if (due)
        {
            ReceiveInputEvent event = pending.event;
            const std::uint64_t placed = std::clamp(position, output_first, output_last);
            event.offset = static_cast<std::size_t>(placed - output_first);
            mDue.push_back(event);
        }
        else
        {
            mPending[kept] = pending;
            ++kept;
        }
    }
    mPending.resize(kept);
}

#if M110_CW_TONE_CANCELLER
// -----------------------------------------------------------------------------
// ReceiveInputStage::take_conditioned  (the canceller's block, less its start-up zeros)
// -----------------------------------------------------------------------------
// 50K view: Converts the canceller's output for one block back to float, leaving out the zeros
//   it hands out for the first delay_samples inputs of a run, so no stand-in sample reaches the
//   receivers.
// Detailed view: The canceller hands out a zero for each of the first delay_samples inputs of a
//   run (the samples it holds back) and a real sample for every input after; input_before is the
//   input index of this block's first sample, so the first min(36,000 - input_before, count)
//   outputs are skipped (none once the run is past the delay; flush() passes delay_samples, so
//   none there). The rest go to mOutput from out_offset, divided by sample_unit (32768) back to
//   full scale, and the residual to mResidual divided by 32768 squared. Passing the zeros on
//   would move every position downstream 36,000 samples past the raw capture's and feed the
//   line's statistics (the end watch's line window, the input gain) digital silence first.
// 5th-grade view: Throw away the blank boxes at the start of the belt and unpack the real ones.
// -----------------------------------------------------------------------------
std::size_t ReceiveInputStage::take_conditioned(std::uint64_t input_before, std::size_t count, std::size_t out_offset)
{
    const std::uint64_t delay = CwToneCanceller::delay_samples;
    const std::size_t skip = input_before < delay ? static_cast<std::size_t>(std::min<std::uint64_t>(delay - input_before, count)) : 0U;
    constexpr double unit_scale = 1.0 / CwToneCanceller::sample_unit;
    const std::size_t kept = count - skip;
    for (std::size_t i = 0U; i < kept; ++i)
    {
        mOutput[out_offset + i] = static_cast<float>(mUnitsOut[skip + i] * unit_scale);
        mResidual[out_offset + i] = static_cast<float>(mUnitsResidual[skip + i] * (unit_scale * unit_scale));
    }
    return kept;
}
#endif

// -----------------------------------------------------------------------------
// ReceiveInputStage::condition  (the block through the canceller, or as it is)
// -----------------------------------------------------------------------------
// 50K view: The second member: the filtered block through the canceller when it is enabled, or
//   copied unchanged, into mOutput from out_offset on; returns the count placed.
// Detailed view: Enabled, each float sample is widened to double and scaled by sample_unit
//   (32768, the WAV's integer units, so the canceller's constants mean what they meant in the
//   prototype), the canceller processes the block, and take_conditioned keeps the real samples
//   (none, or the block's tail, while the canceller fills its delay). Otherwise the block is
//   copied sample for sample. The residual is written only on the canceller's path.
// 5th-grade view: If the whistle eraser is switched on, send the sound through it; if not, pass
//   it along as it is.
// -----------------------------------------------------------------------------
std::size_t ReceiveInputStage::condition(std::span<const float> stream, std::size_t out_offset)
{
#if M110_CW_TONE_CANCELLER
    if (mSettings.cw_cancel)
    {
        for (std::size_t i = 0U; i < stream.size(); ++i)
        {
            mUnitsIn[i] = ::modem::common::widen<double>(stream[i]) * CwToneCanceller::sample_unit;
        }
        const std::uint64_t input_before = mCanceller.input_samples();
        mCanceller.process(std::span<const double>{mUnitsIn}.first(stream.size()), std::span<double>{mUnitsOut}.first(stream.size()), std::span<double>{mUnitsResidual}.first(stream.size()));
        return take_conditioned(input_before, stream.size(), out_offset);
    }
#endif
    std::ranges::copy(stream, std::ranges::next(mOutput.begin(), ::modem::common::to_offset(out_offset)));
    return stream.size();
}

// -----------------------------------------------------------------------------
// ReceiveInputStage::hold_back  (the pre-filter's start-up, dropped)
// -----------------------------------------------------------------------------
// 50K view: Drops the first group_delay_samples (1,000) samples out of the members in a run, the
//   pre-filter's start-up, so what is left starts at raw position 0; returns the count left.
// Detailed view: The filter's causal output runs 1,000 samples behind the raw sample it belongs
//   to, so sample k out of the members is raw sample k - 1,000, conditioned. mRealCount counts
//   every sample out of the members; while it is under 1,000 the front of mOutput (and of
//   mResidual) is skipped and the rest moved up. The canceller's own start-up zeros are already
//   gone (take_conditioned). Without the pre-filter nothing is dropped.
// 5th-grade view: The filter needs a moment to warm up; those first warm-up sounds are not part
//   of the recording, so drop them.
// -----------------------------------------------------------------------------
std::size_t ReceiveInputStage::hold_back(std::size_t count)
{
#if M110_RECEIVE_BAND_LIMIT
    // The filter's output runs group_delay_samples behind the raw sample it belongs to, so the
    // first group_delay_samples samples out of the members in a run are its start-up and are
    // dropped; from then on sample k out is raw sample k - group_delay_samples, conditioned.
    const std::uint64_t held = ReceiveBandLimit::group_delay_samples;
    const std::size_t skip = mRealCount < held ? static_cast<std::size_t>(std::min<std::uint64_t>(held - mRealCount, count)) : 0U;
    mRealCount += count;
    const std::size_t kept = count - skip;
    if (skip > 0U)
    {
        for (std::size_t i = 0U; i < kept; ++i)
        {
            mOutput[i] = mOutput[skip + i];
            mResidual[i] = mResidual[skip + i];
        }
    }
    return kept;
#else
    mRealCount += count;
    return count;
#endif
}

// -----------------------------------------------------------------------------
// ReceiveInputStage::hand_out  (the ready queue: whole host blocks out)
// -----------------------------------------------------------------------------
// 50K view: Appends the block's conditioned samples to the ready queue and returns, at the front
//   of mOutput, as many whole host blocks as it holds (everything at the end of input).
// Detailed view: The `count` samples at the front of mOutput and mResidual join mReady and
//   mReadyResidual. With whole_blocks the count handed out is the queue's size rounded down to
//   block_samples, and the queue keeps the rest (less than a block); at the end the whole queue
//   goes. The handed samples are copied back to the front of mOutput and mResidual (grown if the
//   end hands out more than they hold) and erased from the queues. This keeps the output on the
//   host's block grid while the members' delay (1,000, or 37,000) is not a whole number of blocks.
// 5th-grade view: Collect the cleaned sound in a tray and hand it out only in full scoops, so
//   every scoop lines up with the scoops that went in.
// -----------------------------------------------------------------------------
std::size_t ReceiveInputStage::hand_out(std::size_t count, bool whole_blocks)
{
    mReady.insert(mReady.end(), mOutput.begin(), std::ranges::next(mOutput.begin(), ::modem::common::to_offset(count)));
    mReadyResidual.insert(mReadyResidual.end(), mResidual.begin(), std::ranges::next(mResidual.begin(), ::modem::common::to_offset(count)));
    const std::size_t handed = whole_blocks ? (mReady.size() / mBlockSamples) * mBlockSamples : mReady.size();
    if (mOutput.size() < handed)
    {
        mOutput.resize(handed);
        mResidual.resize(handed);
    }
    std::ranges::copy(std::span<const float>{mReady}.first(handed), mOutput.begin());
    std::ranges::copy(std::span<const float>{mReadyResidual}.first(handed), mResidual.begin());
    mReady.erase(mReady.begin(), std::ranges::next(mReady.begin(), ::modem::common::to_offset(handed)));
    mReadyResidual.erase(mReadyResidual.begin(), std::ranges::next(mReadyResidual.begin(), ::modem::common::to_offset(handed)));
    return handed;
}

// -----------------------------------------------------------------------------
// ReceiveInputStage::process  (one host block through the stage)
// -----------------------------------------------------------------------------
// 50K view: Runs one raw block through the members and returns the conditioned samples ready for
//   the host's ring and receivers, at the raw positions; due_events() then lists the device
//   events the output reached.
// Detailed view: A block larger than 480 samples is a precondition trap (critical_error). With
//   nothing running the host's own span comes back and the output count follows the raw count.
//   Otherwise the pre-filter (where compiled) filters the block, condition() runs the canceller
//   when enabled, hold_back() drops the pre-filter's start-up and hand_out() releases whole
//   blocks: empty spans until delay_samples() plus one block of raw input have arrived, then one
//   host block per host block, conditioned sample n being raw sample n. collect_due runs on the
//   positions handed out. The returned view is valid until the next call.
// 5th-grade view: Put a scoop of sound in at the top; after a short wait, a cleaned scoop of the
//   same size comes out of the bottom each time, in the same order.
// -----------------------------------------------------------------------------
std::span<const float> ReceiveInputStage::process(std::span<const float> raw)
{
    if (raw.size() > maximum_block_samples)
    {
        critical_error(Status{StatusCode::invalid_argument, "ReceiveInputStage: the block is larger than maximum_block_samples"});
    }
    const std::uint64_t output_first = mOutputCount;
    mRawCount += raw.size();
    if (!conditioning())
    {
        mOutputCount += raw.size();
        mLastCount = raw.size();
        collect_due(output_first, mOutputCount, false);
        return raw;
    }
    std::span<const float> stream = raw;
#if M110_RECEIVE_BAND_LIMIT
    mBandLimit.process(raw, std::span<float>{mFiltered}.first(raw.size()));
    stream = std::span<const float>{mFiltered}.first(raw.size());
#endif
    const std::size_t kept = hand_out(hold_back(condition(stream, 0U)), true);
    mOutputCount += kept;
    mLastCount = kept;
    collect_due(output_first, mOutputCount, false);
    return std::span<const float>{mOutput}.first(kept);
}

// -----------------------------------------------------------------------------
// ReceiveInputStage::residual  (the canceller's residual power for the last block)
// -----------------------------------------------------------------------------
// 50K view: The residual power the canceller expects to have left at each sample of the block
//   process() (or flush()) last returned, for the decoder's per-symbol weighting later; empty
//   when the canceller is off or not compiled.
// Detailed view: The values are in full-scale units squared (take_conditioned divides by 32768
//   squared) and line up sample for sample with the returned block, having passed through the
//   same hold-back and ready queue. No receiver reads them yet.
// 5th-grade view: Alongside each cleaned scoop, a note of how much of the whistle may still be
//   left in it.
// -----------------------------------------------------------------------------
std::span<const float> ReceiveInputStage::residual() const noexcept
{
#if M110_CW_TONE_CANCELLER
    if (!mSettings.cw_cancel)
    {
        return {};
    }
    return std::span<const float>{mResidual}.first(std::min(mLastCount, mResidual.size()));
#else
    return {};
#endif
}

// A capture gap at the raw position reached so far, kept pending until collect_due finds it due.
void ReceiveInputStage::announce_capture_gap(std::uint32_t report_frames, std::uint32_t lower_bound_frames)
{
    Pending pending{};
    pending.event.kind = ReceiveInputEvent::Kind::capture_gap;
    pending.event.report_frames = report_frames;
    pending.event.lower_bound_frames = lower_bound_frames;
    pending.raw_position = mRawCount;
    mPending.push_back(pending);
}

// A discontinuity at the raw position reached so far, kept pending like a capture gap.
void ReceiveInputStage::announce_discontinuity()
{
    Pending pending{};
    pending.event.kind = ReceiveInputEvent::Kind::discontinuity;
    pending.raw_position = mRawCount;
    mPending.push_back(pending);
}

// -----------------------------------------------------------------------------
// ReceiveInputStage::flush  (end of input: everything still held, and every pending event)
// -----------------------------------------------------------------------------
// 50K view: Hands out the conditioned samples still inside the members (at most
//   delay_samples()) and makes every pending event due; for offline tools, since a live host
//   never ends.
// Detailed view: With nothing running it returns nothing and settles the events at offset 0.
//   Otherwise the pre-filter's last 1,000 outputs come from 1,000 zeros pushed through it, a block
//   (at most 480) at a time, and go on through the canceller like any block; the canceller then
//   flushes (CwToneCanceller::flush: its remaining blocks with the edge at the input's end, and
//   every real sample not yet out, no zeros). hold_back() and hand_out() run as in process(), but
//   hand_out releases the whole queue, a partial block included. collect_due runs at the end, so
//   every pending event comes due, clamped to the end of what came out.
// 5th-grade view: When the music stops, push the last of the sound through the pipes and hand
//   over any notes still waiting.
// -----------------------------------------------------------------------------
std::span<const float> ReceiveInputStage::flush()
{
    const std::uint64_t output_first = mOutputCount;
    if (!conditioning())
    {
        mLastCount = 0U;
        collect_due(output_first, output_first, true);
        return {};
    }
    std::size_t placed = 0U;
#if M110_RECEIVE_BAND_LIMIT
    // The filter's last group_delay_samples outputs come from zeros pushed through it, a block
    // at a time, and go on through the canceller like any block.
    constexpr std::array<float, maximum_block_samples> zeros{};
    std::size_t remaining = ReceiveBandLimit::group_delay_samples;
    while (remaining > 0U)
    {
        const std::size_t count = std::min(remaining, maximum_block_samples);
        mBandLimit.process(std::span<const float>{zeros}.first(count), std::span<float>{mFiltered}.first(count));
        placed += condition(std::span<const float>{mFiltered}.first(count), placed);
        remaining -= count;
    }
#endif
#if M110_CW_TONE_CANCELLER
    if (mSettings.cw_cancel)
    {
        // The canceller hands out what it still holds: every real sample not yet out, at most
        // delay_samples, and no zeros.
        const std::size_t flushed = mCanceller.flush(mUnitsOut, mUnitsResidual);
        placed += take_conditioned(CwToneCanceller::delay_samples, flushed, placed);
    }
#endif
    const std::size_t kept = hand_out(hold_back(placed), false);
    mOutputCount += kept;
    mLastCount = kept;
    collect_due(output_first, mOutputCount, true);
    return std::span<const float>{mOutput}.first(kept);
}

} // namespace modem::m110a
