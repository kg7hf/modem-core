// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#include "modem/m110a/lane_stream_pass.hpp"

#if M110_BODY_RECEIVER_CIR_ENGINE

#include "modem/common/fec/convolutional_k7.hpp"
#include "modem/m110a/streaming_burst_decoder.hpp"

#include <algorithm>
#include <array>

namespace modem::m110a
{

using ::modem::common::IQSample;
using ::modem::common::Status;

// -----------------------------------------------------------------------------
// align_retained_body_stream  (a held stream's retained pairs on its acquisition's half)
// -----------------------------------------------------------------------------
// 50K view: The tap hands out raw pairs in the front end's output order. When acquisition
//   chose the early half, the symbols before the seam (the commit, where the front end moved
//   back half a symbol) are read one half sample earlier than their raw pairs, and the point
//   produced twice at the seam is skipped. This applies that mapping to the pass's own
//   retained history before its turbo window and the screen read it, so they see the pairs
//   the stream's own training read. A consistency correction: on one recorded live burst it
//   moved the agreement from 0.9543 to 0.9571, and the product's one-octet error stayed.
// Detailed view: history holds the pairs of symbols first_symbol, first_symbol + 1, ...
//   (2k early, 2k + 1 on-time). An empty view comes back when start_symbol is before
//   first_symbol or past the retained pairs. For an early-half burst
//   (alignment.early_before_seam) whose start lies before the seam, logical half index h
//   reads raw half h - 1 (BodyReceiveTimingAlignment::half_index, the same absolute mapping
//   StreamingBurstDecoder applies when it copies its tapped history), so the view needs the
//   half sample before start_symbol's pair: with start_symbol at first_symbol it is not
//   retained, and the empty view comes back before anything is written. The copy runs from
//   the seam (or the end of the history, whichever comes first) down to start_symbol's pair,
//   each slot taking the one before it; running backward, every source is read before it is
//   overwritten, so no second buffer is needed. Slots at and after the seam, everything
//   before start_symbol's pair, and every on-time acquisition's history stay unchanged. The
//   view is history from start_symbol's pair on.
// 5th-grade view: The beads before the knot were strung one place off; starting at the knot
//   and working back, slide each bead over by one, so the string reads evenly.
// -----------------------------------------------------------------------------
::modem::common::IQSampleSpan align_retained_body_stream(::modem::common::MutableIQSampleSpan history, std::uint64_t first_symbol, std::uint64_t start_symbol,
                                                         BodyReceiveTimingAlignment alignment) noexcept
{
    if (start_symbol < first_symbol || start_symbol - first_symbol >= history.size() / 2U)
    {
        return {};
    }
    const auto offset = ::modem::common::narrow<std::size_t>(start_symbol - first_symbol) * 2U;
    if (alignment.early_before_seam && start_symbol < alignment.seam_symbol)
    {
        if (start_symbol == first_symbol)
        {
            return {}; // the preceding half sample is outside the retained history
        }
        const auto end = ::modem::common::narrow<std::size_t>(std::min<std::uint64_t>(alignment.seam_symbol - first_symbol, history.size() / 2U)) * 2U;
        for (auto index = end; index > offset; --index)
        {
            const auto source = alignment.half_index(2U * first_symbol + index - 1U) - 2U * first_symbol;
            history[index - 1U] = history[::modem::common::narrow<std::size_t>(source)];
        }
    }
    return history.subspan(offset);
}

// -----------------------------------------------------------------------------
// LaneStreamPass::LaneStreamPass  (the held stream's workspace, allocated once)
// -----------------------------------------------------------------------------
// 50K view: Allocates the stream's workspace once, at the live tool's sizes (the host
//   reference profile), so a pass does not reallocate it.
// Detailed view: A ring of 32768 half symbols (16384 symbols, room for the whole
//   long-interleave preamble), the training half symbols and expected tribits at
//   BodyReceiveStream::maximum_training_symbols, 16384 symbols of scratch, a 160-symbol
//   frame window, 64 equalized symbols, a metric bank of 2 x 23040 (twice
//   body_scratch_max.coded_bits) and the Viterbi window at the streaming decoder's default
//   traceback depth. Each meets the minimum BodyReceiveStream::initialize checks.
// 5th-grade view: Set out every bowl and spoon before cooking, so nothing has to be fetched
//   halfway through.
// -----------------------------------------------------------------------------
LaneStreamPass::LaneStreamPass()
    : mHalfSymbolRing(32768U), mTrainingHalfSymbols(2U * BodyReceiveStream::maximum_training_symbols), mSymbolScratch(16384U), mExpectedTribits(BodyReceiveStream::maximum_training_symbols),
      mFrameWindow(160U), mEqualizedScratch(64U), mMetricBank(std::size_t{2U} * 23040U), mViterbiWindow(::modem::common::StreamingViterbiK7::default_traceback_depth)
{
}

// The stream's configuration and the block cap; a capacity of zero leaves the pass unconfigured.
void LaneStreamPass::configure(const BodyReceiveStreamConfig& config, std::size_t block_capacity) noexcept
{
    mConfig = config;
    mBlockCapacity = block_capacity;
    mConfigured = block_capacity != 0U;
}

// Views of the buffers the constructor allocated, as BodyReceiveStream::initialize takes them.
BodyReceiveWorkspace LaneStreamPass::workspace() noexcept
{
    BodyReceiveWorkspace view{};
    view.half_symbol_ring = mHalfSymbolRing;
    view.training_half_symbols = mTrainingHalfSymbols;
    view.symbol_scratch = mSymbolScratch;
    view.expected_tribits = mExpectedTribits;
    view.frame_window = mFrameWindow;
    view.equalized_scratch = mEqualizedScratch;
    view.metric_bank = mMetricBank;
    view.viterbi_window = mViterbiWindow;
    return view;
}

// Clears the last pass: the tapped symbols, the counts, the burst's snapshot and the result.
void LaneStreamPass::reset() noexcept
{
    mSymbols.clear();
    mFirstSymbol = 0U;
    mFirstSymbolSet = false;
    mSamplesFed = 0U;
    mActive = false;
    mEnded = false;
    mSnapshot = BurstSnapshot{};
    mBlocks = 0U;
    mResult = LaneStreamPassResult{};
}

// -----------------------------------------------------------------------------
// LaneStreamPass::on_symbol  (keep every tapped T/2 pair, at its stream index)
// -----------------------------------------------------------------------------
// 50K view: Appends each pair the stream's front end produces to the pass's buffer, so a
//   symbol's place in the buffer is its stream index less the first index seen.
// Detailed view: The first call sets mFirstSymbol. A gap in the indices (the stream's search
//   skipped symbols) is filled with zero pairs, so pair k of the buffer stays symbol
//   mFirstSymbol + k; a pair whose index is already filled is dropped. Early goes before
//   on-time, the receiver's own ring layout (ring[2k] early, ring[2k + 1] on-time). The
//   pairs are raw, in the front end's output order; turbo() aligns them to the burst's
//   acquisition half.
// 5th-grade view: Write each beat on the next line of the page, and leave a blank line for
//   a beat that was skipped, so the line numbers match the beat numbers.
// -----------------------------------------------------------------------------
void LaneStreamPass::on_symbol(std::uint64_t symbol_index, IQSample early, IQSample on_time) noexcept
{
    if (!mFirstSymbolSet)
    {
        mFirstSymbol = symbol_index;
        mFirstSymbolSet = true;
    }
    // A gap in the indices (the stream's search skipped symbols) is filled with silence,
    // so the buffer's position stays the stream's symbol index.
    const auto expected = mFirstSymbol + mSymbols.size() / 2U;
    for (auto missing = expected; missing < symbol_index; ++missing)
    {
        mSymbols.emplace_back();
        mSymbols.emplace_back();
    }
    if (symbol_index >= expected)
    {
        mSymbols.push_back(early);
        mSymbols.push_back(on_time);
    }
}

// -----------------------------------------------------------------------------
// LaneStreamPass::on_burst_begin  (keep the first burst's snapshot)
// -----------------------------------------------------------------------------
// 50K view: The stream finished training on a burst; the pass keeps what its turbo window
//   needs: the plan, the first body symbol, the timing alignment, the seed, the geometry
//   and the preamble tail.
// Detailed view: One burst per pass: a begin while a burst is active, or after one has
//   ended, is ignored, so the pass decodes the first burst the stream acquires.
//   snapshot_burst copies the context at the samples fed so far, with no whole-block route
//   (the preamble tail is a view valid only during this call); the pass is then active and
//   its block count starts at zero.
// 5th-grade view: When the first song starts, write down its key and its tempo; ignore any
//   later song on the same tape.
// -----------------------------------------------------------------------------
void LaneStreamPass::on_burst_begin(const BodyReceiveBurstContext& burst) noexcept
{
    if (mActive || mEnded)
    {
        return; // one burst per pass: the first the stream acquires
    }
    mSnapshot = snapshot_burst(burst, mSamplesFed, false);
    mActive = true;
    mBlocks = 0U;
}

// While a burst is active, the blocks completed: the highest block index seen plus one.
void LaneStreamPass::on_block_complete(std::size_t block_index) noexcept
{
    if (mActive)
    {
        mBlocks = std::max(mBlocks, block_index + 1U);
    }
}

// -----------------------------------------------------------------------------
// LaneStreamPass::on_burst_end  (the stream ended the burst: record how)
// -----------------------------------------------------------------------------
// 50K view: The stream stopped equalizing the burst (its own EOM, a loss of lock, a cap, a
//   release); the pass stops feeding audio and keeps how the burst ended for the
//   completion's report.
// Detailed view: Ignored with no active burst. Marks the pass ended (decode() then stops
//   feeding audio and silence), keeps the larger of the blocks counted and
//   blocks_completed, and records that the stream ended the burst, whether it had found its
//   EOM, and the release reason. The turbo window then spans every block completed.
// 5th-grade view: When the music stops, note why, and how many verses were played.
// -----------------------------------------------------------------------------
void LaneStreamPass::on_burst_end(BodyReceiveFault reason, bool eom_found, std::size_t blocks_completed) noexcept
{
    if (!mActive)
    {
        return;
    }
    mActive = false;
    mEnded = true;
    mBlocks = std::max(mBlocks, blocks_completed);
    mResult.stream_ended = true;
    mResult.stream_eom = eom_found;
    mResult.stream_end = reason;
}

Status LaneStreamPass::on_event(const BodyReceiveEvent& /*event*/) noexcept
{
    return Status::success(); // the stream's own octets are not this pass's product; its EOM bounds the burst through the tap
}

// -----------------------------------------------------------------------------
// LaneStreamPass::decode  (one burst's audio through a fresh held stream, then the turbo)
// -----------------------------------------------------------------------------
// 50K view: The offline path in the class: the clock-corrected capture through a fresh
//   BodyReceiveStream of the lane's configuration, in the host's blocks, then one turbo
//   window over every block the stream delivered.
// Detailed view: Clears the last pass; returns the empty result when the pass is not
//   configured or the stream does not initialize. The stream takes this object as its
//   burst tap and its event sink, so every T/2 pair, the burst's begin, its blocks and its
//   end arrive here. The audio goes in block_samples at a time, the last block short, until
//   the audio runs out or the burst ends; a stream error returns the result as it stands,
//   with no decode. Then silent blocks, up to silence_blocks_limit (ten seconds), while the
//   burst is still active, so an open burst reaches its own end; a stream error stops them.
//   A burst still open after that is aborted with no fault, the end the audio device
//   stopping would give it. turbo() then decodes what the stream delivered.
// 5th-grade view: Play the recording to a fresh listener, keep the tape running in silence
//   until the listener hears the message end, then read everything the listener wrote down
//   in one go.
// -----------------------------------------------------------------------------
LaneStreamPassResult LaneStreamPass::decode(std::span<const float> audio)
{
    reset();
    if (!mConfigured)
    {
        return mResult;
    }
    mStream.set_burst_tap(this);
    if (!mStream.initialize(mConfig, workspace()).is_ok())
    {
        return mResult;
    }
    std::array<float, block_samples> block{};
    for (std::size_t offset = 0U; offset < audio.size() && !mEnded; offset += block_samples)
    {
        const auto count = std::min(block_samples, audio.size() - offset);
        std::copy_n(audio.begin() + static_cast<std::ptrdiff_t>(offset), count, block.begin());
        std::fill(block.begin() + static_cast<std::ptrdiff_t>(count), block.end(), 0.0F);
        if (!mStream.process_audio_block(std::span<const float>{block}.first(count), *this).is_ok())
        {
            return mResult;
        }
        mSamplesFed += count;
    }
    block.fill(0.0F);
    for (std::size_t silent = 0U; silent < silence_blocks_limit && mActive; ++silent)
    {
        if (!mStream.process_audio_block(block, *this).is_ok())
        {
            break;
        }
        mSamplesFed += block_samples;
    }
    if (mActive)
    {
        static_cast<void>(mStream.abort_burst(*this, BodyReceiveFault::none)); // the end the audio device stopping would give it
    }
    turbo(mResult);
    return mResult;
}

// -----------------------------------------------------------------------------
// LaneStreamPass::turbo  (one turbo window over every block, from the burst's own seed)
// -----------------------------------------------------------------------------
// 50K view: One window over every block the stream delivered, from the burst's own seed,
//   as the class decodes a lane whole; it also hands out the stream's on-time body symbols
//   for the screen's third stream.
// Detailed view: Nothing is decoded unless the burst ended, completed a block and has a plan,
//   and the tap delivered symbols. The blocks are capped at the configured capacity. The
//   stream starts turbo_burst_preamble_tail_symbols (64) before the first body symbol, the
//   seed's preamble tail as the lanes' streams keep it; nothing is decoded when the tapped
//   symbols do not reach back that far, when align_retained_body_stream rejects the start,
//   or when the aligned stream stops short of the blocks. The on-time sample of every body
//   symbol the blocks span, with the acquisition's carrier and delay spread, goes into the
//   result first: the screen's third stream (the clock-corrected stream, the one that does
//   not walk). The TurboWindowDecoder is sized for the plan and the blocks, and one window
//   runs and emits blocks 0 to blocks from the snapshot's seed, preamble tail, feedforward
//   taps and cursor. exact_eom is an EOM read inside the blocks, within the decoded bits,
//   with no bit errors; window_emit_range cuts the bits at the EOM (as a finalize that
//   trims at it, with no receiver message bound) and the octets are packed LSB first.
//   decoded is set when any octet came out.
// 5th-grade view: Lay the whole message out on the table at once and read it from start to
//   end, using what the opening tune showed about the room's echo.
// -----------------------------------------------------------------------------
void LaneStreamPass::turbo(LaneStreamPassResult& result)
{
    if (!mEnded || mBlocks == 0U || mSnapshot.plan.transmitted_symbols == 0U || !mFirstSymbolSet)
    {
        return;
    }
    const auto blocks = std::min(mBlocks, mBlockCapacity);
    const auto first_body = mSnapshot.first_body_symbol;
    constexpr std::uint64_t reach = turbo_burst_preamble_tail_symbols; // the seed's preamble tail, as the lanes' streams keep it
    const auto start = first_body >= reach ? first_body - reach : 0U;
    if (start < mFirstSymbol)
    {
        return; // the tapped stream does not reach back to the burst's seed
    }
    const auto stream = align_retained_body_stream(mSymbols, mFirstSymbol, start, mSnapshot.timing_alignment);
    if (stream.empty())
    {
        return;
    }
    const auto first_body_relative = static_cast<std::size_t>(first_body - start);
    if (stream.size() / 2U < first_body_relative + blocks * mSnapshot.plan.transmitted_symbols)
    {
        return; // the stream stopped short of the blocks
    }
    // The screen's third stream: the on-time sample of every body symbol the blocks span.
    result.on_time_body.clear();
    for (std::size_t symbol = first_body_relative; symbol < first_body_relative + blocks * mSnapshot.plan.transmitted_symbols; ++symbol)
    {
        result.on_time_body.push_back(stream[2U * symbol + 1U]);
    }
    result.training_frequency_hz = mSnapshot.training_frequency_hz;
    result.delay_spread_symbols = mSnapshot.delay_spread_symbols;
    if (!mDecoder.size(mSnapshot.plan, blocks))
    {
        return;
    }
    WindowSpan window{};
    window.first = 0U;
    window.emit_start = 0U;
    window.emit_end = blocks;
    window.last = blocks;
    TurboWindowRequest request{};
    request.stream = stream;
    request.first_body_symbol = first_body_relative;
    request.window = window;
    request.base = mSnapshot.seed;
    request.preamble_tail = ::modem::common::BitSpan{mSnapshot.tail}.first(mSnapshot.tail_size);
    request.feedforward_taps = mSnapshot.feedforward_taps;
    request.cursor = mSnapshot.cursor;
    auto seed = mSnapshot.seed;
    TurboWindowDecode out{};
    if (!mDecoder.decode(request, seed, out) || out.bits.empty())
    {
        return;
    }
    const auto info = mSnapshot.plan.information_bits;
    result.exact_eom = out.eom_bit < blocks * info && out.eom_bit < out.bits.size() && out.eom_bit_errors == 0U;
    const auto range = window_emit_range(out.bits, info, window, out.eom_bit, out.exact_eom_flush, true, 0U, true);
    LsbOctetPacker packer{};
    result.octets.clear();
    packer.pack(out.bits, range.first_bit, range.last_bit, result.octets);
    result.agreement = out.agreement;
    result.blocks = blocks;
    result.decoded = !result.octets.empty();
}

} // namespace modem::m110a

#endif // M110_BODY_RECEIVER_CIR_ENGINE
