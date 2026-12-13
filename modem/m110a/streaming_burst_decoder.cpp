// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#include "modem/m110a/streaming_burst_decoder.hpp"
#include "modem/m110a/burst_completion.hpp"

#if M110_BODY_RECEIVER_CIR_ENGINE

#include "modem/m110a/capture_decode_options.hpp"
#include "modem/m110a/lane_stream_pass.hpp"
#include "modem/m110a/receive_prefix_fingerprint.hpp"
#include "modem/m110a/serial_burst_capture.hpp"

#include <algorithm>
#include <bit>
#include <chrono>
#include <limits>
#include <utility>

namespace modem::m110a
{

namespace
{

// The tapped history a burst stream reaches back into before its first body symbol: the
// preamble tail the decoder cancels as known.
constexpr std::size_t preamble_reach_symbols = turbo_burst_preamble_tail_symbols;
// The most blocks a lane's stream pass spans (the capture ring's 240 s at the shortest block).
constexpr std::size_t pass_stream_block_capacity = 512U;
constexpr unsigned bits_per_octet = 8U;
// A held output (a short-interleave burst for the selection, a long one for the second pass)
// grows to the capture's longest burst; reserved at construction (hand_off swaps that buffer
// into the first job, and the live held output starts again empty).
constexpr std::size_t held_output_reserve = std::size_t{1} << 17;

} // namespace

StreamingBurstDecoder::~StreamingBurstDecoder() = default;

namespace
{

// -----------------------------------------------------------------------------
// begun_at  (a lane's burst begin, in capture samples)
// -----------------------------------------------------------------------------
// 50K view: Where a lane's burst began: the host's capture position at the begin event less
//   the receiver's lag on reporting it. The pairing (match_second), the completion job's
//   capture window and pass 2's preamble anchor all count from it, so none of them moves with
//   the processor's load.
// Detailed view: The receiver gives its preamble training a per-callback budget; on a loaded
//   processor the training yields and finishes strides later with the same decode, and the
//   host stamps the begin when the receiver reports it. On a recorded live burst the
//   terminal's job window started 240, 480 and 720 samples late across runs, and pass 2
//   decoded different bytes each time. begin_lag_samples (from the end of the stride a
//   training with no budget finishes in to the end of the stride this one finished in) comes
//   off here, in the class: a host-side subtraction would double the lag in
//   preamble_sample_of, which reads the stamp and the symbols tapped at the same moment.
//   A lag past the stamp gives 0.
// 5th-grade view: A busy computer says "a message started" a little late; this backs the
//   clock up by that delay, so the start reads the same every time.
// -----------------------------------------------------------------------------
[[nodiscard]] std::uint64_t begun_at(const BurstSnapshot& snapshot) noexcept
{
    return snapshot.capture_sample >= snapshot.begin_lag_samples ? snapshot.capture_sample - snapshot.begin_lag_samples : 0U;
}

// -----------------------------------------------------------------------------
// preamble_sample_of  (the burst's first preamble sample, counted back from the begin)
// -----------------------------------------------------------------------------
// 50K view: The anchor of pass 2's clock search: the
//   capture sample where the burst's preamble began, from the begin's capture position less
//   the symbols tapped since the preamble began, both without the receiver's lag on reporting
//   the begin. None when no anchor can be placed: the pass then searches without one, and
//   the record's anchored says so. Called once, at the primary's begin of an armed burst.
// Detailed view: tapped is the lane's next symbol less begin_lag_symbols. A begin whose tapped
//   count plus the preamble's symbols falls short of the first body symbol came before the
//   preamble's symbols were tapped: no anchor. Otherwise the count back is (tapped + preamble
//   symbols - first_body_symbol) symbols of body_audio_samples_per_symbol each. Landing at or
//   after the capture's first sample, it is the anchor. The count runs at the nominal rate,
//   so a clock moves it by its share of the preamble (380 samples early over 600L's 4.8 s at
//   +1000 ppm, the largest count-back error measured); one that passes the first sample by
//   at most preamble_count_back_limit_samples (1000, 2.6 times that error and far inside
//   pass 2's +-4000-sample search) anchors at 0. One further back is no clock's error, and
//   the burst is not anchored.
// 5th-grade view: Count the beats back to where the song started. If the count lands a
//   little before the tape's beginning, call it the beginning; if it lands far before, the
//   count is wrong, so give no start at all.
// -----------------------------------------------------------------------------
[[nodiscard]] std::optional<std::uint64_t> preamble_sample_of(const BurstSnapshot& snapshot, std::uint64_t begin_sample, std::uint64_t next_symbol) noexcept
{
    const auto preamble_symbols = body_preamble_symbols(snapshot.mode.interleave);
    const auto tapped = next_symbol >= snapshot.begin_lag_symbols ? next_symbol - snapshot.begin_lag_symbols : 0U;
    if (tapped + preamble_symbols < snapshot.first_body_symbol)
    {
        return std::nullopt;
    }
    const auto back = (tapped + preamble_symbols - snapshot.first_body_symbol) * body_audio_samples_per_symbol;
    if (begin_sample >= back)
    {
        return begin_sample - back;
    }
    if (back - begin_sample <= preamble_count_back_limit_samples)
    {
        return 0U;
    }
    return std::nullopt;
}

} // namespace

// -----------------------------------------------------------------------------
// snapshot_burst  (the host's copy of the receiver's burst context at a begin)
// -----------------------------------------------------------------------------
// 50K view: What a host hands begin() for a lane. The host calls it inside the receiver's
//   begin callback, on the thread that runs that receiver, since the context's preamble tail
//   is a view into the receiver's training workspace that is valid only during that call. The
//   snapshot then travels to the decode thread with the host's capture position at the begin
//   and the host's own whole-block decision (receive_rules.hpp).
// Detailed view: A field copy of what the windows, the pairing, the completion job and the
//   selection's screen read: the mode and block plan, the first body symbol (absolute tap
//   index), the timing alignment, the block limit, the equalizer geometry, the preamble seed,
//   the begin lags (begun_at, preamble_sample_of), the acquisition's carrier and delay spread
//   (the screen). The tail keeps the newest min(context tail, turbo_burst_preamble_tail_symbols)
//   tribits, newest last, and tail_size says how many.
// 5th-grade view: Take a photo of the message's details while they are on the board, because
//   the board is wiped right after.
// -----------------------------------------------------------------------------
BurstSnapshot snapshot_burst(const BodyReceiveBurstContext& burst, std::uint64_t capture_sample, bool whole_block) noexcept
{
    BurstSnapshot snapshot{};
    snapshot.mode = burst.mode;
    snapshot.plan = burst.plan;
    snapshot.first_body_symbol = burst.first_body_symbol;
    snapshot.timing_alignment = burst.timing_alignment;
    snapshot.block_limit = burst.block_limit;
    snapshot.feedforward_taps = burst.feedforward_taps;
    snapshot.cursor = burst.cursor;
    snapshot.seed = burst.seed;
    snapshot.tail_size = std::min(burst.preamble_tail.size(), snapshot.tail.size());
    std::ranges::copy(burst.preamble_tail.last(snapshot.tail_size), snapshot.tail.begin());
    snapshot.capture_sample = capture_sample;
    snapshot.begin_lag_samples = burst.begin_lag_samples;
    snapshot.begin_lag_symbols = burst.begin_lag_symbols;
    snapshot.whole_block = whole_block;
    snapshot.training_frequency_hz = burst.training_frequency_hz;
    snapshot.delay_spread_symbols = burst.delay_spread_symbols;
    return snapshot;
}

// -----------------------------------------------------------------------------
// validate_streaming_burst_options / StreamingBurstDecoder  (checked storage, sized once)
// -----------------------------------------------------------------------------
// 50K view: Builds the object a host drives for its whole receive session: one T/2 history
//   ring per lane, the held output's reserve, the workspace the completion jobs run on (one
//   job at a time), the inline workspace a long burst's decision uses at the hand-off on the
//   decode thread, the lanes' stream pass when the host gives its configuration, and the
//   re-sampled buffer pass 2 reads when the capture bounds it. Sizing them here keeps a burst
//   from allocating them.
// Detailed view: Validation rejects zero, non-power-of-two or unrepresentable history
//   storage before construction. The bit-mask index requires that shape; the constructor
//   enforces the precondition through critical_error. Each ring holds 2 * history_symbols
//   half symbols, and each lane's stream
//   reserves as many. The held output reserves held_output_reserve (128 KiB) for the first
//   held burst (hand_off swaps the buffer into its job). The stream pass is configured for
//   pass_stream_block_capacity (512) blocks. The re-sampled buffer is sized only with the pass
//   on, the capture enabled and a capacity set (the inline comment gives the bound). The
//   routes share the sink, the whole-burst decode options and the capture switch.
// 5th-grade view: Before the first message, set out every bucket the work will need, each big
//   enough for the largest message, so nothing has to be fetched in a hurry later.
// -----------------------------------------------------------------------------
Status validate_streaming_burst_options(const StreamingBurstDecoderOptions& options) noexcept
{
    if (!std::has_single_bit(options.history_symbols) || options.history_symbols > std::numeric_limits<std::size_t>::max() / (2U * sizeof(IQSample)))
    {
        return {::modem::common::StatusCode::invalid_argument, "decoder history requires a representable nonzero power-of-two ring"};
    }
    return Status::success();
}

StreamingBurstDecoder::StreamingBurstDecoder(DecodeSink& sink, const StreamingBurstDecoderOptions& options)
    : mSink(sink), mOptions(options), mRoutes(sink, options.whole_burst, options.capture_enabled)
{
    const auto status = validate_streaming_burst_options(options);
    if (!status.is_ok())
    {
        ::modem::common::critical_error(status);
    }
    for (auto& lane : mLanes)
    {
        lane.history.assign(2U * mOptions.history_symbols, IQSample{});
        lane.stream.reserve(2U * mOptions.history_symbols);
    }
    mHeldOutput.reserve(held_output_reserve);
    mWorkspace = std::make_unique<CompletionWorkspace>();
    mInlineWorkspace = std::make_unique<CompletionWorkspace>();
    if (mOptions.pass_stream)
    {
        mWorkspace->stream_pass = std::make_unique<LaneStreamPass>();
        mWorkspace->stream_pass->configure(*mOptions.pass_stream, pass_stream_block_capacity);
    }
    if (mOptions.second_pass && mOptions.capture_enabled && mOptions.capture_capacity_samples != 0U)
    {
        // The re-sampled capture, sized once. A held burst streams early before its capture
        // reaches the ring's capacity (tick), so the window pass 2 reads, from one lead before
        // the begin to the tail and the EOM margin past the end, is under the capacity plus that
        // margin. With no capacity set there is no such bound, and the buffer grows per burst.
        mWorkspace->resampled.resize(::modem::common::narrow<std::size_t>(mOptions.capture_capacity_samples + selection_margin_samples));
    }
}

// ----------------------------------------------------------------------------- events

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::symbols  (a lane's tapped T/2 symbols into its ring and its stream)
// -----------------------------------------------------------------------------
// 50K view: The symbols event, per lane, on the decode thread in arrival order: every tapped
//   symbol goes into the lane's history ring, and while the lane buffers a burst (active: from
//   seed_stream at its begin until the finalize's start, a route's stop, the second lane's end
//   or the primary's end under a tail) onto the lane's linear burst stream too, which the
//   windows read and the hand-off copies into the completion job.
// Detailed view: half_symbols holds early, on-time pairs from first_index on (a trailing odd
//   sample is ignored). The ring keeps the raw pair at (2 * index) & mask and
//   (2 * index + 1) & mask, and next_symbol follows the newest. The stream appends the pair
//   the burst's timing alignment reads (half_index: one half sample earlier before the seam
//   for an acquisition that won on the early half), read from the ring after this symbol's
//   write, so a shifted early read finds the previous symbol's on-time sample. The stream
//   stops growing at maximum_stream_symbols (12 M symbols, about 1.4 h at 2400 baud); the
//   ring goes on.
// 5th-grade view: Every sound goes onto a short loop that keeps only the latest ones; while a
//   message plays, a copy also goes onto a long tape that keeps the whole message.
// -----------------------------------------------------------------------------
void StreamingBurstDecoder::symbols(LaneId id, std::uint64_t first_index, std::span<const IQSample> half_symbols)
{
    auto& current = lane(id);
    const auto mask = history_mask();
    const auto count = half_symbols.size() / 2U;
    for (std::size_t symbol = 0U; symbol < count; ++symbol)
    {
        const auto index = first_index + symbol;
        const auto early = half_symbols[2U * symbol];
        const auto on_time = half_symbols[2U * symbol + 1U];
        current.history[static_cast<std::size_t>(2U * index) & mask] = early;
        current.history[static_cast<std::size_t>(2U * index + 1U) & mask] = on_time;
        current.next_symbol = index + 1U;
        if (current.active && current.stream.size() / 2U < mOptions.maximum_stream_symbols)
        {
            const auto& alignment = current.snapshot.timing_alignment;
            current.stream.push_back(current.history[::modem::common::narrow<std::size_t>(alignment.half_index(2U * index) & mask)]);
            current.stream.push_back(current.history[::modem::common::narrow<std::size_t>(alignment.half_index(2U * index + 1U) & mask)]);
        }
    }
}

// The block event: the lane's completed blocks become the reported block plus one, never fewer
// than before (a repeated or late report does not lower the count).
void StreamingBurstDecoder::block_complete(LaneId id, std::size_t block) noexcept
{
    auto& current = lane(id);
    current.completed_blocks = std::max(current.completed_blocks, block + 1U);
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::rescale_ring  (the receiver's input gain on the retained symbols)
// -----------------------------------------------------------------------------
// 50K view: The input_gain event: the receiver's input normalization multiplied its own ring
//   from first_symbol_index on, so the class multiplies the T/2 samples it retained of those
//   symbols by the same factor. The receiver reports the gain once per burst when its training
//   begins, before the begin, so the stream seed_stream copies at the begin is in the same
//   scaled domain as the preamble seed.
// Detailed view: Only the symbols still in the ring are scaled: from the later of
//   first_symbol_index and the oldest retained symbol (next_symbol - history_symbols, or 0) up
//   to next_symbol, both halves. The lane's burst stream is not touched; its copies were taken
//   as the symbols came.
// 5th-grade view: When the volume knob was turned for the recent sounds, turn the same knob
//   on the copies kept of them.
// -----------------------------------------------------------------------------
void StreamingBurstDecoder::rescale_ring(Lane& current, std::uint64_t first_symbol_index, float factor) noexcept
{
    const auto mask = history_mask();
    const auto oldest = current.next_symbol > mOptions.history_symbols ? current.next_symbol - mOptions.history_symbols : 0U;
    for (auto symbol = std::max(first_symbol_index, oldest); symbol < current.next_symbol; ++symbol)
    {
        current.history[static_cast<std::size_t>(2U * symbol) & mask] *= factor;
        current.history[static_cast<std::size_t>(2U * symbol + 1U) & mask] *= factor;
    }
}

// The input_gain event, forwarded to the lane's ring (rescale_ring).
void StreamingBurstDecoder::input_gain(LaneId id, std::uint64_t first_index, float factor) noexcept
{
    rescale_ring(lane(id), first_index, factor);
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::seed_stream  (a lane's burst stream copied out of its ring at the begin)
// -----------------------------------------------------------------------------
// 50K view: At a lane's begin, the lane's linear burst stream is rebuilt from its history ring:
//   from the preamble reach (the preamble tail the decoder cancels as known) before the first
//   body symbol to the newest tapped symbol, read through the burst's timing alignment. From
//   here symbols() appends to it, and the lane is active. False, and the lane takes no part in
//   the burst, when the ring no longer holds that start (the host fell behind) or the lane has
//   not yet tapped the first body symbol.
// Detailed view: A host that did not stream the symbols before the body passes them as
//   history (early, on-time pairs of the symbols just before first_body_symbol, oldest
//   first); they go through symbols() at their own indices first, at most first_body_symbol
//   of them. start is first_body_symbol less preamble_reach_symbols (64), or 0. The lane's
//   first_body_symbol becomes stream-relative (first_body - start), and buffer_first_symbol
//   keeps start, the stream's absolute origin (the relock's position count). An early-half
//   alignment whose seam lies past start reads one half sample before start, so the ring must
//   hold one symbol more, and a start at 0 has no half before it. The span check:
//   next_symbol at or past the first body symbol, and next_symbol - start (plus that symbol)
//   within history_symbols.
// 5th-grade view: When a message starts, copy its beginning, and a little before it, off the
//   short loop onto the long tape, if the loop still has it.
// -----------------------------------------------------------------------------
bool StreamingBurstDecoder::seed_stream(Lane& current, std::span<const IQSample> history)
{
    const auto first_body = current.snapshot.first_body_symbol;
    if (!history.empty())
    {
        // A host that did not stream the symbols before the body hands them here: the T/2
        // samples of the symbols just before first_body_symbol, oldest first.
        const auto count = history.size() / 2U;
        const auto first = first_body >= count ? first_body - count : 0U;
        symbols(LaneId{static_cast<std::uint8_t>(&current - mLanes.data())}, first, history.last(2U * (first_body - first)));
        current.next_symbol = std::max(current.next_symbol, first_body);
    }
    const auto start = first_body >= preamble_reach_symbols ? first_body - preamble_reach_symbols : 0U;
    current.first_body_symbol = static_cast<std::size_t>(first_body - start);
    const auto needs_previous_half = current.snapshot.timing_alignment.early_before_seam && start < current.snapshot.timing_alignment.seam_symbol;
    if (current.next_symbol < first_body || current.next_symbol - start + (needs_previous_half ? 1U : 0U) > mOptions.history_symbols || (needs_previous_half && start == 0U))
    {
        return false; // the burst boundary is outside the retained tapped stream
    }
    const auto mask = history_mask();
    current.stream.clear();
    for (auto symbol = start; symbol < current.next_symbol; ++symbol)
    {
        const auto& alignment = current.snapshot.timing_alignment;
        current.stream.push_back(current.history[::modem::common::narrow<std::size_t>(alignment.half_index(2U * symbol) & mask)]);
        current.stream.push_back(current.history[::modem::common::narrow<std::size_t>(alignment.half_index(2U * symbol + 1U) & mask)]);
    }
    current.buffer_first_symbol = static_cast<std::size_t>(start);
    current.active = true;
    return true;
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::begin  (a lane's burst begin: hand off the held burst, arm the new one)
// -----------------------------------------------------------------------------
// 50K view: The begin event, per lane, on the decode thread, with the snapshot the host took
//   in the receiver's begin callback. The second lane's begin seeds its own stream and pairs
//   with the primary's burst when that is armed. The primary's begin starts a new burst: a
//   previous burst still held is handed to a completion job of its own, which runs to its end
//   beside the new burst's windows (nothing of it is dropped); the live state is reset; the
//   route is chosen and the routes are told; a windowed burst's windows are armed, its
//   preamble anchored for pass 2 and the second lane paired. The report carries what the host
//   prints and executes: the route, armed, paired, the previous burst's counters and
//   hand-off, the routes' withheld repair and NO DCD hold.
// Detailed view: The second lane: reset_second, its snapshot and begun_at sample; 75 and
//   4800 bps take no part (their routes are the primary's alone); a stream the ring cannot
//   seed leaves it out; else match_second, which pairs only once the primary is armed, so
//   either lane's begin may complete the pair. The primary: a held burst goes to hand_off, cut
//   short when it has not ended or its windows were armed and not finalized; its two-lane
//   counters are taken before reset_burst. mSecondPass.skip becomes off with the pass off, or
//   route for a burst not on the windows. The preamble anchor goes into the pass's record at
//   the begin, so a burst the pass's gate skips shows it too.
// 5th-grade view: A new message starts: box up the old one for someone else to finish, clear
//   the desk, and get ready to read the new one, with the helper reader joining if it started
//   at the same moment.
// -----------------------------------------------------------------------------
BeginReport StreamingBurstDecoder::begin(LaneId id, BurstId burst, const BurstSnapshot& snapshot, std::span<const IQSample> history)
{
    BeginReport report{};
    auto& current = lane(id);

    if (id == LaneId::second)
    {
        // The second receiver's burst: its own stream, paired with the primary's if that
        // has begun. Only the turbo-streamed modes take part (75 and 4800 bps have their
        // own routes, both the primary's). A held burst's part of this lane is kept for its
        // job first: this begin is the next burst's, and comes before the primary's.
        hold_second_for_hand_off();
        reset_second();
        current.snapshot = snapshot;
        current.begin_sample = begun_at(snapshot);
        if (snapshot.mode.data_rate == DataRate::bps75 || snapshot.mode.data_rate == DataRate::bps4800)
        {
            return report;
        }
        if (!seed_stream(current, history))
        {
            return report;
        }
        match_second(report);
        return report;
    }

    // A new burst while this one is still held: its completion (the held output, the
    // selection, the passes) becomes a job of its own and runs to its end beside this
    // burst's windows; nothing of it is dropped. Cut short when its windows were not done.
    if (held())
    {
        report.completion_queued = true;
        report.completion_cut_short = !mEnded || (mArmed && !mFinalized);
        static_cast<void>(hand_off(report.completion_cut_short));
    }
    report.previous_burst = take_dual_counters();
    const auto previous_burst = mBurst;
    mBurst = burst;
    reset_burst();

    mPlan = snapshot.plan;
    mBeginSample = begun_at(snapshot);
    current.snapshot = snapshot;
    current.begin_sample = mBeginSample;

    // The route, and the routes' own begin: a watch still running for the previous burst
    // is withheld, a whole-block burst holds its NO DCD from here.
    report.route = choose_route(snapshot);
    const auto notice = mRoutes.begin(previous_burst, route_context(), report.route);
    report.repair_withheld = notice.repair_withheld;
    report.withheld_burst = notice.withheld_burst;
    report.hold_from_begin = notice.hold_from_begin;
    if (!mOptions.second_pass)
    {
        mSecondPass.skip = SecondPassSkip::off;
    }
    cap_watches(snapshot);
    if (report.route == BurstRoute::adaptive_payload && mOptions.second_pass && mOptions.capture_enabled)
    {
        hold_adaptive_payload(current, snapshot, history);
        report.hold_adaptive_payload = true;
        return report;
    }
    if (report.route != BurstRoute::windowed)
    {
        if (mOptions.second_pass)
        {
            mSecondPass.skip = SecondPassSkip::route;
        }
        return report;
    }
    report.armed = arm_windows(current, snapshot, history);
    if (report.armed)
    {
        mPreambleSample = preamble_sample_of(snapshot, mBeginSample, current.next_symbol);
        // The pass's record carries the anchor from the begin, so a burst the gate skips shows it too.
        mSecondPass.preamble_sample = mPreambleSample.value_or(0U);
        mSecondPass.anchored = mPreambleSample.has_value();
        match_second(report);
    }
    return report;
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::hold_adaptive_payload  (a 75 bps burst held for pass 2)
// -----------------------------------------------------------------------------
// 50K view: With the second pass on, a 75 bps burst's own octets, which the receiver's
//   adaptive stream decodes, are held to the burst's end instead of reaching the DTE as they
//   are decoded: at the end the burst becomes a completion job like a held windowed burst, and
//   pass 2 decodes its capture again on the corrected clock and can replace them.
//   The host passes them in through take_adaptive_octets.
// Detailed view: The burst takes no windows. Its preamble is anchored as an armed burst's is,
//   from the symbols tapped (a host that handed the history counts it as streamed to the first
//   body symbol), and goes into the pass's record. The hold is the long burst's
//   (mHoldForSecondPass): the hand-off then takes the held octets as the product, and the
//   capture ring's outgrow and a capture gap stream them early, as for a long burst.
// 5th-grade view: For the slowest messages, keep the words in a drawer until the end, so a
//   second, better reading can replace them.
// -----------------------------------------------------------------------------
void StreamingBurstDecoder::hold_adaptive_payload(const Lane& current, const BurstSnapshot& snapshot, std::span<const IQSample> history)
{
    mHoldForSecondPass = true;
    mAdaptiveHeld = true;
    const auto next_symbol = history.empty() ? current.next_symbol : std::max(current.next_symbol, snapshot.first_body_symbol);
    mPreambleSample = preamble_sample_of(snapshot, mBeginSample, next_symbol);
    mSecondPass.preamble_sample = mPreambleSample.value_or(0U);
    mSecondPass.anchored = mPreambleSample.has_value();
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::take_adaptive_octets  (the receiver's 75 bps octets, into the hold)
// -----------------------------------------------------------------------------
// 50K view: The host's hand of a held 75 bps burst's octets: every one of them comes
//   through here, so the class is the burst's one path to the DTE and keeps their order. While
//   the hold stands they join the held output, which the hand-off makes the job's product.
// Detailed view: False for any other burst's octets (the host forwards those as before). Once a
//   capture gap or the ring's outgrow has streamed the held output (stream_held_output), the
//   octets go straight on through the sink, after what was streamed, as the receiver forwarded
//   them before; after a relock that armed the 75 bps repair they are dropped, as the receiver
//   dropped them (the repair delivers the burst's rest). Octets after the burst's end (the
//   receiver ends a burst at its EOM, then flushes the octets before it) join the job's product
//   while the job has not taken its audio (BurstCompletion::extend_product), else go on through
//   the sink.
// 5th-grade view: Put the words in the drawer while the drawer is open; if it had to be emptied
//   early, pass the rest straight on.
// -----------------------------------------------------------------------------
bool StreamingBurstDecoder::take_adaptive_octets(BurstId burst, std::span<const std::uint8_t> octets)
{
    if (burst != mBurst || !mAdaptiveHeld)
    {
        return false;
    }
    if (held())
    {
        mHeldOutput.insert(mHeldOutput.end(), octets.begin(), octets.end());
        return true;
    }
    if (mAdaptiveDropAfterGap)
    {
        return true;
    }
    if (mEnded)
    {
        // The receiver flushes the octets before the EOM after the end it reported: they belong
        // to the burst's job, which has not read its product yet.
        for (auto& job : mJobs)
        {
            if (job->burst() == burst && job->extend_product(octets))
            {
                return true;
            }
        }
    }
    static_cast<void>(emit(octets));
    return true;
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::cap_watches  (a new burst bounds the older 75 bps watches)
// -----------------------------------------------------------------------------
// 50K view: At a primary's begin: every job still watching for its 75 bps burst's end, or
//   waiting for the audio its watch set, ends its window before this burst's preamble, so pass
//   2 never decodes the next burst.
// Detailed view: The bound is one lead (the whole preamble plus 0.35 s) before this begin, which
//   lies before its preamble whatever the begin's lag. Each job capped takes a fresh sequence.
// 5th-grade view: A new message started, so the older ones end before it.
// -----------------------------------------------------------------------------
void StreamingBurstDecoder::cap_watches(const BurstSnapshot& snapshot)
{
    const auto lead = SerialBurstAudioCapture::lead_samples(snapshot.mode.interleave);
    const auto begin = begun_at(snapshot);
    const auto bound = begin >= lead ? begin - lead : 0U;
    for (auto& job : mJobs)
    {
        if (job->watch_open())
        {
            job->cap_watch(bound, mRoutes.next_sequence());
        }
    }
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::choose_route  (which route a burst takes)
// -----------------------------------------------------------------------------
// 50K view: At the primary's begin: a 75 bps burst takes the receiver's adaptive stream,
//   which owns the 75 bps payload; a burst the host flagged whole-block (the uncoded 4800 bps
//   mode with the capture on, by receive_rules.hpp on its audio thread) is decoded whole from
//   the capture at its end (capture_routes.hpp); every other burst takes the windows.
// Detailed view: The data rate is read first, so a 75 bps burst never takes the whole-block
//   route; snapshot.whole_block is the host's flag, carried in, not recomputed here.
// 5th-grade view: The slowest messages are read by the radio itself, the fastest kind all at
//   once at the end, and everything else a piece at a time.
// -----------------------------------------------------------------------------
BurstRoute StreamingBurstDecoder::choose_route(const BurstSnapshot& snapshot) const noexcept
{
    if (snapshot.mode.data_rate == DataRate::bps75)
    {
        return BurstRoute::adaptive_payload;
    }
    if (snapshot.whole_block)
    {
        return BurstRoute::whole_block;
    }
    return BurstRoute::windowed;
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::arm_windows  (a windowed burst's hold, stream and workspace)
// -----------------------------------------------------------------------------
// 50K view: At the primary's begin of a windowed burst: whether its output is held to its end
//   (a held burst ends in a completion job; an unheld one streams to the sink window by
//   window), and whether its windows can run. False when they cannot (the ring no longer holds
//   the burst's start, no preamble seed, the workspace cannot be sized); the windowed product
//   is then the receiver's alone.
// Detailed view: The holds require the capture. A short-interleave burst is held for the
//   selection, a long-interleave one with the second pass on (the inline comments give the
//   reasons). The holds are set before the checks, so a held burst whose windows cannot run
//   still goes to a completion job at its end, with an empty held output. The lane's decoder
//   is sized once for one window of window_total_blocks blocks; each window configures it with
//   its own seed. A missing seed means the receiver ran with seed_channel_estimate off.
// 5th-grade view: Decide whether to keep the pages in a drawer until the end or hand them out
//   as they are read, then check there is a copy of the start, a first guess of the channel,
//   and room on the desk.
// -----------------------------------------------------------------------------
bool StreamingBurstDecoder::arm_windows(Lane& current, const BurstSnapshot& snapshot, std::span<const IQSample> history)
{
    // A short interleaver's windows misread bursts one decode of the whole burst reads
    //: hold this burst's output for the choice at its end, while the capture keeps
    // the burst.
    mHoldForSelection = mOptions.capture_enabled && snapshot.mode.interleave == ::modem::common::BodyInterleave::short_block;
    // A long interleaver's output is held to the burst's end too when the second pass may
    // run: weakness is a burst-level figure.
    mHoldForSecondPass = mOptions.capture_enabled && mOptions.second_pass && snapshot.mode.interleave == ::modem::common::BodyInterleave::long_block;
    mHeldFigure = WindowedFigure{};

    if (!seed_stream(current, history))
    {
        return false;
    }
    if (!snapshot.seed.seeded)
    {
        return false; // no preamble channel seed (seed_channel_estimate off)
    }
    if (!current.decoder.size(mPlan, window_total_blocks))
    {
        return false;
    }
    mArmed = true; // the workspace is sized for one window; each window configures with its own seed
    return true;
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::match_second  (pair the second receiver's burst with the primary's)
// -----------------------------------------------------------------------------
// 50K view: Called from both lanes' begins. The second lane takes part in the primary's burst
//   (its decodes join the window plans and the arbitration, and it keeps its own product)
//   only when both receivers saw the same burst: an armed primary with no window emitted and
//   no finalize done, the second lane buffering a seeded burst of the same data rate and
//   interleave, both begun within half a second of capture (the same preamble on the same
//   audio), and the second lane's workspace sized.
// Detailed view: usable is cleared first, so a failed match leaves the lane out. The
//   distance is between the two lanes' begun_at samples, against pair_match_samples (half a
//   second). A pair clears the second lane's carry (its window 0 decodes from its own
//   preamble seed), sets usable and arbitrates, returns the incumbent to the primary, and
//   reports the distance.
// 5th-grade view: The helper reader joins only if it started reading the same message at
//   about the same moment, and before the main reader has read anything out loud.
// -----------------------------------------------------------------------------
void StreamingBurstDecoder::match_second(BeginReport& report)
{
    auto& second = lane(LaneId::second);
    second.usable = false;
    if (!mArmed || mFinalized || mNextEmitBlock != 0U || !second.active || !second.snapshot.seed.seeded || second.snapshot.mode.data_rate != mPlan.mode.data_rate ||
        second.snapshot.mode.interleave != mPlan.mode.interleave)
    {
        return;
    }
    const auto distance = second.begin_sample > mBeginSample ? second.begin_sample - mBeginSample : mBeginSample - second.begin_sample;
    if (distance > pair_match_samples)
    {
        return;
    }
    if (!second.decoder.size(mPlan, window_total_blocks))
    {
        return;
    }
    second.carry = BodyAdaptiveReceiver::CirChannelSeed{};
    second.usable = true;
    second.arbitrates = true;
    second.paired_burst = mBurst;
    mIncumbent = ReceiveLane::primary;
    report.paired = true;
    report.pair_distance_samples = distance;
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::end  (a lane's burst end: its blocks, the tail, the hand-off, the routes)
// -----------------------------------------------------------------------------
// 50K view: The end event, per lane, on the decode thread. The second lane's end fixes the
//   blocks its tail windows, its whole decode in the job and the no-EOM bound may read, and
//   its own end sample (the burst's last end when it rode a tail). The primary's end records
//   the burst's end, fixes the blocks the windows run to, starts the host's wait for the
//   second lane, sets the tail on the second lane when the primary lost lock while that lane
//   is still in the burst, hands a held burst whose windows are done to its completion job,
//   and arms the routes that run from the end. The finalize itself starts in plan_window.
// Detailed view: The second lane ends at the blocks it held lock through unless its EOM ended
//   it, without the primary's extra block (the inline comment gives the measurement). The
//   primary keeps the block its lost lock began in (inline). mTailCapSample, the primary's
//   end plus second_tail_limit_samples, bounds the tail (tick). Under a tail the primary's
//   stream stops at its lock, so the tail's windows are the second lane's alone. The routes
//   are armed before the settle, which waits for them too.
// 5th-grade view: When a reader stops, note its last good page. If the main reader lost its
//   place but the helper is still reading, let the helper finish the story.
// -----------------------------------------------------------------------------
EndReport StreamingBurstDecoder::end(LaneId id, const BurstEnd& end) noexcept
{
    EndReport report{};
    auto& current = lane(id);
    if (id == LaneId::second)
    {
        current.ended = true;
        // The blocks the lane held lock through: past them its stream is the line, so the
        // tail's windows, the whole decode over the lane and the no-EOM bound end there. Not
        // the block it lost lock in as well (the primary's rule already keeps the burst's
        // own): on a 600S test burst the primary held 11 blocks, lane B all 12 the
        // transmitter sent, and one block more gave a tail window over noise (585 of 512
        // octets; its blocks completed gave 765). Its EOM ends it where it is.
        current.end_blocks = !end.eom_found && end.locked_blocks < end.blocks_completed ? end.locked_blocks : end.blocks_completed;
        current.end_sample = end.capture_sample;
        current.stream_payload_eom = end.eom_found;
        current.active = false;
        return report;
    }
    mEnded = true;
    mEnd = end;
    // The block the lost lock began in is kept: the interleaver spreads its bits over the
    // whole block, and a burst that fades out loses lock in its own last block. Every block
    // after it is the line.
    mEndLockedBlocks = end.locked_blocks < end.blocks_completed ? end.locked_blocks + 1U : end.blocks_completed;
    mSecondWaitExpired = false; // the host's wait for the second lane's last blocks starts now
    // A loss of lock with the second lane still in the burst: the transmission is still on
    // the air, and the held lane goes on decoding it. The finalize waits for its end, and the
    // windows reach its blocks.
    const auto& second = lane(LaneId::second);
    mTailOnSecond = end.reason == BodyReceiveFault::loss_of_lock && second.usable && second.active && !second.ended;
    mTailCapSample = end.capture_sample + mOptions.second_tail_limit_samples;
    if (mTailOnSecond)
    {
        current.active = false; // the primary's stream ends with its lock: the tail's windows are the second lane's alone
    }
    if (mAdaptiveHeld && held())
    {
        // A held 75 bps burst's product is the receiver's own octets: its EOM is the figure
        // rule C reads (no decode at 75 bps reports an agreement).
        mHeldFigure.set_exact_eom(end.eom_found);
        mHeldMessageEnded = end.eom_found;
    }
    decide_long_hold(); // a held burst whose windows are done becomes a completion job
    // The routes that run from the end: the whole-block decode, the gap repair, the
    // no-relock watch; armed before the settle, which now waits for them too.
    const auto notice = mRoutes.end(route_context());
    report.lift_hold_now = notice.lift_hold_now;
    settle_if_done();
    return report;
}

// ----------------------------------------------------------------------------- windows

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::second_window_ready  (the second lane holds a window's blocks)
// -----------------------------------------------------------------------------
// 50K view: Whether the second lane can decode the window that ends at win_last. Read while
//   the burst runs (second_lane_keeps_up, before the window is planned) and for every plan
//   (make_plan gives the second lane a job only when this holds). A lane that is not usable
//   never holds one.
// Detailed view: While its burst runs the lane must hold one block of look-ahead past win_last,
//   as the primary does; once the finalize runs or the lane has ended, none. Its blocks are
//   its end blocks once ended, else its completed blocks, and its stream must hold their
//   symbols from its first body symbol. From the finalize's start the view taken then
//   (mFinalizeSecondBlocks, mFinalizeSecondEnded, mFinalizeSecondStreamSymbols) stands, as one
//   finalize call read it before the schedule ran one window a call.
// 5th-grade view: Before asking the helper about a chapter, check it has read to the end of
//   the chapter, and one page more while the story is still going.
// -----------------------------------------------------------------------------
bool StreamingBurstDecoder::second_window_ready(std::size_t win_last, bool finalizing) const noexcept
{
    const auto& second = lane(LaneId::second);
    if (!second.usable)
    {
        return false;
    }
    const auto blocks = mFinalizeStarted ? mFinalizeSecondBlocks : (second.ended ? second.end_blocks : second.completed_blocks);
    const bool ended = mFinalizeStarted ? mFinalizeSecondEnded : second.ended;
    const auto stream_symbols = mFinalizeStarted ? mFinalizeSecondStreamSymbols : second.stream.size() / 2U;
    const auto needed = (finalizing || ended) ? win_last : win_last + 1U;
    return blocks >= needed && stream_symbols >= second.first_body_symbol + needed * mPlan.transmitted_symbols;
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::make_job  (one lane's decode request for a planned window)
// -----------------------------------------------------------------------------
// 50K view: The job a host runs with run_job for one lane: a view of the lane's burst stream,
//   the window, the lane's preamble seed and tail and its equalizer geometry. The request views
//   the lane's stream, so the host runs the plan's jobs and commits it before the next event
//   can grow that stream.
// Detailed view: During the finalize the second lane's stream is bounded to the symbols the
//   finalize's start saw (mFinalizeSecondStreamSymbols). job.seed, for the host's log, is the
//   preamble seed for window 0 (emit_start 0) and the lane's carry after it (the previous
//   window's channel anchor, which run_job leaves in the carry); the decoder reads the
//   request's base and the lane's carry itself.
// 5th-grade view: Write one reader's card: which pages to read, and its first guess of how the
//   radio sounds.
// -----------------------------------------------------------------------------
void StreamingBurstDecoder::make_job(LaneId id, const WindowSpan& window, bool finalizing, WindowPlan::Job& job) const noexcept
{
    const auto& current = lane(id);
    const auto stream_symbols = (finalizing && id == LaneId::second) ? std::min(mFinalizeSecondStreamSymbols, current.stream.size() / 2U) : current.stream.size() / 2U;
    job.lane = id;
    job.request.stream = IQSampleSpan{current.stream}.first(2U * stream_symbols);
    job.request.first_body_symbol = current.first_body_symbol;
    job.request.window = window;
    job.request.base = current.snapshot.seed;
    job.request.preamble_tail = BitSpan{current.snapshot.tail.data(), current.snapshot.tail_size};
    job.request.feedforward_taps = current.snapshot.feedforward_taps;
    job.request.cursor = current.snapshot.cursor;
    job.seed = window.emit_start == 0U ? current.snapshot.seed : current.carry;
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::finish_finalize  (the finalize has no window left: the windows are done)
// -----------------------------------------------------------------------------
// 50K view: Called from finalize_window when no window remains (the limit reached, a tail past
//   a window that read the EOM, or a stream that does not reach the next window). The burst's
//   windows are done: the plan's result carries finalize_done and the burst's two-lane
//   counters, a held burst goes to its completion job, and the burst settles when nothing else
//   is owed.
// Detailed view: mFinalized set and mArmed cleared stop plan_window for good. finalize_done is
//   the plan-side twin of the commit's windows_done, which finish_window sets when a finalize
//   window itself ends the windows.
// 5th-grade view: No pages left to read: close the book and hand it over.
// -----------------------------------------------------------------------------
void StreamingBurstDecoder::finish_finalize(PlanResult& result) noexcept
{
    mFinalized = true;
    mArmed = false;
    result.finalize_done = true;
    result.dual = take_dual_counters();
    decide_long_hold();
    settle_if_done();
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::plan_window  (phase one: the next window due, one job per lane)
// -----------------------------------------------------------------------------
// 50K view: The host's call on the decode thread, after the events, until it returns no plan:
//   the next window to decode, with one job per lane that takes part. While the burst runs that
//   is the next window whose blocks and one look-ahead block are complete; once the primary has
//   ended, the finalize's next window. The host runs the plan's jobs (run_job, the lanes in
//   parallel) and then commit_window. No plan while the windows are not armed or already
//   finalized, while a capture gap awaits its relock, or after a validated relock (the repair
//   delivers the rest of the burst; the emitted prefix stands).
// Detailed view: A result without a plan can still report the finalize's start or end and a
//   second lane dropped for falling behind. mEnded selects the finalize (finalize_window) over
//   the running schedule (running_window), and the plan is marked finalizing on the same flag.
// 5th-grade view: Ask whether a whole chapter is ready to read; if so, give each reader a card
//   for it.
// -----------------------------------------------------------------------------
PlanResult StreamingBurstDecoder::plan_window()
{
    PlanResult result{};
    if (!mArmed || mFinalized || mCaptureGapPending || mRoutes.validation_requested())
    {
        return result; // a validated relock: the repair delivers the rest, the emitted prefix stands
    }
    const auto window = mEnded ? finalize_window(result) : running_window(result);
    if (window)
    {
        result.plan = make_plan(*window, mEnded);
    }
    return result;
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::running_window  (the window due while the burst runs)
// -----------------------------------------------------------------------------
// 50K view: While the primary's burst runs: the next window once its blocks and one real
//   look-ahead block are complete in the primary, and the second lane has it or has fallen
//   far enough behind to leave the burst. Window 0 is due at ten complete blocks.
// Detailed view: next_window(mNextEmitBlock) runs blocks [first, last): one front guard block
//   (none for window 0, which starts at the real preamble), window_emit_blocks (8) emitted, one
//   back guard. The primary must hold last + 1 complete blocks and their symbols: the engine's
//   lag reach reads past the last block, and out-of-buffer reads return zeros that corrupt the
//   free-end block and, through the SISO backward pass, the emitted blocks. The first test is
//   that block count, made before the window is built.
// 5th-grade view: Read a chapter only once the first page of the next one is in too, so the
//   reader never runs off the end of the pages.
// -----------------------------------------------------------------------------
std::optional<WindowSpan> StreamingBurstDecoder::running_window(PlanResult& result) noexcept
{
    const auto& primary = lane(LaneId::primary);
    if (primary.completed_blocks < mNextEmitBlock + window_emit_blocks + window_back_guard + 1U)
    {
        return std::nullopt;
    }
    const auto window = next_window(mNextEmitBlock);
    if (primary.completed_blocks < window.last + 1U || primary.stream.size() / 2U < primary.first_body_symbol + (window.last + 1U) * mPlan.transmitted_symbols)
    {
        return std::nullopt; // that block's symbols too
    }
    if (!second_lane_keeps_up(window, result))
    {
        return std::nullopt;
    }
    return window;
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::second_lane_keeps_up  (the second lane's part in a running window)
// -----------------------------------------------------------------------------
// 50K view: While the burst runs: true when the window may go ahead (the second lane has it,
//   is not in the burst, or has just left it), false while the window waits for the lane. The
//   second receiver processes each audio block just before the primary, so its window is
//   normally here already; the wait covers a moment's lag, not longer.
// Detailed view: The window waits while the lane has not ended and its completed blocks plus
//   second_lag_blocks (2) reach the primary's. Further behind, or ended without the window,
//   the lane leaves the burst for good: usable is cleared (no more jobs, and its product stops
//   at the windows it had), and the result says second_dropped_behind.
// 5th-grade view: Wait a moment for the helper to catch up; if it is two pages behind, go on
//   without it.
// -----------------------------------------------------------------------------
bool StreamingBurstDecoder::second_lane_keeps_up(const WindowSpan& window, PlanResult& result) noexcept
{
    auto& second = lane(LaneId::second);
    if (!second.usable || second_window_ready(window.last, false))
    {
        return true;
    }
    if (!second.ended && second.completed_blocks + second_lag_blocks >= lane(LaneId::primary).completed_blocks)
    {
        return false;
    }
    second.usable = false;
    result.second_dropped_behind = true;
    return true;
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::begin_finalize  (the finalize's start: the blocks the windows run over)
// -----------------------------------------------------------------------------
// 50K view: The finalize's first step, from finalize_window once the primary has ended. It
//   waits until the second receiver's last blocks are in (the lane's end, or the host's wait for
//   it expired; under a tail, the lane's end or the tail's cap in tick), then fixes what the
//   remaining windows read: the primary's stream stops growing (as the worker's did when its
//   finalize began), the primary's locked blocks are the limit, the tail's blocks on the second
//   lane follow them, and the second lane's view is taken once, so the windows read what one
//   finalize call would have read. False while it waits.
// Detailed view: Under a tail the host's wait does not end the wait; only the lane's end or its
//   cap does. mFinalizeAvailable is the smaller of the blocks completed and mEndLockedBlocks
//. A tail that reaches past them sets mFinalizeTailEnd to the second lane's end blocks
//   and marks the primary's product incomplete: its windows stop at its lock, so it covers part
//   of the burst and is no candidate (a short clean product reads better on the screen than a
//   whole one). The tail gets windows of its own after the locked blocks, never one straddling
//   the lock (inline). The result says finalize_started.
// 5th-grade view: Before reading the last pages, wait for the helper to finish its copy, then
//   count the pages once and read only those.
// -----------------------------------------------------------------------------
bool StreamingBurstDecoder::begin_finalize(PlanResult& result) noexcept
{
    auto& primary = lane(LaneId::primary);
    const auto& second = lane(LaneId::second);
    const bool tail = mTailOnSecond && !second.ended; // the host's wait does not cut the tail: its cap does (tick)
    if (tail || (second.usable && !second.ended && !mSecondWaitExpired))
    {
        return false; // the second receiver's last blocks are still on their way
    }
    mFinalizeStarted = true;
    result.finalize_started = true;
    primary.active = false;
    mFinalizeAvailable = std::min(mEnd.blocks_completed, mEndLockedBlocks);
    // The tail: the second lane's blocks past the primary's locked ones get windows of
    // their own after the primary's, never one window straddling the lock: a window over
    // the locked blocks and the blocks past them decodes worse than one over the locked
    // blocks alone (on a 300S test burst, main's window [8,11) against the lanes' [8,15)),
    // and the primary's windows must be the single lane's bit for bit.
    mFinalizeTailEnd = mFinalizeAvailable;
    if (mTailOnSecond && second.end_blocks > mFinalizeAvailable)
    {
        mFinalizeTailEnd = second.end_blocks;
        mFinalizeOnSecond = true;
        // The primary's windows stop at its lock: its product covers part of the burst and
        // is no candidate (a short clean product reads better on the screen than a whole one).
        primary.product.complete = false;
    }
    mFinalizeSecondBlocks = second.ended ? second.end_blocks : second.completed_blocks;
    mFinalizeSecondEnded = second.ended;
    mFinalizeSecondStreamSymbols = second.stream.size() / 2U;
    return true;
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::finalize_window  (the finalize's next window)
// -----------------------------------------------------------------------------
// 50K view: Once the primary has ended: after begin_finalize, the next window over the blocks
//   the receiver held lock through, then the tail's windows over the second lane's blocks past
//   them. None when those are emitted, when the tail would run past a window that read the EOM
//   (a tail past the EOM is noise), or when no lane's stream reaches the window: the finalize is
//   then done (finish_finalize).
// Detailed view: A finalize window has no look-ahead block. It starts one front guard block
//   before emit_start (block 0 for window 0), emits up to window_emit_blocks blocks within the
//   current limit, and takes the back guard only within the limit, so the last locked window
//   ends at the lock. The limit is mFinalizeAvailable for the locked blocks and
//   mFinalizeTailEnd for the tail. The primary's stream must reach the window's last block, or,
//   with the finalize on the second lane, the second lane's view at the finalize's start. A
//   window whose last is not past its first is empty.
// 5th-grade view: At the end, read the last chapters only as far as the good pages go, then the
//   helper's extra pages, and stop at the words "the end".
// -----------------------------------------------------------------------------
std::optional<WindowSpan> StreamingBurstDecoder::finalize_window(PlanResult& result) noexcept
{
    const auto& primary = lane(LaneId::primary);
    const auto& second = lane(LaneId::second);
    if (!mFinalizeStarted && !begin_finalize(result))
    {
        return std::nullopt;
    }
    const auto emit_start = mNextEmitBlock;
    // The primary's locked blocks first; then the tail's, unless the message already ended.
    const bool tail = emit_start >= mFinalizeAvailable;
    const auto limit = tail ? mFinalizeTailEnd : mFinalizeAvailable;
    if (emit_start >= limit || (tail && mFinalizeEomSeen)) // a tail past the EOM is noise
    {
        finish_finalize(result);
        return std::nullopt;
    }
    WindowSpan window{};
    window.first = emit_start == 0U ? 0U : emit_start - window_front_guard;
    window.emit_start = emit_start;
    window.emit_end = std::min(emit_start + window_emit_blocks, limit);
    window.last = std::min(window.emit_end + window_back_guard, limit);
    const bool primary_reaches = primary.stream.size() / 2U >= primary.first_body_symbol + window.last * mPlan.transmitted_symbols;
    const bool second_reaches = mFinalizeOnSecond && mFinalizeSecondStreamSymbols >= second.first_body_symbol + window.last * mPlan.transmitted_symbols;
    if (window.last <= window.first || (!primary_reaches && !second_reaches))
    {
        finish_finalize(result);
        return std::nullopt;
    }
    return window;
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::lane_reaches  (a lane's stream holds a window's symbols)
// -----------------------------------------------------------------------------
// 50K view: Read by run_job before a decode: a job whose window runs past its lane's stream
//   (the primary's tail windows after its loss of lock) fails at once, with no decode run, and
//   the commit then marks that lane's product incomplete (while the burst is held).
// Detailed view: The stream must hold the symbols through the window's last block from the
//   lane's stream-relative first body symbol. From the finalize's start the second lane is
//   bounded to the symbols the finalize's start saw, as make_job bounds its request.
// 5th-grade view: Do not ask a reader about pages it does not have.
// -----------------------------------------------------------------------------
bool StreamingBurstDecoder::lane_reaches(LaneId id, const WindowSpan& window) const noexcept
{
    const auto& current = lane(id);
    const auto stream_symbols = (mFinalizeStarted && id == LaneId::second) ? std::min(mFinalizeSecondStreamSymbols, current.stream.size() / 2U) : current.stream.size() / 2U;
    return stream_symbols >= current.first_body_symbol + window.last * mPlan.transmitted_symbols;
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::make_plan  (the plan: one job per lane that takes part)
// -----------------------------------------------------------------------------
// 50K view: The plan plan_window returns: the window, whether it is a finalize window, whether
//   it trims at the EOM (a finalize window when the receiver found one), the primary's job
//   always, and the second lane's when it is usable and holds the window.
// Detailed view: jobs[0] is the primary's and jobs[1] the second lane's; job_count says how many
//   the host runs. trim_at_eom and finalizing reach window_emit_range at the commit.
// 5th-grade view: Write the chapter on a card for each reader who has it.
// -----------------------------------------------------------------------------
WindowPlan StreamingBurstDecoder::make_plan(const WindowSpan& window, bool finalizing) const noexcept
{
    const auto& second = lane(LaneId::second);
    WindowPlan plan{};
    plan.window = window;
    plan.trim_at_eom = finalizing && mEnd.eom_found;
    plan.finalizing = finalizing;
    make_job(LaneId::primary, window, finalizing, plan.jobs[0]);
    plan.job_count = 1U;
    if (second.usable && second_window_ready(window.last, finalizing))
    {
        make_job(LaneId::second, window, finalizing, plan.jobs[1]);
        plan.job_count = 2U;
    }
    return plan;
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::run_job  (one lane's decode of a planned window, on any thread)
// -----------------------------------------------------------------------------
// 50K view: The one call that may run off the decode thread: between a plan_window that
//   returned a plan and its commit_window, the host runs each job of the plan once, the lanes'
//   jobs in parallel on its own threads. A job touches only its lane's decoder and carry and
//   reads its lane's stream. The decode goes into out, which the host hands to commit_window in
//   the plan's job order.
// Detailed view: A window past the lane's stream (lane_reaches) is a failed decode with no
//   decode run: the tail's windows past the primary's stream after its loss of lock. Otherwise
//   TurboWindowDecoder::decode runs the window from the preamble seed (window 0) or the lane's
//   carry, and leaves the channel anchor the next window starts from in the carry. out.ok
//   always equals the result, so a failed decode never leaves the previous window's flag for
//   the commit to read.
// 5th-grade view: Each reader reads its own card, at the same time as the other.
// -----------------------------------------------------------------------------
bool StreamingBurstDecoder::run_job(const WindowPlan::Job& job, TurboWindowDecode& out) noexcept
{
    auto& current = lane(job.lane);
    if (!lane_reaches(job.lane, job.request.window))
    {
        // The tail's windows past this lane's stream (the primary after its loss of lock):
        // no decode, and the lane's product is incomplete.
        out.ok = false;
        return false;
    }
    const bool ok = current.decoder.decode(job.request, current.carry, out);
    out.ok = ok; // the commit reads the decode's flag: a failed decode never leaves a stale one
    return ok;
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::commit_window  (phase two: arbitrate, keep the lanes' products, emit)
// -----------------------------------------------------------------------------
// 50K view: The host's call on the decode thread once every job of the plan has run: the
//   lanes' decodes go into the report; a failed primary stops the burst's windows (unless the
//   tail runs on the second lane); the arbiter chooses which lane's decode is delivered; a held
//   burst adds each lane's decode to that lane's own product; the chosen decode's payload is cut
//   at the message's end and emitted (to the sink, or into the held output); and the window's
//   bookkeeping ends the windows at the message's end or the finalize's last window.
// Detailed view: lane_results[i] is jobs[i]'s decode. Under a tail (mTailOnSecond) a failed
//   primary with a good second lane goes on, and the window is the second lane's. The lanes'
//   products are kept only while the burst is held: they feed the completion job's selection.
// 5th-grade view: When both readers finish a chapter, pick the better reading, write it down,
//   and check whether the story has ended.
// -----------------------------------------------------------------------------
WindowReport StreamingBurstDecoder::commit_window(const WindowPlan& plan, std::span<const TurboWindowDecode> lane_results)
{
    WindowReport report{};
    const auto decodes = collect_lane_decodes(plan, lane_results, report);
    const bool primary_ok = decodes.primary != nullptr && decodes.primary->ok;
    const bool second_ok = decodes.second != nullptr && decodes.second->ok;
    if (!primary_ok && !(mTailOnSecond && second_ok))
    {
        stop_on_primary_failure(plan, report);
        return report;
    }
    const auto& chosen = arbitrate(decodes, report);
    if (held())
    {
        accumulate_lane_products(plan, decodes);
    }
    emit_window_range(plan, chosen, report);
    finish_window(plan, report);
    return report;
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::accumulate_lane_products  (each lane's decode into its own product)
// -----------------------------------------------------------------------------
// 50K view: While a burst is held, each lane keeps its own windowed product beside the
//   arbitrated (mixed) output: its decode of each window, over the range its own EOM reading
//   gives it (window_emit_range), packed as the mixed output is. The completion job's selection
//   judges the products (lane_selection.hpp). A lane with no decode of a window has an
//   incomplete product, which is no candidate.
// Detailed view: The primary always accumulates (a null decode makes it incomplete). The
//   second lane accumulates while usable, or when it had a decode of this window, or when it
//   left the burst after its first window (fell behind, or a capture gap took it out): its
//   product then stops where it left and is incomplete, unless its own EOM already ended the
//   message ( item 1). A lane that never paired keeps an empty product (windows 0), which
//   the job reads as never paired.
// 5th-grade view: Besides the best-of-both copy, each reader keeps a copy of only its own
//   reading, so the two can be compared at the end.
// -----------------------------------------------------------------------------
void StreamingBurstDecoder::accumulate_lane_products(const WindowPlan& plan, const LaneDecodes& decodes)
{
    accumulate_lane_product(LaneId::primary, plan, decodes.primary);
    const auto& second = lane(LaneId::second);
    const bool left_mid_burst = !second.usable && second.product.windows != 0U && !second.product.message_ended;
    if (second.usable || decodes.second != nullptr || left_mid_burst)
    {
        accumulate_lane_product(LaneId::second, plan, decodes.second);
    }
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::accumulate_lane_product  (one lane's decode of a window into its product)
// -----------------------------------------------------------------------------
// 50K view: One lane's part of accumulate_lane_products: counts the window, marks the product
//   incomplete when the lane had no decode, and otherwise adds the decode's figures and the
//   octets of its payload range, as emit_window_range does for the mixed output.
// Detailed view: The figure takes the quality over the emitted blocks (weighted by their
//   count) and the agreement over them; the window whose EOM bit lies in the emitted span sets
//   the exact-EOM flag, exact when it read with no bit error. The range is window_emit_range on
//   this lane's own bits and EOM, with the receiver's message end and the finalize's trim as
//   for the mixed output; the product's packer carries a partial octet across windows, and
//   message_ended latches.
// 5th-grade view: Add this chapter to the reader's own copy, with a note of how sure it was.
// -----------------------------------------------------------------------------
void StreamingBurstDecoder::accumulate_lane_product(LaneId id, const WindowPlan& plan, const TurboWindowDecode* decode)
{
    auto& product = lane(id).product;
    ++product.windows;
    if (decode == nullptr || !decode->ok)
    {
        product.complete = false;
        return;
    }
    const auto info = mPlan.information_bits;
    if (decode->quality.valid())
    {
        product.figure.add(static_cast<double>(decode->quality.fraction()), plan.window.emit_end - plan.window.emit_start);
    }
    product.figure.add_agreement(decode->agreement.agreeing, decode->agreement.counted);
    const auto emitted_first_bit = (plan.window.emit_start - plan.window.first) * info;
    const auto emitted_last_bit = (plan.window.emit_end - plan.window.first) * info;
    if (decode->eom_bit >= emitted_first_bit && decode->eom_bit < emitted_last_bit && decode->eom_bit < decode->bits.size())
    {
        product.figure.set_exact_eom(decode->eom_bit_errors == 0U);
    }
    const auto range = window_emit_range(decode->bits, info, plan.window, decode->eom_bit, decode->exact_eom_flush, plan.trim_at_eom, receiver_message_bits(), plan.finalizing);
    product.message_ended = product.message_ended || range.message_ended;
    product.packer.pack(decode->bits, range.first_bit, range.last_bit, product.octets);
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::collect_lane_decodes  (the lanes' decodes by lane, into the report)
// -----------------------------------------------------------------------------
// 50K view: The commit's first step: the plan's jobs and the host's decodes, matched by index
//   (lane_results[i] is jobs[i]'s), become one decode per lane, and each lane's figures go into
//   the report for the host's log (decoded, quality, the exact EOM and flush, the EOM's bit
//   errors, iterations, changed bits).
// Detailed view: min(job_count, lane_results.size()) entries are read; a lane with no job keeps
//   a null decode. The report's lanes are indexed by LaneId.
// 5th-grade view: Sort the two readings by reader and note how each went.
// -----------------------------------------------------------------------------
StreamingBurstDecoder::LaneDecodes StreamingBurstDecoder::collect_lane_decodes(const WindowPlan& plan, std::span<const TurboWindowDecode> lane_results, WindowReport& report) const noexcept
{
    LaneDecodes decodes{};
    const auto count = std::min(plan.job_count, lane_results.size());
    for (std::size_t index = 0U; index < count; ++index)
    {
        const auto& job = ::modem::common::at(plan.jobs, ::modem::common::to_offset(index));
        const auto& result = lane_results[index];
        auto& entry = ::modem::common::at(report.lanes, ::modem::common::to_offset(std::to_underlying(job.lane)));
        entry.decoded = result.ok;
        entry.quality = result.quality;
        entry.exact_eom_flush = result.exact_eom_flush;
        entry.eom_bit_errors = result.eom_bit_errors;
        entry.iterations = result.iterations;
        entry.changed_bits = result.changed_bits;
        (job.lane == LaneId::primary ? decodes.primary : decodes.second) = &result;
    }
    return decodes;
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::stop_on_primary_failure  (the primary's decoder failed: the windows stop)
// -----------------------------------------------------------------------------
// 50K view: A commit whose primary decode failed, with no tail running on the second lane:
//   this burst's windows stop and nothing of the window is emitted. The report carries the
//   burst's two-lane counters; a held burst goes to its completion job (now if the burst has
//   ended, else at its end), whichever way its windows ended; the burst settles when nothing
//   else is owed.
// Detailed view: mArmed is cleared in every case, so owes_more no longer counts the windows;
//   mFinalized is set only for a finalize window. A long burst held for the second pass is
//   delivered through its job here too.
// 5th-grade view: If the main reader cannot read a chapter, stop reading and hand over what is
//   already written.
// -----------------------------------------------------------------------------
void StreamingBurstDecoder::stop_on_primary_failure(const WindowPlan& plan, WindowReport& report) noexcept
{
    report.primary_failed = true;
    report.windows_done = true;
    mArmed = false;
    if (plan.finalizing)
    {
        mFinalized = true;
    }
    report.dual = take_dual_counters();
    decide_long_hold(); // a long burst's held output is delivered whichever way its windows ended
    settle_if_done();
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::arbitrate  (which lane's decode of the window is delivered)
// -----------------------------------------------------------------------------
// 50K view: The arbiter's choice between the two lanes' decodes of the window
//   (choose_window_lane, window_arbiter.hpp); the primary's alone when the second lane did not
//   decode it or no longer arbitrates; the second lane's alone under the tail after the
//   primary's loss of lock. The choice becomes the incumbent for the next window, and a window
//   both lanes decoded counts in the burst's two-lane counters.
// Detailed view: A usable second lane with no decode of the window stops arbitrating for good
//   (each window's seed is carried from the lane's previous window) but stays in the burst
//   (inline comment); the report says second_dropped. The arbiter reads each lane's quality
//   and whether it read the exact EOM and flush: a lane with no decode loses, a window only one
//   lane read as the message's end goes to it, else the incumbent keeps it unless the other's
//   mismatch is under lane_switch_ratio of its own. With no primary decode the commit reaches
//   here only under the tail, so the second lane's decode is returned.
// 5th-grade view: Pick the reader who read the chapter more clearly, staying with the last one
//   unless the other is clearly better.
// -----------------------------------------------------------------------------
const TurboWindowDecode& StreamingBurstDecoder::arbitrate(const LaneDecodes& decodes, WindowReport& report) noexcept
{
    auto& second_lane = lane(LaneId::second);
    const bool decoded = decodes.second != nullptr && decodes.second->ok;
    // A second lane with no decode of this window stays in the burst: its product is
    // incomplete and no candidate, and it outlives the primary's loss of lock;
    // but the arbiter stops reading it, as it did when the lane left: the mix of a burst
    // whose primary never lost lock is bit for bit the single lane's.
    report.second_dropped = second_lane.usable && !decoded;
    if (report.second_dropped)
    {
        second_lane.arbitrates = false;
    }
    const bool second_ok = decoded && second_lane.arbitrates;
    if (decodes.primary == nullptr || !decodes.primary->ok)
    {
        // The tail: the primary's stream ended at its loss of lock, the second lane's goes on.
        report.chosen = ReceiveLane::shadow;
        mIncumbent = ReceiveLane::shadow;
        return *decodes.second;
    }
    const auto& primary = *decodes.primary;
    const LaneWindow primary_window{true, primary.quality, primary.exact_eom_flush};
    const LaneWindow second_window{second_ok, second_ok ? decodes.second->quality : WindowQuality{}, second_ok && decodes.second->exact_eom_flush};
    const auto chosen_lane = choose_window_lane(mIncumbent, primary_window, second_window);
    if (second_ok)
    {
        ++mDual.windows;
        mDual.from_second += chosen_lane == ReceiveLane::shadow ? 1U : 0U;
        mDual.switches += chosen_lane != mIncumbent ? 1U : 0U;
        report.arbitrated = true;
        report.switched = chosen_lane != mIncumbent;
    }
    report.chosen = chosen_lane;
    mIncumbent = chosen_lane;
    return chosen_lane == ReceiveLane::shadow ? *decodes.second : primary;
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::emit_window_range  (the chosen decode's payload, cut and emitted)
// -----------------------------------------------------------------------------
// 50K view: The chosen decode's emitted blocks become payload: the windowed figure takes their
//   quality and agreement, and their bits are cut at the message's end (window_emit_range),
//   packed LSB-first across windows and emitted: to the sink while the burst streams, into the
//   held output while it is held. The next window emits from this one's emit_end.
// Detailed view: The cut, in order of precedence: the exact EOM and its flush or an
//   EOM-terminated finalize, the receiver's message end, or at the burst's end an EOM
//   read with bit errors. From the raw decoded bits, never copy_payload: the EOM-less
//   conformance stream must never be cut at a look-alike. Both lanes' windows cover the same
//   payload bits, so a window from either continues the stream. A decode whose EOM bit lies in
//   the emitted span sets the figure's exact-EOM flag (exact with no bit error) and
//   mFinalizeEomSeen (no tail window after it). A range that ends the message marks the held
//   output's message ended and stops the windows (finish_window). The report carries the
//   range, the agreement, the emitted blocks and the octets taken or held.
// 5th-grade view: Write down the chosen reading of this chapter, stopping at "the end" if it
//   is there, and either hand it out or put it in the drawer.
// -----------------------------------------------------------------------------
void StreamingBurstDecoder::emit_window_range(const WindowPlan& plan, const TurboWindowDecode& chosen, WindowReport& report)
{
    if (chosen.quality.valid())
    {
        mHeldFigure.add(static_cast<double>(chosen.quality.fraction()), plan.window.emit_end - plan.window.emit_start);
    }
    // Rule C's figures for the windowed product (9.3): the agreement over the emitted
    // blocks, and whether the window that read the EOM read it with no bit error.
    mHeldFigure.add_agreement(chosen.agreement.agreeing, chosen.agreement.counted);
    const auto info = mPlan.information_bits;
    const auto emitted_first_bit = (plan.window.emit_start - plan.window.first) * info;
    const auto emitted_last_bit = (plan.window.emit_end - plan.window.first) * info;
    if (chosen.eom_bit >= emitted_first_bit && chosen.eom_bit < emitted_last_bit && chosen.eom_bit < chosen.bits.size())
    {
        mFinalizeEomSeen = true;
        mHeldFigure.set_exact_eom(chosen.eom_bit_errors == 0U);
    }
    report.agreement = chosen.agreement;
    report.emitted_blocks = plan.window.emit_end - plan.window.emit_start;
    const auto range = window_emit_range(chosen.bits, mPlan.information_bits, plan.window, chosen.eom_bit, chosen.exact_eom_flush, plan.trim_at_eom, receiver_message_bits(), plan.finalizing);
    report.range = range;
    if (range.message_ended)
    {
        mEomReached = true;
        mHeldMessageEnded = true;
    }
    mEmitScratch.clear();
    mPacker.pack(chosen.bits, range.first_bit, range.last_bit, mEmitScratch);
    if (!mEmitScratch.empty())
    {
        const auto taken = emit(mEmitScratch);
        (held() ? report.octets_held : report.octets_emitted) = taken;
    }
    mNextEmitBlock = plan.window.emit_end;
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::finish_window  (the window's bookkeeping: do the windows end here?)
// -----------------------------------------------------------------------------
// 50K view: After a window's emit: the message's end stops the windows, and the finalize's
//   last window (up to the EOM, or every block the receiver held and the tail's after them)
//   ends the finalize. When the windows end, the report carries windows_done and the burst's
//   two-lane counters, and a held burst goes to its completion job; the burst settles when
//   nothing else is owed.
// Detailed view: In a finalize the windows end at the message's end or once the next emit block
//   reaches mFinalizeTailEnd (the locked blocks' end, or the tail's), and mFinalized is set.
//   While the burst runs, the message's end only clears mArmed (nothing after it is payload);
//   the burst's end still comes from the receiver, and the hand-off waits for it.
// 5th-grade view: After writing a chapter, check whether the story is over.
// -----------------------------------------------------------------------------
void StreamingBurstDecoder::finish_window(const WindowPlan& plan, WindowReport& report) noexcept
{
    if (plan.finalizing)
    {
        if (mEomReached || mNextEmitBlock >= mFinalizeTailEnd) // the tail's windows come after the locked blocks
        {
            mFinalized = true;
            mArmed = false;
            report.windows_done = true;
            report.dual = take_dual_counters();
        }
    }
    else if (mEomReached)
    {
        mArmed = false; // the window held the message's end: nothing after it is payload
        report.windows_done = true;
        report.dual = take_dual_counters();
    }
    if (report.windows_done)
    {
        decide_long_hold();
    }
    settle_if_done();
}

// ----------------------------------------------------------------------------- output

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::emit  (octets into the held output, or to the sink)
// -----------------------------------------------------------------------------
// 50K view: Where the windows' octets go: into the held output while the burst is held (it
//   goes to the completion job at the hand-off), else to the sink as the burst's octets.
//   Returns how many went out: all of them when held, else the sink's count, since only the
//   octets it took were emitted.
// Detailed view: The octets the sink took are appended to mEmittedPayload, the prefix a
//   capture-gap repair must agree with (emitted_payload). Octets the sink does not take (a late
//   burst, a full ring or a quarantined host takes none) are not offered again on this path; a
//   completion job's first delivery is the one offered again (offer_first).
// 5th-grade view: Put the page in the drawer while the drawer is open, else hand it out and
//   remember what was taken.
// -----------------------------------------------------------------------------
std::size_t StreamingBurstDecoder::emit(std::span<const std::uint8_t> octets)
{
    if (held())
    {
        mHeldOutput.insert(mHeldOutput.end(), octets.begin(), octets.end());
        return octets.size();
    }
    const auto taken = std::min(mSink.octets(mBurst, octets), octets.size());
    mEmittedPayload.insert(mEmittedPayload.end(), octets.begin(), octets.begin() + static_cast<std::ptrdiff_t>(taken));
    return taken;
}

// The receiver's message end, in payload bits from the burst's first body bit, once the burst
// has ended at an EOM the receiver found; 0 otherwise.
std::uint64_t StreamingBurstDecoder::receiver_message_bits() const noexcept
{
    return mEnded && mEnd.eom_found ? mEnd.message_bits : 0U;
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::receiver_bound_octets  (where a decode with no EOM of its own stops)
// -----------------------------------------------------------------------------
// 50K view: For a host: past which octet nothing of the burst is delivered when a decode has
//   no EOM of its own: the receiver's message end, else the blocks the receiver held lock
//   through. The completion job applies the same bound to its own decodes.
// Detailed view: The receiver's message bits / 8 when it found the EOM; else the smaller of the
//   blocks completed and mEndLockedBlocks (the locked blocks plus the block lock was lost in)
//   times the plan's information bits, / 8. Before the end both are 0.
// 5th-grade view: If a reading has no "the end", stop where the radio said the story ended, or
//   where it last heard clearly.
// -----------------------------------------------------------------------------
std::size_t StreamingBurstDecoder::receiver_bound_octets() const noexcept
{
    if (receiver_message_bits() != 0U)
    {
        return static_cast<std::size_t>(receiver_message_bits() / bits_per_octet);
    }
    return std::min(mEnd.blocks_completed, mEndLockedBlocks) * mPlan.information_bits / bits_per_octet;
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::owes_more  (the class still owes the current burst work)
// -----------------------------------------------------------------------------
// 50K view: Whether anything is still to run for the current burst: its windows (armed, not
//   finalized, no gap awaiting its relock), a hold not yet handed off, a completion job of this
//   burst still outstanding, or a route. A host's NO DCD logic reads it each pass, and
//   settle_if_done settles the burst once it is false.
// Detailed view: A job counts while it is in mJobs (until it retires), and only a job of the
//   current burst (mBurst) counts; an older burst's job settles that burst itself. A gap awaiting
//   its relock pauses the windows, so they do not count meanwhile.
// 5th-grade view: Is any reading or checking still left to do on this message?
// -----------------------------------------------------------------------------
bool StreamingBurstDecoder::owes_more() const noexcept
{
    const bool job_outstanding = std::ranges::any_of(mJobs, [this](const auto& job) { return job->burst() == mBurst; });
    return (mArmed && !mFinalized && !mCaptureGapPending) || held() || job_outstanding || mRoutes.owes_more();
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::settle_if_done  (burst_settled once, when nothing is owed)
// -----------------------------------------------------------------------------
// 50K view: Called after each step that can end the burst's work (its end, the finalize, a
//   failure, a commit, a route's report, a relock, a stop): once the burst has ended and nothing
//   is owed, the sink hears burst_settled, once. A burst with a completion job settles when the
//   job retires instead (retire_job).
// Detailed view: mSettled keeps it to one call per burst; reset_burst clears it at the next
//   begin. While a job of this burst is outstanding owes_more is true, so this does nothing,
//   and retire_job sets mSettled when it settles the burst.
// 5th-grade view: When the message is completely done, ring the bell, just once.
// -----------------------------------------------------------------------------
void StreamingBurstDecoder::settle_if_done() noexcept
{
    if (mEnded && !mSettled && !owes_more()) // a job for this burst is owed too: job_done settles it
    {
        mSettled = true;
        mSink.burst_settled(mBurst);
    }
}

// ----------------------------------------------------------------------------- selection

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::audio_request  (the one capture window to copy next)
// -----------------------------------------------------------------------------
// 50K view: The host's question on the decode thread each pass: which capture window to copy
//   from its ring next. The oldest completion job still without its audio comes first (its
//   window is its burst from one lead before the begin to the tail past its last end, fixed at
//   the hand-off by seed_request); with every job served, a route's request
//   (capture_routes.hpp). The host copies the window once it is in, or once its wait is over,
//   and hands it to complete_audio.
// Detailed view: Derived from the state on every call, never cached: one request at a time,
//   and a served job drops out of the scan (has_audio).
// 5th-grade view: Ask for the recording of the oldest message still waiting for one.
// -----------------------------------------------------------------------------
std::optional<AudioRequest> StreamingBurstDecoder::audio_request() const noexcept
{
    // The oldest job still without its audio is served first: its capture window is the
    // burst from one lead before its begin to the tail past its last end.
    for (const auto& job : mJobs)
    {
        if (!job->has_audio())
        {
            return job->request();
        }
    }
    return mRoutes.audio_request();
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::complete_audio  (the host's copy of a requested capture window)
// -----------------------------------------------------------------------------
// 50K view: The host's answer to audio_request, on the decode thread. A job's window (kind
//   selection, or second_pass) is swapped into the waiting job with that request's sequence,
//   which can run from here (runnable_job, on the host's completion thread); the report is
//   empty. Any other kind is a route's: the routes run on it (the gap search may take
//   seconds), and a route report that stops the windows has the stop applied here, after the
//   route's emit, as the worker stopped them; otherwise the burst settles when nothing else is
//   owed.
// Detailed view: audio is the host's copy buffer: swapped into the job (the host gets an empty
//   vector back), or edited in place by the whole-block route (the relocked gaps'
//   corrections), which is why it is a vector. A job request that matches no waiting job is
//   dropped.
// 5th-grade view: When a recording arrives, give it to the message waiting for it, or to the
//   repair crew if they asked for it.
// -----------------------------------------------------------------------------
RouteReport StreamingBurstDecoder::complete_audio(const AudioRequest& request, std::vector<float>& audio, const CaptureWindow& window)
{
    if (request.kind == AudioRequestKind::second_pass_watch)
    {
        // One step of a held 75 bps burst's end watch: to the job that asked.
        for (auto& job : mJobs)
        {
            if (job->watching() && job->request().sequence == request.sequence)
            {
                job->watch_step(audio, window, mRoutes.next_sequence());
                break;
            }
        }
        return RouteReport{};
    }
    if (request.kind == AudioRequestKind::selection || request.kind == AudioRequestKind::second_pass)
    {
        // The job's audio: the host's copy, swapped into the job; the job is runnable from here.
        RouteReport report{};
        for (auto& job : mJobs)
        {
            if (!job->has_audio() && job->request().sequence == request.sequence)
            {
                job->take_audio(audio, window);
                break;
            }
        }
        return report;
    }
    auto report = mRoutes.complete_audio(route_context(), request, audio, window);
    if (report.stopped)
    {
        report.dual = stop_windows(report.stop_reason).dual; // after the route's emit, as the worker stopped them
    }
    else
    {
        settle_if_done();
    }
    return report;
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::tick  (the capture position, once a decode pass)
// -----------------------------------------------------------------------------
// 50K view: The host's call on the decode thread once a pass, before it serves the audio
//   requests, with the capture ring's written count: the tail on the second lane ends at its
//   cap, a held burst that outgrows the capture ring streams early, the routes' probe cadences
//   run, and the completion jobs' deadlines are enforced. The report carries a stream-early
//   release and the deadlines' deliveries for the host's lines.
// Detailed view: The tail's cap (mTailCapSample: the primary's end plus
//   second_tail_limit_samples) ends the second lane's burst at its completed blocks whatever the
//   host does with it, so the finalize can start. The outgrow test, while a held burst has not
//   ended: the position plus the capture's lead and tail reaches the begin plus
//   capture_capacity_samples (no capacity, no test). A burst that streams early gets no
//   completion job and no pass 2. The deadlines run last, after the routes.
// 5th-grade view: Every so often, look at the clock: stop waiting for the helper if it has
//   taken too long, empty the drawer before it overflows, and send out any message whose time
//   is up.
// -----------------------------------------------------------------------------
TickReport StreamingBurstDecoder::tick(std::uint64_t capture_written)
{
    TickReport report{};
    // The tail's cap: the second lane's burst ends here whatever the host does with it.
    auto& second = lane(LaneId::second);
    if (mTailOnSecond && !second.ended && capture_written >= mTailCapSample)
    {
        second.ended = true;
        second.end_blocks = second.completed_blocks;
        second.active = false;
    }
    // A held burst that outgrows the capture ring streams early: the ring could no longer
    // hold it whole for the selection.
    if (held() && !mEnded && mOptions.capture_capacity_samples != 0U &&
        capture_written + SerialBurstAudioCapture::lead_samples(mPlan.mode.interleave) + SerialBurstAudioCapture::tail_samples() >= mBeginSample + mOptions.capture_capacity_samples)
    {
        report.released = stream_held_output();
    }
    mRoutes.tick(route_context(), capture_written);
    deliver_deadlines(capture_written, report);
    return report;
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::deliver_deadlines  (the completion jobs' backstop, from tick)
// -----------------------------------------------------------------------------
// 50K view: A job past its deadline (its burst's last end plus the bound,
//   completion_deadline_sample) whose first delivery is not out delivers main's product (the
//   windows' output at the hand-off) as it is (rule bound); the job's own copies, once its
//   selection has run, follow as alternates. Enforced here, outside the job queue, so a
//   backlog of jobs never pushes a burst past its bound. A burst's own deadline first closes
//   every older first-delivery slot still open (forced, counted): an older burst's later copies
//   are alternates, and the newer one delivers on time and in burst order.
// Detailed view: Jobs are scanned oldest first; one with no deadline (0) or before it is passed.
//   close_older_slots stops the scan at an older burst whose own first delivery is claimed and
//   still queued: everything after it follows its drain. A job already claimed, or whose
//   deadline was already handled, is passed. The deadline is marked before the claim. An empty
//   product sends nothing, so it leaves the claim to the job: the first octets the job finds go
//   out as the burst's, not as an alternate, and its slot stays open; a burst the no-message
//   gate rejected (refused()) sends nothing of main's either, as an empty one. Both are
//   counted, with 0 octets in the report. A claim the job takes between the check and the
//   claim keeps the job's own copy first, uncounted here. The copy goes through offer_first:
//   what the sink does not take stays queued as the burst's first delivery.
// 5th-grade view: If a message's helpers are too slow, send the first copy as it is when time
//   is up; any better copy they find later goes out as an extra.
// -----------------------------------------------------------------------------
void StreamingBurstDecoder::deliver_deadlines(std::uint64_t capture_written, TickReport& report)
{
    for (std::size_t index = 0U; index < mJobs.size(); ++index)
    {
        auto& job = *mJobs[index];
        if (job.deadline_sample() == 0U || capture_written < job.deadline_sample())
        {
            continue;
        }
        if (!close_older_slots(index, report))
        {
            return; // an older burst's own first delivery is queued: everything after it follows its drain
        }
        if (job.first_claimed() || job.deadline_hit())
        {
            continue;
        }
        job.mark_deadline_hit();
        const auto& product = job.main_product();
        // A job whose no-message gate rejected the burst (no evidence of a message) sends
        // nothing of main's product either, as an empty one would.
        const bool refused = job.refused();
        if (!product.empty() && !refused)
        {
            if (!job.claim_first_delivery_for_main())
            {
                continue; // the job claimed it between the check above and here: its copy is the burst's
            }
            static_cast<void>(offer_first(job, product));
        }
        ++mSelection.completion_deadline_hits;
        report.deadlines.push_back(DeadlineDelivery{job.burst(), refused ? 0U : product.size()});
    }
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::close_older_slots  (the older slots, at a newer burst's deadline)
// -----------------------------------------------------------------------------
// 50K view: At the deadline of mJobs[index], every older burst's first-delivery slot must be
//   out before the due burst's copy goes, so the DTE gets the bursts in order. True when every
//   older slot is out; false stops the deadline scan until the host's next drain.
// Detailed view: Oldest first. A slot already out (first_out) is passed. An open one is closed
//   by close_slot (forced, counted in completion_forced_closures) while its claim is free. One
//   whose job holds the claim with its copy not drained yet (claimed before the scan or during
//   it) stops the scan, so neither a forced copy nor the burst at index goes out ahead of it;
//   so does a forced copy the sink did not take whole, which waits queued as that burst's first
//   delivery. The next pass, after the host's drain, goes on from there.
// 5th-grade view: Before sending a late message, make sure every earlier message has gone out,
//   sending the earlier ones as they are if need be.
// -----------------------------------------------------------------------------
bool StreamingBurstDecoder::close_older_slots(std::size_t index, TickReport& report)
{
    for (std::size_t older = 0U; older < index; ++older)
    {
        auto& open = *mJobs[older];
        if (first_out(open))
        {
            continue;
        }
        if (!close_slot(open, &report))
        {
            return false;
        }
        ++mSelection.completion_forced_closures;
        if (!first_out(open))
        {
            return false; // the sink did not take its copy whole; it waits queued: nothing after it goes before it
        }
    }
    return true;
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::close_slot  (one forced closure, settled by the claim)
// -----------------------------------------------------------------------------
// 50K view: A first-delivery slot closed before its job made a delivery (a newer burst's
//   deadline). One decision, the claim: when the job already holds it (its own copy queued,
//   perhaps on the completion thread this moment) the slot stays the job's and false comes
//   back; otherwise the claim is taken here, main's product goes to the sink as the burst's
//   first delivery where there is one, and the job's later copies are alternates.
// Detailed view: The claim comes first (an atomic exchange) and the slot is touched only after
//   it, so the completion thread cannot claim and queue its own copy between a check and the
//   closure. An empty product, or a burst the no-message gate rejected, sends nothing and
//   closes the slot at once (out for the order). Otherwise the copy goes through offer_first:
//   the slot is out once the sink took all of it, and what it did not take waits queued as the
//   burst's first delivery. A deadline not yet counted for the job is counted here, with a
//   report entry when a report is given.
// 5th-grade view: Take the "first copy" ticket from a slow message before its helpers can, and
//   send what it has, or nothing if it has nothing.
// -----------------------------------------------------------------------------
bool StreamingBurstDecoder::close_slot(BurstCompletion& job, TickReport* report)
{
    if (!job.claim_first_delivery_for_main())
    {
        return false;
    }
    const bool deadline_counted = job.deadline_hit();
    job.mark_deadline_hit();
    const auto& product = job.main_product();
    const bool refused = job.refused(); // the no-message gate: nothing of main's goes out
    if (product.empty() || refused)
    {
        job.close_first_slot(); // nothing to deliver: out for the order at once
    }
    else
    {
        // Out for the order only once the sink took all of it; a copy it did not take whole waits
        // queued as the burst's first delivery (the claim taken, so the job's own copies are alternates).
        static_cast<void>(offer_first(job, product));
    }
    if (!deadline_counted)
    {
        ++mSelection.completion_deadline_hits;
        if (report != nullptr)
        {
            report->deadlines.push_back(DeadlineDelivery{job.burst(), refused ? 0U : product.size()});
        }
    }
    return true;
}

// The routes' view of the schedule for a call into them: the burst, the primary's mode and
// activity, the begin, the end, a gap awaiting its relock and the emitted prefix.
RouteContext StreamingBurstDecoder::route_context() const noexcept
{
    const auto& primary = lane(LaneId::primary);
    RouteContext context{};
    context.burst = mBurst;
    context.mode = primary.snapshot.mode;
    context.begin_sample = mBeginSample;
    context.ended = mEnded;
    context.end = mEnd;
    context.lane_active = primary.active;
    context.capture_gap_pending = mCaptureGapPending;
    context.emitted_payload = mEmittedPayload;
    return context;
}

// ----------------------------------------------------------------------------- the second pass

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::stream_held_output  (stop holding: deliver what is held, stream the rest)
// -----------------------------------------------------------------------------
// 50K view: Ends the live burst's hold: what the held output has goes to the sink now, and the
//   rest of the burst streams window by window. Called from tick when a held burst outgrows the
//   capture ring (it can no longer be decoded whole), and from capture_gap (the repair works on
//   what has reached the DTE). Returns what was released, for the host's line.
// Detailed view: A burst not held returns an empty release. The holds are cleared before the
//   emit, so the octets go to the sink, and the burst gets no completion job. With the pass on
//   the record's skip becomes streamed; streamed_early counts it. release.octets is the held
//   output's size, not the sink's count.
// 5th-grade view: The drawer is full, so hand out every page in it and the next pages as they
//   come.
// -----------------------------------------------------------------------------
HoldRelease StreamingBurstDecoder::stream_held_output()
{
    HoldRelease release{};
    if (!held())
    {
        return release;
    }
    mHoldForSelection = false;
    mHoldForSecondPass = false;
    if (mOptions.second_pass)
    {
        mSecondPass.skip = SecondPassSkip::streamed;
    }
    ++mSelection.streamed_early;
    release.released = true;
    release.octets = mHeldOutput.size();
    if (!mHeldOutput.empty())
    {
        emit(mHeldOutput);
        mHeldOutput.clear();
    }
    return release;
}

// ----------------------------------------------------------------------------- the completion jobs

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::decide_long_hold  (a held burst whose windows are done goes to a job)
// -----------------------------------------------------------------------------
// 50K view: The hold's end: once a held burst has ended and its windows are done (at its end,
//   the finalize's last window or its end, a primary failure, a stop), its completion moves
//   into a job of its own, with the lanes' products and a copy of their streams, and the live
//   state is free for the next burst. The job's audio is requested at once (audio_request); the
//   host runs the job when the audio is in. A burst the next begin cuts short goes to hand_off
//   from begin instead.
// Detailed view: Nothing while the burst is not held, has not ended, or still has windows to run
//   (armed and not finalized).
// 5th-grade view: When the last page of a kept-back message is read, hand the whole message to
//   the finishing desk.
// -----------------------------------------------------------------------------
void StreamingBurstDecoder::decide_long_hold()
{
    if (!held() || !mEnded || (mArmed && !mFinalized))
    {
        return;
    }
    static_cast<void>(hand_off(false));
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::seed_lanes  (the job's copies of the lanes)
// -----------------------------------------------------------------------------
// 50K view: Part of the hand-off: each lane's product, snapshot, T/2 stream, what it decoded of
//   the burst (its end and completed blocks) and its stream's own payload go into the job's
//   seed, so the job's selection, screen and whole-lane decodes run on copies while the live
//   lanes take the next burst.
// Detailed view: The second lane's stream is bounded to the symbols the finalize's start saw,
//   as the windows read it; the primary's is copied as it stands. first_body_symbol is
//   stream-relative.
// 5th-grade view: Photocopy each reader's notes and tape, so the finishing desk can work while
//   the readers start on the next message.
// -----------------------------------------------------------------------------
void StreamingBurstDecoder::seed_lanes(CompletionSeed& seed) const
{
    for (std::size_t index = 0U; index < lane_count; ++index)
    {
        const auto id = index == 0U ? LaneId::primary : LaneId::second;
        const auto& from = lane(id);
        auto& to = ::modem::common::at(seed.lanes, ::modem::common::to_offset(index));
        if (id == LaneId::second && held_second_is_this_bursts())
        {
            // The second receiver began the next burst first: its part of this one, as kept.
            const auto& kept = mHeldSecond;
            to.product = kept.product;
            to.snapshot = kept.snapshot;
            to.stream = kept.stream;
            to.first_body_symbol = kept.first_body_symbol;
            to.ended = kept.ended;
            to.end_blocks = kept.end_blocks;
            to.completed_blocks = kept.completed_blocks;
            to.stream_payload = kept.stream_payload;
            to.stream_payload_eom = kept.stream_payload_eom;
            continue;
        }
        to.product = from.product;
        to.snapshot = from.snapshot;
        const auto symbols = (id == LaneId::second && mFinalizeStarted) ? std::min(mFinalizeSecondStreamSymbols, from.stream.size() / 2U) : from.stream.size() / 2U;
        to.stream.assign(from.stream.begin(), from.stream.begin() + static_cast<std::ptrdiff_t>(2U * symbols));
        to.first_body_symbol = from.first_body_symbol;
        to.ended = from.ended;
        to.end_blocks = from.end_blocks;
        to.completed_blocks = from.completed_blocks;
        to.stream_payload = from.stream_payload;
        to.stream_payload_eom = from.stream_payload_eom;
    }
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::seed_request  (the job's capture window and its deadline)
// -----------------------------------------------------------------------------
// 50K view: Part of the hand-off: the capture window the job decodes from (served through
//   audio_request and complete_audio) and the job's deadline, both counted from the burst's
//   last end: the second lane's own end where it rode the tail after the primary's loss of
//   lock. The job's window once ended half a second after the primary's loss of lock: on a
//   recorded live burst that lost lock in block 4 the passes ran out of audio near block 5,
//   and a pass without an exact EOM was bounded to the four locked blocks (720 octets); to the
//   last end both passes read the 1601 octets with the EOM.
// Detailed view: end_last_sample is the primary's end, or under a tail the later of that and
//   the second lane's end event (else the tail's cap). The window runs from one lead before the
//   begin (SerialBurstAudioCapture::lead_samples: the whole preamble plus 0.35 s) to the tail
//   (tail_samples) past the last end, plus selection_margin_samples (half a second) after an
//   EOM; the host waits for it up to that margin plus tail_wait_samples. Its sequence comes
//   from the routes' counter, so a job's request and a route's never share one. The deadline is
//   completion_deadline_sample over the begin and the last end.
// 5th-grade view: Write on the job ticket which part of the recording to fetch, and the time
//   by which the first copy must go out.
// -----------------------------------------------------------------------------
void StreamingBurstDecoder::seed_request(CompletionSeed& seed)
{
    // The burst's last end: the window the passes decode and the deadline count from it. The
    // second lane's own end where it rode the tail after the primary's loss of lock (its end
    // event, else the tail's cap), since the transmission is still on the air after the
    // primary's lock loss; a bound that fired before the message was over would defeat its
    // purpose.
    const auto& second_lane = lane(LaneId::second);
    seed.end_last_sample = seed.end.capture_sample;
    if (mTailOnSecond)
    {
        const bool kept = held_second_is_this_bursts();
        const bool second_ended = kept ? mHeldSecond.ended : second_lane.ended;
        const auto second_end_sample = kept ? mHeldSecond.end_sample : second_lane.end_sample;
        const auto second_end = second_ended && second_end_sample != 0U ? second_end_sample : mTailCapSample;
        seed.end_last_sample = std::max(seed.end_last_sample, second_end);
    }
    // The job's audio: the burst from one lead before its begin to the tail past its end,
    // half a second more after an EOM (the selection's window, as before).
    const auto margin = seed.end.eom_found ? selection_margin_samples : 0U;
    const auto lead = SerialBurstAudioCapture::lead_samples(mPlan.mode.interleave);
    seed.request.kind = AudioRequestKind::selection;
    seed.request.sequence = mRoutes.next_sequence();
    seed.request.first_sample = mBeginSample >= lead ? mBeginSample - lead : 0U;
    seed.request.last_sample = seed.end_last_sample + SerialBurstAudioCapture::tail_samples() + margin; // to the last end: the passes decode the tail lane B rode
    seed.request.wait_samples = margin + tail_wait_samples;
    seed.request.ready = true;
    seed.deadline_sample = completion_deadline_sample(mBeginSample, seed.end_last_sample, mOptions.completion_deadline_samples);
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::hand_off  (a held burst becomes a completion job)
// -----------------------------------------------------------------------------
// 50K view: The hand-off, on the decode thread, from decide_long_hold (the windows done) or
//   from the next burst's begin (cut short). Everything the class does after a held burst's
//   windows (the whole-burst decode and the selection against the windows, the lanes' products
//   and their screen, the whole decode over each lane, the passes, the delivery order) moves
//   into a BurstCompletion built from the burst's live state, so the next burst acquires at
//   once and nothing of this one is dropped. The job is queued in burst order and the live hold
//   is cleared. A long burst's selection runs here, on the inline workspace (its strong
//   product goes out at its end, as before); only a pass it arms waits for the audio and the
//   host's completion thread.
// Detailed view: The seed carries the burst's identity, plan, begin and preamble anchor, its end
//   and locked blocks, gap_damaged, the holds, the held output and its figure, the pass's record
//   so far, the lanes' copies (seed_lanes), the request and the deadline (seed_request). A burst
//   cut short before its end ends at the blocks the primary completed, its end sample counted
//   from the begin over their symbols. The held output is swapped into the seed, so the
//   reserved buffer goes with the job and the live held output starts again empty. A long burst
//   whose selection armed no pass is done at once: run_passes marks it done and job_done drains
//   its delivery (behind an older burst's open slot, if there is one). The counters take the
//   job, a cut short, and the most jobs outstanding at once.
// 5th-grade view: Put everything about the old message in a folder for the finishing desk, so
//   the readers can start on the next message at once.
// -----------------------------------------------------------------------------
std::shared_ptr<BurstCompletion> StreamingBurstDecoder::hand_off(bool cut_short)
{
    CompletionSeed seed{};
    seed.burst = mBurst;
    seed.plan = mPlan;
    seed.begin_sample = mBeginSample;
    seed.preamble_sample = mPreambleSample;
    seed.end = mEnd;
    seed.end_locked_blocks = mEndLockedBlocks;
    seed.ended = true;
    const auto& primary = lane(LaneId::primary);
    if (!mEnded)
    {
        // Cut short before the end was seen: the burst ends at the blocks the primary completed.
        seed.end = BurstEnd{};
        seed.end.blocks_completed = primary.completed_blocks;
        seed.end.locked_blocks = primary.completed_blocks;
        seed.end.capture_sample = mBeginSample + (primary.first_body_symbol + primary.completed_blocks * mPlan.transmitted_symbols) * body_audio_samples_per_symbol;
        seed.end_locked_blocks = primary.completed_blocks;
    }
    seed.gap_damaged = gap_damaged();
    seed.hold_for_selection = mHoldForSelection;
    seed.hold_for_second_pass = mHoldForSecondPass;
    seed.held_output.swap(mHeldOutput);
    seed.held_figure = mHeldFigure;
    seed.held_message_ended = mHeldMessageEnded;
    seed.second_pass = mSecondPass;
    seed_lanes(seed);
    if (cut_short)
    {
        // Cut short by the next burst's begin: the windows still to run are never run, so each
        // lane's product is a prefix of the message (as a lane that left the burst), no candidate
        // unless its own EOM ended the message there ( item 4).
        for (auto& seeded : seed.lanes)
        {
            if (seeded.product.windows != 0U && !seeded.product.message_ended)
            {
                seeded.product.complete = false;
            }
        }
    }
    seed_request(seed);
    mHeldSecond.taken = false; // used, or another burst's: the next held burst keeps its own
    const bool long_hold = seed.hold_for_second_pass;
    // A held 75 bps burst that ended with no EOM may still be on the air: its pass
    // waits for the transmission's end, watched from its last end up to the deadline less the
    // pass's cost.
    const bool watch_end = mAdaptiveHeld && !seed.end.eom_found;
    const auto watch_from = mPreambleSample.value_or(seed.request.first_sample);
    const auto watch_cap = seventy_five_watch_cap_sample(seed.request.first_sample, seed.end_last_sample, seed.deadline_sample, end_watch_limit_samples);
    auto job = std::make_shared<BurstCompletion>(std::move(seed), mOptions);
    mJobs.push_back(job);
    if (long_hold)
    {
        // A long burst's product is its windows: decided here and now, as before (its
        // strong product goes out at its end), on the decode thread's own workspace; only
        // a pass it arms waits for the audio and the host's completion thread.
        job->run_selection(*mInlineWorkspace);
    }
    ++mSelection.completion_jobs;
    mSelection.completion_cut_short += cut_short ? 1U : 0U;
    mSelection.completion_max_depth = std::max(mSelection.completion_max_depth, static_cast<std::uint32_t>(mJobs.size()));
    mHoldForSelection = false;
    mHoldForSecondPass = false;
    mHeldOutput.clear();
    mHeldFigure = WindowedFigure{};
    mHeldMessageEnded = false;
    if (watch_end && job->second_pass_pending())
    {
        job->start_watch(watch_from, watch_cap, mRoutes.next_sequence());
    }
    if (long_hold && !job->second_pass_pending())
    {
        job->run_passes(*mInlineWorkspace); // nothing to run: marks the job done
        job_done(job);
    }
    return job;
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::runnable_job  (the oldest job ready to run, claimed for the caller)
// -----------------------------------------------------------------------------
// 50K view: Where a host takes its next job, on the decode thread (the queue is the decode
//   thread's): the oldest job that has its audio, is not done and has not been taken. The host
//   runs it on its completion thread (or inline) with job->run(completion_workspace()), one job
//   at a time on the class's workspace, then calls job_done on the decode thread.
// Detailed view: take_for_run is an atomic exchange, so each job is taken once. A job still
//   waiting for its audio is passed, so a newer one with its audio can run first.
// 5th-grade view: Hand the finishing desk the oldest folder that has its recording.
// -----------------------------------------------------------------------------
std::shared_ptr<BurstCompletion> StreamingBurstDecoder::runnable_job() noexcept
{
    for (auto& job : mJobs)
    {
        if (job->has_audio() && !job->done() && job->take_for_run())
        {
            return job;
        }
    }
    return nullptr;
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::drain_deliveries  (the jobs' queued deliveries to the sink, each pass)
// -----------------------------------------------------------------------------
// 50K view: The host's call on the decode thread each pass, and the class's after job_done: the
//   jobs' queued deliveries go to the sink in burst order (drain_in_order), then each finished
//   job with nothing left to deliver retires (its records kept, its burst settled). A job never
//   touches the sink itself, so the sink is called from the decode thread alone. Returns the
//   octets of first deliveries the sink took whole.
// Detailed view: Alternates go out in the same drain but do not count in the return.
// 5th-grade view: Send out whatever the finishing desk has ready, in arrival order, then file
//   away the folders that are done.
// -----------------------------------------------------------------------------
std::size_t StreamingBurstDecoder::drain_deliveries()
{
    const auto taken = drain_in_order();
    retire_finished_jobs();
    return taken;
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::first_out  (a job's first-delivery slot no longer holds the bursts after it)
// -----------------------------------------------------------------------------
// 50K view: The burst-order test the drain, the deadlines and the stop share: the job's first
//   delivery went to the sink whole, its slot was closed with nothing to send (a newer burst's
//   deadline or the stop, on an empty or rejected product), or the job finished with nothing
//   left to deliver. Until then every newer burst's first delivery waits behind it.
// Detailed view: A deadline with nothing of main's to send leaves the slot open (the job's first
//   octets go out as the burst's), so an observed deadline alone is not out. A forced or stop
//   copy the sink did not take whole is not out either: it waits queued as the first delivery.
// 5th-grade view: Has this message's first copy really gone out, so the next message may go?
// -----------------------------------------------------------------------------
bool StreamingBurstDecoder::first_out(BurstCompletion& job)
{
    return job.first_delivered() || job.slot_closed() || (job.finished() && !job.deliveries_waiting());
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::drain_in_order  (the queued deliveries, in burst order)
// -----------------------------------------------------------------------------
// 50K view: Oldest job first: a job's queued deliveries go to the sink unless its first
//   delivery is still to go while an older job's is not out (it waits in the job, so the DTE
//   gets the bursts in the order they came); a job whose first delivery went out drains its
//   alternates at once. Returns the octets of first deliveries the sink took whole.
// Detailed view: older_open latches at the first job whose slot is still not out after its own
//   drain, so a job whose first delivery went out in this same pass does not hold back the
//   next one.
// 5th-grade view: Send the messages' first copies strictly in arrival order; extra copies of a
//   message already sent may go at any time.
// -----------------------------------------------------------------------------
std::size_t StreamingBurstDecoder::drain_in_order()
{
    std::size_t taken = 0U;
    bool older_open = false;
    for (auto& job : mJobs)
    {
        if (!older_open || job->first_delivered())
        {
            taken += drain_job(*job);
        }
        older_open = older_open || !first_out(*job);
    }
    return taken;
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::drain_job  (one job's queued deliveries to the sink)
// -----------------------------------------------------------------------------
// 50K view: One job's part of the drain: its queued deliveries, in order, to the sink. An
//   alternate (index from 1) goes through alternate_octets with its number and label and is not
//   offered again; the burst's first delivery (index 0) goes through offer_first, and when the
//   sink does not take all of it, its rest and every delivery after it go back to the head of
//   the job's queue, in order, for a later drain.
// Detailed view: The deliveries are taken out of the job into the class's scratch.
//   offer_first requeues the untaken rest at the head; the deliveries after it go back one
//   place behind it. Returns the octets of first deliveries taken whole.
// 5th-grade view: Hand out a message's copies in order; if the door takes only part of the
//   first copy, put the rest back on top of the pile.
// -----------------------------------------------------------------------------
std::size_t StreamingBurstDecoder::drain_job(BurstCompletion& job)
{
    std::size_t taken = 0U;
    mDeliveryScratch.clear();
    job.take_deliveries(mDeliveryScratch);
    for (std::size_t index = 0U; index < mDeliveryScratch.size(); ++index)
    {
        const auto& delivery = mDeliveryScratch[index];
        if (delivery.index != 0U)
        {
            static_cast<void>(mSink.alternate_octets(job.burst(), delivery.octets, delivery.index, delivery.label));
            continue;
        }
        if (!offer_first(job, delivery.octets))
        {
            // Not all taken: offer_first queued the rest; what followed it waits behind it.
            std::vector<CompletionDelivery> rest(std::make_move_iterator(mDeliveryScratch.begin() + ::modem::common::to_offset(index + 1U)), std::make_move_iterator(mDeliveryScratch.end()));
            job.requeue_front(rest, 1U); // behind the first delivery's rest, which offer_first put at the head
            break;
        }
        taken += delivery.octets.size();
    }
    mDeliveryScratch.clear();
    return taken;
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::offer_first  (the burst's first delivery, made only when taken whole)
// -----------------------------------------------------------------------------
// 50K view: Every first delivery (the job's own, the deadline's, a forced closure's, the
//   stop's) goes to the sink here, through completion_octets with first_chunk set. It counts as
//   made, and the burst's slot is out for the order, only when the sink took all of it; the rest
//   is queued at the head of the job's deliveries and offered again on a later drain. Taking
//   less means "not yet" by the DecodeSink contract (a host takes, and disposes of, what it
//   will never deliver).
// Detailed view: True when taken whole (mark_first_delivered). The requeued rest has index 0, so
//   it is offered as the first delivery again.
// 5th-grade view: The first copy counts as sent only when the door took every page of it.
// -----------------------------------------------------------------------------
bool StreamingBurstDecoder::offer_first(BurstCompletion& job, std::span<const std::uint8_t> octets)
{
    const auto taken = mSink.completion_octets(job.burst(), octets, true);
    if (taken >= octets.size())
    {
        job.mark_first_delivered();
        return true;
    }
    std::vector<CompletionDelivery> rest(1U);
    rest.front().octets.assign(octets.begin() + ::modem::common::to_offset(taken), octets.end());
    job.requeue_front(rest);
    return false;
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::job_done  (the host is through with a job)
// -----------------------------------------------------------------------------
// 50K view: The host's call on the decode thread after a job ran (or the class's, inline): the
//   job is marked finished and the deliveries drain. It retires (its counters folded, its
//   records kept, its burst settled) once its deliveries are out: at once, unless its first
//   waits behind an older burst's.
// Detailed view: The retirement happens in drain_deliveries (retire_finished_jobs), in this
//   call or a later drain.
// 5th-grade view: The finishing desk says the folder is done: send what it holds, and file it
//   once everything has gone out.
// -----------------------------------------------------------------------------
void StreamingBurstDecoder::job_done(const std::shared_ptr<BurstCompletion>& job)
{
    job->mark_finished();
    static_cast<void>(drain_deliveries());
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::retire_finished_jobs  (finished jobs with nothing waiting retire)
// -----------------------------------------------------------------------------
// 50K view: After each drain: every job the host is through with whose deliveries are all out
//   retires (retire_job), in queue order. A job whose first delivery still waits its turn stays.
// Detailed view: retire_job erases the job, so the index stays put after a retirement. A newer
//   job can retire before an older one that still waits.
// 5th-grade view: File away every finished folder that has nothing left to send.
// -----------------------------------------------------------------------------
void StreamingBurstDecoder::retire_finished_jobs()
{
    for (std::size_t index = 0U; index < mJobs.size();)
    {
        const auto job = mJobs[index];
        if (job->finished() && !job->deliveries_waiting())
        {
            retire_job(job); // erases it: the next job is at this index
            continue;
        }
        ++index;
    }
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::retire_job  (a job leaves the queue: counters, records, settle)
// -----------------------------------------------------------------------------
// 50K view: The end of a burst's completion: the job's counters fold into the class's, its
//   records become the class's last records (the second pass, the lane selection, the
//   selection outcome, last_job), it leaves the queue, and the sink hears burst_settled for its
//   burst.
// Detailed view: A job of the current burst sets mSettled, so settle_if_done does not settle the
//   burst again. Called from retire_finished_jobs, and from finish_jobs_now for a done job.
// 5th-grade view: Write the folder's results in the logbook, put it away, and ring the bell for
//   its message.
// -----------------------------------------------------------------------------
void StreamingBurstDecoder::retire_job(const std::shared_ptr<BurstCompletion>& job)
{
    fold_job_counters(mSelection, job->counters());
    mSecondPass = job->second_pass_outcome();
    mLaneSelection = job->lane_selection();
    mLastOutcome = job->selection_outcome();
    mLastJob = job;
    std::erase(mJobs, job);
    if (job->burst() == mBurst)
    {
        mSettled = true; // this settle is the burst's own
    }
    mSink.burst_settled(job->burst());
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::run_pending_jobs  (an inline host runs every runnable job now)
// -----------------------------------------------------------------------------
// 50K view: For a host with no completion thread (the board, the tests): every runnable job
//   runs here, on the caller's thread with the class's workspace, and is done, and the
//   deliveries drain. Returns whether any job ran.
// Detailed view: The loop runs until runnable_job returns none; a final drain follows.
// 5th-grade view: With no finishing desk, finish every ready folder yourself, right now.
// -----------------------------------------------------------------------------
bool StreamingBurstDecoder::run_pending_jobs()
{
    bool worked = false;
    while (auto job = runnable_job())
    {
        job->run(*mWorkspace);
        job_done(job);
        worked = true;
    }
    static_cast<void>(drain_deliveries());
    return worked;
}

// The records a host reads, here and in the two below: the oldest outstanding job's while one
// is there (as seeded, after its selection, or after its passes: the job publishes a copy at
// each point, so the decode thread reads them while it runs), else the class's own (the last
// retired job's, or the current burst's record from its begin: the route's skip, the pass off).
const SecondPassOutcome& StreamingBurstDecoder::second_pass_outcome() const noexcept
{
    return mJobs.empty() ? mSecondPass : mJobs.front()->second_pass_outcome();
}

const SelectionOutcome& StreamingBurstDecoder::selection_outcome() const noexcept
{
    return mJobs.empty() ? mLastOutcome : mJobs.front()->selection_outcome();
}

const LaneSelection& StreamingBurstDecoder::lane_selection() const noexcept
{
    return mJobs.empty() ? mLaneSelection : mJobs.front()->lane_selection();
}

// The current burst's output is held for the selection: by the live decoder while its windows
// run, then by its completion job until the job's selection has run.
bool StreamingBurstDecoder::holding_for_selection() const noexcept
{
    // The hold ends when the job's selection has run (its pass, if any, holds the product, not the windows).
    return mHoldForSelection || std::ranges::any_of(mJobs, [this](const auto& job) { return job->burst() == mBurst && job->selection_hold() && !job->selection_ran(); });
}

// The same for a long burst held for the second pass.
bool StreamingBurstDecoder::holding_for_second_pass() const noexcept
{
    return mHoldForSecondPass || std::ranges::any_of(mJobs, [this](const auto& job) { return job->burst() == mBurst && job->second_pass_hold() && !job->selection_ran(); });
}

// Any outstanding job, of any burst, has not run its selection yet (it waits for its audio, or
// its turn).
bool StreamingBurstDecoder::selection_pending() const noexcept
{
    return std::ranges::any_of(mJobs, [](const auto& job) { return !job->selection_ran(); });
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::selection_counters  (the counters, with the outstanding jobs' folded in)
// -----------------------------------------------------------------------------
// 50K view: The counters for a host's report: the class's own (the hand-offs, the deadlines,
//   the forced closures, the stop's) and the retired jobs', with every outstanding job's
//   counters so far folded into a copy. A job folds into the class's own for good when it
//   retires.
// Detailed view: A job's counters are its published copy (seeded, the selection's or the final
//   one), safe to read while the job runs.
// 5th-grade view: Add up the logbook and the folders still open.
// -----------------------------------------------------------------------------
SelectionCounters StreamingBurstDecoder::selection_counters() const noexcept
{
    auto counters = mSelection;
    for (const auto& job : mJobs)
    {
        fold_job_counters(counters, job->counters());
    }
    return counters;
}

// A job whose selection ran still has its second pass to run (the lanes' passes: below).
bool StreamingBurstDecoder::second_pass_pending() const noexcept
{
    return std::ranges::any_of(mJobs, [](const auto& job) { return job->selection_ran() && job->second_pass_pending() && !job->done(); });
}

// A job whose selection ran still has the lanes' passes to run.
bool StreamingBurstDecoder::lane_pass_pending() const noexcept
{
    return std::ranges::any_of(mJobs, [](const auto& job) { return job->selection_ran() && job->lane_pass_pending() && !job->done(); });
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::finish_jobs_now  (the host's stop: every first delivery now, the jobs let go)
// -----------------------------------------------------------------------------
// 50K view: The host stops, its completion thread already stopped: every outstanding job's
//   first delivery goes out now, the job's own where it made one, else main's product as it is
//   (the deadline's rule; an empty or rejected product sends nothing and claims nothing), in
//   burst order behind the older jobs' queued deliveries; then the jobs are let go and each
//   burst settled. Returns the bursts whose main product was offered at the stop. Nothing is
//   let go silently: what the sink still did not take is counted for the host's report.
// Detailed view: The passes (inline comment) measure progress in queued octets, not deliveries,
//   so a sink taking a few octets a call still drains everything. What is not taken after the
//   last pass is counted per burst (count_undelivered_at_stop). A done job then retires as
//   usual; one not done folds its counters and settles its burst, and its records are not kept.
//   A main product offered and not taken whole counts in the return and again among the
//   undelivered.
// 5th-grade view: Closing time: send every message's first copy in order, keep trying while the
//   door takes anything, write down what could not be sent, then close every folder.
// -----------------------------------------------------------------------------
std::size_t StreamingBurstDecoder::finish_jobs_now()
{
    // Passes in burst order while they move something (octets taken, or a burst's first offer
    // made): what is queued drains, then main's product goes for each burst whose first
    // delivery was never made, stopping at the first burst whose first delivery the sink has not
    // taken whole, so nothing newer passes it. What is still not taken is counted, in order.
    std::size_t delivered = 0U;
    for (;;)
    {
        const auto before = octets_queued();
        const auto offered = offer_at_stop(delivered);
        static_cast<void>(drain_in_order());
        if (offered == 0U && octets_queued() >= before)
        {
            break;
        }
    }
    count_undelivered_at_stop();
    while (!mJobs.empty())
    {
        auto job = mJobs.front();
        if (job->done())
        {
            retire_job(job);
            continue;
        }
        fold_job_counters(mSelection, job->counters());
        mSink.burst_settled(job->burst());
        mJobs.pop_front();
    }
    return delivered;
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::offer_at_stop  (one pass of the stop, in burst order)
// -----------------------------------------------------------------------------
// 50K view: One pass of finish_jobs_now: what is queued drains, then each burst whose first
//   delivery was never made gets main's product (an empty or rejected one closes its slot with
//   nothing sent); the pass stops at the first burst whose first delivery is not out. Returns
//   the bursts offered this pass, slots closed included; delivered counts the products offered.
// Detailed view: A burst whose deadline was not yet counted has it marked and counted here,
//   once. A job that holds the claim (its own copy queued) is not offered again, and the scan
//   stops at it unless its copy went out in the drain.
// 5th-grade view: Go down the line once, sending each message's first copy, and stop at the
//   first one the door would not take whole.
// -----------------------------------------------------------------------------
std::size_t StreamingBurstDecoder::offer_at_stop(std::size_t& delivered)
{
    std::size_t offered = 0U;
    static_cast<void>(drain_in_order());
    for (auto& job : mJobs)
    {
        if (first_out(*job))
        {
            continue;
        }
        if (!job->first_claimed() && !job->slot_closed())
        {
            if (!job->deadline_hit())
            {
                job->mark_deadline_hit();
                ++mSelection.completion_deadline_hits;
            }
            const auto& product = job->main_product();
            if (product.empty() || job->refused()) // nothing, or the no-message gate rejected the burst
            {
                job->close_first_slot(); // nothing follows a stop: the bursts after it may go
                ++offered;
                continue;
            }
            if (job->claim_first_delivery_for_main())
            {
                static_cast<void>(offer_first(*job, product)); // a copy not taken whole waits queued, in order
                ++delivered;
                ++offered;
            }
        }
        if (!first_out(*job))
        {
            break; // its first delivery is not taken: the bursts after it wait behind it
        }
    }
    return offered;
}

// The octets every outstanding job has queued: the stop's measure of progress.
std::size_t StreamingBurstDecoder::octets_queued()
{
    std::size_t octets = 0U;
    for (const auto& job : mJobs)
    {
        octets += job->octets_queued();
    }
    return octets;
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::count_undelivered_at_stop  (what the stop could not deliver)
// -----------------------------------------------------------------------------
// 50K view: At the stop's end, each burst whose first delivery was not made: the octets of its
//   first delivery the sink left queued, or main's product never offered behind an older
//   burst's copy the sink did not take. The host reports the two counters as a failure; nothing
//   is let go unseen.
// Detailed view: A burst the no-message gate rejected counts nothing (nothing of it was due), nor
//   does one whose slot is out or whose claim is taken with nothing queued. In the code,
//   refused is the octets still queued, not the gate.
// 5th-grade view: Write down every message whose first copy never got out, and how long it was.
// -----------------------------------------------------------------------------
void StreamingBurstDecoder::count_undelivered_at_stop()
{
    for (const auto& job : mJobs)
    {
        auto refused = job->first_octets_waiting();
        if (refused == 0U && !job->first_claimed() && !first_out(*job) && !job->refused())
        {
            refused = job->main_product().size();
        }
        if (refused != 0U)
        {
            ++mSelection.completion_stop_undelivered_bursts;
            mSelection.completion_stop_undelivered_octets += refused;
        }
    }
}

// The re-sampled buffer's size in samples, for the footprint report.
std::size_t StreamingBurstDecoder::second_pass_buffer_samples() const noexcept
{
    return mWorkspace->resampled.size();
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::fold_job_counters  (a job's counters into the class's)
// -----------------------------------------------------------------------------
// 50K view: How a job's counters join the class's: the counts are added, and the last burst's
//   figures and wall times are copied. Used at a job's retirement, at the stop, and on a copy
//   for selection_counters.
// Detailed view: The fields folded are the selection's, the lanes', the second pass's and the
//   no-message gate's. The completion counters (jobs, cut short, deadline hits, forced
//   closures, the most jobs outstanding, the stop's undelivered) are the class's own and are not
//   folded; dropped and second_pass_dropped are never counted.
// 5th-grade view: Copy a folder's tallies into the logbook: add the counts, and write down its
//   latest numbers.
// -----------------------------------------------------------------------------
void StreamingBurstDecoder::fold_job_counters(SelectionCounters& into, const SelectionCounters& job) noexcept
{
    into.selections += job.selections;
    into.whole_burst += job.whole_burst;
    into.streamed_early += job.streamed_early;
    into.last_windowed_figure = job.last_windowed_figure;
    into.last_whole_figure = job.last_whole_figure;
    into.last_windowed_octets = job.last_windowed_octets;
    into.last_whole_octets = job.last_whole_octets;
    into.lanes_compared += job.lanes_compared;
    into.lanes_incomplete += job.lanes_incomplete;
    into.lanes_identical += job.lanes_identical;
    into.lanes_by_screen += job.lanes_by_screen;
    into.lanes_by_agreement += job.lanes_by_agreement;
    into.lanes_by_eom += job.lanes_by_eom;
    into.lanes_unresolved += job.lanes_unresolved;
    into.lanes_single += job.lanes_single;
    into.lanes_strong += job.lanes_strong;
    into.lanes_consistent += job.lanes_consistent;
    into.lanes_both_suspect += job.lanes_both_suspect;
    into.lanes_exact_differ += job.lanes_exact_differ;
    into.lanes_extra_delivered += job.lanes_extra_delivered;
    into.lanes_passes += job.lanes_passes;
    into.lanes_pass_chosen += job.lanes_pass_chosen;
    into.lanes_screen_microseconds = job.lanes_screen_microseconds;
    into.lanes_pass_microseconds = job.lanes_pass_microseconds;
    into.lanes_whole_decodes += job.lanes_whole_decodes;
    into.lanes_whole_microseconds = job.lanes_whole_microseconds;
    into.second_pass_runs += job.second_pass_runs;
    into.second_pass_chosen += job.second_pass_chosen;
    into.second_pass_failed += job.second_pass_failed;
    into.completion_refused += job.completion_refused;
    into.completion_refused_octets += job.completion_refused_octets;
}

// ----------------------------------------------------------------------------- the capture gaps

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::capture_gap  (a capture gap in the burst: pause, stream, record)
// -----------------------------------------------------------------------------
// 50K view: The capture-gap event from the host, on the decode thread: the capture lost audio
//   at capture_sample. The schedule pauses until the relock; a held output streams from here
//   (the repair works on what has reached the DTE); the second lane leaves the burst (the repair
//   is the primary's alone); the live burst's pass 2 is skipped (no straight clock line fits a
//   capture with a gap); and the routes record the gap with the capture's estimate of the loss.
//   Returns the hold's release for the host's line.
// Detailed view: The lane is not read: a gap pauses the whole burst. Only a skip still unset
//   (none) or streamed becomes gap. A pass 2 a completion job already holds keeps its own
//   record (inline comment). The stream-early release leaves the burst without a completion
//   job.
// 5th-grade view: The recording skipped: stop reading, hand out what is in the drawer, send the
//   helper home, and tell the repair crew where the skip is.
// -----------------------------------------------------------------------------
HoldRelease StreamingBurstDecoder::capture_gap(LaneId /*lane*/, std::uint64_t capture_sample, std::uint32_t estimated_missing_frames)
{
    const auto release = stream_held_output(); // the repair works on what has reached the DTE
    // A pending pass 2 is not skipped: it is raised after the burst's end, where the routes record
    // no gap and nothing repairs, and the hole lies past the reference's span (9.1).
    if (mOptions.second_pass && (mSecondPass.skip == SecondPassSkip::none || mSecondPass.skip == SecondPassSkip::streamed))
    {
        mSecondPass.skip = SecondPassSkip::gap; // no straight clock line fits a capture with a gap
    }
    mCaptureGapPending = true;
    lane(LaneId::second).usable = false; // the gap repair is the primary's alone
    mRoutes.capture_gap(route_context(), capture_sample, estimated_missing_frames);
    return release;
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::capture_relock  (the relock after a gap: adjust the lane's stream, resume)
// -----------------------------------------------------------------------------
// 50K view: The relock event after a capture gap, on the decode thread. For the primary the
//   routes take it first: a validated relock (validation_wanted, the host's audio-thread
//   decision by receive_rules.hpp) stops the windows and arms the 75 bps route with the adaptive
//   stream's prefix at the gap. Then the lane's burst stream gains or loses the missing half
//   symbols at symbol_index, so its blocks line up with the transmitter's again, and the
//   schedule resumes. A position the stream cannot take disarms the windows.
// Detailed view: The tap index maps into the stream through buffer_first_symbol and the
//   virtual_half_symbol_offset this burst's earlier relocks left. A positive count inserts that
//   many zero half samples, a negative one erases that many; the offset follows. A lane not
//   buffering, or an index before the stream's origin, leaves the stream as it is. A position
//   that maps before the start or past the end, or an erasure past the end, clears mArmed (the
//   burst's windows, whichever lane's stream it was) and reports adjusted false. The gap's pause
//   ends either way, and the burst settles when nothing else is owed.
// 5th-grade view: After the skip, add blank space (or cut the doubled part) on the tape so the
//   pages line up again, then carry on reading.
// -----------------------------------------------------------------------------
RelockReport StreamingBurstDecoder::capture_relock(LaneId id, std::uint64_t symbol_index, std::uint64_t capture_sample, int missing_half_symbols, bool validation_wanted,
                                                   std::size_t adaptive_prefix_octets, std::uint64_t adaptive_prefix_fingerprint)
{
    RelockReport report{};
    if (id == LaneId::primary)
    {
        if (mAdaptiveHeld)
        {
            // A held 75 bps burst reaches the DTE through the class alone: what reached it
            // before the relock is what the class emitted, and a relock that arms the repair stops
            // the rest, as the receiver stopped its own.
            adaptive_prefix_octets = mEmittedPayload.size();
            adaptive_prefix_fingerprint = receive_prefix_fingerprint(mEmittedPayload);
            mAdaptiveDropAfterGap = mAdaptiveDropAfterGap || validation_wanted;
        }
        const auto notice = mRoutes.capture_relock(route_context(), capture_sample, missing_half_symbols, validation_wanted, adaptive_prefix_octets, adaptive_prefix_fingerprint);
        report.armed_75 = notice.armed_75;
        report.armed = notice.armed;
    }
    auto& current = lane(id);
    if (current.active && symbol_index >= current.buffer_first_symbol)
    {
        const auto raw_half = 2U * (symbol_index - current.buffer_first_symbol);
        const auto virtual_half = static_cast<std::int64_t>(raw_half) + current.virtual_half_symbol_offset;
        const auto missing = missing_half_symbols;
        if (virtual_half < 0 || static_cast<std::uint64_t>(virtual_half) > current.stream.size() ||
            (missing < 0 && static_cast<std::size_t>(-missing) > current.stream.size() - static_cast<std::size_t>(virtual_half)))
        {
            mArmed = false;
            report.adjusted = false;
        }
        else if (missing > 0)
        {
            current.stream.insert(current.stream.begin() + virtual_half, static_cast<std::size_t>(missing), IQSample{});
            current.virtual_half_symbol_offset += missing;
        }
        else if (missing < 0)
        {
            current.stream.erase(current.stream.begin() + virtual_half, current.stream.begin() + virtual_half - missing);
            current.virtual_half_symbol_offset += missing;
        }
    }
    mCaptureGapPending = false;
    settle_if_done();
    return report;
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::drop_lane  (a lane whose events were lost leaves the burst)
// -----------------------------------------------------------------------------
// 50K view: The host lost a lane's events (its ring overflowed, or its begin snapshot was
//   dropped): that lane sits the burst out. For the second lane its burst state is cleared
//   (reset_second), so it neither pairs nor keeps a product; nothing is done for the primary.
// Detailed view: A second lane cleared here has an empty product (windows 0), which the
//   completion job reads as never paired.
// 5th-grade view: The helper missed some pages, so it stops helping with this message.
// -----------------------------------------------------------------------------
void StreamingBurstDecoder::drop_lane(LaneId id) noexcept
{
    if (id == LaneId::second)
    {
        reset_second();
    }
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::stop_windows  (the windows stop before the finalize)
// -----------------------------------------------------------------------------
// 50K view: The burst's windows stop for good: a route delivered the burst's payload itself, or
//   gave the burst up (StopReason). Called from complete_audio when a route's report stops the
//   windows, or by a host of its own routes. The primary stops buffering, the burst counts as
//   finalized, the report carries the burst's two-lane counters, a held burst goes to its
//   completion job (once it has ended), and the burst settles when nothing else is owed. The
//   opposite of TurboBurstDecoder::finish, which decodes.
// Detailed view: No window is decoded or emitted here; the emitted prefix stands.
// 5th-grade view: The repair crew finished the message (or gave up), so the readers stop.
// -----------------------------------------------------------------------------
StopReport StreamingBurstDecoder::stop_windows(StopReason reason) noexcept
{
    StopReport report{};
    report.reason = reason;
    mArmed = false;
    lane(LaneId::primary).active = false;
    mFinalized = true;
    report.dual = take_dual_counters();
    decide_long_hold();
    settle_if_done();
    return report;
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::reset  (the live burst is discarded)
// -----------------------------------------------------------------------------
// 50K view: A host discards the live burst (a command overflow, a lost capture): its state, the
//   second lane's and the routes' are dropped. The lanes' history rings, the completion jobs
//   already queued and the counters stay. Returns the burst's two-lane counters; held_octets()
//   and gap_damaged() before the call say what was lost.
// Detailed view: The held output is cleared, not handed off, so a held burst discarded here gets
//   no completion job, and no burst_settled.
// 5th-grade view: Throw away the message being read, but keep the finished folders.
// -----------------------------------------------------------------------------
DualCounters StreamingBurstDecoder::reset() noexcept
{
    const auto dual = take_dual_counters();
    reset_burst();
    reset_second();
    mRoutes.reset();
    return dual;
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::reset_burst  (the live burst's state cleared, at a begin or a reset)
// -----------------------------------------------------------------------------
// 50K view: Clears what belongs to the live burst so the next one starts clean: the holds and
//   the held output, the pass's record and anchor, the primary's stream, blocks, carry, relock
//   offset and product, the schedule's flags and finalize state, the end, the tail, the emitted
//   prefix and the packer. The second lane is unpaired but keeps its stream (its own begin
//   resets it); the rings, the counters and the jobs stay. Called by the primary's begin, after
//   any hand-off, and by reset.
// Detailed view: The second lane's usable is cleared so the pairing is made again at this begin
//   (match_second), and the incumbent returns to the primary. begin sets mBurst, mPlan and the
//   begin sample. The finalize's view of the second lane, mFinalizeAvailable and mTailCapSample
//   are not cleared: begin_finalize and end set them before they are read.
// 5th-grade view: Wipe the desk clean for the next message, but leave the helper's own notes
//   alone.
// -----------------------------------------------------------------------------
void StreamingBurstDecoder::reset_burst() noexcept
{
    auto& primary = lane(LaneId::primary);
    mHoldForSelection = false;
    mHeldOutput.clear();
    mHeldFigure = WindowedFigure{};
    mHoldForSecondPass = false;
    mAdaptiveHeld = false;
    mAdaptiveDropAfterGap = false;
    mHeldMessageEnded = false;
    mPreambleSample.reset();
    mSecondPass = SecondPassOutcome{};
    lane(LaneId::second).usable = false;
    mIncumbent = ReceiveLane::primary;
    primary.active = false;
    primary.stream.clear();
    primary.completed_blocks = 0U;
    primary.virtual_half_symbol_offset = 0;
    primary.carry = BodyAdaptiveReceiver::CirChannelSeed{};
    mArmed = false;
    mFinalized = false;
    mFinalizeStarted = false;
    mCaptureGapPending = false;
    mNextEmitBlock = 0U;
    mEomReached = false;
    mEnded = false;
    mEnd = BurstEnd{};
    mEndLockedBlocks = 0U;
    mSettled = false;
    mSecondWaitExpired = false;
    mTailOnSecond = false;
    mFinalizeOnSecond = false;
    mFinalizeTailEnd = 0U;
    mFinalizeEomSeen = false;
    mEmittedPayload.clear();
    mPacker.reset();
    primary.product.reset();
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::append_lane_payload  (the second lane's stream payload, kept)
// -----------------------------------------------------------------------------
// 50K view: A host that runs the second receiver's stream with its own payload decode
//   (decode_payload: its DFE and Viterbi path) gives the decoded octets here, in order, before
//   the lane's end. With its own EOM the stream bounds the burst where the windows ran past
//   it, and the payload is a candidate of the completion job's selection
//   (LaneSource::second_stream). The primary's payload is the host's own delivery already, so
//   it is not kept.
// Detailed view: Appended to the lane's stream_payload, which the hand-off copies into the job
//   and the lane's next begin clears; the lane's end records whether it read the EOM.
// 5th-grade view: Keep the helper's own plain reading too, in case it is the one that got the
//   ending right.
// -----------------------------------------------------------------------------
void StreamingBurstDecoder::append_lane_payload(LaneId id, std::span<const std::uint8_t> octets)
{
    if (id != LaneId::second)
    {
        return;
    }
    auto& current = lane(id);
    current.stream_payload.insert(current.stream_payload.end(), octets.begin(), octets.end());
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::reset_second  (the second lane's burst state cleared)
// -----------------------------------------------------------------------------
// 50K view: Clears the second lane's burst: its product, stream payload, stream, blocks, end,
//   carry, pairing and relock offset. Called by the second lane's own begin, by drop_lane and by
//   reset. Its ring and snapshot stay (its begin sets the snapshot next).
// Detailed view: The hand-off copies the lanes when the primary's next begin arrives, so a
//   second-lane begin processed before it clears what a still-held burst's job would have
//   copied of this lane.
// 5th-grade view: The helper clears its own desk before its next message.
// -----------------------------------------------------------------------------
void StreamingBurstDecoder::reset_second() noexcept
{
    auto& second = lane(LaneId::second);
    second.product.reset();
    second.stream_payload.clear();
    second.stream_payload_eom = false;
    second.stream.clear();
    second.active = false;
    second.completed_blocks = 0U;
    second.ended = false;
    second.end_blocks = 0U;
    second.end_sample = 0U;
    second.carry = BodyAdaptiveReceiver::CirChannelSeed{};
    second.usable = false;
    second.virtual_half_symbol_offset = 0;
    second.paired_burst = BurstId{};
}

// The second lane's part of the held burst, kept for its job before the second receiver's
// begin of the next burst resets the lane (the hand-off is at the primary's begin, which the
// hosts feed after it). Only a lane paired with the held burst has a part; windows of the held
// burst still to run have no second lane from here, so its product is then incomplete unless
// its own EOM ended the message.
void StreamingBurstDecoder::hold_second_for_hand_off()
{
    const auto& second = lane(LaneId::second);
    if (!held() || second.paired_burst == BurstId{} || second.paired_burst != mBurst)
    {
        return;
    }
    auto& kept = mHeldSecond;
    kept.taken = true;
    kept.burst = mBurst;
    kept.product = second.product;
    if (mArmed && !mFinalized && kept.product.windows != 0U && !kept.product.message_ended)
    {
        kept.product.complete = false;
    }
    kept.snapshot = second.snapshot;
    const auto symbols = mFinalizeStarted ? std::min(mFinalizeSecondStreamSymbols, second.stream.size() / 2U) : second.stream.size() / 2U;
    kept.stream.assign(second.stream.begin(), second.stream.begin() + static_cast<std::ptrdiff_t>(2U * symbols));
    kept.first_body_symbol = second.first_body_symbol;
    kept.ended = second.ended;
    kept.end_blocks = second.end_blocks;
    kept.completed_blocks = second.completed_blocks;
    kept.end_sample = second.end_sample;
    kept.stream_payload = second.stream_payload;
    kept.stream_payload_eom = second.stream_payload_eom;
}

// The burst's two-lane counters, taken (left at zero) for a report.
DualCounters StreamingBurstDecoder::take_dual_counters() noexcept
{
    return std::exchange(mDual, DualCounters{});
}

// ----------------------------------------------------------------------------- what the host reads

// The lane takes part in the burst: the primary while its windows are armed, the second while
// paired (usable).
bool StreamingBurstDecoder::lane_in_burst(LaneId id) const noexcept
{
    return id == LaneId::primary ? mArmed : lane(id).usable;
}

// The lane's blocks: its end blocks once it has ended (only the second lane records an end of
// its own), else its completed blocks.
std::size_t StreamingBurstDecoder::completed_blocks(LaneId id) const noexcept
{
    const auto& current = lane(id);
    return current.ended ? current.end_blocks : current.completed_blocks;
}

// -----------------------------------------------------------------------------
// StreamingBurstDecoder::tapped_history_sample  (one retained T/2 sample of a tapped symbol)
// -----------------------------------------------------------------------------
// 50K view: For a host or a test: the lane's retained early (on_time false) or on-time sample of
//   a tapped symbol, as tapped (the raw ring order, not through the burst's timing alignment,
//   after any input gain); zero once the symbol has left the ring, or before it is tapped.
// Detailed view: The ring holds the last history_symbols symbols: indices from next_symbol -
//   history_symbols (or 0) up to next_symbol.
// 5th-grade view: Look up one old sound on the short loop, if it is still there.
// -----------------------------------------------------------------------------
IQSample StreamingBurstDecoder::tapped_history_sample(LaneId id, std::uint64_t symbol_index, bool on_time) const noexcept
{
    const auto& current = lane(id);
    const auto oldest = current.next_symbol > mOptions.history_symbols ? current.next_symbol - mOptions.history_symbols : 0U;
    if (symbol_index < oldest || symbol_index >= current.next_symbol)
    {
        return IQSample{};
    }
    return current.history[static_cast<std::size_t>(2U * symbol_index + (on_time ? 1U : 0U)) & history_mask()];
}

} // namespace modem::m110a

#endif // M110_BODY_RECEIVER_CIR_ENGINE
