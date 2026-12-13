// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// burst_completion - a held burst's completion as a job of its own: everything the class
// does after a held burst's windows are done (the whole-burst decode and the selection
// between it and the windows, the lanes' products and their screen, the whole decode over
// each lane, the passes from the candidates, the delivery order) runs on this object, built
// from the live decoder's state at the hand-off, so the next burst acquires at once and
// nothing of the old one is dropped.
//
// A job's life: StreamingBurstDecoder::hand_off builds it when the burst's windows are done
// (or when the next burst begins first), and a long burst's selection runs there at once.
// The job asks for the burst's capture window (request()); the host copies it in
// (take_audio) and runs the job (run) on a thread of its own, or inline, one job at a time.
// A job never touches the sink: its copies queue in the job (push_delivery), and the host
// drains them on its decode thread, oldest job first, through the sink as before
// (take_deliveries; requeue_front puts back what the sink did not take).
//
// The first delivery is claimed once (claim_first_delivery): by the job's first copy of the
// burst, or by the decoder when the job has not delivered first in time: at the burst's
// deadline (its last end plus the bound or twice its length on the air, whichever is
// longer), at a newer burst's deadline (a forced closure of this burst's slot) or at the
// host's stop. The decoder then sends main's product (the windows' output at the hand-off)
// as it is, where it has octets and the gate has not refused the burst, and every copy the
// job finds after the claim is an alternate. A burst with no sign of a message delivers
// nothing (the no-message gate).
// =============================================================================
#pragma once

#if M110_BODY_RECEIVER_CIR_ENGINE

#include "modem/common/convert.hpp"
#include "modem/common/types.hpp"
#include "modem/m110a/lane_product.hpp"
#include "modem/m110a/pass_end_watch.hpp"
#include "modem/m110a/reencode_screen.hpp"
#include "modem/m110a/streaming_burst_decoder.hpp"
#include "modem/m110a/two_pass_receiver.hpp"

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <vector>

namespace modem::m110a
{

class LaneStreamPass;

// A lane as the job sees it, copied at the hand-off (StreamingBurstDecoder::seed_lanes): its
// windowed product, its begin snapshot (mode, channel seed, preamble tail, taps, cursor,
// training frequency, delay spread), a copy of its T/2 stream (early and on-time samples per
// symbol; the second lane's bounded as the finalize read it) with its first body symbol in
// the stream's symbols, what it decoded of the burst (ended: its own end, or the tail's cap;
// end_blocks: the blocks that end counts, the locked ones unless its EOM ended it;
// completed_blocks), and its stream's own payload (its DFE and Viterbi path) with whether
// that payload ended at the stream's own EOM.
struct CompletionLane
{
    LaneProduct product{};
    BurstSnapshot snapshot{};
    std::vector<::modem::common::IQSample> stream;
    std::size_t first_body_symbol{};
    bool ended{};
    std::size_t end_blocks{};
    std::size_t completed_blocks{};
    std::vector<std::uint8_t> stream_payload;
    bool stream_payload_eom{};
};

// The scratch one job uses at a time (the host runs the jobs one after another): the
// re-sampled capture, pass 2's workspace, the screen's, the lanes' stream pass (configured
// when the host gives pass_stream), the bits of the no-EOM cut's search, and a decoder per
// lane for the whole decode over its symbols (the live lanes keep theirs for the next burst's
// windows). The decoder holds one for the jobs the host runs, and one of the decode thread's
// own for a long burst's selection at the hand-off.
struct CompletionWorkspace
{
    std::vector<float> resampled;
    TwoPassWorkspace two_pass{};
    ReencodeScreenWorkspace screen{};
    std::unique_ptr<LaneStreamPass> stream_pass{};
    std::vector<std::uint8_t> selection_bits;
    std::array<TurboWindowDecoder, 2> decoders{};

    CompletionWorkspace();
    ~CompletionWorkspace();
    CompletionWorkspace(const CompletionWorkspace&) = delete;
    CompletionWorkspace& operator=(const CompletionWorkspace&) = delete;
    CompletionWorkspace(CompletionWorkspace&&) = delete;
    CompletionWorkspace& operator=(CompletionWorkspace&&) = delete;
};

// One queued delivery: the burst's octets (index 0) or a candidate offered after them
// (index from 1, with what it is), as DecodeSink::octets / alternate_octets take them.
struct CompletionDelivery
{
    std::vector<std::uint8_t> octets;
    std::size_t index{};
    AlternateLabel label{};
};

// What the live decoder hands over (StreamingBurstDecoder::hand_off): the burst's id, plan and
// begin (capture samples), and its preamble's first sample where the tap placed it (pass 2 is
// anchored on it, or does not run); its end as the receiver reported it, or, when the next
// burst cut it short, an end at the blocks the primary completed (ended is true either way;
// only a test seeds a burst that did not end); end_locked_blocks, the decoder's end count (the
// locked blocks and the one the lock was lost in); gap_damaged (a capture gap pending or
// recorded, or a repair: no second pass); the hold it was under (the selection's for a short
// interleave, the second pass's for a long one); the windows' output held to the end with its
// figure and whether its message ended; the lanes' copies. second_pass_option, capture_enabled
// and lane_selection_option are not read: the job reads the class's options.
struct CompletionSeed
{
    BurstId burst{};
    BodyBlockPlan plan{};
    std::uint64_t begin_sample{};
    std::optional<std::uint64_t> preamble_sample{};
    bool ended{};
    BurstEnd end{};
    std::size_t end_locked_blocks{};
    bool gap_damaged{};
    bool hold_for_selection{};
    bool hold_for_second_pass{};
    bool second_pass_option{};
    bool capture_enabled{};
    bool lane_selection_option{};
    std::vector<std::uint8_t> held_output;
    WindowedFigure held_figure{};
    bool held_message_ended{};
    std::array<CompletionLane, 2> lanes{};
    SecondPassOutcome second_pass{}; // the burst's record so far (the skip set at its begin)
    std::uint64_t end_last_sample{}; // the burst's last end: the second lane's own, or the primary's
    std::uint64_t deadline_sample{}; // 0: no deadline, else end_last_sample plus the bound
    AudioRequest request{};          // the burst's capture window the job decodes from
};

// One pass's clock reading into the burst's record: the last reading stands as the pass's
// figures, and the readings over every pass accumulate for the no-message gate (any converged,
// the most windows); the reference's offset in capture samples.
void record_pass_clock(SecondPassOutcome& outcome, const ClockEstimate& clock, std::uint64_t window_first_sample) noexcept;

// One held burst's completion: built at the hand-off, run once on the host's thread, drained
// by the host's decode thread (the file's header gives the job's life).
class BurstCompletion
{
public:
    // The job from the decoder's hand-off; the class's options are held by reference.
    BurstCompletion(CompletionSeed seed, const StreamingBurstDecoderOptions& options);

    [[nodiscard]] BurstId burst() const noexcept { return mBurst; }
    // In capture samples, 0 for none: the burst's last end plus the bound or twice its length on
    // the air, whichever is longer (completion_deadline_sample). The decoder's tick reads it.
    [[nodiscard]] std::uint64_t deadline_sample() const noexcept { return mDeadlineSample; }
    // The burst's ends in capture samples: the primary's (its loss of lock or EOM) and the last lane's.
    [[nodiscard]] std::uint64_t end_primary_sample() const noexcept { return mEnd.capture_sample; }
    [[nodiscard]] std::uint64_t end_last_sample() const noexcept { return mEndLastSample; }
    // The capture window the job decodes from (kind selection): the decoder's audio_request
    // asks for the oldest job's until the host serves it. While a held 75 bps burst's end
    // watch runs, its next step's window instead (kind second_pass_watch).
    [[nodiscard]] const AudioRequest& request() const noexcept { return watching() ? mWatchRequest : mRequest; }
    // The end watch of a held 75 bps burst with no EOM (pass_end_watch.hpp): started
    // by the decoder at the hand-off when the pass is armed, fed the host's copy of each step
    // (watch_step), and capped at the next burst's preamble (cap_watch). sequence numbers the
    // request that follows, so the host arms its wait for it. When the watch ends, the job's
    // window runs to the transmission's end plus the tail.
    void start_watch(std::uint64_t preamble_start, std::uint64_t cap_sample, std::uint32_t sequence) noexcept;
    void watch_step(std::span<const float> audio, const CaptureWindow& window, std::uint32_t sequence) noexcept;
    void cap_watch(std::uint64_t sample, std::uint32_t sequence) noexcept;
    [[nodiscard]] bool watching() const noexcept { return mWatch && mWatch->active(); }
    // A held 75 bps burst's octets that reach the decoder after its end (the receiver ends
    // the burst at its EOM, then flushes the payload): they join the product, and main's copy,
    // while the job has not taken its audio. False once it has, or when it is done.
    [[nodiscard]] bool extend_product(std::span<const std::uint8_t> octets);
    // A watch whose window the host has not served yet: a new burst's begin still bounds it.
    [[nodiscard]] bool watch_open() const noexcept { return mWatch.has_value() && !mHasAudio; }
    // -------------------------------------------------------------------------
    // BurstCompletion::take_for_run  (the host's one claim to run the job)
    // -------------------------------------------------------------------------
    // 50K view: StreamingBurstDecoder::runnable_job hands a job out to be run only through this
    //   claim, so the job runs once whichever host thread looks for work.
    // Detailed view: An atomic exchange of mRunning to true (acquire-release): true for the one
    //   caller that found it false. runnable_job asks only of a job with its audio and not done.
    // 5th-grade view: The first worker to grab the ticket does the job; everyone after finds the
    //   ticket gone.
    // -------------------------------------------------------------------------
    [[nodiscard]] bool take_for_run() noexcept { return !mRunning.exchange(true, std::memory_order_acq_rel); }

    // The audio the job decodes from: the host's copy of the burst's capture window (one
    // lead before the begin to the tail past the last end, half a second more after an EOM),
    // swapped in. Once, before run().
    void take_audio(std::vector<float>& audio, const CaptureWindow& window) noexcept;
    // The audio is in (the job is runnable); the passes are done and the final records published.
    [[nodiscard]] bool has_audio() const noexcept { return mHasAudio; }
    [[nodiscard]] bool done() const noexcept { return mDone.load(std::memory_order_acquire); }

    // The completion, on whatever thread the host runs it: the selection (unless it ran at
    // the hand-off), then the passes it arms, on the audio taken. Queues the deliveries. Once.
    void run(CompletionWorkspace& workspace);
    // The same in two halves (the hand-off of a long burst, an inline host, or a test that
    // looks between them): the selection, then the passes it armed.
    void run_selection(CompletionWorkspace& workspace);
    void run_passes(CompletionWorkspace& workspace);
    // The selection half has run and its records are published.
    [[nodiscard]] bool selection_ran() const noexcept { return mSelectionRan.load(std::memory_order_acquire); }
    // After the selection: a second pass (or the lanes' passes) is still to run.
    [[nodiscard]] bool second_pass_pending() const noexcept { return records().second_pass_pending; }
    [[nodiscard]] bool lane_pass_pending() const noexcept { return records().lane_pass_pending; }
    // A test's hand: the capture window's flags the passes read (a truncated or dropped copy).
    void override_window(const CaptureWindow& window) noexcept { mWindow = window; }
    void drop_audio() noexcept { mAudio.clear(); }
    // A test's hand: a copy offered as the job offers its own (first: the burst's octets while the
    // claim is free, else an alternate), so a case can order it against the host's claim.
    void offer_copy(std::span<const std::uint8_t> octets, bool first) { push_delivery(octets, first, AlternateLabel{}); }

    // -------------------------------------------------------------------------
    // BurstCompletion::claim_first_delivery  (the burst's first delivery, claimed once)
    // -------------------------------------------------------------------------
    // 50K view: The one decision of which copy goes out as the burst's octets. The job takes it
    //   with its first copy (push_delivery, on the thread that runs it). The decoder takes it on
    //   the decode thread when the job has not: at the burst's deadline or at the stop when
    //   main's product has octets and the job has not refused the burst, and at a newer burst's
    //   deadline (a forced closure) whatever the product. True when this call claimed it; a
    //   decoder that claimed it sends main's product as it is where there is one to send, and
    //   every later copy the job finds is an alternate.
    // Detailed view: An atomic exchange of mFirstClaimed to true (acquire-release), so the two
    //   threads cannot both win. The forced closure claims first and closes the slot only when
    //   it won (StreamingBurstDecoder::close_slot), so a copy the job claimed and queued a
    //   moment earlier keeps holding the bursts after it. The product the decoder sends is what
    //   the windows held at the hand-off (main_product()).
    // 5th-grade view: Only one copy may wear the "this is the message" badge, and once someone
    //   has grabbed it, it cannot be grabbed again.
    // -------------------------------------------------------------------------
    [[nodiscard]] bool claim_first_delivery() noexcept { return !mFirstClaimed.exchange(true, std::memory_order_acq_rel); }
    // The claim for main's product (the deadline, a closed slot, the stop): true when this call
    // claimed the first delivery, and then main's product is recorded as sent, in one step under
    // the job's lock, so a job's copy equal to it is not offered again. A claim the job took
    // first leaves the record clear: the job's copies, main's among them, are the burst's.
    [[nodiscard]] bool claim_first_delivery_for_main();
    [[nodiscard]] bool first_claimed() const noexcept { return mFirstClaimed.load(std::memory_order_acquire); }
    // The decoder's deadline, a forced closure or the stop reached the job (set by the decoder,
    // whether or not it sent anything); push_delivery then drops a copy equal to main's product.
    [[nodiscard]] bool deadline_hit() const noexcept { return mDeadlineHit.load(std::memory_order_acquire); }
    void mark_deadline_hit() noexcept { mDeadlineHit.store(true, std::memory_order_release); }
    // The windows' output at the hand-off: the copy the decoder sends when it holds the claim.
    [[nodiscard]] const std::vector<std::uint8_t>& main_product() const noexcept { return mMainProduct; }
    // The no-message gate: the job refused the burst's deliveries;
    // the host's deadline, closure and stop then send nothing of main's product for it either.
    // It reads the published records, so a deadline that fell before the job published its
    // refusal had sent main's product already.
    [[nodiscard]] bool refused() const noexcept { return records().second_pass.refused; }

    // The deliveries queued so far, taken in order (the host's drain, on its decode thread),
    // and whether any wait.
    void take_deliveries(std::vector<CompletionDelivery>& out);
    [[nodiscard]] bool deliveries_waiting();
    // The octets of the burst's first delivery still queued (not taken by the sink so far, or
    // not offered yet behind an older burst), the deliveries queued, and every octet queued.
    [[nodiscard]] std::size_t first_octets_waiting();
    [[nodiscard]] std::size_t deliveries_queued();
    [[nodiscard]] std::size_t octets_queued();
    // Deliveries the sink did not take, back in the queue in their order, `after` places from its head.
    void requeue_front(std::vector<CompletionDelivery>& front, std::size_t after = 0U);

    // The decode thread's marks: the host is through with the job (job_done), its first
    // delivery went to the sink (the job's own, the deadline's or the stop's), and its
    // first-delivery slot was closed without one (a newer burst's deadline, or the stop).
    void mark_finished() noexcept { mFinished = true; }
    [[nodiscard]] bool finished() const noexcept { return mFinished; }
    void mark_first_delivered() noexcept { mFirstDelivered = true; }
    [[nodiscard]] bool first_delivered() const noexcept { return mFirstDelivered; }
    void close_first_slot() noexcept { mSlotClosed = true; }
    [[nodiscard]] bool slot_closed() const noexcept { return mSlotClosed; }

    // The records: the selection's outcome, the second pass's, the lanes', and the counters
    // this job adds. Safe on any thread while the job runs: as seeded until the selection
    // has run, then as it left them, then as the passes left them once done.
    [[nodiscard]] const SelectionOutcome& selection_outcome() const noexcept { return records().outcome; }
    [[nodiscard]] const SecondPassOutcome& second_pass_outcome() const noexcept { return records().second_pass; }
    [[nodiscard]] const LaneSelection& lane_selection() const noexcept { return records().lane_selection; }
    [[nodiscard]] const SelectionCounters& counters() const noexcept { return records().counters; }
    [[nodiscard]] std::size_t held_octets() const noexcept { return mHeldOutput.size(); }
    [[nodiscard]] bool selection_hold() const noexcept { return mSelectionHold; }
    [[nodiscard]] bool second_pass_hold() const noexcept { return mSecondPassHold; }

private:
    // The selection's slots: the two lanes' products (0, 1), the arbitrated windows (2), the
    // whole decode over each lane (3, 4), lane B's stream payload (5).
    static constexpr std::size_t lane_count = 2U;
    static constexpr std::size_t lane_product_count = 2U * lane_count + 2U;
    static constexpr std::size_t lane_whole_slot = lane_count + 1U;
    static constexpr std::size_t lane_stream_slot = 2U * lane_count + 1U;

    // A candidate kept for delivery after the product, with what it is.
    struct ExtraCandidate
    {
        std::vector<std::uint8_t> octets;
        AlternateLabel label{};
    };

    // The records a host reads, copied from the job's own members at the two points it
    // publishes (the selection's end, the passes' end); a reader never touches the members
    // the running job writes.
    struct Records
    {
        SelectionOutcome outcome{};
        SecondPassOutcome second_pass{};
        LaneSelection lane_selection{};
        SelectionCounters counters{};
        bool second_pass_pending{};
        bool lane_pass_pending{};
    };

    // One of the lanes' passes: its reference copy (a view of a slot or of the product), its
    // source, whether the reference's message ended, and what the pass decoded.
    struct LanePass
    {
        std::span<const std::uint8_t> reference{};
        LaneSource source{};
        bool message_complete{};
        bool ran{};
        std::vector<std::uint8_t> payload;
        PassFigure figure{};
        AgreementCount count{};
    };

    // The job's lanes; its records (published copies them, records returns the newest
    // published); whether a hold is still set.
    [[nodiscard]] CompletionLane& lane(LaneId id) noexcept;
    [[nodiscard]] const CompletionLane& lane(LaneId id) const noexcept;
    [[nodiscard]] Records published() const noexcept;
    [[nodiscard]] const Records& records() const noexcept;
    [[nodiscard]] bool held() const noexcept { return mHoldForSelection || mHoldForSecondPass; }
    // The delivery side: the burst's own copy, a candidate after it, and the queue both go into
    // behind the no-message gate and the first-delivery claim.
    std::size_t emit(std::span<const std::uint8_t> octets);
    void alternate(std::span<const std::uint8_t> octets, const AlternateLabel& label);
    void push_delivery(std::span<const std::uint8_t> octets, bool first, const AlternateLabel& label);
    // The no-message gate and its record, once per burst.
    [[nodiscard]] bool no_message_evidence() const noexcept;
    void refuse_delivery(std::size_t octets) noexcept;
    // What a lane-selection candidate is, for its alternate's label.
    [[nodiscard]] AlternateLabel label_of(std::size_t candidate) const noexcept;
    // What the product is, for its alternate after a rule C tie.
    [[nodiscard]] AlternateLabel product_label() const noexcept;
    // The receiver's message end, and the no-EOM cut in octets.
    [[nodiscard]] std::uint64_t receiver_message_bits() const noexcept;
    [[nodiscard]] std::size_t receiver_bound_octets() const noexcept;
    // A whole decode's request over a lane's copied stream; a lane's on-time body symbols.
    void make_job(LaneId id, const WindowSpan& window, TurboWindowRequest& request) const noexcept;
    void lane_on_time_symbols(LaneId id, std::vector<::modem::common::IQSample>& out) const;
    // The lanes' selection at the burst's end: its slots, the whole decode over each lane, the
    // passes it arms, its counters, and its other candidates as alternates.
    void select_lane_products();
    void keep_lane_products();
    void whole_lane_decodes();
    [[nodiscard]] bool whole_lane_decode(LaneId id, std::size_t slot);
    void arm_lane_passes();
    void count_lane_selection() noexcept;
    void deliver_extra_candidates(std::span<const std::uint8_t> delivered, std::span<const std::uint8_t> also_delivered = {});
    // The single pass's deliveries by rule C, the other copy after a tie that differs.
    void deliver_rule_c(std::span<const std::uint8_t> second_payload, const PassFigure& second_figure);
    // The selection half: a short burst's whole decode against the windows, the no-EOM cut, the
    // product with its figures, the pass's gate, and the product delivered or the pass armed.
    [[nodiscard]] SelectionOutcome complete_selection(std::span<const float> burst_audio, const CaptureWindow& window);
    bool bound_whole_payload(std::vector<std::uint8_t>& payload, bool eom_found);
    [[nodiscard]] PassFigure held_figure() const noexcept;
    void record_product(std::vector<std::uint8_t>& payload, const PassFigure& figure, const AgreementCount& count, bool whole_burst, bool message_complete);
    [[nodiscard]] SecondPassSkip second_pass_skip(bool has_agreement) const noexcept;
    void deliver_or_arm(bool has_agreement);
    void deliver_product();
    // The passes half: the single second pass, or the lanes' passes from each reference (batch
    // or held stream), their selection and its order delivered.
    [[nodiscard]] SecondPassOutcome complete_second_pass(std::span<const float> burst_audio, const CaptureWindow& window);
    void run_lane_pass(std::span<const float> burst_audio, const CaptureWindow& window, LanePass& pass);
    void run_stream_pass(std::span<const float> resampled, LanePass& pass);
    void run_lane_passes(std::span<const float> burst_audio, const CaptureWindow& window, std::size_t best, std::array<LanePass, 3>& passes);
    [[nodiscard]] SecondPassOutcome complete_lane_passes(std::span<const float> burst_audio, const CaptureWindow& window);
    [[nodiscard]] bool record_product_pass(const LanePass& pass);
    void deliver_lane_order(std::span<const LaneCandidate> candidates);

    const StreamingBurstDecoderOptions& mOptions;
    // The workspace of the call that runs (run_selection or run_passes), null between calls.
    CompletionWorkspace* mWorkspacePointer{};
    [[nodiscard]] CompletionWorkspace& workspace() noexcept { return *mWorkspacePointer; }

    BurstId mBurst{};
    BodyBlockPlan mPlan{};
    std::uint64_t mBeginSample{};
    std::optional<std::uint64_t> mPreambleSample{};
    bool mEnded{};
    BurstEnd mEnd{};
    std::size_t mEndLockedBlocks{};
    bool mGapDamaged{};
    std::array<CompletionLane, lane_count> mLanes{};
    std::uint64_t mEndLastSample{};
    std::uint64_t mDeadlineSample{};
    AudioRequest mRequest{};
    // A held 75 bps burst's end watch and its next step's request; none for every other burst.
    std::optional<PassEndWatch> mWatch;
    AudioRequest mWatchRequest{};
    std::uint64_t mWindowBaseLast{}; // the window's end the hand-off set: the watch never shortens it
    void finish_watch(const PassEndWatch& watch, std::uint32_t sequence) noexcept;
    // The host's claim to run the job (take_for_run).
    std::atomic<bool> mRunning{false};

    std::vector<float> mAudio;
    CaptureWindow mWindow{};
    bool mHasAudio{};
    std::atomic<bool> mDone{false};
    std::atomic<bool> mSelectionRan{false};
    Records mSeededRecords{};    // before the selection: the burst's record so far, nothing counted
    Records mSelectionRecords{}; // written once, before mSelectionRan's release
    Records mDoneRecords{};      // written once, before mDone's release
    bool mSelectionHold{};       // the hold the job came with
    bool mSecondPassHold{};

    // The held output and the selection.
    bool mHoldForSelection{};
    std::vector<std::uint8_t> mHeldOutput;
    WindowedFigure mHeldFigure{};
    bool mHeldMessageEnded{};
    SelectionOutcome mOutcome{};
    SelectionCounters mCounters{};

    // The second pass and the product it would replace.
    bool mHoldForSecondPass{};
    std::vector<std::uint8_t> mProduct;
    PassFigure mProductFigure{};
    AgreementCount mProductCount{};
    bool mProductMessageComplete{};
    bool mSecondPassPending{};
    SecondPassOutcome mSecondPass{};

    // The two-lane selection.
    LaneSelection mLaneSelection{};
    std::vector<ExtraCandidate> mExtraCandidates;
    std::size_t mLaneBest{};
    bool mLanePassPending{};
    std::array<std::vector<std::uint8_t>, lane_product_count> mLaneProducts{};
    std::array<PassFigure, lane_product_count> mLaneFigures{};
    std::array<AgreementCount, lane_product_count> mLaneCounts{};
    std::array<bool, lane_product_count> mLaneMessageEnded{};
    std::array<bool, lane_product_count> mLaneComplete{};
    WindowedFigure mMixedFigure{};
    std::array<WindowedFigure, lane_count> mLaneWholeFigures{};
    WindowedFigure mLaneStreamFigure{};
    // The lanes' on-time body symbols for the screen: the job's own, since a long burst's
    // selection runs at the hand-off on one workspace and its passes on another.
    std::array<std::vector<::modem::common::IQSample>, lane_count> mLaneOnTime{};
    // The stream pass's clock-corrected symbols (lane_stream_pass): the screen's third stream at the passes.
    std::vector<::modem::common::IQSample> mPassStreamSymbols;
    LaneSymbols mPassStreamLane{};

    // The deliveries (under mMutex: the job's thread queues, the decode thread drains) and the
    // first delivery's claim.
    std::mutex mMutex;
    std::vector<CompletionDelivery> mDeliveries;
    std::vector<std::uint8_t> mMainProduct; // the windows' output at the hand-off: the deadline's delivery
    std::atomic<bool> mFirstClaimed{false};
    std::atomic<bool> mDeadlineHit{false};
    bool mMainSent{}; // main's product went out as the first delivery (under mMutex)
    std::size_t mAlternateIndex{};
    bool mFinished{};       // the decode thread's
    bool mFirstDelivered{}; // the decode thread's
    bool mSlotClosed{};     // the decode thread's
};

} // namespace modem::m110a

#endif // M110_BODY_RECEIVER_CIR_ENGINE
