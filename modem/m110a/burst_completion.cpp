// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#include "modem/m110a/burst_completion.hpp"

#if M110_BODY_RECEIVER_CIR_ENGINE

#include "modem/m110a/capture_decode_options.hpp"
#include "modem/m110a/lane_stream_pass.hpp"
#include "modem/m110a/receive_prefix_fingerprint.hpp"
#include "modem/m110a/serial_burst_capture.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <utility>

namespace modem::m110a
{

namespace
{

constexpr unsigned bits_per_octet = 8U;

// The no-message gate's agreement bound: a fair coin's agreement, and
// the margin over it in units of 1 / sqrt(n) (refusal_bound).
constexpr float chance_agreement = 0.5F;
constexpr float chance_margin = 2.0F; // four standard deviations of a fair coin's mean over n bits, 0.5 / sqrt(n), is 2 / sqrt(n)

// -----------------------------------------------------------------------------
// refusal_bound  (the agreement under which a product reads as noise)
// -----------------------------------------------------------------------------
// 50K view: The no-message gate's line: a product whose re-encode
//   agreement over n compared bits is under it reads as a fair coin would, to four standard
//   deviations. no_message_evidence compares the product's agreement with it, and
//   refuse_delivery records it beside the refusal for the host's burst line.
// Detailed view: Returns 0.5 + 2 / sqrt(n). Decisions re-encoded from noise agree with the
//   received hard decisions on half the bits, and the mean over n bits has a standard deviation
//   of 0.5 / sqrt(n); four of them is 2 / sqrt(n). The line is 0.519 at 11520 bits and 0.537 at
//   2880; a weak real burst reads 0.6 or more. Its callers pass n > 0: the gate returns before
//   it when nothing was counted.
// 5th-grade view: A coin lands heads about half the time. A copy whose re-check agrees with what
//   was heard only about half the time, plus a sliver that shrinks the more bits there are, is
//   no better than coin flips.
// -----------------------------------------------------------------------------
[[nodiscard]] float refusal_bound(std::size_t counted) noexcept
{
    return chance_agreement + chance_margin / std::sqrt(::modem::common::as_real(counted));
}

} // namespace

// -----------------------------------------------------------------------------
// record_pass_clock  (one pass's transmit-clock reading, into the burst's record)
// -----------------------------------------------------------------------------
// 50K view: Each pass 2 reads the transmit clock against its own reference (each lane's pass,
//   then the product's). The last reading stands as the burst's clock figures; the readings
//   over every pass accumulate for the no-message gate (no_message_evidence).
// Detailed view: Copies the ratio's error in ppm, the quality, the windows and the converged
//   flag; clock_windows_any keeps the most windows any reading stacked and clock_converged_any
//   is true once any reading converged. reference_offset goes from the window's own count to
//   capture samples: the window's first sample plus the clock's offset of the reference's first
//   live sample into the window.
// 5th-grade view: Write down what each pass measured. The last one is the answer; if any pass
//   found the clock, that counts as a sign there was a message.
// -----------------------------------------------------------------------------
void record_pass_clock(SecondPassOutcome& outcome, const ClockEstimate& clock, std::uint64_t window_first_sample) noexcept
{
    outcome.clock_error_ppm = clock.ratio.error_ppm();
    outcome.clock_quality = clock.quality;
    outcome.clock_windows = clock.windows;
    outcome.clock_converged = clock.converged;
    outcome.clock_windows_any = std::max(outcome.clock_windows_any, clock.windows);
    outcome.clock_converged_any = outcome.clock_converged_any || clock.converged;
    outcome.reference_offset = ::modem::common::to_offset(window_first_sample) + clock.reference_offset;
}

// Defined here, where LaneStreamPass is a complete type, for the unique_ptr that owns it.
CompletionWorkspace::CompletionWorkspace() = default;
CompletionWorkspace::~CompletionWorkspace() = default;

// -----------------------------------------------------------------------------
// BurstCompletion::BurstCompletion  (the job, built from the live decoder's hand-off)
// -----------------------------------------------------------------------------
// 50K view: StreamingBurstDecoder::hand_off builds the job on the decode thread when a held
//   burst's windows are done (or the next burst begins first), and frees its live state for the
//   next burst at once. Everything the job decodes and delivers comes from this seed, the
//   class's options (held by reference) and the audio the host copies in later (take_audio).
// Detailed view: The lanes and the held output are moved in, not copied. mMainProduct copies
//   the held output as it stands: the windows' output at the hand-off, the copy the decoder sends
//   when it takes the first delivery (the burst's deadline, a forced closure, the stop). The
//   holds are kept twice: mSelectionHold and mSecondPassHold as the job came (the decoder's
//   holding_for_selection and holding_for_second_pass read them until the selection has run),
//   mHoldForSelection and mHoldForSecondPass cleared as the job runs. The seeded records carry
//   the burst's second-pass record so far (its skip, set at the begin), so a host that reads the
//   job before its selection sees the burst's state with nothing counted.
// 5th-grade view: The live decoder packs everything about the finished burst into a box and
//   hands the box over, so it can listen for the next burst right away.
// -----------------------------------------------------------------------------
BurstCompletion::BurstCompletion(CompletionSeed seed, const StreamingBurstDecoderOptions& options)
    : mOptions(options), mBurst(seed.burst), mPlan(seed.plan), mBeginSample(seed.begin_sample), mPreambleSample(seed.preamble_sample), mEnded(seed.ended), mEnd(seed.end),
      mEndLockedBlocks(seed.end_locked_blocks), mGapDamaged(seed.gap_damaged), mLanes(std::move(seed.lanes)), mEndLastSample(seed.end_last_sample), mDeadlineSample(seed.deadline_sample),
      mRequest(seed.request), mSelectionHold(seed.hold_for_selection), mSecondPassHold(seed.hold_for_second_pass), mHoldForSelection(seed.hold_for_selection), mHeldOutput(std::move(seed.held_output)),
      mHeldFigure(seed.held_figure), mHeldMessageEnded(seed.held_message_ended), mHoldForSecondPass(seed.hold_for_second_pass), mSecondPass(seed.second_pass),
      mMainProduct(mHeldOutput) // the windows' output as main delivers it: the deadline's copy
{
    mSeededRecords.second_pass = mSecondPass;
}

// The job's copy of a lane, by its id (primary, second).
CompletionLane& BurstCompletion::lane(LaneId id) noexcept
{
    return ::modem::common::at(mLanes, ::modem::common::to_offset(std::to_underlying(id)));
}

const CompletionLane& BurstCompletion::lane(LaneId id) const noexcept
{
    return ::modem::common::at(mLanes, ::modem::common::to_offset(std::to_underlying(id)));
}

// The job's records as they stand, copied for publishing on the thread that runs it (at the
// selection's end and at the passes' end).
BurstCompletion::Records BurstCompletion::published() const noexcept
{
    return Records{mOutcome, mSecondPass, mLaneSelection, mCounters, mSecondPassPending, mLanePassPending};
}

// -----------------------------------------------------------------------------
// BurstCompletion::records  (the newest records published, safe on any thread)
// -----------------------------------------------------------------------------
// 50K view: Every record a host reads of a job (the outcomes, the lane selection, the
//   counters, the pass flags, refused()) comes through here, on the decode thread, while the job
//   may be running on the host's completion thread. It returns a copy no thread writes again.
// Detailed view: Three copies, each written once before the flag that names it is released:
//   mSeededRecords at construction, mSelectionRecords before mSelectionRan, mDoneRecords before
//   mDone. The newest flag acquired picks the copy, so a reader never touches the members the
//   running job writes; the decode thread had read them while the completion thread wrote them
//  .
// 5th-grade view: The job posts a finished page on the board at two moments; anyone who looks
//   reads the newest posted page, never the one still being written.
// -----------------------------------------------------------------------------
const BurstCompletion::Records& BurstCompletion::records() const noexcept
{
    if (mDone.load(std::memory_order_acquire))
    {
        return mDoneRecords;
    }
    return mSelectionRan.load(std::memory_order_acquire) ? mSelectionRecords : mSeededRecords;
}

// -----------------------------------------------------------------------------
// BurstCompletion::take_audio  (the host's copy of the burst's capture window, swapped in)
// -----------------------------------------------------------------------------
// 50K view: StreamingBurstDecoder::complete_audio calls it on the decode thread when the host
//   serves the job's request (request(), matched by its sequence). From here the job is
//   runnable; the selection and every pass decode this one copy.
// Detailed view: The host's vector is swapped in, so the audio is not copied again, and left
//   empty. The window's flags (truncated, dropped) are kept with it: the whole-burst decode and
//   the passes run only on a window with neither flag set. Called once, before run().
// 5th-grade view: The host hands over the recording of the burst, and the job keeps it.
// -----------------------------------------------------------------------------
void BurstCompletion::take_audio(std::vector<float>& audio, const CaptureWindow& window) noexcept
{
    mAudio.swap(audio);
    audio.clear();
    mWindow = window;
    mHasAudio = true;
}

// -----------------------------------------------------------------------------
// BurstCompletion::start_watch  (a held 75 bps burst's end watch, from the hand-off)
// -----------------------------------------------------------------------------
// 50K view: The decoder starts it when a held 75 bps burst that ended with no EOM has its pass
//   armed: the receiver's end may be pass 1's release, not the transmission's end, and
//   pass 2 needs the rest of the burst. Until the watch ends, request() is its next step.
// Detailed view: The watch runs from the burst's last end, capped at cap_sample. One that ends
//   at once (no room before the cap) leaves the window as it was, with a fresh sequence.
// 5th-grade view: Before fetching the recording, find out where the message really ended.
// -----------------------------------------------------------------------------
void BurstCompletion::start_watch(std::uint64_t preamble_start, std::uint64_t cap_sample, std::uint32_t sequence) noexcept
{
    auto& watch = mWatch.emplace(preamble_start, mEndLastSample, cap_sample);
    mWindowBaseLast = mRequest.last_sample;
    mSecondPass.watched = true;
    if (watch.active())
    {
        mWatchRequest = watch.request(sequence);
        return;
    }
    finish_watch(watch, sequence);
}

// -----------------------------------------------------------------------------
// BurstCompletion::watch_step  (the host's copy of one watch step)
// -----------------------------------------------------------------------------
// 50K view: StreamingBurstDecoder::complete_audio hands the job each copy its watch asked for;
//   the watch reads it and asks for its next step, or ends and sets the job's window.
// Detailed view: A copy for a job not watching is ignored. sequence numbers whichever request
//   follows: the watch's next step, or the job's window once the watch is over.
// 5th-grade view: Listen to the bit of recording that came back, then ask for the next one.
// -----------------------------------------------------------------------------
void BurstCompletion::watch_step(std::span<const float> audio, const CaptureWindow& window, std::uint32_t sequence) noexcept
{
    if (!mWatch || !mWatch->active())
    {
        return;
    }
    auto& watch = *mWatch;
    watch.observe(audio, window);
    if (watch.active())
    {
        mWatchRequest = watch.request(sequence);
        return;
    }
    finish_watch(watch, sequence);
}

// -----------------------------------------------------------------------------
// BurstCompletion::cap_watch  (the next burst began: the window stops at its preamble)
// -----------------------------------------------------------------------------
// 50K view: From the decoder's begin of the next burst: a job whose audio is not in yet ends
//   its watch at the new preamble (or pulls a finished watch's end back to it), so its window
//   never takes in the next burst.
// Detailed view: Nothing for a job without a watch or with its audio in. sequence numbers the
//   job's window request, renewed so the host arms its wait again.
// 5th-grade view: A new message started, so this one cannot have gone on past that point.
// -----------------------------------------------------------------------------
void BurstCompletion::cap_watch(std::uint64_t sample, std::uint32_t sequence) noexcept
{
    if (!mWatch || mHasAudio)
    {
        return;
    }
    auto& watch = *mWatch;
    watch.cap_at(sample);
    finish_watch(watch, sequence);
}

// -----------------------------------------------------------------------------
// BurstCompletion::extend_product  (a held 75 bps burst's last octets, after its end)
// -----------------------------------------------------------------------------
// 50K view: The receiver ends a 75 bps burst at its EOM and flushes the octets before the EOM
//   after that end, so the hand-off takes the product short of them. They join the
//   product and main's copy here, on the decode thread, before the job has its audio: the pass
//   rebuilds from the whole product and the deadline sends it whole.
// Detailed view: Refused once the audio is in (the completion thread may run the job) or the job
//   is done (the product went out). The record's product octets and hash follow.
// 5th-grade view: The last words of the message came in just after the folder was closed: slip
//   them in before anyone reads it.
// -----------------------------------------------------------------------------
bool BurstCompletion::extend_product(std::span<const std::uint8_t> octets)
{
    if (mHasAudio || done())
    {
        return false;
    }
    mProduct.insert(mProduct.end(), octets.begin(), octets.end());
    mMainProduct.insert(mMainProduct.end(), octets.begin(), octets.end());
    mSecondPass.product_octets = mProduct.size();
    mSecondPass.product_hash = receive_prefix_fingerprint(mProduct);
    return true;
}

// The watch is over: the job's window runs to the transmission's end plus the tail (never
// shorter than the window the hand-off set), under a fresh sequence, and the record shows how
// the watch ended.
void BurstCompletion::finish_watch(const PassEndWatch& watch, std::uint32_t sequence) noexcept
{
    const auto ended_at = watch.ended_at();
    mRequest.last_sample = std::max(mWindowBaseLast, ended_at + SerialBurstAudioCapture::tail_samples());
    mRequest.sequence = sequence;
    mSecondPass.watch_end_sample = ended_at;
    mSecondPass.watch_quiet = watch.quiet_found();
    mSecondPass.watch_capped = watch.capped();
}

// -----------------------------------------------------------------------------
// BurstCompletion::run  (the whole completion, on the thread the host runs it on)
// -----------------------------------------------------------------------------
// 50K view: The host runs a job here once its audio is in (runnable_job, run, then job_done):
//   the selection, unless it ran at the hand-off, then the pass or the lanes' passes the
//   selection armed, on the same audio. Every copy it finds goes into the job's delivery queue;
//   nothing reaches the sink from this thread.
// Detailed view: A short-interleave burst's selection (the whole-burst decode against the
//   windows, the lanes' screen) runs here. A long burst's ran at the hand-off on the decode
//   thread's own workspace, so its strong product goes out at its end, and only the pass it armed
//   is left; mSelectionRan says which, so the selection runs once. One
//   job runs at a time on the workspace the host passes.
// 5th-grade view: First pick the best copy so far; then, if it looks shaky, listen to the
//   recording once more.
// -----------------------------------------------------------------------------
void BurstCompletion::run(CompletionWorkspace& workspace)
{
    if (!mSelectionRan.load(std::memory_order_acquire))
    {
        run_selection(workspace); // a long burst's ran at the hand-off, on the decode thread
    }
    run_passes(workspace);
}

// -----------------------------------------------------------------------------
// BurstCompletion::run_selection  (the selection half: the product chosen, then queued or a pass armed)
// -----------------------------------------------------------------------------
// 50K view: Chooses the burst's product and either queues it for delivery or arms the second
//   pass. A short burst's runs from run() on the thread the host runs the job on; a long burst's
//   runs at the hand-off on the decode thread (StreamingBurstDecoder::hand_off), before its
//   audio exists.
//   The records are published at its end.
// Detailed view: With the selection hold (short interleave), complete_selection decodes the
//   capture whole and chooses between that decode and the windows. With the second-pass hold
//   (long interleave) the product is the windows' own: the lanes' selection first
//   (select_lane_products may replace the held output with another copy), then record_product
//   takes the held output with its figure, and deliver_or_arm queues it or arms the pass. The
//   long branch reads no audio, so it can run before take_audio. The workspace pointer is set
//   for the call only; mSelectionRecords is written before mSelectionRan's release (records()).
// 5th-grade view: Pick the best copy now; if it is clearly good, send it, else keep it and plan a
//   second look.
// -----------------------------------------------------------------------------
void BurstCompletion::run_selection(CompletionWorkspace& workspace)
{
    mWorkspacePointer = &workspace;
    const std::span<const float> audio{mAudio};
    if (mHoldForSelection)
    {
        mOutcome = complete_selection(audio, mWindow); // a short burst: the whole decode against the windows
    }
    else if (mHoldForSecondPass)
    {
        // A long burst: the windows' output is the product; nothing here reads the audio.
        mHoldForSecondPass = false;
        select_lane_products();
        record_product(mHeldOutput, held_figure(), AgreementCount{mHeldFigure.agreeing(), mHeldFigure.counted()}, false, mHeldMessageEnded);
        deliver_or_arm(mHeldFigure.counted() != 0U);
    }
    mWorkspacePointer = nullptr;
    mSelectionRecords = published();
    mSelectionRan.store(true, std::memory_order_release);
}

// -----------------------------------------------------------------------------
// BurstCompletion::run_passes  (the passes half: what the selection armed)
// -----------------------------------------------------------------------------
// 50K view: Runs what the selection armed, on the job's audio: the lanes' passes when the lanes
//   disagreed, else the single second pass, each ending with the burst's deliveries queued (or
//   withheld by the no-message gate). With nothing armed it only marks the job done. The final
//   records are published here.
// Detailed view: deliver_or_arm sets mSecondPassPending; arm_lane_passes sets mLanePassPending,
//   which deliver_or_arm keeps only when the pass is not skipped. complete_lane_passes and
//   complete_second_pass deliver the product themselves on any failure (a truncated window, a
//   failed rebuild or decode). mDoneRecords is written before mDone's release; done() then reads
//   true and the host calls job_done on its decode thread. A long burst with nothing armed runs
//   this at the hand-off, on the decode thread's workspace.
// 5th-grade view: Take the second look if one was planned, then close the box.
// -----------------------------------------------------------------------------
void BurstCompletion::run_passes(CompletionWorkspace& workspace)
{
    mWorkspacePointer = &workspace;
    const std::span<const float> audio{mAudio};
    if (mSecondPassPending)
    {
        if (mLanePassPending)
        {
            static_cast<void>(complete_lane_passes(audio, mWindow));
        }
        else
        {
            static_cast<void>(complete_second_pass(audio, mWindow));
        }
    }
    mWorkspacePointer = nullptr;
    mDoneRecords = published();
    mDone.store(true, std::memory_order_release);
}

// -----------------------------------------------------------------------------
// BurstCompletion::emit  (the burst's own copy, offered as its octets)
// -----------------------------------------------------------------------------
// 50K view: Every path that delivers the burst's chosen copy ends here: the selection's choice
//   with the second pass off, the product when no pass replaces it, the pass rule C chose, the
//   winner of the lanes' passes. The copy goes to push_delivery as the burst's first delivery,
//   or as an alternate when the decoder took the first delivery already.
// Detailed view: While a hold is set the octets join the held output instead; the job clears
//   its hold (complete_selection, run_selection) before any path reaches here, so its copies go
//   to the queue. Returns every octet as taken: the queue or the held output keeps them all, and
//   the sink's own take is counted at the host's drain.
// 5th-grade view: Put the chosen copy in the outbox, marked "this is the message".
// -----------------------------------------------------------------------------
std::size_t BurstCompletion::emit(std::span<const std::uint8_t> octets)
{
    if (held())
    {
        mHeldOutput.insert(mHeldOutput.end(), octets.begin(), octets.end());
        return octets.size();
    }
    push_delivery(octets, true, AlternateLabel{});
    return octets.size();
}

// A candidate offered after the burst's octets as its own message (DecodeSink::alternate_octets),
// with what it is.
void BurstCompletion::alternate(std::span<const std::uint8_t> octets, const AlternateLabel& label)
{
    push_delivery(octets, false, label);
}

// What the lane selection's candidate is (its source, its screen figure, its exact EOM), for its
// delivery as an alternate; an index past the selection's candidates gets an empty label.
AlternateLabel BurstCompletion::label_of(std::size_t candidate) const noexcept
{
    if (candidate >= mLaneSelection.candidates)
    {
        return AlternateLabel{};
    }
    return AlternateLabel{mLaneSelection.sources[candidate], mLaneSelection.scores[candidate].figure, mLaneSelection.exact_eom[candidate]};
}

// What the product is, for its delivery as an alternate after a rule C tie: the
// selection's whole-burst decode or the windows' output, its exact EOM, and its agreement as the
// figure (the single pass has no screen score; 0 at 75 bps, where the decoder reports none).
AlternateLabel BurstCompletion::product_label() const noexcept
{
    return AlternateLabel{mSecondPass.product_whole_burst ? LaneSource::whole_burst : LaneSource::mixed, ::modem::common::widen<double>(mProductFigure.agreement), mProductFigure.exact_eom};
}

// -----------------------------------------------------------------------------
// BurstCompletion::no_message_evidence  (the no-message gate)
// -----------------------------------------------------------------------------
// 50K view: True when the burst carried no sign of a message, so the job delivers nothing of
//   it. push_delivery asks before every copy it would queue (the burst's own and every
//   alternate); the answer is the same for all of them, since it reads the burst's end, the
//   recorded product and the clock, never the copy in hand. The case behind it: a detection at
//   the correlation floor in a clip's trailing audio, released by loss of lock with no locked
//   block and no message bits, handed the operator 720 octets of main's windowed product at
//   agreement 0.489 of 11520, no EOM, the clock unconverged.
// Detailed view: Every sign of a message must be absent at once: the stream ended (mEnded)
//   without a locked block (mEnd.locked_blocks) and without a message bit (mEnd.message_bits);
//   the product has no exact EOM; its re-encode agreement over the bits counted is under
//   refusal_bound; and the transmit clock pass 2 measured (clock_windows non-zero) did not
//   converge. One sign keeps the delivery. A seed that did not end, a product with no agreement
//   count, or a product the clock never measured (the second pass skipped or off, so it went to
//   the queue before any pass) is never refused. The decoder's hand-off seeds every burst as
//   ended: one the next burst cut short gets its primary's completed blocks as its locked ones.
//   The locked blocks are the stream's own count (the blocks it held lock through), not
//   mEndLockedBlocks, the decoder's end count, which takes in the block the lock was lost in.
//   A pass that prepared has a converged clock (prepare_second_pass fails otherwise), so only a
//   burst whose last clock reading was a rejected, unconverged one can be refused.
// 5th-grade view: If nothing at all says "this was a real message" (no clear stretch, no end
//   mark, a pattern no better than coin flips, no steady clock), the job hands nothing on, and
//   writes down that it held the copy back.
// -----------------------------------------------------------------------------
bool BurstCompletion::no_message_evidence() const noexcept
{
    if (!mEnded || mEnd.locked_blocks != 0U || mEnd.message_bits != 0U || mProductFigure.exact_eom || mProductCount.counted == 0U || mSecondPass.clock_windows_any == 0U ||
        mSecondPass.clock_converged_any)
    {
        return false;
    }
    const auto agreement = ::modem::common::as_real(mProductCount.agreeing) / ::modem::common::as_real(mProductCount.counted);
    return agreement < refusal_bound(mProductCount.counted);
}

// -----------------------------------------------------------------------------
// BurstCompletion::refuse_delivery  (the refusal, recorded and counted once per burst)
// -----------------------------------------------------------------------------
// 50K view: push_delivery calls it in place of queuing a copy of a burst with no sign of a
//   message. The first call records the refusal in the burst's SecondPassOutcome (refused,
//   refused_octets, refusal_bound) for the host's burst line and counts it, so nothing is
//   withheld silently.
// Detailed view: refused_octets is the size of the first copy withheld: the burst's own copy
//   where the job had one (its product, or the pass that replaced it), else the first
//   alternate's. Later calls return at once, so the counters see one refusal per burst
//   (completion_refused, and its octets in completion_refused_octets). The record reaches the
//   host at the next publish (records()); from then refused() keeps the decoder's deadline,
//   forced closure and stop from sending main's product for the burst.
// 5th-grade view: The first time the job holds a copy back, it writes down how big it was and
//   the score that failed; after that it keeps holding back without writing again.
// -----------------------------------------------------------------------------
void BurstCompletion::refuse_delivery(std::size_t octets) noexcept
{
    if (mSecondPass.refused)
    {
        return;
    }
    mSecondPass.refused = true;
    mSecondPass.refused_octets = octets;
    mSecondPass.refusal_bound = refusal_bound(mProductCount.counted);
    ++mCounters.completion_refused;
    mCounters.completion_refused_octets += octets;
}

// The claim for main's product (the deadline, a closed slot, the stop): the first delivery and the
// record that main's product went out, in one step under the job's lock ( item 2).
bool BurstCompletion::claim_first_delivery_for_main()
{
    const std::scoped_lock lock{mMutex};
    if (!claim_first_delivery())
    {
        return false;
    }
    mMainSent = true;
    return true;
}

// -----------------------------------------------------------------------------
// BurstCompletion::push_delivery  (one copy into the job's delivery queue)
// -----------------------------------------------------------------------------
// 50K view: The one way a job's octets leave it: each copy is queued here, on the thread that
//   runs the job, for the host's decode thread to drain to the sink in burst order
//   (take_deliveries). A copy offered as the burst's own takes the first-delivery claim; when
//   the decoder holds the claim already (taken at the burst's deadline, at a newer burst's
//   deadline or at the stop, with main's product sent where there was one), the copy is queued
//   as an alternate. A burst with no sign of a message queues nothing.
// Detailed view: The no-message gate comes first: a refused burst, or one no_message_evidence
//   finds empty, records the refusal and returns. Then, under the queue's mutex, a first copy
//   claims the delivery (claim_first_delivery: an atomic exchange the decoder's deadline, forced
//   closure and stop take too) and is queued with index 0; any other copy takes the next
//   alternate index, from 1. An unclaimed copy equal to main's product is dropped only when
//   main's product went out as the first delivery (mMainSent, recorded with the claim under the
//   same mutex by claim_first_delivery_for_main, which the deadline, a closed slot and the stop
//   use); when the job itself won the claim, main's product was never sent and that copy goes out.
// 5th-grade view: Drop each copy in the outbox. The first one gets the "this is the message"
//   stamp unless the stamp is gone already; the rest are spares, and an exact repeat of what
//   already went out stays behind.
// -----------------------------------------------------------------------------
void BurstCompletion::push_delivery(std::span<const std::uint8_t> octets, bool first, const AlternateLabel& label)
{
    if (mSecondPass.refused || no_message_evidence())
    {
        refuse_delivery(octets.size());
        return;
    }
    const std::scoped_lock lock{mMutex};
    const bool claimed = first && claim_first_delivery();
    if (!claimed && mMainSent && std::ranges::equal(octets, mMainProduct))
    {
        return;
    }
    CompletionDelivery delivery{};
    delivery.octets.assign(octets.begin(), octets.end());
    delivery.index = claimed ? 0U : ++mAlternateIndex;
    delivery.label = label;
    mDeliveries.push_back(std::move(delivery));
}

// -----------------------------------------------------------------------------
// BurstCompletion::take_deliveries  (the host's drain: every queued copy, in order)
// -----------------------------------------------------------------------------
// 50K view: The decode thread takes the job's queue here (StreamingBurstDecoder::drain_job,
//   oldest job first; a job whose first delivery is still to go waits while an older burst's
//   first-delivery slot is open). The job's thread may be queuing more at the same moment; the
//   mutex keeps the two apart.
// Detailed view: Moves every delivery out in queue order and leaves the queue empty. What the
//   sink does not take comes back through requeue_front: the rest of the first delivery at the
//   head, the deliveries after it behind it.
// 5th-grade view: Empty the outbox into the carrier's bag, in the order the letters went in.
// -----------------------------------------------------------------------------
void BurstCompletion::take_deliveries(std::vector<CompletionDelivery>& out)
{
    const std::scoped_lock lock{mMutex};
    for (auto& delivery : mDeliveries)
    {
        out.push_back(std::move(delivery));
    }
    mDeliveries.clear();
}

// -----------------------------------------------------------------------------
// BurstCompletion::requeue_front  (what the sink did not take, back in the queue)
// -----------------------------------------------------------------------------
// 50K view: A first delivery counts only when the sink took all of it (a refusal means 'not
//   yet'); the rest comes back here and is offered again on the next drain, with the burst's
//   slot open meanwhile, so the bursts after it wait. Before, octets a host did not take during
//   a capture-loss quarantine were counted delivered and never offered again
//  .
// Detailed view: Inserts `front` in its order `after` places from the queue's head (at most the
//   queue's length) and empties it. StreamingBurstDecoder::offer_first puts the first delivery's
//   rest at the head (after 0); drain_job then puts the deliveries that followed it behind that
//   rest (after 1), so the order the job queued them in is kept. Copies the job queued since
//   the drain stay behind them.
// 5th-grade view: Letters the mailbox would not take go back on top of the pile, in the same
//   order, for the next round.
// -----------------------------------------------------------------------------
void BurstCompletion::requeue_front(std::vector<CompletionDelivery>& front, std::size_t after)
{
    const std::scoped_lock lock{mMutex};
    const auto at = mDeliveries.begin() + ::modem::common::to_offset(std::min(after, mDeliveries.size()));
    mDeliveries.insert(at, std::make_move_iterator(front.begin()), std::make_move_iterator(front.end()));
    front.clear();
}

// -----------------------------------------------------------------------------
// BurstCompletion::first_octets_waiting  (the burst's first delivery still in the queue)
// -----------------------------------------------------------------------------
// 50K view: The octets of the burst's first delivery still queued, for the stop's count of
//   what never reached the sink (StreamingBurstDecoder::count_undelivered_at_stop).
// Detailed view: Sums the index-0 deliveries: the rest of a copy the sink has not taken whole,
//   or a claimed copy not drained yet because an older burst's slot is open.
// 5th-grade view: How much of the real message is still sitting in the outbox.
// -----------------------------------------------------------------------------
std::size_t BurstCompletion::first_octets_waiting()
{
    const std::scoped_lock lock{mMutex};
    std::size_t octets = 0U;
    for (const auto& delivery : mDeliveries)
    {
        octets += delivery.index == 0U ? delivery.octets.size() : 0U;
    }
    return octets;
}

// -----------------------------------------------------------------------------
// BurstCompletion::octets_queued  (every octet still queued, alternates included)
// -----------------------------------------------------------------------------
// 50K view: The stop's measure of progress: StreamingBurstDecoder::finish_jobs_now drains and
//   offers while the jobs' queued octets shrink, and stops when a pass moves nothing.
// Detailed view: Counts octets, not deliveries: a sink that takes one octet a call shrinks no
//   delivery count, and counting deliveries had let the stop give up at 2 of 7 octets with the
//   rest counted lost.
// 5th-grade view: Weigh the outbox, so a slow mail carrier still counts as progress.
// -----------------------------------------------------------------------------
std::size_t BurstCompletion::octets_queued()
{
    const std::scoped_lock lock{mMutex};
    std::size_t octets = 0U;
    for (const auto& delivery : mDeliveries)
    {
        octets += delivery.octets.size();
    }
    return octets;
}

// How many deliveries are queued.
std::size_t BurstCompletion::deliveries_queued()
{
    const std::scoped_lock lock{mMutex};
    return mDeliveries.size();
}

// Whether anything is queued: a finished job with nothing waiting retires, and its first-delivery
// slot no longer holds the bursts after it (StreamingBurstDecoder::first_out).
bool BurstCompletion::deliveries_waiting()
{
    const std::scoped_lock lock{mMutex};
    return !mDeliveries.empty();
}

// The receiver's own message end in payload bits: its message bits when it ended at its EOM, else
// 0.
std::uint64_t BurstCompletion::receiver_message_bits() const noexcept
{
    return mEnded && mEnd.eom_found ? mEnd.message_bits : 0U;
}

// -----------------------------------------------------------------------------
// BurstCompletion::receiver_bound_octets  (past which a decode without an EOM delivers nothing)
// -----------------------------------------------------------------------------
// 50K view: The no-EOM bound: a whole-burst decode or a pass that read no EOM of its own
//   delivers nothing past the receiver's message end, or past the blocks the receiver held.
//   bound_whole_payload cuts every such payload here; the capture's margin past the end is for
//   the re-anchor only.
// Detailed view: With the receiver's EOM, its message bits over 8 (whole octets). Without it,
//   the decoder's end count (mEndLockedBlocks: the locked blocks and the one the lock was lost
//   in), never more than the blocks completed. Where the second lane rode a tail past the
//   primary's loss of lock (the last end later than the primary's), the second lane's blocks
//   count where they are more: its end's blocks, else the blocks it completed. On a recorded
//   live burst the passes read nine blocks where the primary held four, and the primary's count
//   alone had cut them to its four. The bound is the blocks times the plan's information bits,
//   over 8.
// 5th-grade view: If a copy never says "the end", stop it where the radio last heard the message
//   clearly.
// -----------------------------------------------------------------------------
std::size_t BurstCompletion::receiver_bound_octets() const noexcept
{
    if (receiver_message_bits() != 0U)
    {
        return static_cast<std::size_t>(receiver_message_bits() / bits_per_octet);
    }
    // Without the receiver's EOM: its end count; under a tail the second lane rode after
    // the primary's loss of lock, the second lane's blocks where they are more.
    auto blocks = std::min(mEnd.blocks_completed, mEndLockedBlocks);
    const auto& second = lane(LaneId::second);
    if (mEndLastSample > mEnd.capture_sample)
    {
        blocks = std::max(blocks, second.ended ? second.end_blocks : second.completed_blocks);
    }
    return blocks * mPlan.information_bits / bits_per_octet;
}

// The whole decode's request over the lane's copied stream, as the live make_job built it: the
// stream, its first body symbol, the window, and the seed, preamble tail, feed-forward taps and
// cursor of the lane's begin snapshot.
void BurstCompletion::make_job(LaneId id, const WindowSpan& window, TurboWindowRequest& request) const noexcept
{
    const auto& current = lane(id);
    request.stream = IQSampleSpan{current.stream};
    request.first_body_symbol = current.first_body_symbol;
    request.window = window;
    request.base = current.snapshot.seed;
    request.preamble_tail = BitSpan{current.snapshot.tail.data(), current.snapshot.tail_size};
    request.feedforward_taps = current.snapshot.feedforward_taps;
    request.cursor = current.snapshot.cursor;
}

// -----------------------------------------------------------------------------
// BurstCompletion::lane_on_time_symbols  (a lane's received body symbols for the screen)
// -----------------------------------------------------------------------------
// 50K view: The re-encode screen scores every candidate on each lane's received symbols; this
//   copies a lane's from the job's T/2 stream into the job's own buffer, at the burst's end
//   selection, so the passes' screen reads them too.
// Detailed view: The stream holds two samples per symbol, early then on-time; the on-time one
//   (index 2 * symbol + 1) of each symbol from the first body symbol (stream-relative) to the
//   copy's end goes out.
// 5th-grade view: From each listener's tape, keep the clearest sample of every sound.
// -----------------------------------------------------------------------------
void BurstCompletion::lane_on_time_symbols(LaneId id, std::vector<IQSample>& out) const
{
    out.clear();
    const auto& current = lane(id);
    const auto symbols = current.stream.size() / 2U;
    for (auto symbol = current.first_body_symbol; symbol < symbols; ++symbol) // first_body_symbol is stream-relative
    {
        out.push_back(current.stream[2U * symbol + 1U]);
    }
}

// -----------------------------------------------------------------------------
// BurstCompletion::select_lane_products  (the lanes' selection at the burst's end)
// -----------------------------------------------------------------------------
// 50K view: The two-lane receiver's choice among the burst's copies (lane_selection.hpp): the
//   two lanes' windowed products, the arbitrated windows, a whole decode over each lane's
//   symbols and lane B's stream payload. The winner's octets become the held output the product
//   is taken from; every other candidate the selection orders after it is kept for delivery as
//   an alternate; and where the copies differ the second pass from each is armed. It runs
//   first in the selection half, from complete_selection or run_selection, with no audio.
// Detailed view: The held output stays as it is when the option is off, when the second lane
//   never paired (no windows: the primary's windows are the product), or when neither lane's
//   product is complete (lanes_incomplete: the mixed output stands). Otherwise
//   keep_lane_products fills the six slots, whole_lane_decodes adds the whole decodes, and the
//   lanes' on-time symbols are copied into the job (mLaneOnTime) for the screen here and at the
//   passes. The arbitrated windows (slot 2) are the preferred candidate: what the single-lane
//   receiver delivers, so a strong one is delivered as it is and the lanes change nothing where
//   nothing failed. The figure the windowed-against-whole choice then reads is the arbitrated
//   windows' wherever the winner's octets are theirs: a lane's own figure is worse where the
//   arbiter took the other lane's windows, and on a 1200S test burst it chose the whole decode's
//   11 bit errors over main's exact windows. The screen's time goes to lanes_screen_microseconds.
//   The selection is counted here only when no lane pass is armed; else the passes count theirs.
// 5th-grade view: Two listeners each wrote the message down; compare their notes and a few other
//   versions, keep the best on top and the close calls underneath.
// -----------------------------------------------------------------------------
void BurstCompletion::select_lane_products()
{
    mLaneSelection = LaneSelection{};
    if (!mOptions.lane_selection)
    {
        return;
    }
    auto& primary = lane(LaneId::primary);
    auto& second = lane(LaneId::second);
    if (second.product.windows == 0U)
    {
        return; // never paired: the primary's windows are the product, as before
    }
    ++mCounters.lanes_compared;
    if (!primary.product.complete && !second.product.complete)
    {
        ++mCounters.lanes_incomplete; // no whole product on either lane: the mixed output stands
        return;
    }
    // The arbitrated windows (what main delivers) are the preferred candidate: a strong one
    // (the single lane's own pass-2 line) is delivered as it is, so the lanes change nothing
    // where nothing failed.
    keep_lane_products();
    whole_lane_decodes();
    lane_on_time_symbols(LaneId::primary, mLaneOnTime[0]);
    lane_on_time_symbols(LaneId::second, mLaneOnTime[1]);
    std::array<LaneCandidate, lane_product_count> candidates{};
    candidates[0] = LaneCandidate{primary.product.octets, primary.product.complete, mLaneFigures[0].exact_eom, mLaneCounts[0], LaneSource::primary};
    candidates[1] = LaneCandidate{second.product.octets, second.product.complete, mLaneFigures[1].exact_eom, mLaneCounts[1], LaneSource::second};
    candidates[2] = LaneCandidate{mLaneProducts[lane_count], true, mLaneFigures[lane_count].exact_eom, mLaneCounts[lane_count], LaneSource::mixed};
    for (std::size_t lane_index = 0U; lane_index < lane_count; ++lane_index)
    {
        const auto slot = lane_whole_slot + lane_index;
        candidates[slot] =
            LaneCandidate{mLaneProducts[slot], !mLaneProducts[slot].empty(), mLaneFigures[slot].exact_eom, mLaneCounts[slot], lane_index == 0U ? LaneSource::primary_whole : LaneSource::second_whole};
    }
    candidates[lane_stream_slot] =
        LaneCandidate{mLaneProducts[lane_stream_slot], !mLaneProducts[lane_stream_slot].empty(), mLaneFigures[lane_stream_slot].exact_eom, mLaneCounts[lane_stream_slot], LaneSource::second_stream};
    const std::array<LaneSymbols, 2> streams{LaneSymbols{mLaneOnTime[0], primary.snapshot.training_frequency_hz, primary.snapshot.delay_spread_symbols},
                                             LaneSymbols{mLaneOnTime[1], second.snapshot.training_frequency_hz, second.snapshot.delay_spread_symbols}};
    const auto started = std::chrono::steady_clock::now();
    mLaneSelection = select_lane_candidates(candidates, lane_count, streams, mPlan.mode, mPlan.information_bits / bits_per_octet, mOptions.lane_selection_options, workspace().screen);
    mCounters.lanes_screen_microseconds = static_cast<std::uint32_t>(std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now() - started).count());
    const auto winner = mLaneSelection.winner_index();
    mLaneBest = winner;
    mHeldOutput = mLaneProducts[winner];
    // The figure the windowed-against-whole choice reads: the arbitrated windows' wherever
    // the winner's octets are theirs (a lane's own product reads its own figure, worse
    // where the arbiter took the other lane's windows: on a 1200S test burst that figure
    // chose the whole decode's 11 bit errors over main's exact windows).
    const bool mixed_octets = std::ranges::equal(mLaneProducts[winner], mLaneProducts[lane_count]);
    mHeldFigure = mixed_octets                 ? mMixedFigure
                  : winner == 0U               ? primary.product.figure
                  : winner == 1U               ? second.product.figure
                  : winner == lane_stream_slot ? mLaneStreamFigure
                                               : mLaneWholeFigures[winner - lane_whole_slot];
    mHeldMessageEnded = mixed_octets ? mLaneMessageEnded[lane_count] : mLaneMessageEnded[winner];
    for (std::size_t index = 1U; index < mLaneSelection.order_count; ++index)
    {
        const auto candidate = mLaneSelection.order[index];
        mExtraCandidates.push_back(ExtraCandidate{mLaneProducts[candidate], label_of(candidate)});
    }
    arm_lane_passes();
    if (!mLanePassPending)
    {
        count_lane_selection(); // else the passes' selection is the one counted
    }
}

// -----------------------------------------------------------------------------
// BurstCompletion::keep_lane_products  (the selection's six slots, with the figures rule C reads)
// -----------------------------------------------------------------------------
// 50K view: Copies the burst's candidates into the job's slots, for the lanes' selection and
//   for the second pass from each copy: the lanes' products, the arbitrated windows, room for
//   the whole decode over each lane, and lane B's stream payload.
// Detailed view: Slot 0 is lane A's windowed product, 1 lane B's, 2 the arbitrated windows (the
//   held output and its figure), 3 and 4 the whole decodes over lane A's and lane B's symbols
//   (cleared here, filled by whole_lane_decodes), 5 lane B's stream payload. Each slot keeps its
//   octets, its agreement count, its PassFigure (exact EOM, agreement ratio) and whether its
//   message ended. A lane whose windows stopped short (the primary under a tail) is marked
//   incomplete and is no candidate, at the passes either. Lane B's stream payload has no
//   agreement figure (its DFE path reports none) and counts only with the stream's own EOM: a
//   stream the host released before its end (the follower's release at the primary's EOM) has
//   drained a partial payload.
// 5th-grade view: Lay out every version of the message side by side, each with its score card.
// -----------------------------------------------------------------------------
void BurstCompletion::keep_lane_products()
{
    for (std::size_t index = 0U; index < lane_count; ++index)
    {
        const auto& product = lane(index == 0U ? LaneId::primary : LaneId::second).product;
        mLaneProducts[index] = product.octets;
        mLaneComplete[index] = product.complete; // a lane whose windows stopped short (the primary under a tail) is no candidate, at the passes either
        mLaneCounts[index] = AgreementCount{product.figure.agreeing(), product.figure.counted()};
        mLaneFigures[index] = PassFigure{product.figure.exact_eom(), mLaneCounts[index].ratio()};
        mLaneMessageEnded[index] = product.message_ended;
    }
    mLaneProducts[lane_count] = mHeldOutput;
    mLaneComplete[lane_count] = true;
    mMixedFigure = mHeldFigure;
    mLaneCounts[lane_count] = AgreementCount{mHeldFigure.agreeing(), mHeldFigure.counted()};
    mLaneFigures[lane_count] = held_figure();
    mLaneMessageEnded[lane_count] = mHeldMessageEnded;
    for (std::size_t lane_index = 0U; lane_index < lane_count; ++lane_index)
    {
        mLaneProducts[lane_whole_slot + lane_index].clear();
        mLaneFigures[lane_whole_slot + lane_index] = PassFigure{};
        mLaneCounts[lane_whole_slot + lane_index] = AgreementCount{};
        mLaneMessageEnded[lane_whole_slot + lane_index] = false;
        mLaneWholeFigures[lane_index] = WindowedFigure{};
    }
    // Lane B's stream's own payload: no agreement figure of its own (the DFE path reports
    // none); its EOM is the stream's.
    const auto& second_lane = lane(LaneId::second);
    const bool stream_eom = second_lane.stream_payload_eom && !second_lane.stream_payload.empty();
    // Only with the stream's own EOM: a stream released by the host before its end (the
    // follower's release at the primary's EOM) has drained a partial payload.
    mLaneProducts[lane_stream_slot] = stream_eom ? second_lane.stream_payload : std::vector<std::uint8_t>{};
    mLaneFigures[lane_stream_slot] = PassFigure{stream_eom, 0.0F};
    mLaneCounts[lane_stream_slot] = AgreementCount{};
    mLaneMessageEnded[lane_stream_slot] = stream_eom;
    mLaneStreamFigure = WindowedFigure{};
    mLaneStreamFigure.set_exact_eom(stream_eom);
}

// -----------------------------------------------------------------------------
// BurstCompletion::whole_lane_decodes  (the offline path in the class: a whole decode per lane)
// -----------------------------------------------------------------------------
// 50K view: One whole turbo decode over each lane's buffered symbols, as the offline tool
//   decodes a burst, gives the selection two more candidates before the passes. It runs inside
//   select_lane_products, on the lanes' stream copies, with no audio.
// Detailed view: Skipped when the arbitrated windows are strong (second_pass_wanted false: an
//   exact EOM and an agreement at or over 0.995): they are delivered as they are and the decodes
//   would cost for nothing. Per lane, only a product with windows that is complete and read no
//   exact EOM: that is the product a whole decode can better (measured on recorded live
//   bursts); one with the EOM would decode the same octets again at the cost of a whole burst,
//   and an incomplete one spans no more than its windows did. Each decode that yields octets
//   counts in lanes_whole_decodes; the time of both goes to lanes_whole_microseconds.
// 5th-grade view: When the notes look shaky, play each listener's whole tape through once more
//   in one go.
// -----------------------------------------------------------------------------
void BurstCompletion::whole_lane_decodes()
{
    if (!second_pass_wanted(mLaneFigures[lane_count]))
    {
        return;
    }
    const auto started = std::chrono::steady_clock::now();
    // Only a lane whose windowed product is whole but read no exact EOM: the one a whole
    // decode can better.
    for (std::size_t lane_index = 0U; lane_index < lane_count; ++lane_index)
    {
        const auto id = lane_index == 0U ? LaneId::primary : LaneId::second;
        const auto& product = lane(id).product;
        if (product.windows != 0U && product.complete && !product.figure.exact_eom() && whole_lane_decode(id, lane_whole_slot + lane_index))
        {
            ++mCounters.lanes_whole_decodes;
        }
    }
    mCounters.lanes_whole_microseconds = static_cast<std::uint32_t>(std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now() - started).count());
}

// -----------------------------------------------------------------------------
// BurstCompletion::whole_lane_decode  (one turbo window over every block a lane's copy holds)
// -----------------------------------------------------------------------------
// 50K view: Decodes a lane's buffered T/2 stream as one window from the burst's own seed and
//   packs it into the lane's whole slot (3 or 4) with its figures, a candidate for the
//   selection. The lane's decoder in the workspace is free (its windows are done). False with
//   nothing to decode, a failed decode or no octets.
// Detailed view: The blocks are the fewer of what the copy spans from the first body symbol
//   (whole blocks of transmitted symbols; the copy is bounded as the finalize read it) and where
//   the lane ended: the primary at the decoder's end count (at most the blocks completed), the
//   second lane at its end's blocks, else the blocks it completed. The window covers blocks
//   [0, blocks) and emits all of them. The decoder is sized to those blocks: sized to a window's
//   ten it rejected any short burst over 6 s or long one over 48 s, and both lanes' whole
//   candidates came out empty. The exact EOM is an EOM bit inside the
//   decoded blocks read with no bit error. window_emit_range (finalizing, trimmed at the EOM)
//   cuts the bits at the decode's own EOM, the receiver's message end or an EOM word read with
//   bit errors; they are packed LSB first, and the figure pools the window's mismatch over the
//   blocks with its agreement.
// 5th-grade view: Play one listener's whole tape back in one go and write out what it says.
// -----------------------------------------------------------------------------
bool BurstCompletion::whole_lane_decode(LaneId id, std::size_t slot)
{
    auto& current = lane(id);
    const auto& second = lane(LaneId::second);
    const auto stream_symbols = current.stream.size() / 2U; // the copy is bounded as the finalize read it
    if (stream_symbols <= current.first_body_symbol || mPlan.transmitted_symbols == 0U)
    {
        return false;
    }
    const auto reach = (stream_symbols - current.first_body_symbol) / mPlan.transmitted_symbols;
    const auto ended = id == LaneId::primary ? std::min(mEnd.blocks_completed, mEndLockedBlocks) : (second.ended ? second.end_blocks : second.completed_blocks);
    const auto blocks = std::min(reach, ended);
    if (blocks == 0U)
    {
        return false;
    }
    WindowSpan window{};
    window.first = 0U;
    window.emit_start = 0U;
    window.emit_end = blocks;
    window.last = blocks;
    TurboWindowRequest request{};
    make_job(id, window, request);
    auto seed = current.snapshot.seed;
    TurboWindowDecode out{};
    auto& decoder = workspace().decoders[id == LaneId::primary ? 0U : 1U];
    // Sized to the blocks it decodes: one window over the whole burst runs past a window's
    // ten blocks on any short burst over 6 s or long one over 48 s.
    if (!decoder.size(mPlan, blocks) || !decoder.decode(request, seed, out) || out.bits.empty())
    {
        return false;
    }
    const auto info = mPlan.information_bits;
    const bool exact_eom = out.eom_bit < blocks * info && out.eom_bit < out.bits.size() && out.eom_bit_errors == 0U;
    const auto range = window_emit_range(out.bits, info, window, out.eom_bit, out.exact_eom_flush, true, receiver_message_bits(), true);
    LsbOctetPacker packer{};
    auto& octets = mLaneProducts[slot];
    octets.clear();
    packer.pack(out.bits, range.first_bit, range.last_bit, octets);
    auto& figure = mLaneWholeFigures[slot - lane_whole_slot];
    figure = WindowedFigure{};
    if (out.quality.valid())
    {
        figure.add(static_cast<double>(out.quality.fraction()), blocks);
    }
    figure.add_agreement(out.agreement.agreeing, out.agreement.counted);
    figure.set_exact_eom(exact_eom);
    mLaneCounts[slot] = out.agreement;
    mLaneFigures[slot] = PassFigure{exact_eom, out.agreement.ratio()};
    mLaneMessageEnded[slot] = range.message_ended;
    return !octets.empty();
}

// -----------------------------------------------------------------------------
// BurstCompletion::arm_lane_passes  (whether the second pass runs from each copy)
// -----------------------------------------------------------------------------
// 50K view: Copies that differ get the second pass from each, when the capture can serve it,
//   and the passes then join the copies in one more selection (complete_lane_passes). So does
//   the one whole product after the primary's loss of lock (rule single), so its pass competes
//   with it under the screen instead of rule C alone: on a recorded live burst the held lane's
//   1187 octets carried bit errors that the offline decode's copy did not.
// Detailed view: Armed when the selection ran with a judged rule (not strong, identical or none:
//   such a product costs no pass), with at least two candidates judged or rule single, and with
//   both the second_pass and capture_enabled options on. deliver_or_arm can still drop the
//   passes: a capture gap, or (fewer than two judged) a product the gate skips as strong or for
//   no agreement.
// 5th-grade view: If the listeners disagree, plan a second look at each version.
// -----------------------------------------------------------------------------
void BurstCompletion::arm_lane_passes()
{
    const auto rule = mLaneSelection.rule;
    const bool judged = rule != LaneRule::strong && rule != LaneRule::identical && rule != LaneRule::none; // a strong or identical product costs no pass
    mLanePassPending = mLaneSelection.ran && judged && (mLaneSelection.judged >= 2U || rule == LaneRule::single) && mOptions.second_pass && mOptions.capture_enabled;
}

// -----------------------------------------------------------------------------
// BurstCompletion::count_lane_selection  (the lanes' rule into the counters)
// -----------------------------------------------------------------------------
// 50K view: Counts the burst's lane selection by the rule that settled it, for the host's
//   counters. Once per burst: at the burst's end when no lane pass is armed, in deliver_product
//   when the armed passes do not run, else after the passes' selection.
// Detailed view: One counter per LaneRule (none counts nothing), and lanes_exact_differ when
//   both lanes' products read an exact EOM and differ.
// 5th-grade view: Make a tally mark for the rule that picked the winner.
// -----------------------------------------------------------------------------
void BurstCompletion::count_lane_selection() noexcept
{
    switch (mLaneSelection.rule)
    {
    case LaneRule::identical:
        ++mCounters.lanes_identical;
        break;
    case LaneRule::screen:
        ++mCounters.lanes_by_screen;
        break;
    case LaneRule::agreement:
        ++mCounters.lanes_by_agreement;
        break;
    case LaneRule::eom:
        ++mCounters.lanes_by_eom;
        break;
    case LaneRule::unresolved:
        ++mCounters.lanes_unresolved;
        break;
    case LaneRule::single:
        ++mCounters.lanes_single;
        break;
    case LaneRule::strong:
        ++mCounters.lanes_strong;
        break;
    case LaneRule::consistent:
        ++mCounters.lanes_consistent;
        break;
    case LaneRule::both_suspect:
        ++mCounters.lanes_both_suspect;
        break;
    case LaneRule::none:
    default:
        break;
    }
    mCounters.lanes_exact_differ += mLaneSelection.exact_eom_both ? 1U : 0U;
}

// -----------------------------------------------------------------------------
// BurstCompletion::deliver_extra_candidates  (the selection's other copies, as alternates)
// -----------------------------------------------------------------------------
// 50K view: After the burst's own copy (the product, or the pass that replaced it), every
//   candidate the lanes' selection ordered after its winner is queued as an alternate: its own
//   message for the downstream check, labeled with what it is (DecodeSink::alternate_octets,
//   whose default takes none).
// Detailed view: A candidate equal to the copy just delivered, or to also_delivered (the
//   product a rule C tie queued after it,; empty when none), is skipped; each one queued
//   counts in lanes_extra_delivered. The list empties, so a later call queues nothing twice.
//   select_lane_products kept the candidates from its order; the lanes' passes replace them with
//   their own order (deliver_lane_order).
// 5th-grade view: After the main copy, put the close-call versions in the outbox too, each with
//   a tag saying where it came from.
// -----------------------------------------------------------------------------
void BurstCompletion::deliver_extra_candidates(std::span<const std::uint8_t> delivered, std::span<const std::uint8_t> also_delivered)
{
    for (const auto& candidate : mExtraCandidates)
    {
        if (std::ranges::equal(candidate.octets, delivered) || (!also_delivered.empty() && std::ranges::equal(candidate.octets, also_delivered)))
        {
            continue;
        }
        ++mCounters.lanes_extra_delivered;
        alternate(candidate.octets, candidate.label);
    }
    mExtraCandidates.clear();
}

// -----------------------------------------------------------------------------
// BurstCompletion::complete_selection  (a short burst's selection: the whole decode against the windows)
// -----------------------------------------------------------------------------
// 50K view: A short-interleave burst has ended and its windows are decoded: the job decodes it
//   once more whole from the capture and takes the decode burst_selection.hpp picks as the
//   product. With the second pass off the product is queued at once; else deliver_or_arm queues
//   it now or arms the pass. It runs from run_selection on the completion thread, on the job's
//   audio, and returns the outcome the burst's record shows.
// Detailed view: The whole decode runs only on a window with neither flag set that holds audio;
//   its fields go into the outcome. A turbo decode gives the whole figure: its payload is cut by
//   bound_whole_payload and, with no EOM, its per-block mismatch is judged over no more than the
//   receiver's blocks (the blocks completed, at most the decoder's end count). A decode that
//   cannot be made, or one that is not a turbo decode, has no figure, so the windowed output is
//   chosen (choose_burst_decode). The lanes' selection runs before the choice, so the windowed
//   figure is the lanes' winner's. The last figures and octets, the choice and the selection
//   go into the counters. With the second pass on, the chosen copy becomes the product with its
//   figure (rule C after the selection); the held output
//   is cleared once the whole decode is the product.
// 5th-grade view: Read the whole recording once more and keep whichever reading looks cleaner.
// -----------------------------------------------------------------------------
SelectionOutcome BurstCompletion::complete_selection(std::span<const float> burst_audio, const CaptureWindow& window)
{
    mHoldForSelection = false;
    SelectionOutcome outcome{};
    DecodeFigure whole{};
    std::vector<std::uint8_t> whole_payload;
    PassFigure whole_pass{};
    AgreementCount whole_count{};
    bool whole_message_complete{};

    if (!window.truncated && !window.dropped && !burst_audio.empty())
    {
        auto result = decode_serial_burst(burst_audio, capture_decode_options(mOptions.whole_burst, true));
        if (result)
        {
            auto& decoded = result.value();
            outcome.whole_decoded = true;
            outcome.turbo_decoded = decoded.turbo_decoded;
            outcome.eom_found = decoded.eom_found;
            outcome.eom_bit_errors = decoded.eom_bit_errors;
            outcome.blocks = decoded.blocks;
            outcome.first_body_symbol = decoded.first_body_symbol;
            outcome.delay_spread_symbols = decoded.delay_spread_symbols;
            outcome.reanchor_shift = decoded.reanchor_shift;
            outcome.geometry = decoded.geometry;
            outcome.mean_probe_error = decoded.mean_probe_error;
            if (decoded.turbo_decoded)
            {
                std::span<const float> judged{decoded.block_coded_mismatch};
                whole_message_complete = bound_whole_payload(decoded.payload, decoded.eom_found);
                if (!decoded.eom_found)
                {
                    judged = judged.first(std::min({judged.size(), mEnd.blocks_completed, mEndLockedBlocks}));
                }
                whole = whole_burst_figure(judged);
                whole_payload = std::move(decoded.payload);
                whole_count = decoded.agreement;
                whole_pass = PassFigure{decoded.eom_found && decoded.eom_bit_errors == 0U, whole_count.ratio()};
            }
        }
    }

    select_lane_products(); // the lanes' choice first; the windowed figure below is the winner's
    const auto windowed = mHeldFigure.figure();
    const auto choice = choose_burst_decode(windowed, whole);
    outcome.windowed = windowed;
    outcome.whole = whole;
    outcome.choice = choice;
    outcome.windowed_octets = mHeldOutput.size();
    outcome.whole_octets = whole_payload.size();
    mCounters.last_windowed_figure = static_cast<float>(windowed.mean_mismatch);
    mCounters.last_whole_figure = static_cast<float>(whole.mean_mismatch);
    mCounters.last_windowed_octets = static_cast<std::uint32_t>(mHeldOutput.size());
    mCounters.last_whole_octets = static_cast<std::uint32_t>(whole_payload.size());
    mCounters.whole_burst += choice == BurstChoice::whole_burst ? 1U : 0U;
    ++mCounters.selections;
    if (!mOptions.second_pass)
    {
        const auto delivered = choice == BurstChoice::whole_burst ? std::span<const std::uint8_t>{whole_payload} : std::span<const std::uint8_t>{mHeldOutput};
        emit(delivered);
        deliver_extra_candidates(delivered);
        mHeldOutput.clear();
        return outcome;
    }
    // The selection's choice is the product; the second pass's gate (deliver_or_arm) queues it
    // now or arms a second decode (rule C after the selection, two-pass-receiver.md 9.2).
    if (choice == BurstChoice::whole_burst)
    {
        record_product(whole_payload, whole_pass, whole_count, true, whole_message_complete);
        mHeldOutput.clear();
        deliver_or_arm(whole_count.counted != 0U);
    }
    else
    {
        record_product(mHeldOutput, held_figure(), AgreementCount{mHeldFigure.agreeing(), mHeldFigure.counted()}, false, mHeldMessageEnded);
        deliver_or_arm(mHeldFigure.counted() != 0U);
    }
    return outcome;
}

// -----------------------------------------------------------------------------
// BurstCompletion::bound_whole_payload  (where a decode without an EOM stops)
// -----------------------------------------------------------------------------
// 50K view: Cuts a whole-burst decode's or a pass's payload where a window decoded after the
//   burst would end it, and never past the blocks the receiver held. Every decode the job
//   makes of the capture goes through it before it is a candidate. Returns whether the message
//   is complete: its own EOM, or an EOM word read with bit errors.
// Detailed view: With the decode's own EOM (the batch decoder's eom_found, or the stream pass's
//   exact EOM) the payload stands and true comes back. Without it the bound starts at
//   receiver_bound_octets; the payload is unpacked LSB first (as the windows pack) into the
//   workspace's selection_bits, and find_tolerant_message_end looks for an EOM word read with
//   bit errors whose flush reads as zeros (message_end.hpp). Where it finds one, the bound moves
//   to the octet of that word's first bit and the message counts as complete. The payload is
//   cut to the bound when longer; the capture's margin past the end is for the re-anchor only.
// 5th-grade view: If a copy has no clear "the end", look for a smudged one; either way, keep
//   nothing past where the radio stopped hearing the message.
// -----------------------------------------------------------------------------
bool BurstCompletion::bound_whole_payload(std::vector<std::uint8_t>& payload, bool eom_found)
{
    if (eom_found)
    {
        return true;
    }
    // No EOM: nothing past the blocks the receiver held, and an EOM word read with bit
    // errors ends it earlier.
    auto bound = receiver_bound_octets();
    workspace().selection_bits.clear();
    for (const auto octet : payload)
    {
        for (unsigned bit = 0U; bit < bits_per_octet; ++bit)
        {
            workspace().selection_bits.push_back(static_cast<std::uint8_t>((octet >> bit) & 1U)); // packed LSB first, as the windows pack
        }
    }
    bool tolerant = false;
    if (const auto end = find_tolerant_message_end(workspace().selection_bits, mPlan.information_bits); end)
    {
        bound = std::min(bound, end->eom_bit / bits_per_octet);
        tolerant = true;
    }
    if (payload.size() > bound)
    {
        payload.resize(bound);
    }
    return tolerant;
}

// The held output's figure as rule C reads it: its exact EOM and its pooled agreement ratio.
PassFigure BurstCompletion::held_figure() const noexcept
{
    return PassFigure{mHeldFigure.exact_eom(), AgreementCount{mHeldFigure.agreeing(), mHeldFigure.counted()}.ratio()};
}

// -----------------------------------------------------------------------------
// BurstCompletion::record_product  (the burst's product, taken with its figures)
// -----------------------------------------------------------------------------
// 50K view: The copy the job delivers unless a pass replaces it: the selection's choice (a short
//   burst) or the windows' output (a long one). The second pass is rebuilt from it, rule C and
//   the no-message gate read its figures, and the burst's record shows them.
// Detailed view: The payload is taken, not copied (swapped in, the caller's vector left empty).
//   The figure (exact EOM, agreement ratio), the agreement count and whether the message is
//   complete are kept for the pass; the record gets whether it is the whole-burst decode, its
//   exact EOM, its agreement counts, its octets and its FNV-1a hash (receive_prefix_fingerprint),
//   so a host can tell the candidates apart.
// 5th-grade view: Put the chosen copy on the desk with its score card, ready to compare with a
//   second try.
// -----------------------------------------------------------------------------
void BurstCompletion::record_product(std::vector<std::uint8_t>& payload, const PassFigure& figure, const AgreementCount& count, bool whole_burst, bool message_complete)
{
    mProduct.swap(payload);
    payload.clear();
    mProductFigure = figure;
    mProductCount = count;
    mProductMessageComplete = message_complete;
    mSecondPass.product_whole_burst = whole_burst;
    mSecondPass.product_exact_eom = figure.exact_eom;
    mSecondPass.product_agreeing = count.agreeing;
    mSecondPass.product_counted = count.counted;
    mSecondPass.product_octets = mProduct.size();
    mSecondPass.product_hash = receive_prefix_fingerprint(mProduct);
}

// -----------------------------------------------------------------------------
// BurstCompletion::second_pass_skip  (why the pass does not run on the product)
// -----------------------------------------------------------------------------
// 50K view: The second pass's gate on the recorded product:
//   none when the pass runs, else the reason the burst's record carries.
// Detailed view: In order: gap when a capture gap was pending or recorded, or a repair ran;
//   no_agreement when the product carries no agreement count, except at 75 bps, where no decode
//   carries one and the pass runs on every held product (224 to 299 of 300 offline with
//   the pass on every burst, 273 with it only where no exact EOM was read); strong when the
//   product reads an exact EOM with an agreement at or over 0.995 (second_pass_wanted false).
// 5th-grade view: Skip the second look if the recording has a hole, if there is no score to
//   compare, or if the first copy is already clearly right.
// -----------------------------------------------------------------------------
SecondPassSkip BurstCompletion::second_pass_skip(bool has_agreement) const noexcept
{
    if (mGapDamaged)
    {
        return SecondPassSkip::gap;
    }
    // 75 bps reports no agreement for any decode, so its pass runs on every held product.
    if (!has_agreement && mPlan.mode.data_rate != DataRate::bps75)
    {
        return SecondPassSkip::no_agreement;
    }
    if (!second_pass_wanted(mProductFigure))
    {
        return SecondPassSkip::strong;
    }
    return SecondPassSkip::none;
}

// -----------------------------------------------------------------------------
// BurstCompletion::deliver_or_arm  (the product queued now, or the pass armed)
// -----------------------------------------------------------------------------
// 50K view: The end of the selection half: the product goes to the queue now when the pass is
//   skipped; else the pass (or the lanes' passes) is armed for run_passes on the job's audio
//   (the selection's window). has_agreement says whether the product carries an agreement count.
// Detailed view: The skip comes from second_pass_skip and is recorded. Where the lanes' passes
//   are armed and the lanes disagree (two or more judged), a strong product or one with no
//   agreement runs the passes anyway; a capture gap still skips them. A skipped burst goes to
//   deliver_product, which also settles the lanes' own selection and its alternates.
// 5th-grade view: If the first copy is clearly good, mail it now; if not, plan the second look.
// -----------------------------------------------------------------------------
void BurstCompletion::deliver_or_arm(bool has_agreement)
{
    mSecondPass.skip = second_pass_skip(has_agreement);
    if (mLanePassPending && mLaneSelection.judged >= 2U && (mSecondPass.skip == SecondPassSkip::strong || mSecondPass.skip == SecondPassSkip::no_agreement))
    {
        mSecondPass.skip = SecondPassSkip::none; // the lanes disagree: the passes run whatever the product's figure says
    }
    if (mSecondPass.skip != SecondPassSkip::none)
    {
        deliver_product();
        return;
    }
    // The pass runs on the job's audio (the selection's window), after the selection.
    mSecondPassPending = true;
}

// -----------------------------------------------------------------------------
// BurstCompletion::deliver_product  (the product and the lanes' alternates, with no pass)
// -----------------------------------------------------------------------------
// 50K view: Queues the recorded product as the burst's octets, then the lanes' other candidates
//   as alternates. It is the fallback of every pass path: a skipped pass, a truncated window, a
//   failed rebuild or decode, rule C keeping the product, a lanes' selection with no order.
// Detailed view: When the lanes' passes were armed and do not run, the lanes' selection of the
//   burst's end stands: it is counted here and its order delivered. An empty product queues no
//   copy of its own and takes no first-delivery claim; the alternates are queued either way,
//   and the product is cleared.
// 5th-grade view: No second look this time: mail the copy on the desk, then the close calls.
// -----------------------------------------------------------------------------
void BurstCompletion::deliver_product()
{
    if (mLanePassPending)
    {
        mLanePassPending = false; // no pass: the lanes' own selection stands, its order delivered
        count_lane_selection();
    }
    if (!mProduct.empty())
    {
        emit(mProduct);
    }
    deliver_extra_candidates(mProduct);
    mProduct.clear();
}

// -----------------------------------------------------------------------------
// BurstCompletion::complete_second_pass  (the single second pass: rebuild, re-sample, decode, rule C)
// -----------------------------------------------------------------------------
// 50K view: The second pass on one product: the product is
//   rebuilt as transmitted audio, the capture's transmit clock is measured against it, the
//   capture is re-sampled onto that clock and decoded whole again, and rule C chooses between the
//   product and the new decode. It runs from run_passes when the lanes did not arm their passes.
//   Anything that fails delivers the product.
// Detailed view: A window with either flag set, or no audio, records the truncated skip. The
//   rebuild reads the primary lane's mode, the product's payload and completeness, the blocks
//   completed, the preamble sample relative to the window (anchored only when it lies inside:
//   pass 2 is anchored on the preamble or does not run) and the last end relative to the
//   window, so the pass decodes the tail lane B rode. The re-sampled buffer is the workspace's,
//   grown to the window when shorter. A failed prepare records prepare_failed with its message,
//   and records the rejected clock reading where there is one; the no-message gate reads
//   it. A decode that fails or is not a turbo decode records decode_failed. Otherwise the
//   pass's payload is cut like the product's, its figures recorded, and rule C
//   (deliver_rule_c: an exact EOM first, then the agreement, ties to the pass except a 75 bps
//   tie on the nominal clock) picks it or the product, the chosen copy is queued as the burst's
//   octets, then, on a tie whose copies differ, the other as an alternate
//   (two_pass_tie_alternate), then the lanes' alternates; the product is then cleared. Each run counts in second_pass_runs, each failure in
//   second_pass_failed, each pass chosen in second_pass_chosen.
// 5th-grade view: Rebuild what the sender must have sent, use it to correct the speed of the
//   recording, listen again, and keep whichever reading is better.
// -----------------------------------------------------------------------------
SecondPassOutcome BurstCompletion::complete_second_pass(std::span<const float> burst_audio, const CaptureWindow& window)
{
    mSecondPassPending = false;
    if (window.truncated || window.dropped || burst_audio.empty())
    {
        mSecondPass.skip = SecondPassSkip::truncated;
        deliver_product();
        return mSecondPass;
    }
    FirstPassDecode first{};
    first.mode = lane(LaneId::primary).snapshot.mode;
    first.payload = mProduct;
    first.message_complete = mProductMessageComplete;
    first.completed_blocks = mEnd.blocks_completed;
    if (mPreambleSample && *mPreambleSample >= window.first_sample)
    {
        first.first_preamble_sample = ::modem::common::narrow<std::size_t>(*mPreambleSample - window.first_sample);
    }
    mSecondPass.anchored = first.first_preamble_sample.has_value();
    if (mEndLastSample > window.first_sample)
    {
        first.end_sample = ::modem::common::narrow<std::size_t>(mEndLastSample - window.first_sample); // the last end: the tail lane B rode
    }
    if (workspace().resampled.size() < burst_audio.size())
    {
        workspace().resampled.resize(burst_audio.size());
    }
    const auto resampled = std::span<float>{workspace().resampled}.first(burst_audio.size());
    ++mCounters.second_pass_runs;
    const auto prepared = prepare_second_pass(burst_audio, first, mOptions.second_pass_options, workspace().two_pass, resampled);
    if (!prepared)
    {
        mSecondPass.skip = SecondPassSkip::prepare_failed;
        mSecondPass.error_message = prepared.error().message;
        // A rejected clock reading is still recorded, so the record can judge the rejection
        // and the no-message gate reads it.
        if (const auto& reading = workspace().two_pass.clock_reading())
        {
            record_pass_clock(mSecondPass, *reading, window.first_sample);
        }
        ++mCounters.second_pass_failed;
        deliver_product();
        return mSecondPass;
    }
    record_pass_clock(mSecondPass, prepared.value().clock, window.first_sample);
    auto decoded = decode_serial_burst(resampled, capture_decode_options(mOptions.whole_burst, true));
    // At 75 bps the walk's own decode is the pass's (no turbo decode runs on that mode): it
    // equals a fresh receiver's on every one of the 160 75 bit/s moderate-channel development renders ( step 0).
    const bool seventy_five = first.mode.data_rate == DataRate::bps75;
    if (!decoded || (!decoded.value().turbo_decoded && !seventy_five))
    {
        mSecondPass.skip = SecondPassSkip::decode_failed;
        mSecondPass.error_message = decoded ? "the re-sampled capture's decode is not a turbo decode" : decoded.error().message;
        ++mCounters.second_pass_failed;
        deliver_product();
        return mSecondPass;
    }
    auto& second = decoded.value();
    bound_whole_payload(second.payload, second.eom_found);
    const PassFigure second_figure{second.eom_found && second.eom_bit_errors == 0U, second.agreement.ratio()};
    mSecondPass.ran = true;
    mSecondPass.second_exact_eom = second_figure.exact_eom;
    mSecondPass.second_agreeing = second.agreement.agreeing;
    mSecondPass.second_counted = second.agreement.counted;
    mSecondPass.second_octets = second.payload.size();
    mSecondPass.second_hash = receive_prefix_fingerprint(second.payload);
    deliver_rule_c(second.payload, second_figure);
    return mSecondPass;
}

// -----------------------------------------------------------------------------
// BurstCompletion::deliver_rule_c  (the single pass's deliveries, by rule C)
// -----------------------------------------------------------------------------
// 50K view: Rule C (choose_two_pass; at 75 bps choose_two_pass_without_agreement) picks the
//   product or pass 2's copy, and the copies go out: the chosen one as the burst's octets, and
//   on a tie whose copies differ the other one after it as an alternate
//   (an unresolved choice sends every distinct candidate, the
//   preferred first).
// Detailed view: The choice is recorded in chose_second. At 75 bps with a product, a tie goes
//   to the pass only when its clock is off nominal (second_pass_moved_clock on the clock it
//   recorded), else to the product; elsewhere, or with no product, a tie goes to the
//   pass. A chosen pass counts in second_pass_chosen and is queued, with the product after it
//   on a tie (labeled by product_label). A product chosen on a tie is queued with pass 2's copy
//   after it (labeled product_pass). The lanes' alternates come last, skipping either copy
//   already queued; the product is then cleared. A product chosen with no tie goes out as with
//   no pass (deliver_product).
// 5th-grade view: Mail the better reading; when the two scored the same and say different
//   things, mail the other one too, after it.
// -----------------------------------------------------------------------------
void BurstCompletion::deliver_rule_c(std::span<const std::uint8_t> second_payload, const PassFigure& second_figure)
{
    // At 75 bps the decoder reports no agreement, so a tie carries no evidence: pass 2 goes
    // first only when it read the burst on a clock it measured off nominal ( gate). An
    // empty product has nothing to send first, so rule C's own tie rule stands for it.
    const bool seventy_five = lane(LaneId::primary).snapshot.mode.data_rate == DataRate::bps75 && !mProduct.empty();
    const auto choice =
        seventy_five ? choose_two_pass_without_agreement(mProductFigure, second_figure, second_pass_moved_clock(mSecondPass.clock_error_ppm)) : choose_two_pass(mProductFigure, second_figure);
    mSecondPass.chose_second = choice == TwoPassChoice::second_pass;
    const bool tie_alternate = two_pass_tie_alternate(mProductFigure, mProduct, second_figure, second_payload);
    if (!mSecondPass.chose_second && !tie_alternate)
    {
        deliver_product();
        return;
    }
    if (mSecondPass.chose_second)
    {
        ++mCounters.second_pass_chosen;
        emit(second_payload);
        if (tie_alternate)
        {
            alternate(mProduct, product_label());
        }
    }
    else
    {
        emit(mProduct);
        alternate(second_payload, AlternateLabel{LaneSource::product_pass, ::modem::common::widen<double>(second_figure.agreement), second_figure.exact_eom});
    }
    const std::span<const std::uint8_t> first_copy = mSecondPass.chose_second ? second_payload : std::span<const std::uint8_t>{mProduct};
    const std::span<const std::uint8_t> other_copy = mSecondPass.chose_second ? std::span<const std::uint8_t>{mProduct} : second_payload;
    deliver_extra_candidates(first_copy, tie_alternate ? other_copy : std::span<const std::uint8_t>{});
    mProduct.clear();
}

// -----------------------------------------------------------------------------
// BurstCompletion::run_lane_pass  (one of the lanes' passes, from one reference)
// -----------------------------------------------------------------------------
// 50K view: One second pass from one reference copy, as complete_second_pass runs it from the
//   product: the reference rebuilt, the clock measured against it, the capture re-sampled and
//   decoded whole, by the batch decoder or (product_stream_pass) through the held stream. The
//   result stays in the LanePass as a candidate; nothing is delivered here. A pass that cannot
//   be made is left out (pass.ran false).
// Detailed view: The rebuild is set up as in complete_second_pass (the anchor, the last end,
//   the re-sampled buffer), from the reference's payload and completeness. Each pass counts in
//   second_pass_runs and lanes_passes; a failure records its skip, its message and any clock
//   reading in the burst's record and counts in second_pass_failed. The record's skip is
//   therefore the last pass's outcome, its clock the last reading taken and its message the last
//   failure's (the product's own pass runs last). A batch decode is cut like any decode without
//   an EOM and its figure kept; a pass that ran sets the skip to none.
// 5th-grade view: Take one version, use it to correct the recording's speed, and listen again.
// -----------------------------------------------------------------------------
void BurstCompletion::run_lane_pass(std::span<const float> burst_audio, const CaptureWindow& window, LanePass& pass)
{
    FirstPassDecode first{};
    first.mode = lane(LaneId::primary).snapshot.mode;
    first.payload = pass.reference;
    first.message_complete = pass.message_complete;
    first.completed_blocks = mEnd.blocks_completed;
    if (mPreambleSample && *mPreambleSample >= window.first_sample)
    {
        first.first_preamble_sample = ::modem::common::narrow<std::size_t>(*mPreambleSample - window.first_sample);
    }
    mSecondPass.anchored = first.first_preamble_sample.has_value();
    if (mEndLastSample > window.first_sample)
    {
        first.end_sample = ::modem::common::narrow<std::size_t>(mEndLastSample - window.first_sample); // the last end: the tail lane B rode
    }
    if (workspace().resampled.size() < burst_audio.size())
    {
        workspace().resampled.resize(burst_audio.size());
    }
    const auto resampled = std::span<float>{workspace().resampled}.first(burst_audio.size());
    ++mCounters.second_pass_runs;
    ++mCounters.lanes_passes;
    const auto prepared = prepare_second_pass(burst_audio, first, mOptions.second_pass_options, workspace().two_pass, resampled);
    if (!prepared)
    {
        mSecondPass.skip = SecondPassSkip::prepare_failed;
        mSecondPass.error_message = prepared.error().message;
        if (const auto& reading = workspace().two_pass.clock_reading())
        {
            record_pass_clock(mSecondPass, *reading, window.first_sample);
        }
        ++mCounters.second_pass_failed;
        return;
    }
    record_pass_clock(mSecondPass, prepared.value().clock, window.first_sample);
    if (pass.source == LaneSource::product_stream_pass)
    {
        run_stream_pass(resampled, pass);
        return;
    }
    auto decoded = decode_serial_burst(resampled, capture_decode_options(mOptions.whole_burst, true));
    if (!decoded || !decoded.value().turbo_decoded)
    {
        mSecondPass.skip = SecondPassSkip::decode_failed;
        mSecondPass.error_message = decoded ? "the re-sampled capture's decode is not a turbo decode" : decoded.error().message;
        ++mCounters.second_pass_failed;
        return;
    }
    auto& second = decoded.value();
    bound_whole_payload(second.payload, second.eom_found);
    pass.payload = std::move(second.payload);
    pass.count = second.agreement;
    pass.figure = PassFigure{second.eom_found && second.eom_bit_errors == 0U, pass.count.ratio()};
    pass.ran = true;
    mSecondPass.skip = SecondPassSkip::none;
}

// -----------------------------------------------------------------------------
// BurstCompletion::run_stream_pass  (the held stream's pass over the re-sampled capture)
// -----------------------------------------------------------------------------
// 50K view: The offline path in the class (lane_stream_pass.hpp): a held BodyReceiveStream runs
//   over the clock-corrected capture, its own EOM bounding the burst, and one turbo window
//   decodes every block it delivered. It runs from run_lane_pass for the product_stream_pass
//   reference, only when the host configured the workspace's stream pass (pass_stream).
// Detailed view: The blocks it spanned (the record keeps its earlier value when the stream
//   spanned none), its EOM and how it ended go into the record. A stream that did not decode
//   records decode_failed and is left out. Otherwise its octets are cut at its exact EOM or,
//   without one, as any decode without an EOM; its on-time body symbols become the screen's
//   third stream (mPassStreamLane, with the stream's training frequency and delay spread), on
//   which the passes' selection scores every candidate; the pass gets its octets, agreement and
//   figure.
// 5th-grade view: Replay the corrected recording through a careful listener that stops at the
//   message's end, and write down what it heard.
// -----------------------------------------------------------------------------
void BurstCompletion::run_stream_pass(std::span<const float> resampled, LanePass& pass)
{
    if (!workspace().stream_pass || !workspace().stream_pass->configured())
    {
        return;
    }
    auto streamed = workspace().stream_pass->decode(resampled);
    mSecondPass.pass_stream_blocks = streamed.blocks != 0U ? streamed.blocks : mSecondPass.pass_stream_blocks;
    mSecondPass.pass_stream_eom = streamed.stream_eom;
    mSecondPass.pass_stream_end = streamed.stream_end;
    if (!streamed.decoded)
    {
        mSecondPass.skip = SecondPassSkip::decode_failed;
        mSecondPass.error_message = "the held stream's pass over the re-sampled capture did not decode";
        ++mCounters.second_pass_failed;
        return;
    }
    bound_whole_payload(streamed.octets, streamed.exact_eom);
    mPassStreamSymbols = std::move(streamed.on_time_body);
    mPassStreamLane = LaneSymbols{mPassStreamSymbols, streamed.training_frequency_hz, streamed.delay_spread_symbols};
    pass.payload = std::move(streamed.octets);
    pass.count = streamed.agreement;
    pass.figure = PassFigure{streamed.exact_eom, pass.count.ratio()};
    pass.ran = true;
    mSecondPass.skip = SecondPassSkip::none;
}

// -----------------------------------------------------------------------------
// BurstCompletion::run_lane_passes  (the three references, and the order they run in)
// -----------------------------------------------------------------------------
// 50K view: Sets up the lanes' passes and runs each that applies: from the best candidate of the
//   burst's end (the batch decoder), from the product (the batch decoder) and from the product
//   again through the held stream (lane_stream_pass) where the host gave one.
//   complete_lane_passes then puts the copies and the passes through one selection.
// Detailed view: passes[0] is the best candidate's (best_pass), passes[1] the product's
//   (product_pass), passes[2] the product's through the held stream (product_stream_pass); each
//   carries its reference's message completeness. The best's pass is left out when the product
//   is the best (the same reference twice), and the stream pass when the workspace has no
//   configured stream pass; the product's own pass always runs. The held stream's pass runs
//   first (it read the winning copy on recorded live bursts), then the
//   best's, then the product's. The array keeps its order, so the selection reads the
//   candidates as before.
// 5th-grade view: Take up to three versions and give each its own second look, the most careful
//   listener first.
// -----------------------------------------------------------------------------
void BurstCompletion::run_lane_passes(std::span<const float> burst_audio, const CaptureWindow& window, std::size_t best, std::array<LanePass, 3>& passes)
{
    passes[0].reference = mLaneProducts[best];
    passes[0].source = LaneSource::best_pass;
    passes[0].message_complete = mLaneMessageEnded[best];
    passes[1].reference = mProduct;
    passes[1].source = LaneSource::product_pass;
    passes[1].message_complete = mProductMessageComplete;
    passes[2].reference = mProduct;
    passes[2].source = LaneSource::product_stream_pass;
    passes[2].message_complete = mProductMessageComplete;
    const bool product_is_best = std::ranges::equal(mProduct, mLaneProducts[best]);
    const bool stream = workspace().stream_pass && workspace().stream_pass->configured();
    static constexpr std::array<std::size_t, 3> run_order{2U, 0U, 1U};
    for (const auto index : run_order)
    {
        if ((index == 0U && product_is_best) || (index == 2U && !stream))
        {
            continue;
        }
        run_lane_pass(burst_audio, window, passes[index]);
    }
}

// -----------------------------------------------------------------------------
// BurstCompletion::complete_lane_passes  (the lanes' passes and their selection)
// -----------------------------------------------------------------------------
// 50K view: The lanes disagreed, so the capture is decoded whole again on the clock measured
//   against the best candidate of the burst's end and against the product (the arbitrated
//   windows, or the whole-burst decode where the selection made it the product), and the copies
//   and the passes go through one selection. The candidate the single-lane receiver delivers
//   (the product, or its pass when rule C chooses it) is preferred. The winner is queued as the
//   burst's octets and the rest of the order as alternates. It runs from run_passes.
// Detailed view: A window with either flag set, or no audio, records the truncated skip and
//   delivers the product and the lanes' own order, as the product's pass would. Otherwise the
//   candidates are the six slots of the burst's end (a lane's product only when complete, the
//   others when not empty), the product (source whole_burst or mixed), then each pass that ran.
//   The product's own pass is passes[1] whether or not the product is the best candidate (the
//   best's pass is left out when they are the same); reading passes[0] there had lost rule C's
//   choice and kept a wrong product first, on a test burst with a -1000 ppm clock offset. A pass
//   counts as rule C's choice only as a whole copy (record_product_pass). The screen scores every
//   candidate on the two lanes' streams and on the stream pass's clock-corrected symbols (empty
//   when it did not run): recorded for every candidate, leading only under the pass_stream
//   figure option. The selection is counted and timed (lanes_pass_microseconds).
// 5th-grade view: Put every version and every second look side by side, prefer what one listener
//   alone would have sent, and mail the winner first and the close calls after it.
// -----------------------------------------------------------------------------
SecondPassOutcome BurstCompletion::complete_lane_passes(std::span<const float> burst_audio, const CaptureWindow& window)
{
    mSecondPassPending = false;
    if (window.truncated || window.dropped || burst_audio.empty())
    {
        mSecondPass.skip = SecondPassSkip::truncated;
        deliver_product();
        return mSecondPass;
    }
    mLanePassPending = false;
    const auto started = std::chrono::steady_clock::now();
    // The references: the best candidate of the burst's end (its pass left out where it is the
    // product), and the product (the arbitrated windows, or the whole-burst decode).
    const bool whole = mSecondPass.product_whole_burst;
    const auto best = std::min(mLaneBest, lane_product_count - 1U);
    std::array<LanePass, 3> passes{};
    run_lane_passes(burst_audio, window, best, passes);
    const auto pass_count = passes.size();
    // The candidates, as at the burst's end (the lanes' products, the arbitrated windows,
    // the whole decode over each lane, lane B's stream payload), then the product, then the
    // passes that ran.
    std::array<LaneCandidate, lane_candidate_limit> candidates{};
    std::size_t count = 0U;
    static constexpr std::array<LaneSource, lane_product_count> sources{LaneSource::primary,       LaneSource::second,       LaneSource::mixed,
                                                                        LaneSource::primary_whole, LaneSource::second_whole, LaneSource::second_stream};
    for (std::size_t slot = 0U; slot < lane_product_count; ++slot)
    {
        const bool complete = slot < lane_count ? mLaneComplete[slot] : !mLaneProducts[slot].empty();
        candidates[count++] = LaneCandidate{mLaneProducts[slot], complete && !mLaneProducts[slot].empty(), mLaneFigures[slot].exact_eom, mLaneCounts[slot], sources[slot]};
    }
    candidates[count++] = LaneCandidate{mProduct, true, mProductFigure.exact_eom, mProductCount, whole ? LaneSource::whole_burst : LaneSource::mixed};
    // The single-lane receiver delivers the product, or its pass when rule C chooses it: the
    // product's own pass is passes[1] in every case, whether or not the product is the best.
    std::size_t preferred = lane_product_count;
    const auto& product_pass = passes[1];
    for (std::size_t index = 0U; index < pass_count; ++index)
    {
        const auto& pass = passes[index];
        if (!pass.ran)
        {
            continue;
        }
        if (&pass == &product_pass && record_product_pass(pass))
        {
            preferred = count;
        }
        candidates[count++] = LaneCandidate{pass.payload, true, pass.figure.exact_eom, pass.count, pass.source};
    }
    const auto& primary = lane(LaneId::primary);
    const auto& second = lane(LaneId::second);
    // The lanes' streams, and the stream pass's clock-corrected symbols as the third (empty
    // when it did not run): every candidate is scored on it too, for the record (the
    // figure option says whether it leads).
    const std::array<LaneSymbols, 3> streams{LaneSymbols{mLaneOnTime[0], primary.snapshot.training_frequency_hz, primary.snapshot.delay_spread_symbols},
                                             LaneSymbols{mLaneOnTime[1], second.snapshot.training_frequency_hz, second.snapshot.delay_spread_symbols}, mPassStreamLane};
    const std::span<const LaneCandidate> judged{candidates.data(), count};
    mLaneSelection = select_lane_candidates(judged, preferred, streams, mPlan.mode, mPlan.information_bits / bits_per_octet, mOptions.lane_selection_options, workspace().screen);
    count_lane_selection();
    mCounters.lanes_pass_microseconds = static_cast<std::uint32_t>(std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now() - started).count());
    deliver_lane_order(judged);
    mProduct.clear();
    return mSecondPass;
}

// -----------------------------------------------------------------------------
// BurstCompletion::record_product_pass  (the product's own pass, as rule C reads it)
// -----------------------------------------------------------------------------
// 50K view: Records the product's pass in the burst's record, as the single pass would, and
//   returns whether the single-lane receiver would deliver it in place of the product; then it,
//   not the product, is the selection's preferred candidate.
// Detailed view: The record gets ran, the pass's exact EOM, agreement counts, octets and hash.
//   Only a whole copy counts: one with an exact EOM, or at least as long as the product; a pass
//   that read no EOM and stopped short of the product is partial and is not judged. A whole
//   copy is chosen when choose_two_pass picks it.
// 5th-grade view: Write down the second look's score and say whether it beats the first copy;
//   a reading cut short does not count.
// -----------------------------------------------------------------------------
bool BurstCompletion::record_product_pass(const LanePass& pass)
{
    mSecondPass.ran = true;
    mSecondPass.second_exact_eom = pass.figure.exact_eom;
    mSecondPass.second_agreeing = pass.count.agreeing;
    mSecondPass.second_counted = pass.count.counted;
    mSecondPass.second_octets = pass.payload.size();
    mSecondPass.second_hash = receive_prefix_fingerprint(pass.payload);
    const bool whole_copy = pass.figure.exact_eom || pass.payload.size() >= mProduct.size();
    return whole_copy && choose_two_pass(mProductFigure, pass.figure) == TwoPassChoice::second_pass;
}

// -----------------------------------------------------------------------------
// BurstCompletion::deliver_lane_order  (the passes' selection, queued in its order)
// -----------------------------------------------------------------------------
// 50K view: Queues the passes' selection: the winner as the burst's octets, every other
//   candidate in the selection's order as its own message after it. This order replaces the
//   alternates kept at the burst's end.
// Detailed view: With an empty order (the selection did not run) the product is delivered as
//   with no pass. A winner that is a pass sets chose_second and counts in second_pass_chosen
//   and lanes_pass_chosen; each alternate counts in lanes_extra_delivered and carries its label
//   from the passes' selection (label_of).
// 5th-grade view: Mail the winner first, then the close calls in order, each with its tag.
// -----------------------------------------------------------------------------
void BurstCompletion::deliver_lane_order(std::span<const LaneCandidate> candidates)
{
    mExtraCandidates.clear();
    if (mLaneSelection.order_count == 0U)
    {
        deliver_product();
        return;
    }
    const auto& winner = candidates[mLaneSelection.winner_index()];
    const bool pass_won = lane_source_is_pass(winner.source);
    mSecondPass.chose_second = pass_won;
    mCounters.second_pass_chosen += pass_won ? 1U : 0U;
    mCounters.lanes_pass_chosen += pass_won ? 1U : 0U;
    emit(winner.octets);
    for (std::size_t index = 1U; index < mLaneSelection.order_count; ++index)
    {
        ++mCounters.lanes_extra_delivered;
        const auto candidate = mLaneSelection.order[index];
        alternate(candidates[candidate].octets, label_of(candidate));
    }
}

} // namespace modem::m110a

#endif // M110_BODY_RECEIVER_CIR_ENGINE
