// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// streaming_burst_decoder - the burst schedule of the streaming turbo decode: when a
// window is decoded, which lane's decode is delivered, where the message ends, which
// bursts are held to their end, the hand-off of a held burst to its completion job and the
// delivery of the jobs' copies in burst order, and the routes
// that work from the host's capture ring: the capture-gap repair, the no-relock repair,
// the 4800 bps whole-block decode and the 75 bps route (capture_routes.hpp).
// =============================================================================
// A host that streams a burst a window at a time (the terminal's turbo worker) made
// these decisions itself. The core runs one to n receiver paths and makes every receive
// decision, so they live here, owning no threads, rings or clocks (the threading contract
// is below):
//  - one to n lanes (two today: the primary receiver and the second, timing tracker
//    off), each with its T/2 history ring and burst stream, its burst snapshot, its block
//    counts and its TurboWindowDecoder with its carry;
//  - the pairing of the second receiver's burst with the primary's; the second lane
//    leaves the burst when it falls behind, and leaves only the arbitration when it fails
//    a window (it decodes on for its own product and for the tail);
//  - the window schedule while the burst runs and its finalize once the burst has ended,
//    with the tail on the second lane when the primary ends on a loss of lock while the
//    second lane is still in the burst;
//  - the output: the octet packer, the incumbent lane and the windowed figure; a held
//    burst's output (a short-interleave burst for the selection,; a long one for the
//    second pass) and each lane's own product while the burst is held;
//  - the completion jobs (burst_completion.hpp): when a held burst's windows are done, or
//    the next begin cuts them short, its completion (the whole-burst decode and the
//    selection, the lanes' screen, the passes) becomes a job of its own, so the next burst
//    acquires at once and nothing is dropped; the jobs' deliveries go to the sink in burst
//    order, with a deadline per burst as a backstop and a stop that drains while the sink
//    takes octets;
//  - the capture routes, owned here and driven through this class.
//
// Events come in per lane, in arrival order, on one thread (the host's decode thread).
// Windows go out in two phases so a host decodes the lanes in parallel: plan_window() hands
// one job per lane, the host runs each with run_job(), then commit_window() arbitrates,
// cuts at the message end and emits. Octets go out through a typed DecodeSink. Audio comes
// in on request: audio_request() names the capture window to copy (a completion job's,
// oldest first, or a route's), the host copies it from its ring once the window is in, or
// its own wait for the tail is over, and hands it to complete_audio(), whose report says
// what the host prints and executes. What stays with the host: its threads and rings
// (the completion thread among them), its audio-clock waits (it tells the class when one
// is over), its capture ring (it answers the requests, and tells the class the capture
// position once a pass: tick()), the DTE's late-burst rule, and the NO DCD holds at the
// receiver, which it sets on its audio thread by the rules in receive_rules.hpp and lifts
// as the reports say.
//
// Threading contract. The class is not thread-safe, with two exceptions. First, between a
// plan_window() that returned a plan and the commit_window() of that plan, the only calls
// are run_job(), one per job of the plan, each from any thread, concurrently with the
// other lanes' jobs but never the same lane twice; a job touches only its lane's decoder
// and carry and reads its lane's stream. Second, a completion job taken with
// runnable_job() runs on one thread of the host's (job->run(completion_workspace()), one
// job at a time on that workspace) while the decode thread goes on: the job works on its
// own copies, queues its deliveries instead of calling the sink, and publishes its records
// for the decode thread to read; job_done() follows on the decode thread. Every other call
// is single-threaded and never overlaps a plan/commit pair. complete_audio() may run for
// seconds (the gap search).
// =============================================================================
#pragma once

#include "modem/common/completion_deadline.hpp"
#include "modem/common/convert.hpp"
#include "modem/m110a/body_receive_stream.hpp"
#include "modem/m110a/burst_selection.hpp"
#include "modem/m110a/capture_routes.hpp"
#include "modem/m110a/lane_product.hpp"
#include "modem/m110a/lane_selection.hpp"
#include "modem/m110a/serial_burst_decode.hpp"
#include "modem/m110a/turbo_window_decoder.hpp"
#include "modem/m110a/two_pass_receiver.hpp"
#include "modem/m110a/two_pass_selection.hpp"
#include "modem/m110a/window_arbiter.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <memory>
#include <optional>
#include <span>
#include <utility>
#include <vector>

namespace modem::m110a
{

#if M110_BODY_RECEIVER_CIR_ENGINE

enum class LaneId : std::uint8_t
{
    primary,
    second
};

inline constexpr std::size_t lane_count = 2U;

// A burst as the host snapshots it at the receiver's burst begin: the context's fields,
// its preamble tail copied (the span is valid only during the call), the capture position
// of the begin (the pairing and the routes' audio range) and whether the burst takes the
// whole-block route (receive_rules.hpp, applied by the host on its audio thread).
struct BurstSnapshot
{
    BodyMode mode{};
    BodyBlockPlan plan{};
    // The first body symbol, absolute in the tap's symbol count; how the tapped pairs are read
    // (an early-half acquisition reads one half sample earlier before the seam); the most body
    // blocks the receiver equalizes for the burst.
    std::uint64_t first_body_symbol{};
    BodyReceiveTimingAlignment timing_alignment{};
    std::size_t block_limit{};
    // The trained equalizer geometry and the preamble channel seed (seeded false: none).
    std::size_t feedforward_taps{};
    std::size_t cursor{};
    BodyAdaptiveReceiver::CirChannelSeed seed{};
    // The newest preamble tribits, newest last, and how many are in use.
    std::array<std::uint8_t, turbo_burst_preamble_tail_symbols> tail{};
    std::size_t tail_size{};
    // The host's capture position at the begin event, in capture samples.
    std::uint64_t capture_sample{};
    // The receiver's lag on reporting the begin (BodyReceiveBurstContext::begin_lag_samples
    // and begin_lag_symbols): the class takes it off capture_sample and off the symbols tapped.
    std::uint64_t begin_lag_samples{};
    std::uint64_t begin_lag_symbols{};
    bool whole_block{};
    // The acquisition's carrier and delay spread, for the lane selection's screen.
    float training_frequency_hz{};
    std::size_t delay_spread_symbols{};
};

[[nodiscard]] BurstSnapshot snapshot_burst(const BodyReceiveBurstContext& burst, std::uint64_t capture_sample, bool whole_block) noexcept;

struct BeginReport
{
    BurstRoute route{BurstRoute::windowed};
    bool armed{};  // windows will be decoded: the preamble seed is there, the workspace sized, the history held the burst start
    bool paired{}; // the second receiver's burst joined this one (either lane's begin may complete the pair)
    // How far apart the two lanes' begins were, in capture samples.
    std::uint64_t pair_distance_samples{};
    // What this begin took from the previous burst: its two-lane counters, and whether its
    // completion (its held output, its selection and passes) became a job of its own
    // because this burst began first: cut short when its windows were not done.
    DualCounters previous_burst{};
    bool completion_queued{};
    bool completion_cut_short{};
    // The routes: a no-relock watch still running for the previous burst is withheld (the
    // host prints its line, counts a failed validation and lifts that burst's hold, before
    // this begin's own lines), and a whole-block burst holds its NO DCD from here.
    bool repair_withheld{};
    BurstId withheld_burst{};
    bool hold_from_begin{};
    // A 75 bps burst with the second pass on: the class holds the receiver's own 75 bps
    // octets to the burst's end, so pass 2 can replace them. The host passes each of them to
    // take_adaptive_octets instead of the DTE, and forwards any the class does not take.
    bool hold_adaptive_payload{};
};

// One window to decode, one job per lane that takes part (the primary first). The
// requests view the lanes' streams: run every job, then commit_window(), before the next
// event. `seed` is the seed the window decodes from, for the host's log.
struct WindowPlan
{
    struct Job
    {
        LaneId lane{LaneId::primary};
        TurboWindowRequest request{};
        BodyAdaptiveReceiver::CirChannelSeed seed{};
    };

    WindowSpan window{};
    // trim_at_eom: a finalize window of a burst the receiver ended at an EOM, so the payload
    // ends at the decode's EOM; finalizing: a window of the finalize (the burst has ended);
    // job_count: the jobs to run, 1 (the primary) or 2.
    bool trim_at_eom{};
    bool finalizing{};
    std::array<Job, lane_count> jobs{};
    std::size_t job_count{};
};

// What plan_window() returns: a window to run, or none yet; the finalize's start (the
// burst has ended and its last windows begin) and its end; a second lane dropped for
// falling behind the primary.
struct PlanResult
{
    std::optional<WindowPlan> plan{};
    bool finalize_started{};
    bool finalize_done{};
    DualCounters dual{}; // with finalize_done
    bool second_dropped_behind{};
};

// One lane's decode of a window, for the host's log: exact_eom_flush says the exact EOM word
// and its flush lie in the emitted span.
struct LaneReport
{
    bool decoded{};
    WindowQuality quality{};
    bool exact_eom_flush{};
    std::size_t eom_bit_errors{};
    unsigned iterations{};
    unsigned changed_bits{};
};

struct WindowReport
{
    bool primary_failed{}; // the primary's decoder failed: this burst's windows stop
    std::array<LaneReport, lane_count> lanes{};
    bool second_dropped{}; // the second lane had no decode of this window and left the arbitration (it stays in the burst)
    bool arbitrated{};     // both lanes decoded: chosen and switched are the arbiter's
    ReceiveLane chosen{ReceiveLane::primary};
    bool switched{};
    EmitRange range{};
    std::size_t octets_emitted{}; // the octets the sink took, or
    std::size_t octets_held{};    // the octets held for the selection or the second pass
    bool windows_done{};          // the message ended, or the finalize's last window: no more windows
    DualCounters dual{};          // with windows_done
    AgreementCount agreement{};   // the delivered decode's agreement over its emitted blocks
    std::size_t emitted_blocks{};
};

// The relock after a capture gap: whether the lane's stream could be adjusted (false
// disarmed the windows), and the 75 bps route's arming for the host's line.
struct RelockReport
{
    bool adjusted{true};
    bool armed_75{};
    RelockOutcome armed{};
};

// The burst's end: a burst released at a gap nothing here can repair lifts its NO DCD now.
struct EndReport
{
    bool lift_hold_now{};
};

// One deadline delivery of a tick: the burst, and the octets of main's product sent for it
// (0: nothing sent, the first delivery left to the job).
struct DeadlineDelivery
{
    BurstId burst{};
    std::size_t octets{};
};

// What a tick did: a held output released because the burst outgrew the capture ring (the
// host prints its line; the release is not work), and the deadlines' deliveries.
struct TickReport
{
    HoldRelease released{};
    // A job past its deadline (the burst's last end plus the bound, completion_deadline_sample)
    // whose first delivery was not out, or an older job's slot a newer deadline closed: main's
    // product for that burst went out as it is (rule bound); an empty one, or one the
    // no-message gate rejected (octets 0), sent nothing and left the first delivery to the job.
    std::vector<DeadlineDelivery> deadlines;
};

// The selection's counters (the host adds the whole decode's wall time, its clock's).
struct SelectionCounters
{
    // The short-interleave selections run, the bursts whose selection took the
    // whole-burst decode, and the held bursts that streamed early (the capture ring outgrown,
    // or a gap).
    std::uint32_t selections{};
    std::uint32_t whole_burst{};
    std::uint32_t streamed_early{};
    std::uint32_t dropped{}; // always 0: a begin hands a held burst to a completion job instead of dropping it
    // The completion jobs: queued, cut short by the next burst's begin (their windows not
    // done), first deliveries made by the deadline (main's product, or an empty or rejected
    // one counted with nothing sent), and the most jobs outstanding at once.
    std::uint32_t completion_jobs{};
    std::uint32_t completion_cut_short{};
    std::uint32_t completion_deadline_hits{};
    std::uint32_t completion_max_depth{};
    // An older burst's first-delivery slot closed at a newer burst's deadline (its later
    // copies are alternates), so the newer one met its deadline in burst order.
    std::uint32_t completion_forced_closures{};
    // Completions the no-message gate rejected: bursts whose
    // every sign of a message was absent (SecondPassOutcome::refused), and the octets
    // main's product held for them. A host reports each one with its figures.
    std::uint32_t completion_refused{};
    std::uint64_t completion_refused_octets{};
    // At a host's stop: bursts whose first delivery the sink still had not taken whole after the
    // drains made no more progress, and their octets (a failure the host reports; nothing is let
    // go silently).
    std::uint32_t completion_stop_undelivered_bursts{};
    std::uint64_t completion_stop_undelivered_octets{};
    float last_windowed_figure{};
    float last_whole_figure{};
    std::uint32_t last_windowed_octets{};
    std::uint32_t last_whole_octets{};
    // The two-lane selection: the bursts both lanes decoded whole, how each was settled, the
    // bursts whose two lanes' products both read an exact EOM and differ, and the candidates
    // delivered after a winner.
    std::uint32_t lanes_compared{};
    std::uint32_t lanes_incomplete{};
    std::uint32_t lanes_identical{};
    std::uint32_t lanes_by_screen{};
    std::uint32_t lanes_by_agreement{};
    std::uint32_t lanes_by_eom{};
    std::uint32_t lanes_unresolved{};
    std::uint32_t lanes_single{};
    std::uint32_t lanes_strong{};
    std::uint32_t lanes_consistent{};
    std::uint32_t lanes_both_suspect{};
    std::uint32_t lanes_exact_differ{};
    std::uint32_t lanes_extra_delivered{};
    // The second pass from each lane's product: the passes run, the bursts whose winner was
    // one of them, and the last burst's wall time in the screen and in the passes.
    std::uint32_t lanes_passes{};
    std::uint32_t lanes_pass_chosen{};
    std::uint32_t lanes_screen_microseconds{};
    std::uint32_t lanes_pass_microseconds{};
    // The whole turbo decode over each lane's buffered symbols (the offline path in the
    // class): the decodes run and the last burst's wall time in them.
    std::uint32_t lanes_whole_decodes{};
    std::uint32_t lanes_whole_microseconds{};
    // The second pass: the decodes it ran, the bursts it delivered, the passes dropped (always 0
    // since a begin hands a held burst to a completion job instead of dropping its pass), and
    // the passes whose rebuild or decode failed.
    std::uint32_t second_pass_runs{};
    std::uint32_t second_pass_chosen{};
    std::uint32_t second_pass_dropped{};
    std::uint32_t second_pass_failed{};
};

// Each lane's T/2 history ring, in symbols (a power of two), and the most symbols a burst
// stream keeps (12 M symbols is about 1.4 h at 2400 baud; a sliding buffer is the memory
// follow-up).
inline constexpr std::size_t default_history_symbols = 8192U;
inline constexpr std::size_t default_maximum_stream_symbols = 12'000'000UZ;

// How far the begin's count back over the preamble may pass the stream's first sample and
// still anchor the second pass there. The count runs at the nominal rate, so a clock moves it
// by its share of the preamble (380 samples early over 600L's 4.8 s at +1000 ppm); a count
// past this limit is no clock's error, and the burst is not anchored. Far inside the pass's
// +-4000-sample search (two_pass_receiver.cpp).
inline constexpr std::uint64_t preamble_count_back_limit_samples = 1000U;

class BurstCompletion;
struct CompletionWorkspace;
struct CompletionDelivery;
struct CompletionSeed;

// The completion job's deadline (D9): the common backstop rule (common/completion_deadline.hpp),
// which the family arbiter's hold follows too.
using ::modem::common::completion_deadline_bound_seconds;
using ::modem::common::completion_deadline_length_factor;
using ::modem::common::completion_deadline_sample;

// The end watch of a held 75 bps burst with no EOM stops early enough for its pass to
// finish before the deadline: this long, plus a share of the window the pass decodes. The
// share is generous against what was measured: the whole-burst decode of a re-sampled 75 bps
// capture took 1.9 s median and 8.0 s at worst on 60 s bursts (P29b mod75, 160 renders).
inline constexpr std::uint64_t pass_cost_floor_samples = std::uint64_t{10U} * body_audio_sample_rate_hz;
inline constexpr std::uint64_t pass_cost_window_divisor = 4U;

// -----------------------------------------------------------------------------
// seventy_five_watch_cap_sample  (the latest sample a 75 bps end watch reads)
// -----------------------------------------------------------------------------
// 50K view: Where a held 75 bps burst's end watch stops if the signal has not stopped first
//: the deadline less the pass's cost, so the deadline stays a backstop and never
//   becomes the window. Pass 2 then decodes from the burst's start to the watch's end.
// Detailed view: The pass's cost is pass_cost_floor_samples plus the window from first_sample
//   to the cap over pass_cost_window_divisor; solved for the cap, that is first_sample plus
//   (deadline - floor - first_sample) times divisor / (divisor + 1). With no deadline (0) the
//   watch's own limit, end_last_sample plus limit_samples, is the cap. Never before
//   end_last_sample: the burst's own audio is always the pass's.
// 5th-grade view: Keep listening for the end of the message, but stop in time to read it again
//   before the last mail pickup.
// -----------------------------------------------------------------------------
[[nodiscard]] constexpr std::uint64_t seventy_five_watch_cap_sample(std::uint64_t first_sample, std::uint64_t end_last_sample, std::uint64_t deadline_sample, std::uint64_t limit_samples) noexcept
{
    if (deadline_sample == 0U)
    {
        return end_last_sample + limit_samples;
    }
    if (deadline_sample <= first_sample + pass_cost_floor_samples)
    {
        return end_last_sample;
    }
    const auto room = deadline_sample - pass_cost_floor_samples - first_sample;
    const auto cap = first_sample + room * pass_cost_window_divisor / (pass_cost_window_divisor + 1U);
    return cap > end_last_sample ? cap : end_last_sample;
}

struct StreamingBurstDecoderOptions
{
    // The host keeps a capture ring of the burst's audio: a short-interleave burst's
    // output is then held for the selection, and the capture routes run. Its
    // capacity, in samples, bounds a held burst: one that outgrows it streams early.
    bool capture_enabled{};
    std::uint64_t capture_capacity_samples{};
    // The whole-burst decode of the selection and the routes: the host's whole-block
    // options (capture_decode_options.hpp applies the acquisition scan and, where a
    // route asks for it, the turbo payload on the product engine settings).
    SerialBurstDecodeOptions whole_burst{};
    // Nonzero power of two, with storage for twice as many IQSamples representable.
    std::size_t history_symbols{default_history_symbols};
    std::size_t maximum_stream_symbols{default_maximum_stream_symbols};
    // The second pass of the two-pass receiver: a
    // weak product's burst is rebuilt from its bytes, re-sampled onto the measured clock and
    // decoded again, and rule C keeps the better. Needs the capture. A long-interleave
    // burst's output is then held to its end, as a short one's is for the selection. Off
    // gives the class as it was, bit for bit: a test seam and the live tool's option, never
    // a terminal's (the PC runs its best decoder).
    bool second_pass{true};
    // The two-lane selection between the lanes' own products at a held burst's end
    // (lane_selection.hpp). Off, the arbiter's lane-mixed output is the product as before
    // (a test seam and the live tool's option: off must be today's class bit for bit).
    bool lane_selection{true};
    LaneSelectionOptions lane_selection_options{};
    // The completion job's deadline, a backstop, in capture samples after the burst's last
    // end, at least: by then main's product goes out as it is whether or not the job has made
    // its own first delivery (its later copies are alternates). A long burst gets twice its
    // length on the air instead (completion_deadline_sample). 0: no deadline (the tests' inline
    // host).
    std::uint64_t completion_deadline_samples{completion_deadline_bound_seconds * body_audio_sample_rate_hz};
    // The tail on the second lane: when the primary ends on a loss of lock while the second
    // lane is still in the burst, the transmission is still on the air, so the finalize
    // waits for the second lane's own end, this long past the primary's end at most (the
    // host's follower releases it the moment the primary acquires a new burst, or at the
    // same cap), and the windows then run on to the second lane's blocks.
    std::uint64_t second_tail_limit_samples{120U * static_cast<std::uint64_t>(body_audio_sample_rate_hz)};
    SecondPassOptions second_pass_options{};
    // The lanes' passes decode the clock-corrected capture with a held stream feeding one
    // turbo window (lane_stream_pass.hpp: the offline path) when the host gives the
    // stream's configuration here (its second receiver's); without it, the batch decoder.
    std::optional<BodyReceiveStreamConfig> pass_stream{};
};

// Check caller-supplied storage geometry before constructing the decoder.
// Invalid options return invalid_argument; no allocations or state changes occur.
[[nodiscard]] Status validate_streaming_burst_options(const StreamingBurstDecoderOptions& options) noexcept;

class StreamingBurstDecoder
{
public:
    // The second receiver's burst is the primary's when both began within half a second
    // of capture (the same preamble on the same audio); the primary waits for the second's
    // window no more than this many blocks.
    static constexpr std::uint64_t pair_match_samples = body_audio_sample_rate_hz / 2U;
    static constexpr std::size_t second_lag_blocks = 2U;
    // The tail wait and the selection's margin (burst_events.hpp), kept here by name:
    // half a second each, in capture samples.
    static constexpr std::uint64_t tail_wait_samples = ::modem::m110a::tail_wait_samples;
    static constexpr std::uint64_t selection_margin_samples = ::modem::m110a::selection_margin_samples;

    // Precondition: validate_streaming_burst_options(options) succeeds. A violation
    // reaches the existing critical_error handler before any history allocation.
    StreamingBurstDecoder(DecodeSink& sink, const StreamingBurstDecoderOptions& options);
    // Neither copied nor moved: it refers to its sink, a host's running window jobs refer to
    // its lanes, and its completion jobs refer to its options.
    StreamingBurstDecoder(const StreamingBurstDecoder&) = delete;
    StreamingBurstDecoder& operator=(const StreamingBurstDecoder&) = delete;
    StreamingBurstDecoder(StreamingBurstDecoder&&) = delete;
    StreamingBurstDecoder& operator=(StreamingBurstDecoder&&) = delete;
    ~StreamingBurstDecoder(); // defined where LaneStreamPass is complete

    // ---- events from the host, per lane, in arrival order ----

    // The lane's burst begin. For the primary, `burst` is the receiver's sequence; the
    // second lane's is not used. `history` is for a host that did not stream the symbols
    // before the body: the T/2 samples (early, on-time) of the symbols just before
    // first_body_symbol, oldest first; empty when every symbol came through symbols(),
    // since the class holds the ring.
    [[nodiscard]] BeginReport begin(LaneId lane, BurstId burst, const BurstSnapshot& snapshot, std::span<const IQSample> history = {});
    // The lane's tapped symbols from first_index on: two T/2 samples per symbol, early
    // then on-time, as BodyReceiveBurstTap::on_symbol delivers them.
    void symbols(LaneId lane, std::uint64_t first_index, std::span<const IQSample> half_symbols);
    // The lane's block `block` is complete (the receiver's block event).
    void block_complete(LaneId lane, std::size_t block) noexcept;
    // The receiver multiplied its ring from first_index on by factor (input normalization).
    void input_gain(LaneId lane, std::uint64_t first_index, float factor) noexcept;
    // The lane's burst end: the blocks the windows run to, the tail on the second lane, the
    // hand-off of a held burst whose windows are done, and the routes that run from the end
    // (the whole-block decode, the gap repair, the no-relock watch). The finalize starts in
    // plan_window().
    EndReport end(LaneId lane, const BurstEnd& end) noexcept;
    // A lane's stream's own decoded payload (decode_payload on that stream: its DFE and
    // Viterbi path), in order, before the lane's end: with its own EOM the stream bounds
    // the burst where the windows ran past it, and the payload is a candidate of the
    // completion job's selection (LaneSource::second_stream). The primary's is the host's own
    // delivery already, so only the second lane's is kept.
    void append_lane_payload(LaneId lane, std::span<const std::uint8_t> octets);
    // The receiver's own 75 bps octets of `burst`, in order, for a burst whose begin reported
    // hold_adaptive_payload: the class is then that burst's one path to the DTE. It holds
    // them, or, once a capture gap streamed the hold, passes them on (or drops them after a relock
    // that armed the 75 bps repair, as the receiver did). False for any other burst's octets,
    // which the host forwards as before.
    [[nodiscard]] bool take_adaptive_octets(BurstId burst, std::span<const std::uint8_t> octets);
    // The host's wait for the second lane's last blocks after the primary's end (an
    // audio-clock wait, the host's) is over: the finalize no longer waits for that lane.
    void second_lane_wait_expired() noexcept { mSecondWaitExpired = true; }
    // A capture gap in the lane's burst, at capture_sample, with the capture's estimate
    // of the loss: the schedule pauses until the relock, a held output streams from here
    // (the repair works on what reached the DTE), the second lane leaves the burst (the
    // repair is the primary's alone), and the routes record the gap.
    HoldRelease capture_gap(LaneId lane, std::uint64_t capture_sample, std::uint32_t estimated_missing_frames);
    // The relock after a gap: the lane's stream gains or loses the missing half symbols at
    // symbol_index; a position outside the stream disarms the windows. validation_wanted
    // is the host's audio-thread decision (receive_rules.hpp), where it set the hold: a
    // validated relock stops the windows, and arms the 75 bps route with the adaptive
    // stream's prefix at the gap. The schedule resumes either way.
    [[nodiscard]] RelockReport capture_relock(LaneId lane, std::uint64_t symbol_index, std::uint64_t capture_sample, int missing_half_symbols, bool validation_wanted,
                                              std::size_t adaptive_prefix_octets, std::uint64_t adaptive_prefix_fingerprint);
    // The capture position, once a decode pass, before the host serves the audio
    // requests: the tail on the second lane ends at its cap, a held burst that outgrew the
    // capture streams early, the probes' cadences run, and the completion jobs' deadlines
    // are enforced.
    [[nodiscard]] TickReport tick(std::uint64_t capture_written);
    // The lane's events were lost (its ring overflowed, its begin snapshot dropped): the second
    // lane leaves the burst, its state cleared; nothing is done for the primary.
    void drop_lane(LaneId lane) noexcept;
    // The windows stop before the finalize: a route delivered the burst's payload itself,
    // or gave the burst up. The routes' reports ask for it; a host of its own routes may
    // call it (the opposite of TurboBurstDecoder::finish, which decodes).
    StopReport stop_windows(StopReason reason) noexcept;
    // The live burst is discarded (a command overflow, a lost capture): its state, the second
    // lane's and the routes' are dropped; the lanes' history rings, the completion jobs
    // already queued and the counters stay. Returns the burst's two-lane counters;
    // held_octets() and gap_damaged() before the call say what was lost.
    DualCounters reset() noexcept;

    // ---- the window schedule ----

    // The next window due, in two phases. Nothing while the burst runs until the window and
    // one real look-ahead block are complete in the primary and the second lane has them (or
    // falls far enough behind to leave); once the burst has ended, the finalize: its windows
    // to the blocks the receiver held lock through, then the tail's on the second lane,
    // trimmed at the EOM when the receiver found one, once the second lane has ended or the
    // host's wait for it has expired (under a tail, its end or its cap). Nothing while a gap
    // awaits its relock, or a relock was validated: the repair delivers the rest of that burst.
    [[nodiscard]] PlanResult plan_window();
    // One lane's decode of the planned window: touches that lane's decoder and carry only,
    // so the jobs of one plan may run on different threads at the same time.
    [[nodiscard]] bool run_job(const WindowPlan::Job& job, TurboWindowDecode& out) noexcept;
    // Arbitrates the lanes' decodes (lane_results[i] is jobs[i]'s), cuts at the message end
    // and emits: to the sink, or into the held output of a held burst.
    [[nodiscard]] WindowReport commit_window(const WindowPlan& plan, std::span<const TurboWindowDecode> lane_results);

    // ---- the audio requests: the completion jobs (the selection) and the routes ----

    // The one capture window to copy now, if any: the oldest completion job's still without
    // its audio (its burst from one lead before the begin to the tail past its last end), or
    // a route's. The host copies [first_sample, last_sample) from its ring once the window is
    // in, or its wait of wait_samples is over, and hands it to complete_audio(). Derived from
    // the class's state on every call, never cached.
    [[nodiscard]] std::optional<AudioRequest> audio_request() const noexcept;
    // The host's copy. For a job's request it is swapped into the job, which can run from
    // there, and the report is empty (the job's outcome is in its records). For a route's,
    // audio is the host's copy buffer, edited in place by the whole-block route (the relocked
    // gaps' corrections), which is why it is a vector; the report carries the route's figures
    // and lines and the instructions the host executes, and the schedule's stop, if the route
    // asked for one, is applied here.
    [[nodiscard]] RouteReport complete_audio(const AudioRequest& request, std::vector<float>& audio, const CaptureWindow& window);

    // ---- what the host reads ----

    // A window, the finalize, a hold not yet handed off, a completion job of this burst or a
    // route is still to run.
    [[nodiscard]] bool owes_more() const noexcept;
    // The class's counters with the outstanding jobs' so far folded in (a job folds for good when it retires).
    [[nodiscard]] SelectionCounters selection_counters() const noexcept;
    // The live burst: its id and plan; its windows still run (armed), its windows are done
    // (finalized), the primary has ended and with what; a gap awaits its relock.
    [[nodiscard]] BurstId burst() const noexcept { return mBurst; }
    [[nodiscard]] const BodyBlockPlan& plan() const noexcept { return mPlan; }
    [[nodiscard]] bool armed() const noexcept { return mArmed; }
    [[nodiscard]] bool finalized() const noexcept { return mFinalized; }
    [[nodiscard]] bool ended() const noexcept { return mEnded; }
    [[nodiscard]] const BurstEnd& burst_end() const noexcept { return mEnd; }
    [[nodiscard]] bool capture_gap_pending() const noexcept { return mCaptureGapPending; }
    // A validated relock stopped the windows: the host's own window gate reads it too.
    [[nodiscard]] bool validation_requested() const noexcept { return mRoutes.validation_requested(); }
    // A gap is damaged: a gap awaits its relock, a repair is requested or pending, or gaps
    // are recorded. A host counts a failed validation when it discards such a burst.
    [[nodiscard]] bool gap_damaged() const noexcept { return mCaptureGapPending || mRoutes.damaged(); }
    [[nodiscard]] std::size_t recorded_gaps() const noexcept { return mRoutes.recorded_gaps(); }
    // The lane is buffering a burst's stream: its begin seeded it from the ring, and neither
    // the finalize nor a route's stop has ended it. The routes count a burst's capture gaps
    // against it.
    [[nodiscard]] bool lane_active(LaneId id) const noexcept { return lane(id).active; }
    // The lane takes part in the burst: the primary while its windows are armed, the second
    // while paired.
    [[nodiscard]] bool lane_in_burst(LaneId lane) const noexcept;
    // The burst's output is held for the selection (or the second pass): by the live
    // decoder while its windows run, by its completion job after that, until the job's
    // selection has run.
    [[nodiscard]] bool holding_for_selection() const noexcept;
    [[nodiscard]] bool holding_for_second_pass() const noexcept;
    // A completion job has not run its selection yet (it waits for its audio, or its turn).
    [[nodiscard]] bool selection_pending() const noexcept;
    // A job's selection armed a second pass (or the lanes' passes) it has not run yet.
    [[nodiscard]] bool second_pass_pending() const noexcept;
    [[nodiscard]] bool lane_pass_pending() const noexcept;
    // The burst's second pass so far: its decision, figures and choice. The oldest
    // outstanding job's while one is there, else the last retired job's (last_job() says
    // whose), or the current burst's from its begin (reset at a begin).
    [[nodiscard]] const SecondPassOutcome& second_pass_outcome() const noexcept;
    // The selection outcome (the whole decode against the windows), by the same rule.
    [[nodiscard]] const SelectionOutcome& selection_outcome() const noexcept;
    [[nodiscard]] const BurstCompletion* last_job() const noexcept { return mLastJob.get(); }

    // ---- the completion jobs ----

    // The oldest job that has its audio and has not been taken to run, claimed for the
    // caller; none otherwise. The host runs it on its completion thread (or inline):
    // job->run(completion_workspace()), then job_done(job) on the decode thread.
    [[nodiscard]] std::shared_ptr<BurstCompletion> runnable_job() noexcept;
    // The workspace the jobs run on, one at a time.
    [[nodiscard]] CompletionWorkspace& completion_workspace() noexcept { return *mWorkspace; }
    // A job that ran: its deliveries drained; it retires (its counters folded, its records
    // kept, its burst settled) once its deliveries are out.
    void job_done(const std::shared_ptr<BurstCompletion>& job);
    // The jobs' queued deliveries through the sink, in burst order (the decode thread,
    // each pass), then the finished jobs retired. Returns the octets of first deliveries the
    // sink took whole.
    std::size_t drain_deliveries();
    // An inline host (the board, the tests): every runnable job run and done here, now.
    // True when any ran.
    bool run_pending_jobs();
    // The jobs queued and not yet retired.
    [[nodiscard]] std::size_t jobs_outstanding() const noexcept { return mJobs.size(); }
    // The outstanding jobs, oldest first (the decode thread): a host reads a new job's ends
    // to size its burst's NO DCD hold.
    [[nodiscard]] const std::deque<std::shared_ptr<BurstCompletion>>& jobs() const noexcept { return mJobs; }
    // The host stops, its completion thread stopped first: every outstanding job's first
    // delivery now (main's product where the job has not made its own), drained in burst
    // order while the sink takes octets, what it still did not take counted, the jobs let go.
    // Returns the bursts whose main product was offered at the stop.
    std::size_t finish_jobs_now();
    // The deadline's audio-time bound, for a host that sizes its own hold after it, and the
    // second lane's tail limit, which can put the burst's last end that far past the primary's.
    [[nodiscard]] std::uint64_t completion_deadline_samples() const noexcept { return mOptions.completion_deadline_samples; }
    [[nodiscard]] std::uint64_t second_tail_limit_samples() const noexcept { return mOptions.second_tail_limit_samples; }
    // The octets the live burst holds (none once it is handed to its job).
    [[nodiscard]] std::size_t held_octets() const noexcept { return mHeldOutput.size(); }
    // The re-sampled capture's buffer, in samples: sized once, at construction, for the longest
    // window the capture ring holds (design 9.1; with no capacity set it grows per burst). For
    // the footprint report and its test.
    [[nodiscard]] std::size_t second_pass_buffer_samples() const noexcept;
    // The live burst's begin in capture samples (the host's stamp less the receiver's lag),
    // the next block a window emits, and a lane's blocks (its end blocks once it has ended).
    [[nodiscard]] std::uint64_t begin_sample() const noexcept { return mBeginSample; }
    [[nodiscard]] std::size_t next_emit_block() const noexcept { return mNextEmitBlock; }
    [[nodiscard]] std::size_t completed_blocks(LaneId lane) const noexcept;
    // The octets of this burst the sink took, in order: the prefix a repair must agree with.
    [[nodiscard]] std::span<const std::uint8_t> emitted_payload() const noexcept { return mEmittedPayload; }
    // Past which octet nothing of a burst is delivered when a decode has no EOM of its own:
    // the receiver's message end, else the blocks it held lock through.
    [[nodiscard]] std::size_t receiver_bound_octets() const noexcept;
    // A lane's retained T/2 sample of a tapped symbol: early (on_time false) or on-time;
    // zero once it has left the ring.
    [[nodiscard]] IQSample tapped_history_sample(LaneId lane, std::uint64_t symbol_index, bool on_time) const noexcept;

private:
    // One receiver path. next_symbol is the next tapped symbol's absolute index; the stream's
    // first_body_symbol is stream-relative and buffer_first_symbol is the stream's first
    // symbol, absolute; begin_sample is the lane's begun_at; end_blocks are the blocks its
    // windows may read once it has ended (only the second lane records an end of its own);
    // carry is the previous window's channel anchor, the next window's seed.
    struct Lane
    {
        std::vector<IQSample> history; // ring by (2 * index) & mask
        std::uint64_t next_symbol{};
        std::vector<IQSample> stream; // the burst's linear T/2 buffer
        std::size_t first_body_symbol{};
        std::size_t buffer_first_symbol{};
        bool active{}; // buffering a burst
        BurstSnapshot snapshot{};
        std::uint64_t begin_sample{};
        std::size_t completed_blocks{};
        bool ended{};
        std::size_t end_blocks{};
        std::uint64_t end_sample{}; // the lane's end in capture samples (the second lane: its own end, the burst's last end under a tail)
        BodyAdaptiveReceiver::CirChannelSeed carry{};
        TurboWindowDecoder decoder{};
        bool usable{}; // the second lane: paired with the primary's burst and decoding its windows
        // The second lane's decodes take part in the windows' arbitration until it fails a
        // window: from there the mix is the primary's alone, as it was when a failed lane
        // left the burst (on a 300S test burst: lanes on must not change a burst where the
        // primary never lost lock). The lane keeps decoding for its own product and for the
        // tail after the primary's loss of lock.
        bool arbitrates{};
        // The half symbols this burst's relocks inserted (positive) or erased (negative) so
        // far: the tap index's shift into the stream.
        std::int64_t virtual_half_symbol_offset{};
        // The lane's own windowed product while the burst is held.
        LaneProduct product{};
        std::vector<std::uint8_t> stream_payload; // the stream's own decoded payload (append_lane_payload)
        bool stream_payload_eom{};                // its end read the EOM
        BurstId paired_burst{};                   // the second lane: the burst match_second paired it with
    };

    // The second lane's part of a held burst, taken at the second receiver's begin of the
    // next burst: the hosts feed each block's second-receiver events before the primary's,
    // so that begin comes before the primary's, which hands the held burst off. The job is
    // seeded from this, not from the lane the new burst has reset.
    struct HeldSecondLane
    {
        bool taken{};
        BurstId burst{};
        LaneProduct product{};
        BurstSnapshot snapshot{};
        std::vector<IQSample> stream;
        std::size_t first_body_symbol{};
        bool ended{};
        std::size_t end_blocks{};
        std::size_t completed_blocks{};
        std::uint64_t end_sample{};
        std::vector<std::uint8_t> stream_payload;
        bool stream_payload_eom{};
    };

    // The two lanes' decodes of one window, by lane (null: that lane had no job).
    struct LaneDecodes
    {
        const TurboWindowDecode* primary{};
        const TurboWindowDecode* second{};
    };

    [[nodiscard]] Lane& lane(LaneId id) noexcept { return ::modem::common::at(mLanes, ::modem::common::to_offset(std::to_underlying(id))); }
    [[nodiscard]] const Lane& lane(LaneId id) const noexcept { return ::modem::common::at(mLanes, ::modem::common::to_offset(std::to_underlying(id))); }
    // The rings' index mask: 2 * history_symbols half samples, a power of two.
    [[nodiscard]] std::size_t history_mask() const noexcept { return 2U * mOptions.history_symbols - 1U; }
    [[nodiscard]] bool seed_stream(Lane& lane, std::span<const IQSample> history);
    void rescale_ring(Lane& lane, std::uint64_t first_symbol_index, float factor) noexcept;
    void reset_burst() noexcept;
    void reset_second() noexcept;
    void hold_second_for_hand_off();
    [[nodiscard]] bool held_second_is_this_bursts() const noexcept { return mHeldSecond.taken && mHeldSecond.burst == mBurst; }
    DualCounters take_dual_counters() noexcept;
    void match_second(BeginReport& report);
    [[nodiscard]] BurstRoute choose_route(const BurstSnapshot& snapshot) const noexcept;
    [[nodiscard]] bool arm_windows(Lane& current, const BurstSnapshot& snapshot, std::span<const IQSample> history);
    [[nodiscard]] bool second_window_ready(std::size_t win_last, bool finalizing) const noexcept;
    void make_job(LaneId id, const WindowSpan& window, bool finalizing, WindowPlan::Job& job) const noexcept;
    // plan_window's steps: the window due while the burst runs, or in its finalize; the
    // second lane's part in it; the plan with one job per lane.
    [[nodiscard]] std::optional<WindowSpan> running_window(PlanResult& result) noexcept;
    [[nodiscard]] bool second_lane_keeps_up(const WindowSpan& window, PlanResult& result) noexcept;
    [[nodiscard]] std::optional<WindowSpan> finalize_window(PlanResult& result) noexcept;
    [[nodiscard]] bool begin_finalize(PlanResult& result) noexcept;
    void finish_finalize(PlanResult& result) noexcept;
    [[nodiscard]] WindowPlan make_plan(const WindowSpan& window, bool finalizing) const noexcept;
    // commit_window's steps: the lanes' decodes and their figures; the primary's failure;
    // which lane's decode is delivered; what of it is payload; the window's bookkeeping.
    [[nodiscard]] LaneDecodes collect_lane_decodes(const WindowPlan& plan, std::span<const TurboWindowDecode> lane_results, WindowReport& report) const noexcept;
    void stop_on_primary_failure(const WindowPlan& plan, WindowReport& report) noexcept;
    [[nodiscard]] const TurboWindowDecode& arbitrate(const LaneDecodes& decodes, WindowReport& report) noexcept;
    void emit_window_range(const WindowPlan& plan, const TurboWindowDecode& chosen, WindowReport& report);
    // The two-lane products (lane_selection.hpp): each lane's decode of a held window
    // packed into its own product, for the completion job's selection (burst_completion.hpp).
    [[nodiscard]] bool lane_reaches(LaneId id, const WindowSpan& window) const noexcept;
    void accumulate_lane_products(const WindowPlan& plan, const LaneDecodes& decodes);
    void accumulate_lane_product(LaneId id, const WindowPlan& plan, const TurboWindowDecode* decode);
    void finish_window(const WindowPlan& plan, WindowReport& report) noexcept;
    [[nodiscard]] std::uint64_t receiver_message_bits() const noexcept;
    std::size_t emit(std::span<const std::uint8_t> octets);
    HoldRelease stream_held_output();
    // The burst's output is held: a short-interleave burst for the selection, a long one for
    // the second pass; both end in a completion job.
    [[nodiscard]] bool held() const noexcept { return mHoldForSelection || mHoldForSecondPass; }

public:
    // The held burst's lane selection, for the host's record (none when it did not run): the
    // oldest outstanding job's while one is there, else the last retired job's.
    [[nodiscard]] const LaneSelection& lane_selection() const noexcept;

private:
    // The hold's end: a held burst whose windows are done (or cut short by the next
    // burst's begin) becomes a completion job.
    void decide_long_hold();
    // A 75 bps burst held for pass 2, and the older bursts' end watches a begin bounds.
    void hold_adaptive_payload(const Lane& current, const BurstSnapshot& snapshot, std::span<const IQSample> history);
    void cap_watches(const BurstSnapshot& snapshot);
    [[nodiscard]] std::shared_ptr<BurstCompletion> hand_off(bool cut_short);
    void seed_lanes(CompletionSeed& seed) const;
    void seed_request(CompletionSeed& seed);
    static void fold_job_counters(SelectionCounters& into, const SelectionCounters& job) noexcept;
    void deliver_deadlines(std::uint64_t capture_written, TickReport& report);
    [[nodiscard]] static bool first_out(BurstCompletion& job);
    [[nodiscard]] bool close_older_slots(std::size_t index, TickReport& report);
    [[nodiscard]] bool close_slot(BurstCompletion& job, TickReport* report);
    std::size_t drain_job(BurstCompletion& job);
    [[nodiscard]] std::size_t offer_at_stop(std::size_t& delivered);
    [[nodiscard]] std::size_t octets_queued();
    void count_undelivered_at_stop();
    [[nodiscard]] bool offer_first(BurstCompletion& job, std::span<const std::uint8_t> octets);
    std::size_t drain_in_order();
    void retire_job(const std::shared_ptr<BurstCompletion>& job);
    void retire_finished_jobs();
    // The routes' view of the schedule, for each call into them.
    [[nodiscard]] RouteContext route_context() const noexcept;
    void settle_if_done() noexcept;

    DecodeSink& mSink;
    StreamingBurstDecoderOptions mOptions;
    std::array<Lane, lane_count> mLanes{};
    CaptureRoutes mRoutes;

    // The burst. mBeginSample: the primary's begun_at, in capture samples. mArmed: the windows
    // run. mNextEmitBlock: the next block a window emits. mEomReached: a window's range ended
    // the message. mEndLockedBlocks: the locked blocks plus the block lock was lost in.
    // mFinalizeAvailable: the primary's blocks the finalize's windows run to.
    BurstId mBurst{};
    BodyBlockPlan mPlan{};
    std::uint64_t mBeginSample{};
    bool mArmed{};
    bool mFinalized{};
    bool mFinalizeStarted{};
    bool mCaptureGapPending{};
    std::size_t mNextEmitBlock{};
    bool mEomReached{};
    bool mEnded{};
    BurstEnd mEnd{};
    std::size_t mEndLockedBlocks{};
    std::size_t mFinalizeAvailable{};
    std::size_t mFinalizeTailEnd{}; // the tail's last block on the second lane, at or past mFinalizeAvailable
    bool mFinalizeEomSeen{};        // a window's decode read the EOM: no tail window past it
    // The second lane's view the finalize works from, taken when it starts: the blocks it
    // had then, as one finalize call read them before the schedule ran a window a call.
    std::size_t mFinalizeSecondBlocks{};
    bool mFinalizeSecondEnded{};
    std::size_t mFinalizeSecondStreamSymbols{};
    // The tail on the second lane: set when the primary ended on a loss of lock with the
    // second lane still in the burst; the finalize then covers the second lane's blocks, up
    // to mTailCapSample (the primary's end plus second_tail_limit_samples) at most.
    bool mTailOnSecond{};
    bool mFinalizeOnSecond{};
    std::uint64_t mTailCapSample{};
    bool mSettled{};
    bool mSecondWaitExpired{};

    // The output: the lane whose decode the last window delivered, the packer carried across
    // windows, the emit's scratch, the octets the sink took (in order) and the two-lane
    // counters.
    ReceiveLane mIncumbent{ReceiveLane::primary};
    LsbOctetPacker mPacker{};
    std::vector<std::uint8_t> mEmitScratch;
    std::vector<std::uint8_t> mEmittedPayload;
    DualCounters mDual{};
    // The held output while the burst is held (a short-interleave burst for the selection,
    // a long one for the second pass): the windows' octets and figure, handed to the job.
    bool mHoldForSelection{};
    bool mHoldForSecondPass{};
    bool mAdaptiveHeld{};         // a 75 bps burst whose receiver's octets the class holds for pass 2
    bool mAdaptiveDropAfterGap{}; // its relock armed the 75 bps repair: the receiver's later octets are dropped
    std::vector<std::uint8_t> mHeldOutput;
    WindowedFigure mHeldFigure{};
    bool mHeldMessageEnded{};
    // The second lane's part of a held burst, kept across the next burst's second-lane begin (HeldSecondLane).
    HeldSecondLane mHeldSecond{};
    // Pass 2's preamble anchor, in capture samples; the class's own counters and the retired
    // jobs'.
    std::optional<std::uint64_t> mPreambleSample{};
    SelectionCounters mSelection{};

    // The completion jobs: outstanding in burst order, the scratch one job at a time uses,
    // the last job done (the records a host reads), and the drain's scratch.
    std::deque<std::shared_ptr<BurstCompletion>> mJobs;
    std::unique_ptr<CompletionWorkspace> mWorkspace;
    std::unique_ptr<CompletionWorkspace> mInlineWorkspace; // the long hold's decision at the hand-off, on the decode thread
    std::shared_ptr<BurstCompletion> mLastJob;
    std::vector<CompletionDelivery> mDeliveryScratch;
    // The records: the burst's second pass (the route's skip, or the last job's), the
    // last job's lane selection and selection outcome.
    SecondPassOutcome mSecondPass{};
    LaneSelection mLaneSelection{};
    SelectionOutcome mLastOutcome{};
};

#endif // M110_BODY_RECEIVER_CIR_ENGINE

} // namespace modem::m110a
