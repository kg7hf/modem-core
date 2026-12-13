// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// capture_routes - the receive routes that work from the host's capture ring
//: the capture-gap repair, the no-relock
// repair, the 4800 bps whole-block decode and the 75 bps route.
// =============================================================================
// A host that kept its burst audio in a ring (the terminal's turbo worker) made these
// decisions itself. They live here, owned by StreamingBurstDecoder and driven through
// it: events in (the schedule forwards the burst's begin, its capture gaps and relocks,
// its end, and the capture position once a pass), audio requests out (the class says
// which capture window it needs and when; the host copies it from its ring and hands
// it to complete_audio), and a report back with what the host prints and executes:
// hold or lift the burst's NO DCD, request the receiver's release, publish the
// validated fills, count a failed validation. The octets go out through the sink the
// schedule hands over, as the schedule's own do. Single-threaded, owning no threads,
// rings or clocks; complete_audio may run for seconds (the gap search), on the host's
// decode thread, as the worker's routes did.
//
// The capture-route decisions:
//  - 4800 bps: hold the NO DCD from the begin; decode the captured burst once its tail
//    is in or the host's wait for it is over, with the relocked gaps' corrections
//    applied to the copy; while the burst is open, probe the capture from two seconds
//    on at an interval of max(2 s, span/4), and on an EOM deliver and make the
//    receiver's end a no-op.
//  - the capture-gap repair: a gap counts against the burst while a lane or a route is
//    active; a relock the host validated freezes the windows and, at the end, the
//    burst is decoded whole with one gap searched or several gaps' candidate sets
//    tried; a decode whose prefix equals what reached the DTE delivers the suffix.
//  - the no-relock repair: a burst released at a gap the receiver could not relock
//    after waits for the transmission's end, measured on the band energy, then takes
//    the repair over all of it; a new preamble during the watch withholds the repair.
//  - 75 bps: the adaptive stream owns the payload; a validated relock arms a probe of
//    the retained audio every two seconds while the burst runs and once more at its
//    end, accepting a 75 bps replay whose first octets fingerprint to what the stream
//    delivered.
// =============================================================================
#pragma once

#include "modem/m110a/burst_events.hpp"
#include "modem/m110a/gap_sizes.hpp"
#include "modem/m110a/serial_burst_decode.hpp"
#include "modem/m110a/serial_gap_repair.hpp"
#include "modem/m110a/transmission_end.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace modem::m110a
{

#if M110_BODY_RECEIVER_CIR_ENGINE

// The repair checks a burst's gaps up to this many, and narrows each gap's candidate
// sizes once there are more than narrow_search_above_gaps of them, since the core
// searches every combination.
inline constexpr std::size_t maximum_recorded_gaps = 32U;
inline constexpr std::size_t narrow_search_above_gaps = 3U;
// The 4800 bps EOM probe: the streaming walk's own EOM match is unreliable on a fading
// uncoded burst (measured 9/40 never release), so while a 4800 burst is open the capture
// is decoded whole at a growing cadence, from two seconds on at an interval of at least
// two seconds and a quarter of the burst's span so far.
inline constexpr std::uint64_t whole_block_probe_minimum_span_samples = std::uint64_t{2U} * body_audio_sample_rate_hz;
inline constexpr std::uint64_t whole_block_probe_span_divisor = 4U;
// A wrong 75 bps Walsh phase can keep the live stream from finding the EOM, so the
// retained audio is probed at a bounded cadence as the message arrives.
inline constexpr std::uint64_t seventy_five_probe_cadence_samples = std::uint64_t{2U} * body_audio_sample_rate_hz;
// Watching for a no-relock burst's end: quarter-second windows, eight of them
// quiet in a row (two seconds, which a fade does not last); the line measured over the
// second before the preamble and the burst over up to two seconds before the gap; a
// bound on the watch inside the capture ring's 240 s; and the repair takes the capture
// past the quiet run by half a second.
inline constexpr std::uint64_t end_window_samples = body_audio_sample_rate_hz / 4U;
inline constexpr std::size_t end_quiet_windows = 8U;
inline constexpr std::uint64_t end_line_samples = body_audio_sample_rate_hz;
inline constexpr std::uint64_t end_burst_samples = std::uint64_t{2U} * body_audio_sample_rate_hz;
inline constexpr std::uint64_t end_watch_limit_samples = std::uint64_t{120U} * body_audio_sample_rate_hz;
inline constexpr std::uint64_t end_repair_margin_samples = body_audio_sample_rate_hz / 2U;

// A capture gap in the burst: where the capture reported it, the receiver's relock
// after it, and the capture's own estimate of what was lost.
struct CaptureGap
{
    std::uint64_t sample{};
    int missing_half_symbols{};               // the probe-inferred step at the relock (0 before it)
    std::uint32_t estimated_missing_frames{}; // the capture's own estimate
    bool resolved{};                          // the receiver relocked after it

    [[nodiscard]] GapEvidence evidence() const noexcept { return {missing_half_symbols, estimated_missing_frames, resolved}; }
};

// What the routes read of the schedule, passed with each call: the burst, its mode and
// begin position, its end once it has one, whether the primary lane still buffers it,
// whether a gap awaits its relock, and the octets the sink took (the prefix a repair
// must agree with).
struct RouteContext
{
    BurstId burst{};
    BodyMode mode{};
    std::uint64_t begin_sample{};
    bool ended{};
    BurstEnd end{};
    bool lane_active{};
    bool capture_gap_pending{};
    std::span<const std::uint8_t> emitted_payload{};
};

// What the host does with the burst's NO DCD at the receiver: hold it, lift it now, or
// lift it once the audio thread has drained the burst's octets to the DTE.
enum class HoldAction : std::uint8_t
{
    none,
    hold,
    lift_now,
    lift_after_drain
};

// The instructions a report carries for the host to execute, in this order after the
// lines it prints: the hold, the fills it publishes, the receiver's release.
struct HostActions
{
    HoldAction hold{HoldAction::none};
    bool request_release{};   // ask the receiver to release the burst (a route delivered, or gave up)
    bool failed_validation{}; // one more failed capture-gap validation
};

// The lines the host prints from a report, in the report's order; dual_counters is the
// schedule's two-lane line, printed where the worker printed it among a route's lines.
enum class RouteLine : std::uint8_t
{
    dual_counters,
    whole_block_audio_unavailable,
    whole_block_repair_unavailable,
    whole_block_decode_failed,
    whole_block_delivered,
    whole_block_probe_delivered,
    gap_skipped,
    gap_capture_unavailable,
    gap_several_rejected,
    gap_single_rejected,
    gap_several_delivered,
    gap_single_delivered,
    gap_inconclusive,
    gap_75_several_unresolved,
    gap_75_phase_unresolved,
    gap_75_replay_conflicts,
    gap_75_several_delivered,
    gap_75_single_delivered,
    gap_75_inconclusive,
    watch_started,
    watch_limit,
    repair_begins
};

inline constexpr std::size_t maximum_route_lines = 4U;

// The whole-block decode's figures (the fields the host's lines print).
struct WholeBlockOutcome
{
    std::uint64_t window_first{};
    std::uint64_t window_last{};
    bool truncated{};
    bool dropped{};
    std::size_t samples{}; // the copy's size when the line was formed (after the corrections)
    const char* error_message{""};
    std::size_t bytes{};
    std::size_t blocks{};
    bool eom_found{};
    bool provisional{};
    std::size_t reanchor_shift{};
    int geometry{};
    float probe_error{};
};

// The coded gap repair's figures. has_result says the search returned a decode: the
// result fields are its, else error_message says why there was none.
struct GapRepairOutcome
{
    std::size_t gaps{};
    bool all_resolved{};
    bool tap_eom{};
    bool truncated{};
    bool dropped{};
    std::size_t samples{};
    std::uint64_t window_first{};
    std::uint64_t window_last{};
    std::size_t prefix{};          // the octets already at the DTE
    std::size_t candidate_count{}; // one gap: the sizes searched
    bool has_result{};
    bool phase_resolved{};
    const char* error_message{""};
    std::size_t fill{}; // one gap: the fill chosen
    std::size_t bytes{};
    float probe_error{};
    std::size_t eom_bit_errors{};
    float runner_probe_error{};
    std::size_t runner_fill{};
    std::size_t runner_bytes{};
    std::size_t runner_eom_bit_errors{};
};

// The 75 bps route's figures.
struct Gap75Outcome
{
    bool final_attempt{};
    std::size_t gaps{};
    std::size_t prefix{}; // the octets the adaptive stream delivered
    bool has_result{};
    bool phase_resolved{};
    const char* error_message{""};
    std::size_t eom_hypotheses{}; // several gaps: the replay's
    std::size_t fill{};           // one gap: the fill chosen
    std::size_t bytes{};
    float probe_error{};
    float runner_probe_error{};
    std::size_t runner_bytes{};
    std::size_t eom_bit_errors{};
    std::size_t runner_eom_bit_errors{};
};

// The no-relock watch's figures: the measurements and the threshold when it starts,
// where the transmission ended and how far the repair takes the capture, in samples
// after the receiver's release.
struct WatchOutcome
{
    bool line_known{};
    float line_energy{};
    float burst_energy{};
    float threshold{};
    bool usable{};
    std::uint64_t ended_after_samples{};
    std::uint64_t repair_to_samples{};
    std::uint64_t limit_samples{};
};

// The 75 bps route's arming at a validated relock, for the host's line.
struct RelockOutcome
{
    std::uint32_t reported_frames{};
    int missing_half_symbols{};
    std::size_t prefix_octets{};
    std::uint64_t marker_sample{};
};

// What one completed audio request produced: the instructions, the schedule's stop
// (which the decoder applies and whose counters it fills in), the validated fills
// (into storage of the class, valid until its next call), the selection's outcome when
// the request was the selection's, each route's figures, and the lines to print.
struct RouteReport
{
    HostActions actions{};
    bool stopped{};
    StopReason stop_reason{StopReason::repair_delivered};
    DualCounters dual{};
    std::span<const std::size_t> validated_fills{};
    bool selected{};
    SelectionOutcome selection{};
    bool second_passed{}; // this report completes the burst's second pass
    SecondPassOutcome second_pass{};
    WholeBlockOutcome whole_block{};
    GapRepairOutcome gap{};
    Gap75Outcome gap_75{};
    WatchOutcome watch{};
    std::array<RouteLine, maximum_route_lines> lines{};
    std::size_t line_count{};
};

class CaptureRoutes
{
public:
    struct BeginNotice
    {
        bool repair_withheld{}; // a no-relock watch was running: its repair is withheld
        BurstId withheld_burst{};
        bool hold_from_begin{}; // the whole-block route: hold the NO DCD now
    };

    struct RelockNotice
    {
        bool armed_75{};
        RelockOutcome armed{};
    };

    struct EndNotice
    {
        bool lift_hold_now{}; // released at a gap, and nothing here can repair it
    };

    // The sink the routes deliver through, the host's whole-block decode options, and
    // whether the host keeps a capture ring at all (the 75 bps route and the end watch
    // need one).
    CaptureRoutes(DecodeSink& sink, const SerialBurstDecodeOptions& whole_burst, bool capture_enabled);
    // Neither copied nor moved: it refers to its sink.
    CaptureRoutes(const CaptureRoutes&) = delete;
    CaptureRoutes& operator=(const CaptureRoutes&) = delete;
    CaptureRoutes(CaptureRoutes&&) = delete;
    CaptureRoutes& operator=(CaptureRoutes&&) = delete;
    ~CaptureRoutes() = default;

    // ---- events, from the schedule, in arrival order ----

    // The primary's burst begin, with the route the schedule chose. previous_burst is the
    // burst before it: a watch still running for it is withheld.
    BeginNotice begin(BurstId previous_burst, const RouteContext& context, BurstRoute route) noexcept;
    // A capture gap at capture_sample, with the capture's estimate of the loss.
    void capture_gap(const RouteContext& context, std::uint64_t capture_sample, std::uint32_t estimated_missing_frames);
    // The relock after it: the receiver's probe-inferred step, whether the host requests the
    // validation (receive_rules.hpp, decided on its audio thread, where the hold goes up),
    // and the 75 bps stream's prefix at the gap.
    RelockNotice capture_relock(const RouteContext& context, std::uint64_t capture_sample, int missing_half_symbols, bool validation_wanted, std::size_t adaptive_prefix_octets,
                                std::uint64_t adaptive_prefix_fingerprint) noexcept;
    // The burst's end (context.end): the routes that run from here on.
    EndNotice end(const RouteContext& context) noexcept;
    // The capture position, once a decode pass: the probes' cadences.
    void tick(const RouteContext& context, std::uint64_t capture_written) noexcept;

    // ---- the audio request and its completion ----

    [[nodiscard]] std::optional<AudioRequest> audio_request() const noexcept;
    // The host's copy of the requested window. audio is the host's copy buffer: the
    // whole-block route edits it in place (the relocked gaps' corrections) before it
    // decodes, which is why it is a vector and not a span.
    [[nodiscard]] RouteReport complete_audio(const RouteContext& context, const AudioRequest& request, std::vector<float>& audio, const CaptureWindow& window);
    // Every request takes its number from here, the schedule's selection included.
    [[nodiscard]] std::uint32_t next_sequence() noexcept { return ++mSequence; }

    // ---- what the schedule reads ----

    // A route still has work: a validation requested or pending, a watch running, or a
    // whole-block decode or probe to come.
    [[nodiscard]] bool owes_more() const noexcept;
    // A validated relock: the windows stop here and the repair delivers the rest.
    [[nodiscard]] bool validation_requested() const noexcept { return mValidationRequested; }
    // A gap is damaged: a repair requested, pending, or gaps recorded. A host counts a
    // failed validation when it discards such a burst.
    [[nodiscard]] bool damaged() const noexcept;
    [[nodiscard]] std::size_t recorded_gaps() const noexcept { return mGaps.size(); }
    [[nodiscard]] bool whole_block_active() const noexcept { return mWholeBlockActive; }
    [[nodiscard]] bool seventy_five_active() const noexcept { return mSeventyFiveActive; }
    [[nodiscard]] bool awaiting_transmission_end() const noexcept { return mAwaitingTransmissionEnd; }
    // The burst is discarded: every route's state goes, the request numbering stays.
    void reset() noexcept;

private:
    enum class WatchPhase : std::uint8_t
    {
        none,
        line,
        burst,
        windows
    };

    struct PendingRequest
    {
        AudioRequestKind kind{};
        std::uint32_t sequence{};
        std::uint64_t first_sample{};
        std::uint64_t last_sample{};
        std::optional<std::uint64_t> wait_samples{};
        bool open_ended{};
        bool immediate{};
    };

    [[nodiscard]] bool route_or_lane_active(const RouteContext& context) const noexcept;
    [[nodiscard]] bool derive_await_end(const RouteContext& context) const noexcept;
    void raise(AudioRequestKind kind, std::uint64_t first_sample, std::uint64_t last_sample, std::optional<std::uint64_t> wait_samples, bool open_ended, bool immediate) noexcept;
    void arm_validation(const RouteContext& context, std::uint64_t repair_end_sample) noexcept;
    void tick_seventy_five_probe(const RouteContext& context, std::uint64_t capture_written) noexcept;
    void tick_whole_block_probe(const RouteContext& context, std::uint64_t capture_written) noexcept;
    // The whole-block route.
    [[nodiscard]] bool apply_gap_corrections(std::vector<float>& audio, std::uint64_t first_sample) const;
    void complete_whole_block_end(const RouteContext& context, std::vector<float>& audio, const CaptureWindow& window, RouteReport& report);
    void complete_whole_block_probe(const RouteContext& context, std::vector<float>& audio, const CaptureWindow& window, RouteReport& report);
    // The coded gap repair.
    void complete_gap_repair(const RouteContext& context, std::span<const float> audio, const CaptureWindow& window, RouteReport& report);
    [[nodiscard]] bool repair_qualifies() const noexcept;
    [[nodiscard]] bool repair_window_usable(std::span<const float> audio, const CaptureWindow& window) const noexcept;
    [[nodiscard]] std::span<const SerialGapCandidateSet> candidate_sets(std::uint64_t window_first);
    void repair_several_gaps(const RouteContext& context, std::span<const float> audio, const CaptureWindow& window, RouteReport& report);
    void repair_single_gap(const RouteContext& context, std::span<const float> audio, const CaptureWindow& window, RouteReport& report);
    void deliver_repair(const RouteContext& context, std::span<const std::uint8_t> payload, std::span<const std::size_t> fills, RouteReport& report);
    void give_up_repair(RouteReport& report) noexcept;
    // The 75 bps route.
    void complete_gap_probe_75(const RouteContext& context, bool final_attempt, std::span<const float> audio, const CaptureWindow& window, RouteReport& report);
    [[nodiscard]] bool probe_75_qualifies() const noexcept;
    [[nodiscard]] bool probe_75_window_usable(std::span<const float> audio, const CaptureWindow& window) const noexcept;
    void probe_75_several(const RouteContext& context, bool final_attempt, std::span<const float> audio, const CaptureWindow& window, RouteReport& report);
    void probe_75_single(const RouteContext& context, bool final_attempt, std::span<const float> audio, const CaptureWindow& window, RouteReport& report);
    [[nodiscard]] bool prefix_matches(std::span<const std::uint8_t> payload) const noexcept;
    void deliver_75(const RouteContext& context, std::span<const std::uint8_t> payload, std::span<const std::size_t> fills, RouteReport& report);
    void fail_probe_75(bool final_attempt, RouteReport& report) noexcept;
    void finish_75_unrecovered(RouteReport& report) noexcept;
    // The no-relock watch.
    void start_end_watch(const RouteContext& context) noexcept;
    void raise_burst_measurement(const RouteContext& context) noexcept;
    void begin_watch_windows(RouteReport& report) noexcept;
    void complete_end_watch_line(const RouteContext& context, std::span<const float> audio, const CaptureWindow& window) noexcept;
    void complete_end_watch_burst(std::span<const float> audio, const CaptureWindow& window, RouteReport& report) noexcept;
    void complete_end_watch_window(const RouteContext& context, std::span<const float> audio, const CaptureWindow& window, RouteReport& report) noexcept;
    void begin_gap_repair(const RouteContext& context, std::uint64_t ended_at, std::uint64_t repair_to, RouteReport& report) noexcept;
    [[nodiscard]] std::span<const std::size_t> keep_fills(std::span<const std::size_t> fills) noexcept;

    DecodeSink& mSink;
    SerialBurstDecodeOptions mWholeBurst;
    bool mCaptureEnabled{};
    std::uint32_t mSequence{};
    std::optional<PendingRequest> mPending{};

    // The gaps of the burst, recorded while a lane or a route is active, and the
    // audio thread's view mirrored from the ordered events: a gap since the last begin
    // or relock.
    std::vector<CaptureGap> mGaps;
    bool mGapAwaitingRelock{};

    // The whole-block route.
    bool mWholeBlockActive{};
    bool mWholeBlockPending{}; // the burst ended; decode once the tail has arrived
    bool mWholeBlockProbeEmitted{};
    std::uint64_t mWholeBlockEndSample{};
    std::uint64_t mWholeBlockProbeSample{}; // the capture position at the last probe

    // The gap validation (the coded repair, or the 75 bps route's final probe).
    bool mValidationRequested{};
    bool mValidationPending{};
    std::uint64_t mValidationEndSample{};

    // The 75 bps route.
    bool mSeventyFiveActive{};
    std::size_t mSeventyFivePrefixOctets{};
    std::uint64_t mSeventyFivePrefixFingerprint{};
    std::uint64_t mSeventyFiveProbeSample{};

    // The no-relock watch.
    bool mAwaitingTransmissionEnd{};
    WatchPhase mWatchPhase{WatchPhase::none};
    std::optional<float> mLineEnergy{};
    float mBurstEnergy{};
    std::uint64_t mEndWatchStart{};  // the receiver's release, where the watch began
    std::uint64_t mEndWatchSample{}; // the next window's first sample
    std::optional<TransmissionEnd> mTransmissionEnd{};

    // The repair's scratch, sized once: the candidate sizes and sets of several gaps,
    // and the fills a report refers to.
    std::array<GapSizes<4U>, maximum_recorded_gaps> mSizeStorage{};
    std::array<SerialGapCandidateSet, maximum_recorded_gaps> mSets{};
    std::array<std::size_t, maximum_recorded_gaps> mFills{};
    std::size_t mFillCount{};
};

#endif // M110_BODY_RECEIVER_CIR_ENGINE

} // namespace modem::m110a
