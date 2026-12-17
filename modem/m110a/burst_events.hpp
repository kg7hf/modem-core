// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// burst_events - the vocabulary the streaming burst decoder, its capture routes and its
// completion jobs share: a burst's id, route and end, the audio
// the class asks the host for and what the host hands back, the held output's early
// release, the selection's and the second pass's outcomes, the alternates' labels, and the
// typed sink the octets go out through.
// =============================================================================
// Moved here from streaming_burst_decoder.hpp, so capture_routes.hpp and
// streaming_burst_decoder.hpp include one header one way round. Every sample position
// here is in capture samples, at body_audio_sample_rate_hz (48 kHz).
// =============================================================================
#pragma once

#include "modem/m110a/body_receive_stream.hpp"
#include "modem/m110a/body_waveform.hpp"
#include "modem/m110a/burst_selection.hpp"
#include "modem/m110a/lane_selection.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace modem::m110a
{

#if M110_BODY_RECEIVER_CIR_ENGINE

// The receiver's sequence number for a burst (ModemReceiveStream::on_burst_begin); 0 is none.
using BurstId = std::uint32_t;

// The receiver's burst end (BodyReceiveBurstEnd) with the capture position of the end: why it
// ended (a BodyReceiveFault), whether it found the EOM, the blocks it completed, the payload bits
// before the EOM, the blocks it held lock through (blocks_completed, except on a loss of lock
// without the EOM, where it stops at the block the lost lock began in), and the capture
// sample of the end.
struct BurstEnd
{
    BodyReceiveFault reason{BodyReceiveFault::none};
    bool eom_found{};
    std::size_t blocks_completed{};
    std::uint64_t message_bits{}; // with eom_found: the payload bits before the EOM
    std::size_t locked_blocks{};
    std::uint64_t capture_sample{};
};

// Which route a burst takes: the windows of the schedule, the whole-block decode of the
// capture at the burst's end (4800 bps), or the receiver's own adaptive stream (75 bps).
enum class BurstRoute : std::uint8_t
{
    windowed,
    whole_block,
    adaptive_payload
};

// The two-lane counters of a burst, for the host's log; switches counts the windows decoded
// from both lanes that the arbiter took from a different lane than the window before.
struct DualCounters
{
    std::size_t windows{};     // windows decoded from both lanes
    std::size_t from_second{}; // of those, emitted from the second
    std::size_t switches{};
};

// Why the windows stopped before the finalize: a route delivered the burst's payload
// itself, or gave the burst up.
enum class StopReason : std::uint8_t
{
    repair_delivered,
    validation_gave_up
};

// What stop_windows returns: why the windows stopped, and the burst's two-lane counters.
struct StopReport
{
    StopReason reason{StopReason::repair_delivered};
    DualCounters dual{};
};

// A burst's capture tail is waited for no longer than half a second of audio; a
// short-interleave burst the receiver ended at its EOM takes the capture half a second
// past the end as well (the decoder re-anchors on an earlier path only with the block
// after the EOM).
inline constexpr std::uint64_t tail_wait_samples = body_audio_sample_rate_hz / 2U;
inline constexpr std::uint64_t selection_margin_samples = body_audio_sample_rate_hz / 2U;

// Which audio the class asks for: a completion job's capture window (selection: the burst
// from a lead before its begin to the tail past its last end, which the job's selection and
// passes decode), the 4800 bps burst at its end or probed while it runs, the capture-gap
// repair's whole burst, the 75 bps route's probe of the retained audio (while the burst
// runs, and once more at its end), and the no-relock watch's two measurements and its
// quarter-second windows. second_pass is served as a job's audio, as selection is; the
// class's own jobs ask with selection (the tests' rig asks with second_pass to serve a job's
// passes apart from its selection).
enum class AudioRequestKind : std::uint8_t
{
    selection,
    whole_block_end,
    whole_block_probe,
    gap_repair,
    gap_probe_75,
    end_watch_line,
    end_watch_burst,
    end_watch_window,
    second_pass,
    // One step of a held 75 bps burst's end watch: the line before its preamble, its own
    // last stretch, then quarter-second windows after its end until the signal stops. The
    // decoder hands each to the job that asked; the job's own window follows from the watch.
    second_pass_watch
};

// The audio the class needs from the host's capture ring, [first_sample, last_sample),
// and when to copy it. sequence numbers every request the class makes, so a host arms
// its one audio-clock wait when it first sees a request (and the decoder matches a job's
// copy to its job by it). wait_samples is the most audio heard the host should wait for
// the tail before copying what it has; none means no such fallback (the watch's windows
// are read only once captured). open_ended means the copy runs to the host's own written
// position when it copies (last_sample is the capture position at the request), and the
// request is due at once. immediate means the audio is already in the past and the host
// serves the request before its next event, as a synchronous copy. ready is the class's
// own precondition (the selection's windowed side is done); the host serves a request
// only when it is ready.
struct AudioRequest
{
    AudioRequestKind kind{AudioRequestKind::selection};
    std::uint32_t sequence{};
    std::uint64_t first_sample{};
    std::uint64_t last_sample{};
    std::optional<std::uint64_t> wait_samples{};
    bool open_ended{};
    bool immediate{};
    bool ready{true};
};

// What the host copied: the window it could fill, [first_sample, last_sample), and the ring's
// flags, as SerialBurstCaptureWindow reports them: truncated when the start came back later
// than asked (overwritten before or during the copy), dropped when the capture has dropped
// samples under a hold at some point, not necessarily in this window. A completion job
// decodes no window with either flag set.
struct CaptureWindow
{
    std::uint64_t first_sample{};
    std::uint64_t last_sample{};
    bool truncated{};
    bool dropped{};
};

// A held output released early (a capture gap, a burst that outgrew the capture): whether a
// hold was released, and the held octets it delivered then.
struct HoldRelease
{
    bool released{};
    std::size_t octets{};
};

// What a short-interleave burst's selection made of it (BurstCompletion::complete_selection):
// the whole-burst decode's own fields (whether it was a turbo decode, its EOM, matched within
// two bits, and that match's bit errors, the blocks it decoded, its first body symbol counted
// from the capture window's first sample, its delay spread in symbols, the re-anchor shift
// it adopted, its geometry 0 auto / 1 short / 2 long, its mean per-block probe residual), the
// two figures choose_burst_decode compared (each a mean re-encode mismatch), its choice, and
// the octets each decode held.
struct SelectionOutcome
{
    bool whole_decoded{}; // decode_serial_burst returned a decode (its fields below)
    bool turbo_decoded{};
    bool eom_found{};
    std::size_t eom_bit_errors{};
    std::size_t blocks{};
    std::size_t first_body_symbol{};
    std::size_t delay_spread_symbols{};
    std::size_t reanchor_shift{};
    int geometry{};
    float mean_probe_error{};
    DecodeFigure windowed{};
    DecodeFigure whole{};
    BurstChoice choice{BurstChoice::windowed};
    std::size_t windowed_octets{};
    std::size_t whole_octets{};
};

// Why the second pass did not run on a burst.
enum class SecondPassSkip : std::uint8_t
{
    none,           // it ran, or is still to run
    off,            // the class's second_pass option is off
    route,          // the burst is not the windows' (75 and 4800 bps)
    strong,         // the product read an exact EOM with an agreement at or above the gate (0.995)
    gap,            // a capture gap was pending or recorded, or a repair ran
    no_agreement,   // the product carries no agreement figure
    streamed,       // the held output streamed early (the ring outgrew the burst, or a gap)
    truncated,      // the capture window came back truncated or dropped, or the job had no audio
    prepare_failed, // the rebuild or the clock measurement failed
    decode_failed   // the whole-burst decode of the re-sampled capture failed or is not a turbo decode, or the held stream's pass did not decode
};

// The second pass on one burst: whether it ran (or why not), the two candidates' figures
// (the agreement as the counts behind it), the clock it measured, and rule C's choice.
// Octets and the FNV-1a hash of each candidate's payload let a host tell the candidates
// apart. With the lanes' passes the second candidate is the product's own pass, ran says
// that pass decoded, the skip is the last pass's outcome, the clock the last reading taken
// and the error message the last failure's.
struct SecondPassOutcome
{
    bool ran{};
    SecondPassSkip skip{SecondPassSkip::none};
    bool product_whole_burst{}; // the product was the selection's whole-burst decode
    bool product_exact_eom{};
    std::size_t product_agreeing{};
    std::size_t product_counted{};
    std::size_t product_octets{};
    std::uint64_t product_hash{};
    bool second_exact_eom{};
    std::size_t second_agreeing{};
    std::size_t second_counted{};
    std::size_t second_octets{};
    std::uint64_t second_hash{};
    // The transmit clock measured against the rebuilt product: its error in parts per million,
    // the stacked profile's peak over its mean per window (quality), the profile windows the fit stacked,
    // and whether the reading is trusted (a pass prepares only on a converged clock).
    double clock_error_ppm{};
    float clock_quality{};
    std::size_t clock_windows{};
    bool clock_converged{};
    // Over every pass of the burst (the lanes' passes each read a clock, the product's last):
    // the most windows any reading stacked, and whether any reading converged. The gate reads
    // these: a clock that converged against any pass's reference is a sign of a message.
    std::size_t clock_windows_any{};
    bool clock_converged_any{};
    // The no-message gate: the job refused every delivery of
    // this burst, since no sign of a message was there: the stream never locked a block
    // and read no message bits, the product has no exact EOM, its agreement is under
    // refusal_bound (one half plus two over the square root of product_counted, a
    // four-sigma bound) and no pass's clock converged (clock_converged_any).
    // refused_octets is the size of the first copy withheld: the burst's own copy (main's
    // product where nothing replaced it), else the first alternate's. A host reports both,
    // never silently.
    bool refused{};
    std::size_t refused_octets{};
    float refusal_bound{};
    // Where the pass placed the burst and where the clock found it, both in capture
    // samples: the preamble from the tap at the begin (0 when it could not be placed), and
    // the reference's first live sample, so a host can tell an alignment slip.
    // Anchored when the clock's alignment is searched within half a segment of that
    // preamble; when not, pass 2 does not run (the skip is prepare_failed).
    std::uint64_t preamble_sample{};
    std::int64_t reference_offset{};
    bool anchored{};
    // A pass's copy won and went out as the burst's octets (the single pass by rule C, or a
    // pass that won the lanes' passes' selection); the last failure's message, "" when none.
    bool chose_second{};
    const char* error_message{""};
    // The lanes' stream pass (lane_stream_pass.hpp): how its stream ended and the blocks it spanned.
    std::size_t pass_stream_blocks{};
    bool pass_stream_eom{};
    BodyReceiveFault pass_stream_end{BodyReceiveFault::none};
    // A held 75 bps burst's end watch (pass_end_watch.hpp): whether it ran, the capture
    // sample where the transmission ended by it, and whether a quiet run or the cap (the
    // deadline less the pass's cost, or the next burst's preamble) ended it.
    bool watched{};
    std::uint64_t watch_end_sample{};
    bool watch_quiet{};
    bool watch_capped{};
};

// What an alternate is: the candidate's source, its screen figure and whether it read an
// exact EOM, so a host that saves the alternates can say what each copy is (the capture
// monitor's sidecar).
struct AlternateLabel
{
    LaneSource source{LaneSource::mixed};
    double figure{};
    bool exact_eom{};
};

// Where the decoded octets go. A typed interface rather than function pointers plus a
// void* context: this seam never crosses the C ABI.
class DecodeSink
{
public:
    // A burst's octets, in order (the live windows' and the routes'). Returns how many the host
    // took: a late burst, a full ring or a quarantined host takes none, and only the taken ones
    // count as emitted.
    [[nodiscard]] virtual std::size_t octets(BurstId burst, std::span<const std::uint8_t> octets) noexcept = 0;
    // Another candidate for the same burst (the two-lane receiver's unresolved selection,
    // lane_selection.hpp): a whole message of its own, offered after the burst's octets for
    // the downstream check to keep the good one. A host that can hand it to its DTE as its
    // own message takes it; this default takes none, since appended to the burst's octets
    // it would corrupt both messages. candidate counts from 1; label says what the
    // candidate is; returns the octets taken. The class offers each alternate once: what the
    // host does not take is not offered again.
    [[nodiscard]] virtual std::size_t alternate_octets(BurstId burst, std::span<const std::uint8_t> candidate_octets, std::size_t candidate, const AlternateLabel& label) noexcept
    {
        static_cast<void>(burst);
        static_cast<void>(candidate_octets);
        static_cast<void>(candidate);
        static_cast<void>(label);
        return 0U;
    }
    // A completion job's delivery of the burst's octets (burst_completion.hpp): the job's
    // own copy, or main's product when the decoder took the first delivery (at the burst's
    // deadline, at a newer burst's deadline, or at the stop). first_chunk marks the burst's
    // first delivery, after which a host lifts the burst's NO DCD hold; the class calls this
    // only with the first delivery or the rest of one, so it is always true. A host whose DTE
    // order needs them apart from the live windows' octets takes them here; this default
    // takes them as the burst's octets. The class counts the burst's first delivery made only
    // when all of it is taken; what is not taken stays queued in the job and is offered
    // again, and the bursts after it wait. A host takes what it will never deliver (late by
    // its DTE's rule) and disposes of it, so a refusal always means 'not yet'.
    [[nodiscard]] virtual std::size_t completion_octets(BurstId burst, std::span<const std::uint8_t> octets, bool first_chunk) noexcept
    {
        static_cast<void>(first_chunk);
        return this->octets(burst, octets);
    }
    // The class owes the burst nothing more: its windows are done, its selection, if it
    // had one, is made, and its routes have delivered or given up.
    virtual void burst_settled(BurstId burst) noexcept = 0;

protected:
    DecodeSink() = default;
    DecodeSink(const DecodeSink&) = default;
    DecodeSink& operator=(const DecodeSink&) = default;
    DecodeSink(DecodeSink&&) = default;
    DecodeSink& operator=(DecodeSink&&) = default;
    ~DecodeSink() = default;
};

#endif // M110_BODY_RECEIVER_CIR_ENGINE

} // namespace modem::m110a
