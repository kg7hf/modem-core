// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once
#include "modem/common/convert.hpp"
#include "modem/common/status.hpp"
#include "modem/common/types.hpp"

/*
50K view
---------
Ale2GLinkStation owns one station's part of a 2G ALE exchange. A caller sends
a call, the addressed station responds, and the caller acknowledges. Commands
and received frames advance a state machine; returned events ask the application
to transmit or report a link transition.

Detailed view
-------------
The ordinary transmitted handshake has these shapes:

    caller A                              responder B
    TO[B]xN TO[B] TIS[A]      -> call
                              <- response TO[A] TIS[B]
    TO[B] TWAS[A]            -> acknowledgment

The emitted conclusions follow the invitation/refusal meaning of TIS/TWAS in
A.5.2.3.3. Receive behavior also uses exchange state: a concluding acknowledgment
from the expected peer may be TIS or TWAS, while a repeated scanning call causes
one response retry. Its configured ACK window starts at transmit completion; further
re-calls cannot start another retry. A TWAS in an established link terminates it. Do not
apply one conclusion rule without considering the current leg of the exchange.

While idle, a frame must contain a complete destination that pertains to a local
address, and invite a response, before a reply is possible. A sounding has no
destination and is not answered even if its conclusion is TIS. This destination
check also establishes the non-null element required by later call classification.

Address recognition uses words/ale_address.hpp (A.5.2.4, Table A-XI). Individual
calls use the ordinary handshake; net, group, wildcard and AnyCall responses use
their slot rules. AllCall produces stop_and_listen without a response. During
an existing handshake only, a truncated local destination may be accepted when
all peer, state and response-window checks hold. The idle call path never uses
that relaxation. See destination_is_truncated_self() for the remaining ambiguity.

Time and ownership
------------------
The caller supplies monotonic milliseconds from one timeline to every timed
operation. Deadline comparisons use a signed difference for uint32_t wrap;
intervals and service gaps must remain below half that counter's range. Transmit
completion means the caller has finished the transmission and can begin receive
turnaround, not merely that a frame was queued. Regular on_tick() calls drive
wait, response-slot and inactivity timers even when no new frame arrives.

Response windows are configurable policy built from protocol timing units.
They are not a complete conformance claim. Abort events distinguish a missing
response from a wrong conclusion or an unusable address so the application can
choose whether to retry or move to another channel.

The class does no audio, PTT, driver, clock or UI work and owns no heap storage.
Serialize access to an instance. The application executes outgoing frames,
reports transmit completion and arbitrates the transmitter against scanning or
other services; a protocol transmit event alone does not establish radio readiness.

5th-grade view
--------------
Send a call, wait for the intended station, then finish the handshake. An unrelated
station or a partial address does not become permission to transmit. When a reply
fails to arrive, return a reason and let the application choose what to do next.
*/

#include "modem/m141/link/slot_timing.hpp"
#include "modem/m141/orderwire/ale_capabilities.hpp"
#include "modem/m141/orderwire/ale_lqa.hpp"
#include "modem/m141/orderwire/ale_orderwire.hpp"
#include "modem/m141/profiles/ale_2g_profile.hpp"
#include "modem/m141/rx/frame_assembler.hpp"
#include "modem/m141/words/ale_address.hpp"
#include "modem/m141/words/ale_frame.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

namespace modem::m141
{

// How long to wait for a peer's transmission before giving up.
//
// Derived, not chosen: the peer must turn its transmitter around (Tt), then send a
// reply whose longest form is a full five-word address plus a full five-word
// conclusion (2 x 5 x Trw), and the whole thing is subject to the propagation
// allowance (Tp). Everything here is integral, so the constant is exact.
inline constexpr std::uint32_t ale_default_reply_window_ms{ale_tune_time_ms + (2U * ale_max_address_words * ale_redundant_word_ms) + ale_propagation_allowance_ms};

// How long a reply that is arriving may go without another word before it is given up, when the
// host reports the words of a reply (Ale2GLinkStation::note_reply_word).
//
// Derived, not chosen: the next word is one Trw away, and A.5.5.3.2 gives the end of a frame a
// "last word wait" Tlww = Trw. The sum is the standard's own detection period Tdrw.
inline constexpr std::uint32_t ale_default_reply_word_wait_ms{ale_detect_redundant_word_ms};

// The longest a word report can hold the wait open, from the reply's first word. The longest
// frame this library assembles has its last word (ale_max_frame_words - 1) word times after its
// first, and the last word wait Tlww = Trw of A.5.5.3.2 follows it. It is a limit on the wait
// itself, not on the words counted: once a reply's first word is counted the wait ends here at
// the latest. No word and no reply_word_wait_ms moves it later, and a response or acknowledgment
// window set longer than this ends here as well. A channel that never falls silent therefore
// cannot hold a handshake beyond it. A station that is told of no word keeps its window as set.
inline constexpr std::uint32_t ale_max_reply_ms{::modem::common::narrow<std::uint32_t>(ale_max_frame_words) * ale_redundant_word_ms};

// How many channels the network scans. The ONLY deployment term in the scanning-call
// length; everything else is normative. Defaulted to the five-channel case the
// standard works out in full (A.5.3), because that is the one value the caller can show is
// right rather than assert. A real deployment must set its own.
inline constexpr std::size_t ale_default_scan_channels = 5U;

// Scanning-call length for an outgoing call, in redundant words - DERIVED, not chosen.
//
// This was a bare constant, and it was wrong by a factor of three. The comment it
// carried sized the call against the per-channel DWELL (200 ms at 5 ch/s), giving six
// words for a ten-channel network. But A.5.2.5.1 requires the call to outlast the scan
// PERIOD, and Table A-XV defines that period as Ts >= C x Tdrw with Tdrw = 784 ms - not
// as C x the minimum dwell. For ten channels the real figure is 7840 ms, so six words
// (2352 ms) covered a three-channel scan set and no more. A station using it would have
// called into a network that was never listening on that channel at the time, and the
// failure looks exactly like poor propagation.
//
// Now `ale_scanning_call_words_for_channels`, which reproduces the standard's own
// five-channel arithmetic (12 Trw = 4704 ms) as a static_assert. Note what that means:
// the SCANNING call alone, for five channels, fills the whole Tc = 4704 ms budget that
// the previous default treated as room for the entire frame.
inline constexpr std::size_t ale_default_scanning_words = ale_scanning_call_words_for_channels(ale_default_scan_channels);

// How many ADDITIONAL individual self addresses (own callsigns, A.5.2.4.10) a station may
// answer to, beyond the primary configured address. Fixed-capacity so the station stays
// allocation-free. A.4.3.2 and A.5.2.4.1 ask for at least 20 self addresses "in any
// combination of individual and net calls": the primary address and 19 more are 20 individual
// addresses, and the net table below holds 20 nets, so any mix of 20 fits.
inline constexpr std::size_t ale_max_self_addresses = 19U;

// How many nets a station may belong to (A.5.5.4.2). Each membership is a common net address,
// this station's individual member address, its assigned slot, and the net size.
inline constexpr std::size_t ale_max_net_memberships = 20U;

// The least the standard allows (A.4.3.2: at least 20 different sets of self-addressing
// information). Checked here so a later edit of either constant fails the build, not a link.
inline constexpr std::size_t ale_min_self_addresses_required = 20U;
static_assert((ale_max_self_addresses + 1U) >= ale_min_self_addresses_required, "A.4.3.2: at least 20 individual self addresses");
static_assert(ale_max_net_memberships >= ale_min_self_addresses_required, "A.4.3.2: at least 20 nets, so any mix of 20 self addresses fits");

// Default, non-zero seed for the slot-selection PRNG when the application does not seed it (a
// zero xorshift32 state is degenerate). Deterministic, so an unseeded station is still testable.
inline constexpr std::uint32_t ale_default_random_seed = 0xA1E5EEDU;

struct Ale2GLinkTiming
{
    std::uint32_t response_window_ms{ale_default_reply_window_ms};
    std::uint32_t acknowledgment_window_ms{ale_default_reply_window_ms};
    std::size_t scanning_words{ale_default_scanning_words};
    // The wait-for-activity timer Twa (A.5.5.3.5.2): how long an established link may carry no
    // traffic, sent or received, before the station leaves it. The standard makes the timer
    // mandatory with a typical 30 s (Table A-XV) and requires that the operator can disable it,
    // which is 0.
    std::uint32_t wait_for_activity_ms{ale_wait_for_activity_ms};
    // The wait between two words of a reply that is arriving (note_reply_word). A host whose
    // receiver hands over a word, or the finished frame, later than it was on the air adds that
    // delay here. Last, so that code which lists the values above in order still means the same.
    std::uint32_t reply_word_wait_ms{ale_default_reply_word_wait_ms};
};

enum class Ale2GLinkState : std::uint8_t
{
    idle,              // scanning or listening; nothing in progress
    calling,           // the local call is on the air
    awaiting_response, // individual call sent, listening for the one response
    awaiting_replies,  // the local one-to-many (AnyCall) call is out; collecting slotted responses until Twrn (A.5.5.4.5)
    awaiting_slot,     // a one-to-many call for this station arrived; waiting for the local TDMA slot (A.5.5.4.1)
    responding,        // a call for this station arrived; the local response is on the air
    awaiting_ack,      // response sent, listening for the acknowledgment
    acknowledging,     // the response arrived; the local acknowledgment is on the air
    linked             // the handshake completed
};

enum class Ale2GLinkAction : std::uint8_t
{
    none,            // nothing for the caller to do
    transmit,        // `outgoing()` holds a frame: send it, then call on_transmit_complete()
    linked,          // the handshake completed on this event
    stop_and_listen, // an AllCall broadcast addressed to this station arrived (A.5.5.4.4): stop scanning
                     // and receive it - `peer()` is the broadcaster (empty, with the reason
                     // unusable_address, when its address is too long to hold). this station never answers
                     // an AllCall.
    aborted,         // the exchange failed and the station returned to idle
    message_sent,    // a linked message (send_linked_message) finished TRANSMITTING. That is
                     // the whole claim: 2G ALE has no per-message acknowledgment short of the
                     // ARQ orderwires, so this never means delivered and never means read.
    link_ended       // the wait-for-activity timer (Twa) ran out and the station left the link
                     // and returned to idle (A.5.5.3.5.2). Nothing was sent: the standard only
                     // recommends a termination, and `terminate_link()` is how an application
                     // sends one before the timer fires.
};

// Why an exchange was abandoned. Reported rather than swallowed: on HF the difference
// between "nobody answered" and "somebody answered wrongly" is the difference between
// retrying this channel and moving to another one.
enum class Ale2GLinkAbort : std::uint8_t
{
    none,
    response_timeout,       // nobody answered the local call
    acknowledgment_timeout, // this station answered, and the caller never acknowledged
    wrong_conclusion,       // the peer's reply carried the wrong conclusion (A.5.5)
    unusable_address        // the peer's address did not reassemble cleanly, or is too long to hold
};

// `abort_reason` explains an `aborted` action. It is also unusable_address on a
// stop_and_listen whose broadcaster, or a `none` whose one-to-many responder, has an
// address longer than the 15 characters a peer can hold (A.5.2.3.2): the exchange goes
// on, but that address could not be recorded.
struct Ale2GLinkEvent
{
    Ale2GLinkAction action{Ale2GLinkAction::none};
    Ale2GLinkAbort abort_reason{Ale2GLinkAbort::none};
};

// One station's half of the handshake.
//
// Drive it with: configure() once; begin_call() to originate; on_frame() for every
// reassembled frame heard; on_transmit_complete() when a frame this station produced
// has finished going out; on_tick() periodically so timeouts can fire.
//
// Bounded and allocation-free: the addresses are fixed-capacity arrays and the
// outgoing frame is an Ale2GFrame, so the station owns no heap at any point.
class Ale2GLinkStation
{
public:
    // `own_address` is 1..15 characters, the A.5.2.3.2 limit.
    [[nodiscard]] ::modem::common::Status configure(std::string_view own_address, const Ale2GLinkTiming& timing = {}) noexcept;

    // Register an ADDITIONAL individual self address the station also answers - another of
    // its own callsigns (A.5.2.4.10). 1..15 characters, up to ale_max_self_addresses of
    // them. A call to any of these is answered with that same address as the identity, so a
    // caller links to the address it called. Configuration; call after configure(), before
    // an exchange.
    [[nodiscard]] ::modem::common::Status add_self_address(std::string_view address) noexcept;

    // Join a net (A.5.5.4.2). `net_address` is the common address the caller dials; the station
    // recognises a call to it and answers - in its assigned TDMA `slot_number` (1..net_size,
    // A.5.5.4.1) - as its own `member_address`. `net_size` is the total number of slots. The Tswt
    // timing assumes a uniform net (all members' addresses the length of `member_address`); a
    // mixed-length net is a later refinement. Addresses 1..15 characters; up to
    // ale_max_net_memberships nets. Configuration; call after configure().
    [[nodiscard]] ::modem::common::Status add_net_membership(std::string_view net_address, std::string_view member_address, std::uint8_t slot_number, std::uint8_t net_size) noexcept;

    // Seed the slot-selection PRNG. AnyCall and wildcard responders pick a RANDOM slot 1..16
    // (A.5.5.4.5); the selection must vary between stations or their responses collide, but it
    // must also be deterministic to test. Entropy is the platform's job (like the clock): the
    // application seeds this from a real source; the sequence is then a pure function of the
    // seed. A zero seed is replaced with the fixed default. Configuration; call after configure().
    void seed_random(std::uint32_t seed) noexcept;

    // THE LQA REPORT this station would send, for when a caller asks for one. A.5.4.2 makes the
    // exchange mandatory: a call whose message section carries a CMD LQA word with KA1 set
    // means "the receiving station shall respond with an LQA report in the handshake", and
    // this is what that report says.
    //
    // The APPLICATION owns the measurement. A.5.4.1.1's BER is the average of
    // non-unanimous votes over a frame, which is counted in the receive path and not here,
    // and SINAD is not measured by this library at all - so a station that measures
    // nothing simply never calls this and sends the no-measurement codes, which is a legal
    // report.
    //
    // KA1 on the REPORT this station sends is the caller's own question, not an echo: set it only if
    // this station is polling-capable and requests their figures back (A.5.4.1).
    void set_lqa_report(const Ale2GLqaReport& report) noexcept;

    // True when the frame this station last accepted asked for an LQA report (its KA1 was set), so
    // the next response will carry one. Cleared when that response is built.
    [[nodiscard]] bool lqa_report_owed() const noexcept { return mLqaOwed; }

    // The most recent peer LQA report, and whether the last frame carried one at all.
    //
    // THIS IS THE OTHER DIRECTION, and the asymmetry is the whole reason it is kept separate
    // rather than folded into LQA memory. Local LQA memory scores local reception, from vote counts
    // over frames this station received (A.5.4.1). A report the peer sends describes reception at the peer.
    // Averaging the two would produce a single number meaning two different things, and no
    // caller could tell afterwards which direction a channel's score came from. So this is
    // handed out as the peer's statement and the application chooses what to do with it.
    //
    // Valid until the next accepted frame.
    [[nodiscard]] bool has_peer_lqa_report() const noexcept { return mPeerReportValid; }
    [[nodiscard]] const Ale2GLqaReport& peer_lqa_report() const noexcept { return mPeerReport; }

    // THE VERSION AND CAPABILITIES FUNCTIONS (A.5.6.6, mandatory in table A-XVI). A call or a response
    // whose message section carries a CMD 'v' 'c' 'q' asks for a capabilities report, and one carrying
    // a CMD 'v' 's' asks for the version. The station answers in the handshake, in the same frame as an
    // LQA report when both are asked: the response to a call, and the acknowledgment of a response. A
    // slotted response (net, group or AnyCall) carries only the LQA word, because its slot is timed
    // for no more, and an AQC exchange carries none.
    //
    // The APPLICATION owns what the answers say, like the LQA figures: set_capabilities holds the
    // fields of table A-XXVII to A-XXIX as the controller is programmed, and set_version_text the
    // printable text the version answer carries. A station that sets neither still answers, with the
    // capabilities this station can state for itself (it accepts AMD, answers LQA requests, and holds
    // the activity timeout it was configured with) and the text "MODEM-CORE ALE 2G".
    void set_capabilities(const Ale2GCapabilities& capabilities) noexcept;

    // The text a version request is answered with, 1..90 AMD characters (A.5.7.2.3: expanded ASCII 64,
    // upper case). The answer goes out as an AMD message, which is the one format of table A-XXVI this
    // station can send; a request that accepts only DTM or DBM is not answered. A request that names no
    // format is answered as AMD.
    [[nodiscard]] ::modem::common::Status set_version_text(std::string_view text) noexcept;

    // True when the last accepted frame asked for a capabilities report or a version, so the next
    // response carries it. Cleared when that response is built.
    [[nodiscard]] bool capabilities_report_owed() const noexcept { return mCapabilitiesOwed; }
    [[nodiscard]] bool version_report_owed() const noexcept { return mVersionOwed; }

    // THE CAPABILITIES THE PEER LAST REPORTED, valid while the last accepted frame carried a whole
    // report (a CMD 'v' 'c' 'r' and its five DATA words, none lost). Like the LQA report it describes
    // the peer and is handed out as their statement. A version answer arrives as an ordinary AMD
    // message.
    [[nodiscard]] bool has_peer_capabilities() const noexcept { return mPeerCapabilitiesValid; }
    [[nodiscard]] const Ale2GCapabilities& peer_capabilities() const noexcept { return mPeerCapabilities; }

    // A REPLY THAT IS STILL ARRIVING. The standard times the wait for a reply to its START: the
    // linking attempt has failed if the expected reply "does not start to arrive" within the wait for
    // reply time, and a station that reads the beginning of the reply in time processes the rest of
    // the frame (A.5.5.3.2, A.5.5.3.3). on_frame() is given a frame only when it is complete, so
    // without this report the response and acknowledgment windows run to the END of a reply, and a
    // reply longer than the window is lost. A response that carries an LQA report, a capabilities
    // report and a version is 19 words, 7448 ms, against ale_default_reply_window_ms.
    //
    // A host whose receiver has the words as they arrive reports each one here, with the time it
    // was received. The first word counted must lead a reply to this station: a TO word with the
    // first three characters of the address the reply is sent to, received before the window ran
    // out. From then on every word reported keeps the wait open for reply_word_wait_ms after it,
    // and never later than ale_max_reply_ms after the first, where the wait ends whatever is still
    // arriving and whatever the window was set to. A word only ever moves the wait later; the one
    // time it moves earlier is at the first word, when a window longer than that limit is cut to
    // it. The frame itself still arrives through on_frame(), which alone advances the handshake;
    // when the words stop and no frame follows, on_tick() aborts with the timeout of the state, as
    // before.
    //
    // Returns true when the word was counted. That is only in an individual exchange, while this
    // station waits for the response or the acknowledgment: a one-to-many exchange waits by the
    // slot times of A.5.5.4, and an AQC exchange packs its words differently. A host that reports
    // nothing gets the windows exactly as they were.
    [[nodiscard]] bool note_reply_word(std::uint32_t word24, std::uint32_t now_ms) noexcept;

    // Originate a call. On success the station is `calling` and `outgoing()` holds the
    // frame to transmit. A non-empty `orderwire` makes it a call that also carries a message
    // section - it auto-links and delivers text, the way ION2G's message feature does.
    [[nodiscard]] ::modem::common::Result<Ale2GLinkEvent> begin_call(std::string_view destination, std::uint32_t now_ms, std::string_view orderwire = {}) noexcept;

    // Originate an AQC-ALE unit call (A.5.8.2.1/.2): the compact packed-address variant. The
    // handshake is the same three legs, built with the AQC frame builders - the response is answered
    // with an AQC acknowledgment (conclusion section only, A.5.8.2.2), and the exchange latches on
    // the peer's conclusion-only AQC ack. `destination` is 1..6 characters (the AQC address limit).
    [[nodiscard]] ::modem::common::Result<Ale2GLinkEvent> begin_aqc_call(std::string_view destination, std::uint32_t now_ms) noexcept;

    // Originate a one-to-many NET call (A.5.5.4.2). A net address is an ordinary address the
    // station cannot tell from an individual one, so the caller names it explicitly. `net_size` is
    // the number of member slots and `member_words` their (uniform) address word count; both size
    // the wait-for-reply timeout Twrn only. The call is broadcast to the net address; members
    // answer in their slots; after Twrn the station acknowledges the NET address (A.5.5.4.2.3),
    // concluding TIS to link. On success the station is `calling` and `outgoing()` holds the frame.
    [[nodiscard]] ::modem::common::Result<Ale2GLinkEvent> begin_net_call(std::string_view net_address, std::uint8_t net_size, std::uint32_t now_ms, std::uint8_t member_words = 1U) noexcept;

    // Originate a one-to-many GROUP call (A.5.5.4.3): a call to an ad-hoc set of individually
    // addressed stations. `destinations` are their addresses, 1..15 characters each, at most
    // ale_max_group_first_words unique first words and ale_max_group_address_words words in total.
    // The call is broadcast to the whole list (a scanning THRU/REP call, then the leading call sent
    // twice); each member answers in the slot fixed by the addresses AFTER its own in the list, so the
    // last address answers first (A.5.5.4.3.4b, figure A-35); after
    // Twrn = Tswt(members + 1) the station acknowledges the subset it heard - one member with an
    // ordinary reply, several with a group acknowledgment - concluding TIS to link. On success the
    // station is `calling` and `outgoing()` holds the frame. This is the caller that the group
    // responder answers; it pairs with begin_group_call's own responder for a full group handshake.
    [[nodiscard]] ::modem::common::Result<Ale2GLinkEvent> begin_group_call(std::span<const std::string_view> destinations, std::uint32_t now_ms) noexcept;

    // A reassembled frame was heard. Frames that are not part of this station's
    // business - soundings, calls to others, unconcluded fragments - return `none`.
    [[nodiscard]] Ale2GLinkEvent on_frame(const Ale2GReceivedFrame& frame, std::uint32_t now_ms) noexcept;

    // The frame in `outgoing()` has finished being transmitted.
    [[nodiscard]] Ale2GLinkEvent on_transmit_complete(std::uint32_t now_ms) noexcept;

    // Let time pass so a window can expire. Cheap; call it as often as convenient.
    [[nodiscard]] Ale2GLinkEvent on_tick(std::uint32_t now_ms) noexcept;

    // Drop an established link (or abandon an exchange) and return to idle.
    void release() noexcept;

    // END AN ESTABLISHED LINK ON THE AIR (A.5.5.3.5, the gap recorded as R3-04).
    //
    // release() above is a LOCAL reset: it forgets the link here and leaves the PEER still
    // linked, so two stations end up with different ideas about whether the channel is busy.
    // This sends the termination the standard describes - the peer's address, concluded TWAS,
    // the same shape as an acknowledgment - and drops the link when it has gone out.
    //
    // A station that never terminates stays linked until its process stops, and a linked
    // station is busy: it scans nothing and sounds nothing. That is what made this missing
    // piece matter on the air rather than only on paper.
    //
    // On success the station still reports linked and `outgoing()` holds the frame to send;
    // call on_transmit_complete() after it, which is where the link is actually dropped.
    [[nodiscard]] ::modem::common::Result<Ale2GLinkEvent> terminate_link() noexcept;

    // SEND A MESSAGE TO THE PEER ON AN ESTABLISHED LINK .
    //
    // The frame is the linked counterpart of the call-with-message, in the REPLY shape
    // (ale_build_reply_message): the peer's address twice, the message section - the same
    // CMD/DATA chain and AMD space padding begin_call's orderwire uses, the text carried
    // VERBATIM - concluded TIS, with NO scanning call because a linked peer is not
    // scanning. TIS is not a choice: a TWAS from this station is the A.5.5.3.5 link termination and
    // the peer would drop the link under that termination rule.
    //
    // DEPTH ONE, by design: one message may be pending between this call and its
    // on_transmit_complete(); a second submission is refused with `busy` and CHANGES
    // NOTHING - a refused or invalid submission never touches outgoing(). Any deeper queue
    // belongs to the application, which owns scheduling and the radio.
    //
    // COMPLETION MEANS TRANSMITTED, never delivered and never read: there is no
    // per-message acknowledgment in 2G ALE short of the ARQ orderwires, which are out of
    // scope here. on_transmit_complete() reports Ale2GLinkAction::message_sent and the
    // station simply remains linked; no window is armed and no retry exists at this layer.
    //
    // THE TEXT IS VALIDATED AS FORMAL AMD FIRST (ale_amd_text_valid: the A.5.7.2.3
    // ASCII-64 subset and the length limit) and a refused or busy submission changes
    // NOTHING, outgoing() included. Supported on an ordinary INDIVIDUAL baseline link
    // only; the AQC, net, group and slotted variants are refused rather than assumed.
    // The origin is the NEGOTIATED identity - the self address the peer actually
    // linked to - never blindly the primary.
    //
    // HOST CORRELATION, because on_transmit_complete(now_ms) is untagged: the host must
    // tie each completion to its own playback generation or token, so a completion from
    // a cancelled or superseded playout - or from before a relink - is never fed to this
    // station as if it finished the CURRENT pending message. (The terminal's existing
    // transmit path already keys completions to its exact playback token and masks
    // frames during a pending playout; any other host must do the equivalent.)
    //
    // On success the station still reports linked and `outgoing()` holds the frame;
    // transmit it and call on_transmit_complete(), or cancel_linked_message() instead.
    [[nodiscard]] ::modem::common::Result<Ale2GLinkEvent> send_linked_message(std::string_view message) noexcept;

    // Withdraw a pending linked message BEFORE it is transmitted. Valid only between
    // send_linked_message() and its on_transmit_complete(), and the caller warrants the
    // frame was not and will not be sent - a message already on the air cannot be
    // recalled. The pending frame is discarded and the station simply remains linked;
    // a later on_transmit_complete() cannot report a cancelled message as sent, because
    // nothing is pending any more. If the PEER terminates the link while a message is
    // pending, the pending message dies with the link (release() clears it) and no
    // message_sent is ever reported for it.
    [[nodiscard]] ::modem::common::Status cancel_linked_message() noexcept;

    // True between send_linked_message() and its completion or cancellation. While it is
    // true, terminate_link() is refused (both would own outgoing()): complete or cancel
    // the message first.
    [[nodiscard]] bool linked_message_pending() const noexcept { return mMessaging; }

    // TRAFFIC ON THE ESTABLISHED LINK THAT THIS CLASS CANNOT SEE. Twa (A.5.5.3.5.2) counts
    // "voice, data, or control traffic ... sent or received", and this class sees ALE frames
    // only. A host that keys voice or a data waveform to the linked peer, or that receives the
    // linked peer's traffic by a demodulator of its own, reports it here; the wait-for-activity
    // deadline then restarts from `now_ms`, as it does for an ALE frame from the peer.
    //
    // `peer_address` is the station the traffic was exchanged with, spelled as peer() returns it. The
    // report is taken only while this station is linked to exactly that peer and is not sending
    // its termination; any other report returns false and changes nothing, so a report that
    // arrives after the link ended, or after a new link to another station came up, cannot keep
    // the wrong link alive. `now_ms` is the same wrapping 32-bit millisecond clock every other
    // call here takes. A report never moves the deadline EARLIER: one stamped before the last
    // traffic this class counted is accepted and has no effect.
    //
    // True says the report belonged to the established link, not that a timer runs: with Twa
    // disabled (0) there is none to restart. Nothing is sent and no state but the Twa deadline
    // changes. Energy on the channel is not traffic; report only a transmission the host made
    // to the peer, or content it demodulated from the peer.
    [[nodiscard]] bool note_link_traffic(std::string_view peer_address, std::uint32_t now_ms) noexcept;

    [[nodiscard]] Ale2GLinkState state() const noexcept { return mState; }
    [[nodiscard]] bool is_linked() const noexcept { return mState == Ale2GLinkState::linked; }
    [[nodiscard]] const Ale2GFrame& outgoing() const noexcept { return mOutgoing; }

    // The station at the other end of the exchange, empty when there is none.
    [[nodiscard]] std::string_view peer() const noexcept { return std::string_view{mPeer.data(), mPeerLength}; }

    [[nodiscard]] std::string_view own_address() const noexcept { return std::string_view{mOwn.data(), mOwnLength}; }

    // The number of leading scanning-call words in the current outgoing frame, for linking
    // protection's Tsc/Tlc word-number sequencing (B.5.3.1): the scanning-call length while a call
    // is on the air (state `calling`), zero for a response / acknowledgment / slotted reply, which
    // carry no scanning call. (A group/net calling cycle's THRU/REP rotation is only approximated by
    // this count; the receiver's +/-1 PI search absorbs the small boundary difference.)
    [[nodiscard]] std::size_t outgoing_scanning_words() const noexcept { return (mState == Ale2GLinkState::calling) ? mTiming.scanning_words : 0U; }

private:
    // One of the station's own individual addresses.
    struct SelfAddress
    {
        std::array<char, ale_max_address_characters> text{};
        std::size_t length{};
    };

    // Membership in a net (A.5.5.4.2): the common net address the caller dials, this station's
    // individual member address for responding, its assigned slot, and the net size.
    struct NetMembership
    {
        std::array<char, ale_max_address_characters> net_address{};
        std::array<char, ale_max_address_characters> member_address{};
        std::size_t net_length{};
        std::size_t member_length{};
        std::uint8_t slot{};
        std::uint8_t net_size{};
    };

    // A responder heard during an AnyCall's reply window (A.5.5.4.5). The caller acknowledges any
    // SUBSET of the responders; this station holds up to a group-address-worth and acknowledge that subset -
    // individually when one replied, with a group address when several did.
    struct Responder
    {
        std::array<char, ale_max_address_characters> text{};
        std::size_t length{};
    };

    // State handlers run after on_frame has refreshed reports and response obligations.
    // They preserve the state's address checks and update only that exchange's state.
    [[nodiscard]] Ale2GLinkEvent idle_frame(const Ale2GReceivedFrame& frame, std::uint32_t now_ms) noexcept;
    [[nodiscard]] Ale2GLinkEvent response_frame(const Ale2GReceivedFrame& frame) noexcept;
    [[nodiscard]] Ale2GLinkEvent acknowledgment_frame(const Ale2GReceivedFrame& frame, std::uint32_t now_ms) noexcept;
    [[nodiscard]] Ale2GLinkEvent reply_frame(const Ale2GReceivedFrame& frame) noexcept;
    [[nodiscard]] Ale2GLinkEvent linked_frame(const Ale2GReceivedFrame& frame, std::uint32_t now_ms) noexcept;

    [[nodiscard]] bool addressed_to_us(const Ale2GReceivedFrame& frame) const noexcept;
    [[nodiscard]] bool from_our_peer(const Ale2GReceivedFrame& frame) const noexcept;

    // TRUE WHEN THE DESTINATION IS the local ADDRESS WITH ITS LAST WORD MISSING, which is the one
    // corruption an ALE receiver cannot see. Used ONLY on the handshake legs, and only beside
    // from_our_peer(); see the definition for why that pairing is what makes it safe.
    [[nodiscard]] bool destination_is_truncated_self(const Ale2GReceivedFrame& frame) const noexcept;
    [[nodiscard]] ::modem::common::Status set_peer(std::string_view address) noexcept;
    [[nodiscard]] Ale2GLinkEvent abort(Ale2GLinkAbort reason) noexcept;
    // Arm the receive window after the initial response or its single retry finishes.
    void arm_acknowledgment_deadline(std::uint32_t now_ms) noexcept;

    // Enter the linked state at `now_ms` and start Twa, or restart it for traffic. Twa of 0 is the
    // operator's "disabled". The timer does not expire while a termination or a linked message
    // of this station is pending.
    void enter_linked(std::uint32_t now_ms) noexcept;
    void note_activity(std::uint32_t now_ms) noexcept;
    [[nodiscard]] bool activity_expired(std::uint32_t now_ms) const noexcept;

    // The word leads a reply to this station: a TO word with the first three characters of the
    // address the reply is sent to, which is the address this station called or answered as.
    [[nodiscard]] bool leads_reply_to_us(std::uint32_t word24) const noexcept;

    // What a response owes the frame it answers: the LQA word, the capabilities report and the version
    // message the frame asked for, in that order, written into `out` (the words of one message
    // section). Clears the debts. Empty for an AQC exchange, whose reply has no message section.
    // `read_owed` sets the debts from a frame; the caller checks whether the frame was addressed to this station.
    static constexpr std::size_t owed_message_capacity = 1U + ale_capabilities_report_words + ale_amd_max_characters / ale_characters_per_word;
    [[nodiscard]] std::size_t compose_owed_message(std::span<std::uint32_t, owed_message_capacity> out) noexcept;
    void read_owed(const Ale2GReceivedFrame& frame) noexcept;
    [[nodiscard]] Ale2GCapabilities capabilities_for_report() const noexcept;

    // The awaiting_slot branch of on_tick, lifted out so on_tick stays inside the
    // repository's complexity gate. Attaching an LQA report to the slotted leg added two
    // decisions to a function that was already a four-state deadline dispatcher at the
    // ceiling, and the gate counts functions over CCN 15 across the whole repository.
    [[nodiscard]] Ale2GLinkEvent transmit_slotted_response() noexcept;

    // The individual self address an INDIVIDUAL call names, or empty when the call is not an
    // individual call to one of the local addresses (a broadcast, a one-to-many call, or not
    // for this station). The returned view is used verbatim as the responder identity. Includes each net
    // member address, so a direct call to a member address is answered immediately.
    [[nodiscard]] std::string_view individual_self_match(std::string_view called) const noexcept;

    // The net a call is addressed to (its net address matches `called`), or nullptr. A call to a
    // net address is answered in a slot, not immediately.
    [[nodiscard]] const NetMembership* net_for(std::string_view called) const noexcept;

    // Set up the slotted response to a net call and enter awaiting_slot; the response fires when
    // the slot-wait timer expires in on_tick.
    [[nodiscard]] Ale2GLinkEvent begin_slotted_response(const NetMembership& net, std::string_view caller, std::uint32_t now_ms) noexcept;

    // Set up the slotted response to an AnyCall or wildcard call: a random slot 1..16 with the
    // fixed AnyCall slot width, answering as the primary own address (A.5.5.4.5/.6). Enters
    // awaiting_slot; returns none (and does not respond) if the local address is too long for the
    // AnyCall response envelope. `aqc` marks an AQC AnyCall so the slotted response is built with
    // the AQC reply builder (A.5.8.2.5).
    [[nodiscard]] Ale2GLinkEvent begin_anycall_response(std::string_view caller, std::uint32_t now_ms, bool aqc) noexcept;

    // Set up the slotted response to a GROUP call (A.5.5.4.3): find the station's own address in the
    // leading call, DERIVE the slot from the addresses that follow it (A.5.5.4.3.4b - the slot is 1
    // plus their number, and their lengths size the wait), and answer as that address in that slot.
    // A station that joined after the scanning call still finds its slot, because every address after
    // its own was heard, but the size of the group is not available to it, so it holds the default
    // Twan (twelve one-word addresses). Enters awaiting_slot; returns none (and stays silent) if the
    // station is not a member.
    [[nodiscard]] Ale2GLinkEvent begin_group_response(const Ale2GReceivedFrame& frame, std::string_view caller, std::uint32_t now_ms) noexcept;

    // Record a responder heard during an AnyCall's reply window, de-duplicated on the full
    // significant address. Ignored once a group-address-worth is held, or when adding it would
    // push the eventual acknowledgment past the group word budget - acknowledging a subset is
    // exactly what A.5.5.4.5 permits.
    void note_responder(std::string_view address) noexcept;

    // Advance the slot-selection PRNG (xorshift32) and return the next value.
    [[nodiscard]] std::uint32_t next_random() noexcept;

    [[nodiscard]] std::string_view extra_self_view(std::uint8_t index) const noexcept { return std::string_view{mExtraSelf[index].text.data(), mExtraSelf[index].length}; }

    [[nodiscard]] std::string_view respond_as() const noexcept { return std::string_view{mRespondAs.data(), mRespondAsLength}; }

    std::array<char, ale_max_address_characters> mOwn{};
    std::size_t mOwnLength{};
    std::array<SelfAddress, ale_max_self_addresses> mExtraSelf{};
    std::uint8_t mExtraSelfCount{};
    std::array<NetMembership, ale_max_net_memberships> mNets{};
    std::uint8_t mNetCount{};
    std::array<char, ale_max_address_characters> mPeer{};
    std::size_t mPeerLength{};

    // The identity a pending/slotted response goes out as (the called individual or net-member
    // address), captured when the response is decided and used when it is built.
    std::array<char, ale_max_address_characters> mRespondAs{};
    std::size_t mRespondAsLength{};

    Ale2GLinkTiming mTiming{};
    Ale2GFrame mOutgoing{};
    Ale2GLinkState mState{Ale2GLinkState::idle};
    std::uint32_t mDeadlineMs{};
    bool mDeadlineArmed{};
    bool mResponseRetried{}; // at most one retransmitted response per exchange
    // A reply the host reports word by word (note_reply_word): whether its first word was counted
    // in the current wait, and the time after which its words no longer hold the wait open.
    bool mReplyArriving{};
    std::uint32_t mReplyLimitMs{};
    bool mSlotted{};                     // the current exchange is a slotted one-to-many response
    std::uint32_t mSlottedAckWindowMs{}; // Twan, armed after a slotted response is sent
    // The report this station would send, and whether the last accepted frame asked for one.
    Ale2GLqaReport mLqaReport{};
    Ale2GLqaReport mPeerReport{}; // what the peer last told this station about the local signal
    bool mPeerReportValid{};
    bool mTerminating{}; // a termination is on the air; the link drops when it completes
    bool mMessaging{};   // a linked message is pending (send_linked_message to completion/cancel)
    // The wait-for-activity timer Twa (A.5.5.3.5.2), armed while linked and restarted by traffic.
    // Kept apart from mDeadlineMs, which times the handshake states this one outlives.
    std::uint32_t mActivityDeadlineMs{};
    bool mActivityArmed{};
    bool mLqaOwed{};
    // The Version and Capabilities functions (A.5.6.6): what the answer holds, what the last frame asked
    // for, and what the peer last reported.
    Ale2GCapabilities mCapabilities{};
    bool mHaveCapabilities{};
    std::array<char, ale_amd_max_characters> mVersionText{};
    std::size_t mVersionTextLength{};
    bool mCapabilitiesOwed{};
    bool mVersionOwed{};
    std::uint32_t mVersionFormats{};
    Ale2GCapabilities mPeerCapabilities{};
    bool mPeerCapabilitiesValid{};
    bool mOneToManyCall{};                                          // the current OUTGOING call is a one-to-many (AnyCall/net) caller
    bool mCollectResponders{};                                      // gather responders to group-acknowledge (AnyCall, A.5.5.4.5),
                                                                    // rather than acknowledging a fixed peer (net call, A.5.5.4.2.3)
    std::uint32_t mReplyWaitMs{};                                   // Twrn, armed after a one-to-many call is sent (A.5.5.4)
    bool mReplyHeard{};                                             // a slotted reply arrived during a one-to-many call this station made
    std::array<Responder, ale_max_group_first_words> mResponders{}; // AnyCall responders collected this window
    std::uint8_t mResponderCount{};                                 // how many of mResponders are populated
    std::uint32_t mRngState{ale_default_random_seed};               // slot-selection PRNG (AnyCall/wildcard)
    bool mAqcExchange{};                                            // the current exchange is AQC-ALE (A.5.8): answer with the AQC
                                                                    // builders and accept the conclusion-only AQC acknowledgment
    bool mConfigured{};
};

} // namespace modem::m141
