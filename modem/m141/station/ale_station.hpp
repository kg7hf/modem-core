// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once
#include "modem/common/status.hpp"
#include "modem/common/types.hpp"

#include "modem/m141/aqc/aqc_frame_assembler.hpp"
#include "modem/m141/link/link_station.hpp"
#include "modem/m141/lp/linking_protection.hpp"
#include "modem/m141/lp/lp_receiver.hpp"
#include "modem/m141/lqa/lqa_memory.hpp"
#include "modem/m141/rx/frame_assembler.hpp"
#include "modem/m141/rx/receive_stream.hpp"
#include "modem/m141/rx/receive_types.hpp"
#include "modem/m141/words/ale_address.hpp"
#include "modem/m141/words/ale_frame.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

// =============================================================================
// ale_station.hpp - shared 2G ALE station facade
// =============================================================================
// 50K view: Compose audio decoding, frame assembly and the call/response/acknowledge
// state machine behind one command and event interface. The caller owns devices,
// transmit scheduling and scan arbitration; this class contains no UI or driver.
//
// Detailed view: Ale2GReceiveStream emits words to the frame assembler. Idle flush
// closes a frame when the peer stops transmitting and waits for a reply. Completed
// frames drive Ale2GLinkStation, and next_event() supplies value-owned events for
// incoming calls, messages, transmit requests and link transitions.
//
// The station clock is sample-based: process_audio() advances it by received
// samples and on_transmit_complete() by samples actually played. on_tick() evaluates
// timers at that clock without advancing it. This differs from using Ale2GLinkStation
// or Ale2GScanEngine directly, where the caller supplies monotonic milliseconds.
// Do not count the same elapsed audio twice through receive and transmit callbacks.
//
// With LP enabled, local transmit completion retires receive acquisition/tracking state
// so the next peer transmission can acquire its own word numbering. The configured key
// and TOD remain intact. The application owns current TOD; this class does not retain
// spent-TOD history or enforce replay rejection.
// Receive-only transmission boundaries, scanning-call TOD progression and protected
// message/AQC validity remain separate limitations; this is not a complete LP implementation.
//
// On a transmit event, consume outgoing(), render and send it, then report completion
// with the played sample count. The caller serializes all station access and drains
// events regularly. The receiver and event queue use fixed storage; measure
// sizeof(Ale2GStation) in the target build and allocate it outside a small task stack.
//
// 5th-grade view: Feed audio, execute the station's transmit requests and collect
// its events. The same protocol object can serve a PC or embedded controller;
// changing a device or UI does not require a different handshake implementation.
// =============================================================================

namespace modem::m141
{

// A received AMD message is at most one frame element's worth of characters (the assembler cap).
inline constexpr std::size_t ale_station_max_message_characters = ale_max_element_characters;

// How many events may be queued between drains. A pump produces a handful (an incoming call and a
// transmit, say); a UI that drains after each pump never approaches this.
inline constexpr std::size_t ale_station_event_capacity = 16U;

// The kind of call a heard frame was, for an incoming-call event. A net call is addressed with an
// ordinary individual-shaped address, so it is reported as `individual` here (the caller's own net
// memberships tell it apart); everything else is distinguishable from the address alone.
enum class Ale2GCallType : std::uint8_t
{
    unknown,
    individual,
    group,
    anycall,
    allcall,
    wildcard
};

enum class Ale2GStationEventType : std::uint8_t
{
    transmit,        // outgoing() holds a frame - send it, then call on_transmit_complete()
    incoming_call,   // a call addressed to this station arrived (call_type, peer); a response may follow
    linked,          // the three-way handshake completed
    link_failed,     // an exchange this station was in aborted (abort_reason)
    message,         // an AMD/orderwire message arrived (message text)
    stop_and_listen, // an AllCall broadcast addressed to this station (peer = broadcaster); never answered
    link_ended       // the wait-for-activity timer ran out: the station left the link (A.5.5.3.5.2)
};

// The link quality of a heard frame: the average coarse BER (non-unanimous 2/3 votes out of 48,
// A.5.4.1.1) over the frame's words. Higher disagreement counts indicate worse reception; `score()` inverts the count (higher better),
// matching the LQA memory's convention.
struct Ale2GLinkQuality
{
    std::uint8_t vote_disagreements{}; // 0..48, averaged over the frame; higher is worse
    bool valid{};                      // false when no words were measured

    [[nodiscard]] std::uint8_t score() const noexcept
    {
        if (!valid)
        {
            return 0U;
        }

        const std::uint8_t capped = (vote_disagreements > ale_lqa_votes_per_word) ? ale_lqa_votes_per_word : vote_disagreements;
        return ale_lqa_votes_per_word - capped; // capped <= ale_lqa_votes_per_word
    }
};

// One high-level event. `peer()` and `message()` carry the data inline, so an event stays valid
// after later pumps - a UI can queue events without racing the accessors.
struct Ale2GStationEvent
{
    Ale2GStationEventType type{};
    Ale2GCallType call_type{Ale2GCallType::unknown};   // incoming_call
    Ale2GLinkAbort abort_reason{Ale2GLinkAbort::none}; // link_failed; stop_and_listen (unusable_address: peer empty)
    Ale2GLinkQuality quality{};                        // incoming_call / message
    std::array<char, ale_max_address_characters> peer_text{};
    std::size_t peer_length{};
    std::array<char, ale_station_max_message_characters> message_text{};
    std::uint8_t message_length{};

    [[nodiscard]] std::string_view peer() const noexcept { return std::string_view{peer_text.data(), peer_length}; }
    [[nodiscard]] std::string_view message() const noexcept { return std::string_view{message_text.data(), message_length}; }
};

// Linking-protection configuration for a station (Appendix B). AL-0 (the default) is a zero-cost
// passthrough - no key, no seed search. AL-1/AL-2 protect the word path with the given 128-bit key;
// `accept_coarse_time` adds the two coarse-TOD acquisition seeds (B.5.3.2). AL-3/AL-4 (NSA) are out
// of scope. When LP is active the application must also supply the time-of-day via set_tod().
struct Ale2GLpConfig
{
    Ale2GLpApplicationLevel level{Ale2GLpApplicationLevel::al0_unprotected};
    Ale2GHalfloopKey key{};
    bool accept_coarse_time{false};
};

class Ale2GStation final : private Ale2GWordSink
{
public:
    // Configure the station: the local address, the link timing, and the receiver options. Call once
    // before driving. `own_address` is 1..15 characters (A.5.2.3.2).
    [[nodiscard]] ::modem::common::Status open(std::string_view own_address, const Ale2GLinkTiming& timing = {}, const Ale2GReceiveOptions& options = {}) noexcept;

    // Enable linking protection (Appendix B). Call after open(); AL-0 leaves the station a plain
    // passthrough. Also call set_tod() with a current time-of-day before an LP exchange.
    void configure_lp(const Ale2GLpConfig& config) noexcept;

    // Set the current time-of-day and frequency the LP seed is built from (figure B-3 fields; the
    // word number is managed internally). The ALE entity owns TOD and keeps it within +/-1 PI of the
    // peer (B.4.5). Re-set it between transmissions to track real time.
    void set_tod(const Ale2GLpSeedFields& tod) noexcept;

    // Additional self addresses and net memberships (see Ale2GLinkStation). Call after open().
    [[nodiscard]] ::modem::common::Status add_self_address(std::string_view address) noexcept;
    [[nodiscard]] ::modem::common::Status add_net_membership(std::string_view net_address, std::string_view member_address, std::uint8_t slot_number, std::uint8_t net_size) noexcept;
    void seed_random(std::uint32_t seed) noexcept;

    // Originate a call. On success the station is calling and a `transmit` event is queued; send
    // outgoing() and call on_transmit_complete() when it has gone out.
    [[nodiscard]] ::modem::common::Status begin_call(std::string_view destination, std::string_view orderwire = {}) noexcept;
    // Originate an AQC-ALE unit call (A.5.8) - the compact packed-address handshake.
    [[nodiscard]] ::modem::common::Status begin_aqc_call(std::string_view destination) noexcept;
    [[nodiscard]] ::modem::common::Status begin_net_call(std::string_view net_address, std::uint8_t net_size, std::uint8_t member_words = 1U) noexcept;
    [[nodiscard]] ::modem::common::Status begin_group_call(std::span<const std::string_view> destinations) noexcept;

    // Feed a block of contiguous 48 kHz float audio. Runs the receive pipeline and the
    // link FSM; any resulting events are queued for next_event().
    // THE CLOCK ADVANCES HERE, by the samples given. See mAudioSamples.
    void process_audio(std::span<const float> audio) noexcept;

    // The frame this station asked to transmit (the last `transmit` event) has finished going out.
    // AND HERE, by the samples actually played - the rendered frame plus whatever keying tone
    // the consumer put in front of it, which the consumer accounts for. With LP active,
    // this also resets receive acquisition/tracking for the next peer transmission,
    // preserving its configured key and TOD. Call only for a completed local transmission.
    void on_transmit_complete(std::size_t samples_played) noexcept;

    // Let time pass: fire link timeouts and the idle flush that completes a frame after the peer
    // has stopped. Call regularly.
    // Runs the timers against the clock as it stands. Takes no time of its own: a station that
    // is neither hearing nor sending audio is not advancing through the protocol either.
    void on_tick() noexcept;

    // Traffic the host exchanged with the linked peer outside ALE (see
    // Ale2GLinkStation::note_link_traffic). It restarts the wait-for-activity timer at the clock
    // as it stands; false when this station is not linked to `peer_address`.
    [[nodiscard]] bool note_link_traffic(std::string_view peer_address) noexcept { return mLink.note_link_traffic(peer_address, audio_ms()); }

    // Drop an established link (or abandon an exchange) and return to idle.
    void release() noexcept;

    // Pop the oldest queued event into `out`; returns false when the queue is empty.
    [[nodiscard]] bool next_event(Ale2GStationEvent& out) noexcept;

    [[nodiscard]] Ale2GLinkState state() const noexcept { return mLink.state(); }
    [[nodiscard]] bool is_linked() const noexcept { return mLink.is_linked(); }
    [[nodiscard]] std::string_view peer() const noexcept { return mLink.peer(); }
    [[nodiscard]] std::string_view own_address() const noexcept { return mLink.own_address(); }
    // The frame to transmit. When LP is active this is the LINKING-PROTECTED copy of the link's
    // outgoing frame (built at the transmit event); at AL-0 it is the link's frame verbatim.
    [[nodiscard]] const Ale2GFrame& outgoing() const noexcept { return mTxProtected ? mTxFrame : mLink.outgoing(); }
    // The most recently received AMD message text (empty until one arrives).
    [[nodiscard]] std::string_view received_message() const noexcept { return std::string_view{mMessageText.data(), mMessageLength}; }
    // The link quality of the most recently completed frame.
    [[nodiscard]] Ale2GLinkQuality link_quality() const noexcept { return mQuality; }

private:
    void on_word(const Ale2GReceivedWord& word) noexcept override; // Ale2GWordSink: the stream's word path
    void route_word(const Ale2GReceivedWord& word) noexcept;       // one plaintext word -> its assembler
    void prepare_tx() noexcept;                                    // build the (optionally LP-protected) tx frame
    // `end_of_frame_ms` is when the frame's LAST WORD arrived, which is what the link station
    // must time its slots and timeouts from - never the moment the silence after it was noticed.
    void handle_completed_frame(const Ale2GReceivedFrame& frame, std::uint32_t end_of_frame_ms) noexcept;

    // The clock, in milliseconds of audio. uint32 milliseconds wrap after about 49 days of
    // continuous audio; the protocol's own windows are seconds, and the link station already
    // takes uint32 ms, so this matches it rather than widening every interface.
    [[nodiscard]] std::uint32_t audio_ms() const noexcept { return static_cast<std::uint32_t>((mAudioSamples * 1000U) / ale_audio_sample_rate_hz.hertz()); }
    void maybe_idle_flush() noexcept;
    void translate_link_event(const Ale2GLinkEvent& event) noexcept;
    void enqueue(const Ale2GStationEvent& event) noexcept;
    void set_message(const Ale2GReceivedFrame& frame) noexcept;
    [[nodiscard]] static Ale2GCallType classify_call(const Ale2GReceivedFrame& frame) noexcept;

    Ale2GReceiveStream mStream{};
    Ale2GFrameAssembler mAssembler{};
    Ale2GAqcFrameAssembler mAqcAssembler{}; // parallel assembler for AQC-ALE words (A.5.8)
    Ale2GLinkStation mLink{};

    // Linking protection (Appendix B). At AL-0 these stay inert and outgoing()/on_word behave
    // exactly as before. When active, mTxFrame holds the protected outgoing copy and mLpRx decrypts
    // incoming words before they reach the assemblers.
    Ale2GLpConfig mLpConfig{};
    Ale2GLpSeedFields mTod{};
    Ale2GLpReceiver mLpRx{};
    Ale2GFrame mTxFrame{};
    bool mTxProtected{};

    // ONE CLOCK, IN AUDIO TIME, and the reason it is not the wall clock.
    //
    // Appendix A states every timing in word and symbol periods - Tw, Trw, Tlww, the response
    // slots - so they are all durations of AIR TIME. A wall clock measures something else: when
    // this program got round to noticing. The streaming receiver reports a word some way after
    // the audio that carried it, so a threshold of one Trw measured from the REPORT can expire
    // before a word that is already on its way, and the last word of a transmission is dropped.
    // Premature completion can truncate a multiword address and make the peer reply
    // to that truncated address instead of the full local address.
    //
    // Counting samples instead makes one Trw mean one Trw of silence ON THE AIR, which is what
    // the clause says. The residual quantisation is one audio block, not the decoder's latency,
    // and it rounds the clock FORWARD, so a threshold fires late rather than early.
    std::uint64_t mAudioSamples{};
    std::uint32_t mLastWordMs{};
    std::uint32_t mPreviousWordMs{}; // the word before it: when a gap-ended frame actually ended
    std::size_t mWordsSeen{};        // stream words emitted at the last audio pump (idle-timer edge)
    bool mFrameReady{};              // a completed frame is waiting in mAssembler.completed()

    std::uint32_t mVoteSum{}; // coarse-BER accumulation over the current frame's words
    std::uint32_t mVoteCount{};
    std::size_t mPreviousSymbol{}; // symbol index of the word before, so a lost word shows as a wider spacing
    bool mHavePreviousSymbol{};
    Ale2GLinkQuality mQuality{};

    std::array<char, ale_station_max_message_characters> mMessageText{};
    std::uint8_t mMessageLength{};

    std::array<Ale2GStationEvent, ale_station_event_capacity> mEvents{};
    std::size_t mEventHead{};
    std::size_t mEventCount{};
    std::uint32_t mEventsDropped{};

    bool mOpen{};
};

} // namespace modem::m141
