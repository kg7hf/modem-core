// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#include "modem/m141/station/ale_station.hpp"

#include "modem/common/convert.hpp"
#include "modem/m141/aqc/aqc_word.hpp"
#include "modem/m141/profiles/ale_2g_profile.hpp"

#include <tuple>

// =============================================================================
// ale_station.cpp - composition of the receive pipeline and the link FSM
// =============================================================================
// The one non-obvious mechanism here is the IDLE FLUSH. Ale2GFrameAssembler completes a
// frame when it sees the symbol-index GAP before the NEXT word - perfect for a recording,
// a deadlock on the air: the peer calls, stops, and waits, so no next word ever arrives and
// the frame never completes. Real time has to stand in for that word, so one gap's worth of
// silence (ale_frame_gap_words word times) flushes the assembler. Everything else is routing:
// words to the assembler, completed frames to the link FSM, and link events out as high-level
// station events, with the incoming-call, message and link-quality information a UI needs added
// on the way.
// =============================================================================

namespace modem::m141
{
namespace
{

// How long silence must last before an in-progress frame is declared over, when no further
// word arrives to end it (see the header note). TWO thresholds, because the two cases are
// not the same question.
//
// A CONCLUDED frame is finished: TIS or TWAS terminates a transmission (A.5.2.3.3), so once
// one has arrived there is nothing more to wait for and A.5.5.2.4 gives one Trw. Waiting
// longer delays the reply and can consume the peer's response window even though
// the received frame was complete. Use the shorter concluded-frame silence rule.
//
// An UNCONCLUDED frame is still arriving and a word may simply have been lost to a fade, so
// the long tolerance stays exactly as it was. That is what ale_frame_gap_words is for, and
// shortening it would cut one faded transmission into two.
constexpr std::uint32_t concluded_flush_ms{ale_redundant_word_ms};
constexpr std::uint32_t idle_flush_ms{ale_frame_gap_words * ale_redundant_word_ms};

// Copy an address view into an event's fixed peer field.
void set_peer(Ale2GStationEvent& event, std::string_view address) noexcept
{
    const std::size_t length = (address.size() < ale_max_address_characters) ? address.size() : ale_max_address_characters;

    for (std::size_t index = 0U; index < length; ++index)
    {
        event.peer_text[index] = address[index];
    }

    event.peer_length = length;
}

} // namespace

::modem::common::Status Ale2GStation::open(std::string_view own_address, const Ale2GLinkTiming& timing, const Ale2GReceiveOptions& options) noexcept
{
    const ::modem::common::Status configured = mLink.configure(own_address, timing);

    if (!configured.is_ok())
    {
        return configured;
    }

    const ::modem::common::Status opened = mStream.open(options, this);

    if (!opened.is_ok())
    {
        return opened;
    }

    mVoteSum = 0U;
    mVoteCount = 0U;
    mHavePreviousSymbol = false;
    mQuality = Ale2GLinkQuality{};
    mMessageLength = 0U;
    mLastWordMs = 0U;
    mPreviousWordMs = 0U;
    mWordsSeen = 0U;
    mFrameReady = false;
    mEventHead = 0U;
    mEventCount = 0U;
    mEventsDropped = 0U;
    mOpen = true;
    return ::modem::common::Status::success();
}

::modem::common::Status Ale2GStation::add_self_address(std::string_view address) noexcept
{
    return mLink.add_self_address(address);
}

::modem::common::Status Ale2GStation::add_net_membership(std::string_view net_address, std::string_view member_address, std::uint8_t slot_number, std::uint8_t net_size) noexcept
{
    return mLink.add_net_membership(net_address, member_address, slot_number, net_size);
}

void Ale2GStation::seed_random(std::uint32_t seed) noexcept
{
    mLink.seed_random(seed);
}

::modem::common::Status Ale2GStation::begin_call(std::string_view destination, std::string_view orderwire) noexcept
{
    const ::modem::common::Result<Ale2GLinkEvent> begun = mLink.begin_call(destination, audio_ms(), orderwire);

    if (!begun.has_value())
    {
        return begun.error();
    }

    translate_link_event(begun.value());
    return ::modem::common::Status::success();
}

::modem::common::Status Ale2GStation::begin_aqc_call(std::string_view destination) noexcept
{
    const ::modem::common::Result<Ale2GLinkEvent> begun = mLink.begin_aqc_call(destination, audio_ms());

    if (!begun.has_value())
    {
        return begun.error();
    }

    translate_link_event(begun.value());
    return ::modem::common::Status::success();
}

::modem::common::Status Ale2GStation::begin_net_call(std::string_view net_address, std::uint8_t net_size, std::uint8_t member_words) noexcept
{
    const ::modem::common::Result<Ale2GLinkEvent> begun = mLink.begin_net_call(net_address, net_size, audio_ms(), member_words);

    if (!begun.has_value())
    {
        return begun.error();
    }

    translate_link_event(begun.value());
    return ::modem::common::Status::success();
}

::modem::common::Status Ale2GStation::begin_group_call(std::span<const std::string_view> destinations) noexcept
{
    const ::modem::common::Result<Ale2GLinkEvent> begun = mLink.begin_group_call(destinations, audio_ms());

    if (!begun.has_value())
    {
        return begun.error();
    }

    translate_link_event(begun.value());
    return ::modem::common::Status::success();
}

void Ale2GStation::process_audio(std::span<const float> audio) noexcept
{
    // BEFORE processing, so a word reported from this block is stamped with the block's end.
    // That rounds a word's time forward by at most one block, which makes a threshold fire
    // late rather than early - the safe direction when the alternative is cutting a word.
    mAudioSamples += audio.size();
    mStream.process_audio(audio); // fires on_word() per accepted word, which may complete a frame

    // A word arriving this pump resets the quiet timer; the timer expiring flushes the frame.
    if (mStream.statistics().words_emitted != mWordsSeen)
    {
        mWordsSeen = mStream.statistics().words_emitted;
        mLastWordMs = audio_ms();
    }

    maybe_idle_flush();
}

void Ale2GStation::on_transmit_complete(std::size_t samples_played) noexcept
{
    // The transmission itself consumed time: advance the clock by what was played, so the
    // link's own timers see the air time the local turn took rather than standing still through it.
    mAudioSamples += samples_played;
    // And restart the quiet timer: the silence that matters begins when transmission stops, not at the
    // last word the receiver accepted before transmission started.
    mLastWordMs = audio_ms();
    mPreviousWordMs = mLastWordMs;
    if (mLpConfig.level != Ale2GLpApplicationLevel::al0_unprotected)
    {
        // This explicit TX-to-RX boundary starts a new peer transmission, whose word
        // numbering starts again (B.5.3.1.d). Retire only LP acquisition/tracking state;
        // reset() retains the configured key and TOD. Do not do this at message or
        // audio-block boundaries within an incoming transmission.
        mLpRx.reset();
    }
    translate_link_event(mLink.on_transmit_complete(audio_ms()));
}

void Ale2GStation::on_tick() noexcept
{
    maybe_idle_flush();
    translate_link_event(mLink.on_tick(audio_ms()));
}

void Ale2GStation::release() noexcept
{
    mLink.release();
}

void Ale2GStation::configure_lp(const Ale2GLpConfig& config) noexcept
{
    mLpConfig = config;
    mTxProtected = false;

    if (config.level != Ale2GLpApplicationLevel::al0_unprotected)
    {
        mLpRx.configure(config.key, ale_lp_pi_seconds(config.level), config.accept_coarse_time);
        mLpRx.set_tod(mTod);
    }
}

void Ale2GStation::set_tod(const Ale2GLpSeedFields& tod) noexcept
{
    mTod = tod;
    mLpRx.set_tod(mTod);
}

void Ale2GStation::on_word(const Ale2GReceivedWord& word) noexcept
{
    // Coarse-BER accumulation (A.5.4.1.1): the vote count is per word, so a frame's quality is
    // the average over its words, summed here and sampled when the frame completes.
    // Coarse-BER accumulation is FEC-layer and cipher-independent, so it stays on the RECEIVED word
    // (A.5.4.1.1) before any linking-protection decrypt.
    mVoteSum += word.vote_disagreements;
    ++mVoteCount;

    // A word the receiver could not decode leaves a spacing of more than one word period inside its
    // transmission, and A.5.4.1.1 adds 48 to the total for each such word. Counting only the words
    // that decoded made every faded frame read better than it was.
    if (mHavePreviousSymbol)
    {
        const std::size_t missed = ale_missing_words_between(mPreviousSymbol, word.symbol_index);
        mVoteSum += ale_uncorrectable_word_votes * ::modem::common::narrow<std::uint32_t>(missed);
        mVoteCount += ::modem::common::narrow<std::uint32_t>(missed);
    }

    mPreviousSymbol = word.symbol_index;
    mHavePreviousSymbol = true;
    // Kept because a word arriving after a gap ENDS the previous frame, and that frame ended at
    // the word before this one. Overwriting mLastWordMs first would stamp it with this word's
    // time, which is the gap later again.
    mPreviousWordMs = mLastWordMs;
    mLastWordMs = audio_ms();

    if (mLpConfig.level == Ale2GLpApplicationLevel::al0_unprotected)
    {
        route_word(word); // no LP: straight to the assemblers, exactly as before
        return;
    }

    // LP active (Appendix B): decrypt the ciphertext word through the seed-search receiver, then
    // route each recovered plaintext word (0, 1, or 2 - two when a buffered acquisition pair
    // confirms). A word that never decrypts plausibly is dropped, which the assembler tolerates as a
    // fade.
    std::array<Ale2GReceivedWord, 2U> plaintext{};
    const std::size_t count = mLpRx.on_cipher_word(word, plaintext);

    for (std::size_t index = 0U; index < count; ++index)
    {
        route_word(plaintext[index]);
    }
}

void Ale2GStation::route_word(const Ale2GReceivedWord& word) noexcept
{
    // Route each word to the assembler for its variant: an AQC-ALE word (A.5.8) to the AQC
    // assembler, a baseline word to the baseline one. The address-differentiation flag makes the
    // two word sets disjoint (A.5.8.1.1.2), so a word belongs to exactly one path.
    if (aqc_is_address_word(word.word))
    {
        if (mAqcAssembler.add(word))
        {
            handle_completed_frame(mAqcAssembler.completed(), mPreviousWordMs);
        }
    }
    else
    {
        // Before the assembler: a word of a reply this station is waiting for keeps that wait open
        // (Ale2GLinkStation::note_reply_word), and the frame the word may complete is judged by a
        // station that is still waiting. The link station counts only what leads or continues a
        // reply to it, so every baseline word is offered.
        std::ignore = mLink.note_reply_word(word.word, mLastWordMs);

        if (mAssembler.add(word))
        {
            handle_completed_frame(mAssembler.completed(), mPreviousWordMs);
        }
    }
}

void Ale2GStation::prepare_tx() noexcept
{
    if (mLpConfig.level == Ale2GLpApplicationLevel::al0_unprotected)
    {
        mTxProtected = false;
        return;
    }

    // Protect a station-owned copy of the link's outgoing frame, so outgoing() exposes the protected
    // words while the link keeps its plaintext frame. tsc_words comes from the link's current leg
    // (a call has a scanning call; a response/ack does not), per B.5.3.1.
    mTxFrame = mLink.outgoing();
    ale_lp_protect_frame(mTxFrame, mLpConfig.key, mTod, ale_lp_pi_seconds(mLpConfig.level), mLink.outgoing_scanning_words());
    mTxProtected = true;
}

void Ale2GStation::maybe_idle_flush() noexcept
{
    // A concluded frame needs only one Trw; an unconcluded one keeps the long fade tolerance.
    // Either assembler may hold the stranded frame, so the SHORTER threshold applies as soon as
    // whichever one holds a frame says it is concluded.
    const bool concluded = mAssembler.current().concluded || mAqcAssembler.current().concluded;
    const std::uint32_t threshold = concluded ? concluded_flush_ms : idle_flush_ms;

    if ((audio_ms() - mLastWordMs) <= threshold)
    {
        return;
    }

    // The frame ended when its LAST WORD arrived, not now: the just-observed silence is not
    // part of it. The link station times its response slot and its timeouts from this stamp, so
    // handing it the flush time instead told it every frame ended a gap's worth of silence later
    // than it did - the second half of the same defect, and the half that survives even a
    // correct threshold.
    const std::uint32_t end_of_frame_ms = mLastWordMs;
    mLastWordMs = audio_ms(); // do not re-fire every tick while idle

    // Flush BOTH assemblers: a transmission is entirely one variant, so one flush is a no-op, but
    // whichever assembler holds the stranded frame must be given the chance to complete it (the
    // same "a peer that calls and waits produces no gap" case the baseline path documents).
    if (mAssembler.flush())
    {
        handle_completed_frame(mAssembler.completed(), end_of_frame_ms);
    }

    if (mAqcAssembler.flush())
    {
        handle_completed_frame(mAqcAssembler.completed(), end_of_frame_ms);
    }
}

void Ale2GStation::handle_completed_frame(const Ale2GReceivedFrame& frame, std::uint32_t end_of_frame_ms) noexcept
{
    // Sample and reset the coarse-BER accumulator for this frame's link quality.
    if (mVoteCount > 0U)
    {
        mQuality.vote_disagreements = ::modem::common::narrow<std::uint8_t>(mVoteSum / mVoteCount); // a mean of uint8 votes
        mQuality.valid = true;
    }
    else
    {
        mQuality = Ale2GLinkQuality{};
    }

    mVoteSum = 0U;
    mVoteCount = 0U;

    const Ale2GLinkState previous_state = mLink.state();
    // end_of_frame_ms, not audio_ms(): see maybe_idle_flush. Every slot and timeout the link derives
    // from this frame is measured from when the transmission actually ended.
    const Ale2GLinkEvent link_event = mLink.on_frame(frame, end_of_frame_ms);

    // Incoming call: this station was idle and this frame put this station into an exchange (a response, a slot, a
    // link) or asked this station to stop and listen for an AllCall. Emitted before the resulting action so
    // a UI sees "call from X" ahead of "responding".
    const bool acted = (mLink.state() != Ale2GLinkState::idle) || (link_event.action == Ale2GLinkAction::stop_and_listen);

    if ((previous_state == Ale2GLinkState::idle) && acted)
    {
        Ale2GStationEvent call{};
        call.type = Ale2GStationEventType::incoming_call;
        call.call_type = classify_call(frame);
        call.quality = mQuality;
        set_peer(call, mLink.peer());
        enqueue(call);
    }

    // A received AMD/orderwire message - the link layer otherwise never delivers it.
    if (frame.has_message)
    {
        set_message(frame);
        Ale2GStationEvent message{};
        message.type = Ale2GStationEventType::message;
        message.quality = mQuality;
        set_peer(message, mLink.peer());

        for (std::uint8_t index = 0U; index < mMessageLength; ++index)
        {
            message.message_text[index] = mMessageText[index];
        }

        message.message_length = mMessageLength;
        enqueue(message);
    }

    translate_link_event(link_event);
}

void Ale2GStation::translate_link_event(const Ale2GLinkEvent& event) noexcept
{
    Ale2GStationEvent out{};

    switch (event.action)
    {
    case Ale2GLinkAction::none:
        return;

    case Ale2GLinkAction::transmit:
        prepare_tx(); // build the (optionally LP-protected) outgoing frame for this leg
        out.type = Ale2GStationEventType::transmit;
        break;

    case Ale2GLinkAction::linked:
        out.type = Ale2GStationEventType::linked;
        out.quality = mQuality;
        set_peer(out, mLink.peer());
        break;

    case Ale2GLinkAction::aborted:
        out.type = Ale2GStationEventType::link_failed;
        out.abort_reason = event.abort_reason;
        set_peer(out, mLink.peer()); // peer is cleared by abort(); usually empty here
        break;

    case Ale2GLinkAction::stop_and_listen:
        out.type = Ale2GStationEventType::stop_and_listen;
        out.abort_reason = event.abort_reason; // unusable_address: the broadcaster could not be recorded
        set_peer(out, mLink.peer());
        break;

    case Ale2GLinkAction::message_sent:
        // The facade exposes no linked-message submission yet, so its own link
        // station can never report one; when it does, the completion becomes a
        // station event of its own rather than being folded into another type.
        return;

    case Ale2GLinkAction::link_ended:
        out.type = Ale2GStationEventType::link_ended; // idle again; the peer was cleared with the link
        break;
    }

    enqueue(out);
}

void Ale2GStation::set_message(const Ale2GReceivedFrame& frame) noexcept
{
    mMessageLength = 0U;

    for (const Ale2GFrameElement& element : frame.view())
    {
        if ((element.type != Ale2GWordType::cmd) || !element.complete())
        {
            continue;
        }

        const std::string_view text = element.view();

        for (const char character : text)
        {
            if (mMessageLength >= ale_station_max_message_characters)
            {
                return;
            }

            mMessageText[mMessageLength] = character;
            ++mMessageLength;
        }
    }
}

Ale2GCallType Ale2GStation::classify_call(const Ale2GReceivedFrame& frame) noexcept
{
    if (frame.group_call)
    {
        return Ale2GCallType::group;
    }

    const Ale2GFrameElement* destination = frame.destination();

    if (destination == nullptr)
    {
        return Ale2GCallType::unknown;
    }

    switch (ale_classify_address(destination->view()))
    {
    case Ale2GAddressKind::individual:
        return Ale2GCallType::individual; // a net call is individual-shaped and reads as this

    case Ale2GAddressKind::wildcard:
        return Ale2GCallType::wildcard;

    case Ale2GAddressKind::global_allcall:
    case Ale2GAddressKind::selective_allcall:
        return Ale2GCallType::allcall;

    case Ale2GAddressKind::global_anycall:
    case Ale2GAddressKind::selective_anycall:
    case Ale2GAddressKind::double_selective_anycall:
        return Ale2GCallType::anycall;

    case Ale2GAddressKind::inlink:
    case Ale2GAddressKind::null:
    case Ale2GAddressKind::invalid:
        return Ale2GCallType::unknown;
    }

    return Ale2GCallType::unknown;
}

void Ale2GStation::enqueue(const Ale2GStationEvent& event) noexcept
{
    if (mEventCount >= ale_station_event_capacity)
    {
        ++mEventsDropped; // oldest-preserving: a full queue drops new events, counted not written
        return;
    }

    const std::size_t tail = (mEventHead + mEventCount) % ale_station_event_capacity;
    mEvents[tail] = event;
    ++mEventCount;
}

bool Ale2GStation::next_event(Ale2GStationEvent& out) noexcept
{
    if (mEventCount == 0U)
    {
        return false;
    }

    out = mEvents[mEventHead];
    mEventHead = (mEventHead + 1U) % ale_station_event_capacity;
    --mEventCount;
    return true;
}

} // namespace modem::m141
