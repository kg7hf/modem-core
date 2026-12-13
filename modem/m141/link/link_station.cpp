// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#include "modem/m141/link/link_station.hpp"

#include "modem/m141/aqc/aqc_frame.hpp"
#include "modem/m141/orderwire/ale_orderwire.hpp"
#include "modem/m141/words/ale_word.hpp"

#include <algorithm>
#include <span>

// =============================================================================
// link_station.cpp
// =============================================================================
// Every transition is driven by one of four inputs - a call request, a heard frame, a
// finished transmission, or the clock - and the whole protocol is small enough to read
// in one screen. What deserves comment is not the shape of the machine but the two
// places where the obvious implementation is wrong: the conclusion test that keeps this
// station off the air when it hears a sounding, and the wrap-safe clock comparison.
// =============================================================================

namespace modem::m141
{
namespace
{

// An address is usable as an identity only if its chain reassembled without a hole.
[[nodiscard]] bool usable(const Ale2GFrameElement* element) noexcept
{
    return (element != nullptr) && element->complete();
}

// A scanning call repeats a lead word MANY times to catch a receiver still stepping channels
// (A.5.2.5). Its presence tells a re-call (the caller repeating the whole call because it did
// not hear this station) apart from an acknowledgment. The threshold is > 2, not > 1: a reply now carries
// the standard leading redundant word (Tlrw = the first word sent as 2 copies, `ale_build_reply`),
// which is NOT a scanning call. A real scanning call repeats far more - >= 4 lead words even for a
// one-channel scan (`ale_scanning_call_words_for_channels`) - so 2 copies is unambiguously the
// leading redundant word. Counting 2 as a scanning call made the responder read the Tlrw ack as a
// re-call and re-send its response forever instead of linking.
[[nodiscard]] bool has_scanning_call(const Ale2GReceivedFrame& frame) noexcept
{
    for (const Ale2GFrameElement& element : frame.view())
    {
        if (element.repeats > 2U)
        {
            return true;
        }
    }

    return false;
}

} // namespace

::modem::common::Status Ale2GLinkStation::configure(std::string_view own_address, const Ale2GLinkTiming& timing) noexcept
{
    if (own_address.empty() || (own_address.size() > ale_max_address_characters))
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "Ale2GLinkStation: own address must be 1..15 characters"};
    }

    if ((timing.scanning_words == 0U) || (timing.response_window_ms == 0U) || (timing.acknowledgment_window_ms == 0U) || (timing.reply_word_wait_ms == 0U))
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "Ale2GLinkStation: timing values must be non-zero"};
    }

    mOwnLength = own_address.size();

    for (std::size_t index = 0U; index < own_address.size(); ++index)
    {
        mOwn[index] = own_address[index];
    }

    mExtraSelfCount = 0U; // a (re)configure resets identity to the primary address alone
    mNetCount = 0U;
    mTiming = timing;
    mConfigured = true;
    release();
    return ::modem::common::Status::success();
}

::modem::common::Status Ale2GLinkStation::add_self_address(std::string_view address) noexcept
{
    if (!mConfigured)
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "Ale2GLinkStation: configure() first"};
    }

    if (address.empty() || (address.size() > ale_max_address_characters))
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "Ale2GLinkStation: self address must be 1..15 characters"};
    }

    if (mExtraSelfCount >= ale_max_self_addresses)
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "Ale2GLinkStation: too many self addresses"};
    }

    SelfAddress& slot = mExtraSelf[mExtraSelfCount];
    slot.length = address.size();

    for (std::size_t index = 0U; index < address.size(); ++index)
    {
        slot.text[index] = address[index];
    }

    ++mExtraSelfCount;
    return ::modem::common::Status::success();
}

::modem::common::Status Ale2GLinkStation::add_net_membership(std::string_view net_address, std::string_view member_address, std::uint8_t slot_number, std::uint8_t net_size) noexcept
{
    if (!mConfigured)
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "Ale2GLinkStation: configure() first"};
    }

    if (net_address.empty() || (net_address.size() > ale_max_address_characters) || member_address.empty() || (member_address.size() > ale_max_address_characters))
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "Ale2GLinkStation: net and member addresses are 1..15 characters"};
    }

    if ((slot_number == 0U) || (net_size == 0U) || (slot_number > net_size))
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "Ale2GLinkStation: slot must be 1..net_size"};
    }

    if (mNetCount >= ale_max_net_memberships)
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "Ale2GLinkStation: too many net memberships"};
    }

    NetMembership& net = mNets[mNetCount];
    net.net_length = net_address.size();
    net.member_length = member_address.size();
    net.slot = slot_number;
    net.net_size = net_size;

    for (std::size_t index = 0U; index < net_address.size(); ++index)
    {
        net.net_address[index] = net_address[index];
    }

    for (std::size_t index = 0U; index < member_address.size(); ++index)
    {
        net.member_address[index] = member_address[index];
    }

    ++mNetCount;
    return ::modem::common::Status::success();
}

void Ale2GLinkStation::set_lqa_report(const Ale2GLqaReport& report) noexcept
{
    mLqaReport = report;
}

// Does this frame's message section ask for an LQA report? A.5.4.2: a CMD LQA word with
// KA1 set means "the receiving station shall respond with an LQA report in the
// handshake". The element's CHARACTERS cannot answer this - KA1 is one bit inside the
// second character - so it is read from the lead word the assembler kept.
[[nodiscard]] bool lqa_report_requested(const Ale2GReceivedFrame& frame) noexcept
{
    for (const Ale2GFrameElement& element : frame.view())
    {
        if ((element.type == Ale2GWordType::cmd) && ale_is_lqa_word(element.lead_word) && ale_lqa_word_report(element.lead_word).report_requested)
        {
            return true;
        }
    }

    return false;
}

// The LQA report a frame's message section carries, if any. lqa_report_requested above reads
// only the KA1 REQUEST bit out of the same word; this hands back the MEASUREMENT beside it -
// the peer's BER, SINAD and multipath, which is their view of how they hear this station. Read from the
// lead word for the same reason: the fields straddle the 7-bit character boundaries `text` is
// built on, so KA1 and BE5-BE1 are not reachable through the element's characters.
[[nodiscard]] bool find_lqa_report(const Ale2GReceivedFrame& frame, Ale2GLqaReport& out) noexcept
{
    for (const Ale2GFrameElement& element : frame.view())
    {
        if ((element.type == Ale2GWordType::cmd) && ale_is_lqa_word(element.lead_word))
        {
            out = ale_lqa_word_report(element.lead_word);
            return true;
        }
    }

    return false;
}

namespace
{

// Does this frame's message section carry a version request (CMD 'v' 's')? Hands back the formats it
// accepts for the answer (table A-XXVI).
[[nodiscard]] bool find_version_query(const Ale2GReceivedFrame& frame, std::uint32_t& formats) noexcept
{
    for (const Ale2GFrameElement& element : frame.view())
    {
        if ((element.type == Ale2GWordType::cmd) && ale_is_version_query_word(element.lead_word))
        {
            formats = ale_version_query_of_word(element.lead_word).formats;
            return true;
        }
    }

    return false;
}

// Does this frame's message section carry a capabilities query (CMD 'v' 'c' 'q')?
[[nodiscard]] bool has_capabilities_query(const Ale2GReceivedFrame& frame) noexcept
{
    for (const Ale2GFrameElement& element : frame.view())
    {
        if ((element.type == Ale2GWordType::cmd) && ale_is_capabilities_query_word(element.lead_word))
        {
            return true;
        }
    }

    return false;
}

// The capabilities report a frame carries, if it carries a whole one. The report is a CMD word and five
// DATA words; the assembler folds the continuations into the CMD element, so the 21-bit fields are read
// back out of the characters (three of seven bits per word). A report with a lost or truncated word is
// not decoded: a field read from a damaged chain would state a capability the peer never reported.
[[nodiscard]] bool find_peer_capabilities(const Ale2GReceivedFrame& frame, Ale2GCapabilities& out) noexcept
{
    for (const Ale2GFrameElement& element : frame.view())
    {
        if ((element.type != Ale2GWordType::cmd) || !ale_is_capabilities_report_word(element.lead_word))
        {
            continue;
        }

        constexpr std::size_t characters = ale_capabilities_report_words * ale_characters_per_word;

        if (element.chain_broken || element.truncated || (element.word_count != ale_capabilities_report_words) || (element.length != characters))
        {
            return false;
        }

        std::array<std::uint32_t, ale_capabilities_report_data_words> fields{};

        for (std::size_t index = 0U; index < ale_capabilities_report_data_words; ++index)
        {
            const std::size_t first = (index + 1U) * ale_characters_per_word;
            fields[index] = (ascii_code(element.text[first]) << 14U) | (ascii_code(element.text[first + 1U]) << 7U) | ascii_code(element.text[first + 2U]);
        }

        out = ale_decode_capabilities_fields(fields);
        return true;
    }

    return false;
}

} // namespace

void Ale2GLinkStation::set_capabilities(const Ale2GCapabilities& capabilities) noexcept
{
    mCapabilities = capabilities;
    mHaveCapabilities = true;
}

::modem::common::Status Ale2GLinkStation::set_version_text(std::string_view text) noexcept
{
    if (text.empty() || !ale_amd_text_valid(text))
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "Ale2GLinkStation: the version text must be 1..90 AMD characters"};
    }

    std::ranges::copy(text, mVersionText.begin());
    mVersionTextLength = text.size();
    return ::modem::common::Status::success();
}

// What this station can state about itself when the application set nothing: it accepts AMD, answers an
// LQA request, and holds the activity timeout it was configured with.
Ale2GCapabilities Ale2GLinkStation::capabilities_for_report() const noexcept
{
    if (mHaveCapabilities)
    {
        return mCapabilities;
    }

    Ale2GCapabilities derived{};
    derived.protocols = ale_vap_accepting_amd;
    derived.polling = ale_pp_lqa_report;
    derived.activity_timeout = ale_capabilities_twa_code(mTiming.wait_for_activity_ms / 1000U);
    return derived;
}

// Set the debts a frame's message section creates. The caller has decided the frame is for this station.
void Ale2GLinkStation::read_owed(const Ale2GReceivedFrame& frame) noexcept
{
    mLqaOwed = lqa_report_requested(frame);
    mCapabilitiesOwed = has_capabilities_query(frame);
    mVersionFormats = 0U;
    mVersionOwed = find_version_query(frame, mVersionFormats);
}

std::size_t Ale2GLinkStation::compose_owed_message(std::span<std::uint32_t, owed_message_capacity> out) noexcept
{
    std::size_t count = 0U;

    // An AQC reply is the conclusion section only (A.5.8.2.2): it has nowhere to put a message section,
    // so what was asked is dropped and the debts cleared, never carried into a later exchange.
    if (!mAqcExchange)
    {
        if (mLqaOwed)
        {
            out[count] = ale_build_lqa_word(mLqaReport);
            ++count;
        }

        if (mCapabilitiesOwed)
        {
            for (const std::uint32_t word : ale_encode_capabilities_report(capabilities_for_report()))
            {
                out[count] = word;
                ++count;
            }
        }

        // A request that accepts no AMD (only DTM or DBM) is not answered; one that names no format is.
        if (mVersionOwed && ((mVersionFormats == 0U) || ((mVersionFormats & ale_version_format_amd) != 0U)))
        {
            static constexpr std::string_view default_version = "MODEM-CORE ALE 2G";
            const std::string_view text = (mVersionTextLength != 0U) ? std::string_view{mVersionText.data(), mVersionTextLength} : default_version;
            const ::modem::common::Result<std::size_t> words = ale_encode_amd(text, std::span<std::uint32_t>{out}.subspan(count));

            if (words.has_value())
            {
                count += words.value();
            }
        }
    }

    mLqaOwed = false;
    mCapabilitiesOwed = false;
    mVersionOwed = false;
    return count;
}

void Ale2GLinkStation::seed_random(std::uint32_t seed) noexcept
{
    mRngState = (seed == 0U) ? ale_default_random_seed : seed;
}

std::uint32_t Ale2GLinkStation::next_random() noexcept
{
    // xorshift32 - a tiny, allocation-free, deterministic PRNG. Adequate for spreading slot
    // choices across responders; it is not a cryptographic generator.
    std::uint32_t value = mRngState;
    value ^= value << 13U;
    value ^= value >> 17U;
    value ^= value << 5U;
    mRngState = value;
    return value;
}

::modem::common::Status Ale2GLinkStation::set_peer(std::string_view address) noexcept
{
    // A received address element can reassemble to far more than the 15 characters an address
    // may hold (A.5.2.3.2). Such an address is rejected, and the peer is CLEARED: left alone it
    // would still name whoever the station last heard from.
    if (address.empty() || (address.size() > mPeer.size()))
    {
        mPeerLength = 0U;
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "Ale2GLinkStation: a peer address must be 1..15 characters"};
    }

    mPeerLength = address.size();

    std::copy_n(address.begin(), address.size(), mPeer.begin());

    return ::modem::common::Status::success();
}

void Ale2GLinkStation::note_responder(std::string_view address) noexcept
{
    if (address.empty() || (address.size() > ale_max_address_characters))
    {
        return;
    }

    // De-duplicate: a responder heard in more than one word, or re-heard, is one responder.
    for (std::uint8_t index = 0U; index < mResponderCount; ++index)
    {
        if (std::string_view{mResponders[index].text.data(), mResponders[index].length} == address)
        {
            return;
        }
    }

    // Hold at most a group-address-worth of distinct responders. Beyond that this station acknowledges the
    // subset already collected, which A.5.5.4.5 expressly permits ("any subset").
    if (mResponderCount >= ale_max_group_first_words)
    {
        return;
    }

    // Keep the running address-word total within the group acknowledgment's budget so the frame
    // built at Twrn cannot overflow it; a responder that would not fit is simply left out of the
    // acknowledged subset rather than aborting the whole exchange.
    const std::size_t words_needed = ale_address_words(address.size());
    std::size_t total_words = 0U;

    for (std::uint8_t index = 0U; index < mResponderCount; ++index)
    {
        total_words += ale_address_words(mResponders[index].length);
    }

    if ((total_words + words_needed) > ale_max_group_address_words)
    {
        return;
    }

    Responder& slot = mResponders[mResponderCount];
    slot.length = address.size();

    for (std::size_t index = 0U; index < address.size(); ++index)
    {
        slot.text[index] = address[index];
    }

    ++mResponderCount;
}

bool Ale2GLinkStation::addressed_to_us(const Ale2GReceivedFrame& frame) const noexcept
{
    // A group call (A.5.5.4.3) names several members, and frame.destination() surfaces only the
    // longest-complete one, so a station listed as any OTHER member would look unaddressed. Group
    // membership - one of the station's addresses anywhere in the leading call, in either pass or in
    // whatever part of it a late arrival caught - is what the test below reads.
    if (frame.group_call)
    {
        std::array<const Ale2GFrameElement*, ale_max_frame_elements> members{};
        const std::size_t member_count = frame.group_addresses(std::span<const Ale2GFrameElement*>{members});

        for (std::size_t index = 0U; index < member_count; ++index)
        {
            if (usable(members[index]) && !individual_self_match(members[index]->view()).empty())
            {
                return true;
            }
        }
    }

    const Ale2GFrameElement* destination = frame.destination();

    if (!usable(destination))
    {
        return false;
    }

    const std::string_view called = destination->view();
    const bool linked = (mState == Ale2GLinkState::linked);

    // The primary address also resolves the self-independent kinds: a global All/AnyCall
    // pertains to every station, a null to none, the in-link address only while linked
    // (ale_address_pertains, A.5.2.4 / Table A-XI). The loop then adds the individual,
    // wildcard and selective matches against the local additional own addresses.
    if (ale_address_pertains(called, own_address(), linked))
    {
        return true;
    }

    for (std::uint8_t index = 0U; index < mExtraSelfCount; ++index)
    {
        if (ale_address_pertains(called, extra_self_view(index), linked))
        {
            return true;
        }
    }

    // A call to a net address this station belongs to (the net call) or to the local member address (the ack, or a
    // direct individual call) is also for this station.
    for (std::uint8_t index = 0U; index < mNetCount; ++index)
    {
        const NetMembership& net = mNets[index];
        const std::string_view net_addr{net.net_address.data(), net.net_length};
        const std::string_view member_addr{net.member_address.data(), net.member_length};

        if (ale_address_pertains(called, net_addr, linked) || ale_address_pertains(called, member_addr, linked))
        {
            return true;
        }
    }

    return false;
}

std::string_view Ale2GLinkStation::individual_self_match(std::string_view called) const noexcept
{
    // Only a plain individual address names a single station to answer immediately; a
    // wildcard/selective/global/null/in-link pattern is never an individual match.
    if (ale_classify_address(called) != Ale2GAddressKind::individual)
    {
        return {};
    }

    const std::string_view significant = ale_address_significant(called);

    if (significant == own_address())
    {
        return own_address();
    }

    for (std::uint8_t index = 0U; index < mExtraSelfCount; ++index)
    {
        const std::string_view self = extra_self_view(index);

        if (significant == self)
        {
            return self;
        }
    }

    // A DIRECT individual call to a net member address is answered immediately (it names one
    // station); only a call to the shared NET address is slotted (net_for, below).
    for (std::uint8_t index = 0U; index < mNetCount; ++index)
    {
        const std::string_view member{mNets[index].member_address.data(), mNets[index].member_length};

        if (significant == member)
        {
            return member;
        }
    }

    return {};
}

const Ale2GLinkStation::NetMembership* Ale2GLinkStation::net_for(std::string_view called) const noexcept
{
    if (ale_classify_address(called) != Ale2GAddressKind::individual)
    {
        return nullptr;
    }

    const std::string_view significant = ale_address_significant(called);

    for (std::uint8_t index = 0U; index < mNetCount; ++index)
    {
        if (significant == std::string_view{mNets[index].net_address.data(), mNets[index].net_length})
        {
            return &mNets[index];
        }
    }

    return nullptr;
}

Ale2GLinkEvent Ale2GLinkStation::begin_slotted_response(const NetMembership& net, std::string_view caller, std::uint32_t now_ms) noexcept
{
    mAqcExchange = false; // a baseline slotted response establishes its own (non-AQC) exchange

    if (!set_peer(caller).is_ok())
    {
        return Ale2GLinkEvent{Ale2GLinkAction::aborted, Ale2GLinkAbort::unusable_address};
    }

    // Respond as the local net-member address, in the local assigned slot. Timing is A.5.5.4.1: the wait
    // before this station transmits is Tswt(slot); after it does, it waits Twan for the acknowledgment. Both
    // count the caller's address length (from the call) and, for a uniform net, the local member
    // address length; there is no response message section here, so Tmsg = 0.
    const std::size_t caller_words = ale_address_words(caller.size());
    const std::size_t member_words = ale_address_words(net.member_length);
    const std::size_t slot_wait_tw = ale_slot_wait_tw_uniform(net.slot, caller_words, 0U, member_words);
    const std::size_t ack_wait_tw = ale_wait_for_ack_tw_uniform(net.net_size, caller_words, 0U, member_words);

    mRespondAsLength = net.member_length;
    mRespondAs = net.member_address;
    mSlotted = true;
    mSlottedAckWindowMs = ale_tw_to_ms(ack_wait_tw);
    mDeadlineMs = now_ms + ale_tw_to_ms(slot_wait_tw);
    mDeadlineArmed = true;
    mState = Ale2GLinkState::awaiting_slot;
    return Ale2GLinkEvent{}; // nothing on the air yet; the slot timer fires it in on_tick
}

Ale2GLinkEvent Ale2GLinkStation::begin_anycall_response(std::string_view caller, std::uint32_t now_ms, bool aqc) noexcept
{
    mAqcExchange = aqc; // an AQC AnyCall is answered with the AQC reply builder (A.5.8.2.5)

    const std::size_t caller_words = ale_address_words(caller.size());
    const std::size_t own_words = ale_address_words(mOwnLength);

    // A.5.5.4.5: a responder's self address must be no longer than five words minus twice the
    // caller's. If ours will not fit the response envelope, stay silent rather than overrun it.
    if ((own_words == 0U) || ((own_words + (2U * caller_words)) > ale_max_address_words))
    {
        return Ale2GLinkEvent{};
    }

    if (!set_peer(caller).is_ok())
    {
        return Ale2GLinkEvent{Ale2GLinkAction::aborted, Ale2GLinkAbort::unusable_address};
    }

    // A random slot 1..16 with the fixed AnyCall slot width (no LQA message here, so 20 Tw).
    const std::size_t slot = 1U + (next_random() % ale_anycall_slots);
    const std::size_t width = ale_anycall_slot_width_tw;

    mRespondAsLength = mOwnLength;
    mRespondAs = mOwn;
    mSlotted = true;
    mSlottedAckWindowMs = ale_tw_to_ms(ale_anycall_wait_for_ack_tw(width));
    mDeadlineMs = now_ms + ale_tw_to_ms(ale_anycall_slot_wait_tw(slot, width));
    mDeadlineArmed = true;
    mState = Ale2GLinkState::awaiting_slot;
    return Ale2GLinkEvent{}; // the slot timer fires the response in on_tick
}

Ale2GLinkEvent Ale2GLinkStation::begin_group_response(const Ale2GReceivedFrame& frame, std::string_view caller, std::uint32_t now_ms) noexcept
{
    mAqcExchange = false; // a baseline group response establishes its own (non-AQC) exchange

    // The leading call as heard: every address in order, both passes, or the part a late arrival
    // caught.
    std::array<const Ale2GFrameElement*, ale_max_frame_elements> heard{};
    const std::size_t heard_count = frame.group_addresses(std::span<const Ale2GFrameElement*>{heard});

    // A.5.5.4.3.4b: "a slot counter shall be set to 1 and incremented for each address that
    // follows" the station's own address, and set back to 1 if the address comes round again. So
    // the slot is 1 plus the number of addresses AFTER the station's own in the call, and the LAST
    // address answers first (figure A-35: SAMUEL, listed last, is slot 1). The words of those
    // addresses are the ones ahead of this station in the slot order, and each widens the wait
    // (A.5.5.4.1.2). An address that cannot be read still holds its place and counts as the minimum
    // one word.
    std::string_view respond{};
    std::size_t own_index = heard_count;

    for (std::size_t index = 0U; index < heard_count; ++index)
    {
        const Ale2GFrameElement* member = heard[index];
        const std::string_view self = usable(member) ? individual_self_match(member->view()) : std::string_view{};

        if (!self.empty())
        {
            respond = self;
            own_index = index; // the later occurrence replaces an earlier one
        }
    }

    if (respond.empty())
    {
        return Ale2GLinkEvent{}; // not a member of this group call - recognised, but silent
    }

    if (!set_peer(caller).is_ok())
    {
        return Ale2GLinkEvent{Ale2GLinkAction::aborted, Ale2GLinkAbort::unusable_address};
    }

    // Slot order is the calling order reversed: the entry after ours in the call is two slots
    // ahead of the last one, and so on back to the address that follows ours directly.
    std::array<std::size_t, ale_max_frame_elements> preceding_words{};
    std::size_t preceding_count = 0U;

    for (std::size_t index = heard_count; index > (own_index + 1U); --index)
    {
        const Ale2GFrameElement* member = heard[index - 1U];
        preceding_words[preceding_count] = usable(member) ? member->word_count : 1U;
        ++preceding_count;
    }

    const std::size_t slot = preceding_count + 1U;

    // Timing (A.5.5.4.1.3): Tswt(slot) counts the caller's address (from the call), no response
    // message section, and each preceding responder's address length. The wait-for-ack Twan spans
    // every slot - the caller waits Twrn = Tswt(NS + 1), NS = the number of members, before its
    // acknowledgment - so the responder holds Twan = Twrn + Tdrw. This matches the star-group worked
    // example (A.5.5.4.3.7), which slot_timing_tests.cpp checks. A station that tuned in after the
    // scanning call never saw the whole list, so NS is not available to it; it holds the default
    // Twan, "equal to the longest possible group call of twelve one-word addresses" (A.5.5.4.3.4).
    const std::size_t caller_words = ale_address_words(caller.size());
    const std::size_t slot_wait_tw = ale_slot_wait_tw(slot, caller_words, 0U, std::span<const std::size_t>{preceding_words.data(), preceding_count});
    std::size_t ack_wait_tw = 0U;

    if (frame.group_scanned)
    {
        std::array<const Ale2GFrameElement*, ale_max_frame_elements> members{};
        const std::size_t member_count = frame.group_members(std::span<const Ale2GFrameElement*>{members});
        std::array<std::size_t, ale_max_frame_elements> all_words{};

        for (std::size_t index = 0U; index < member_count; ++index)
        {
            all_words[index] = usable(members[index]) ? members[index]->word_count : 1U;
        }

        ack_wait_tw = ale_slot_wait_tw(member_count + 1U, caller_words, 0U, std::span<const std::size_t>{all_words.data(), member_count}) + ale_tdrw_tw;
    }
    else
    {
        const std::array<std::size_t, ale_max_group_address_words> longest_group{1U, 1U, 1U, 1U, 1U, 1U, 1U, 1U, 1U, 1U, 1U, 1U};
        ack_wait_tw = ale_slot_wait_tw(ale_max_group_address_words + 1U, caller_words, 0U, std::span<const std::size_t>{longest_group}) + ale_tdrw_tw;
    }

    if (respond.size() > mRespondAs.size())
    {
        return abort(Ale2GLinkAbort::unusable_address);
    }

    mRespondAsLength = respond.size();

    for (std::size_t index = 0U; (index < respond.size()) && (index < mRespondAs.size()); ++index)
    {
        mRespondAs[index] = respond[index];
    }

    mSlotted = true;
    mSlottedAckWindowMs = ale_tw_to_ms(ack_wait_tw);
    mDeadlineMs = now_ms + ale_tw_to_ms(slot_wait_tw);
    mDeadlineArmed = true;
    mState = Ale2GLinkState::awaiting_slot;
    return Ale2GLinkEvent{}; // the slot timer fires the response in on_tick
}

namespace
{

// A LOST LAST ADDRESS WORD LEAVES NO TRACE. A.5.2.3 carries a 4-6 character address as a lead
// word plus a DATA continuation, so KG7HF goes out as TO[KG7] DATA[HF@]. Lose the continuation
// and KG7HF arrives as KG7 - and nothing in the frame says so. A 3-character word ends on a
// word boundary, so the element reads complete(), and chain_broken only catches a hole INSIDE a
// chain (a DATA where a DATA was not due). The one thing left to test is the SHAPE: a whole
// number of words, shorter than the local address, and identical to its opening characters.
[[nodiscard]] bool opens_our_address(std::string_view called, std::string_view self) noexcept
{
    const std::string_view heard = ale_address_significant(called);
    const std::string_view wanted = ale_address_significant(self);

    // starts_with, not substr: the same test without substr's out_of_range
    // path, which a -fno-exceptions embedded build cannot link.
    return !heard.empty() && (heard.size() < wanted.size()) && ((heard.size() % ale_characters_per_word) == 0U) && wanted.starts_with(heard);
}

} // namespace

// 50K view: Permit a lost final destination word only inside an existing handshake.
// Detailed view: Both callers also require from_our_peer(), an expected reply state
// and its active window. The idle path still requires the complete local address.
// A remaining ambiguity is a frame from that same peer to a different station whose
// address shares the received prefix; these checks narrow it but cannot eliminate it.
// 5th-grade view: A damaged reply from the station already being called can still
// complete the exchange. A partial address heard while idle cannot start a reply.
bool Ale2GLinkStation::destination_is_truncated_self(const Ale2GReceivedFrame& frame) const noexcept
{
    const Ale2GFrameElement* destination = frame.destination();

    if (!usable(destination))
    {
        return false;
    }

    const std::string_view called = destination->view();

    // ONLY AN INDIVIDUAL ADDRESS CAN HAVE LOST A WORD THIS WAY. A wildcard, a selective call, an
    // AllCall and the in-link address all MEAN something exactly as they stand, and
    // ale_address_pertains has already decided them; reading one as a truncation would give it a
    // second meaning that depends on who is listening.
    if (ale_classify_address(called) != Ale2GAddressKind::individual)
    {
        return false;
    }

    // the local address, the additional ones, and the member address this station answered a net call as -
    // every address an acknowledgment could legitimately be sent to.
    if (opens_our_address(called, own_address()) || opens_our_address(called, respond_as()))
    {
        return true;
    }

    for (std::uint8_t index = 0U; index < mExtraSelfCount; ++index)
    {
        if (opens_our_address(called, extra_self_view(index)))
        {
            return true;
        }
    }

    return false;
}
bool Ale2GLinkStation::from_our_peer(const Ale2GReceivedFrame& frame) const noexcept
{
    const Ale2GFrameElement* origin = frame.origin();
    return (mPeerLength > 0U) && usable(origin) && (origin->view() == peer());
}

Ale2GLinkEvent Ale2GLinkStation::abort(Ale2GLinkAbort reason) noexcept
{
    mState = Ale2GLinkState::idle;
    mPeerLength = 0U;
    mRespondAsLength = 0U;
    mSlotted = false;
    mOneToManyCall = false; // the exchange KIND retires with the exchange (review P2:
                            // a stale one-to-many flag blocked a later linked message)
    mCollectResponders = false;
    mResponderCount = 0U;
    mDeadlineArmed = false;
    mResponseRetried = false;
    mActivityArmed = false;
    mAqcExchange = false; // an aborted AQC exchange must not relax a later exchange's awaiting_ack gate
    mOutgoing.clear();
    return Ale2GLinkEvent{Ale2GLinkAction::aborted, reason};
}

::modem::common::Result<Ale2GLinkEvent> Ale2GLinkStation::terminate_link() noexcept
{
    if (mState != Ale2GLinkState::linked)
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "Ale2GLinkStation: terminate_link() needs an established link"};
    }

    if (mMessaging)
    {
        // Both would own outgoing(); building the terminator here would silently discard
        // the pending message and later report neither. Complete or cancel it first.
        return ::modem::common::Status{::modem::common::StatusCode::busy, "Ale2GLinkStation: a linked message is pending; complete or cancel it before terminating"};
    }

    // THE SAME SHAPE AS AN ACKNOWLEDGMENT: the peer's address, concluded TWAS with the local
    // (A.5.5.3.5). TWAS is what says no answer is wanted, which is the whole message - there is
    // nothing to negotiate about ending a link, so there is no leg after this one.
    const ::modem::common::Status built = ale_build_reply(mOutgoing, peer(), own_address(), Ale2GWordType::twas);

    if (!built.is_ok())
    {
        return built;
    }

    // The link is NOT dropped here. It is dropped in on_transmit_complete, because releasing
    // now would let this station accept a fresh call while its own terminator was still going
    // out - and the peer would hear a call from a station still recorded as linked.
    mTerminating = true;
    return Ale2GLinkEvent{Ale2GLinkAction::transmit, Ale2GLinkAbort::none};
}

::modem::common::Result<Ale2GLinkEvent> Ale2GLinkStation::send_linked_message(std::string_view message) noexcept
{
    if (mState != Ale2GLinkState::linked)
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "Ale2GLinkStation: send_linked_message() needs an established link"};
    }

    if (mTerminating)
    {
        return ::modem::common::Status{::modem::common::StatusCode::busy, "Ale2GLinkStation: the link is terminating"};
    }

    if (mMessaging)
    {
        // DEPTH ONE: the single in-FSM slot is taken until on_transmit_complete() or
        // cancel_linked_message(). Deeper queueing is the application's policy.
        return ::modem::common::Status{::modem::common::StatusCode::busy, "Ale2GLinkStation: a linked message is already pending"};
    }

    // SUPPORTED VARIANT ONLY: an ordinary individual baseline link with one negotiated
    // peer. The AQC, net, group and slotted framings have their own frame shapes and
    // timing, none of which this slice verified - so they are REFUSED, typed, rather
    // than silently assumed to carry the same message frame.
    if (mAqcExchange || mOneToManyCall || mCollectResponders || mSlotted || peer().empty())
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "Ale2GLinkStation: linked messages are supported on an individual baseline link only"};
    }

    // FORMAL AMD VALIDATION FIRST (A.5.7.2.3's ASCII-64 subset and the length limit),
    // before anything is touched: ale_build_message itself is a generic orderwire
    // builder and would happily carry characters an AMD peer must reject.
    if (!ale_amd_text_valid(message))
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "Ale2GLinkStation: not a valid AMD message (ASCII-64 subset, length limit)"};
    }

    // STRONG FAILURE GUARANTEE: build into a local frame, so a message the builder
    // rejects changes nothing - outgoing() included. ale_build_reply_message shares
    // the CMD/DATA chain and AMD space padding with begin_call's orderwire path, in
    // the REPLY shape: leading call only, no scanning call, because the linked peer
    // is not scanning. TIS, never TWAS: TWAS is the A.5.5.3.5 termination
    // under that termination rule.
    //
    // THE NEGOTIATED IDENTITY, not blindly the primary: a station called on one of its
    // additional self addresses answered AS that address (respond_as, the identity the
    // peer linked to), and the peer's from_our_peer match is strict - a message signed
    // with the primary address would be ignored at the other end.
    const std::string_view origin = respond_as().empty() ? own_address() : respond_as();
    Ale2GFrame built{};
    const ::modem::common::Status status = ale_build_reply_message(built, peer(), origin, message, Ale2GWordType::tis);

    if (!status.is_ok())
    {
        return status;
    }

    mOutgoing = built;
    mMessaging = true;
    return Ale2GLinkEvent{Ale2GLinkAction::transmit, Ale2GLinkAbort::none};
}

::modem::common::Status Ale2GLinkStation::cancel_linked_message() noexcept
{
    if (!mMessaging)
    {
        // Nothing pending: either nothing was submitted, or it already completed - and a
        // message already on the air cannot be recalled.
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "Ale2GLinkStation: no linked message is pending"};
    }

    mMessaging = false;
    mOutgoing.clear();
    return ::modem::common::Status::success();
}

void Ale2GLinkStation::release() noexcept
{
    mState = Ale2GLinkState::idle;
    mTerminating = false;
    mMessaging = false; // a pending message dies with the link; it is never reported sent
    mPeerLength = 0U;
    mRespondAsLength = 0U;
    mSlotted = false;
    mOneToManyCall = false; // the exchange KIND retires with the exchange (review P2)
    mCollectResponders = false;
    mResponderCount = 0U;
    mDeadlineArmed = false;
    mResponseRetried = false;
    mActivityArmed = false;
    mAqcExchange = false;
    mPeerReportValid = false;
    mPeerCapabilitiesValid = false;
    mOutgoing.clear();
}

::modem::common::Result<Ale2GLinkEvent> Ale2GLinkStation::begin_call(std::string_view destination, [[maybe_unused]] std::uint32_t now_ms, std::string_view orderwire) noexcept
{
    // now_ms is not read here: the window is armed when the call finishes going out

    if (!mConfigured)
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "Ale2GLinkStation: configure() first"};
    }

    if (mState != Ale2GLinkState::idle)
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "Ale2GLinkStation: an exchange is already in progress"};
    }

    mAqcExchange = false; // this caller path originates baseline calls (AQC origination is a later slice)

    // A one-to-many AnyCall (@@?, @@A, @AB) is its own caller flow: broadcast to many, each of
    // which replies in a random slot (A.5.5.4.5). There is no single peer to fix up front - it
    // is set when a responder is heard - and this first increment carries no message section.
    const Ale2GAddressKind destination_kind = ale_classify_address(destination);
    const bool is_anycall =
        (destination_kind == Ale2GAddressKind::global_anycall) || (destination_kind == Ale2GAddressKind::selective_anycall) || (destination_kind == Ale2GAddressKind::double_selective_anycall);

    if (is_anycall)
    {
        if (!orderwire.empty())
        {
            return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "Ale2GLinkStation: AnyCall with a message is not supported"};
        }

        const ::modem::common::Status anycall = ale_build_anycall(mOutgoing, destination, own_address(), mTiming.scanning_words, Ale2GWordType::tis);

        if (!anycall.is_ok())
        {
            return anycall;
        }

        mPeerLength = 0U; // no single peer yet; set when a responder replies
        mOneToManyCall = true;
        mCollectResponders = true; // gather the slotted responders and acknowledge the subset (A.5.5.4.5)
        mResponderCount = 0U;
        mReplyHeard = false;
        // Twrn = Tswt(NS+1) for the fixed-width AnyCall slots (A.5.5.4.5), in ms.
        mReplyWaitMs = ale_tw_to_ms(ale_anycall_slot_wait_tw(ale_anycall_slots + 1U, ale_anycall_slot_width_tw));
        mState = Ale2GLinkState::calling;
        return Ale2GLinkEvent{Ale2GLinkAction::transmit, Ale2GLinkAbort::none};
    }

    if (!set_peer(destination).is_ok())
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "Ale2GLinkStation: destination must be 1..15 characters"};
    }

    // Requesting an LQA report. A.5.4.2: a call whose message section carries a CMD LQA word
    // with KA1 set means the receiving station shall answer with an LQA report in the handshake.
    // The question and the local figures are the SAME word, which is why mLqaReport serves both
    // roles - set_lqa_report's own comment says KA1 there is the local question, not an echo. So a
    // station asks by setting report_requested on the report it would send.
    const std::uint32_t lqa_request = mLqaReport.report_requested ? ale_build_lqa_word(mLqaReport) : 0U;

    // ONE MESSAGE SECTION, so the two cannot both be asked for. A text orderwire needs the
    // CMD/DATA continuation chain and the LQA word is a CMD word of its own; splicing both would
    // need a chain this builder does not construct, and silently dropping one of them would send
    // a call that looks like what was asked for and is not.
    if ((lqa_request != 0U) && !orderwire.empty())
    {
        mPeerLength = 0U;
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "Ale2GLinkStation: a call cannot carry both a message and an LQA request"};
    }

    // The call concludes TIS: it needs an answer (A.5.2.3.3). With an orderwire it also
    // carries a message section - a call that auto-links and delivers text, the way ION2G's
    // message feature does - otherwise it is a bare individual call, with or without the
    // single-word LQA request above.
    const ::modem::common::Status built = orderwire.empty() ? ale_build_individual_call(mOutgoing, destination, own_address(), mTiming.scanning_words, Ale2GWordType::tis, lqa_request)
                                                            : ale_build_message(mOutgoing, destination, own_address(), orderwire, mTiming.scanning_words, Ale2GWordType::tis);

    if (!built.is_ok())
    {
        mPeerLength = 0U;
        return built;
    }

    mOneToManyCall = false;
    mCollectResponders = false;
    mResponderCount = 0U;
    mState = Ale2GLinkState::calling;
    return Ale2GLinkEvent{Ale2GLinkAction::transmit, Ale2GLinkAbort::none};
}

::modem::common::Result<Ale2GLinkEvent> Ale2GLinkStation::begin_aqc_call(std::string_view destination, [[maybe_unused]] std::uint32_t now_ms) noexcept
{
    // now_ms is not read here: the response window is armed when the call finishes going out

    if (!mConfigured)
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "Ale2GLinkStation: configure() first"};
    }

    if (mState != Ale2GLinkState::idle)
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "Ale2GLinkStation: an exchange is already in progress"};
    }

    if (!set_peer(destination).is_ok())
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "Ale2GLinkStation: destination must be 1..6 characters"};
    }

    // An AQC unit call concluded TIS (A.5.8.2.1/.2). mAqcExchange makes the response an AQC reply
    // and the acknowledgment the conclusion-only AQC ack, and relaxes the awaiting_ack gate for the
    // peer's conclusion-only AQC ack.
    const ::modem::common::Status built = aqc_build_call(mOutgoing, destination, own_address(), mTiming.scanning_words, Ale2GWordType::tis);

    if (!built.is_ok())
    {
        mPeerLength = 0U;
        return built;
    }

    mAqcExchange = true;
    mOneToManyCall = false;
    mCollectResponders = false;
    mResponderCount = 0U;
    mState = Ale2GLinkState::calling;
    return Ale2GLinkEvent{Ale2GLinkAction::transmit, Ale2GLinkAbort::none};
}

::modem::common::Result<Ale2GLinkEvent> Ale2GLinkStation::begin_net_call(std::string_view net_address, std::uint8_t net_size, [[maybe_unused]] std::uint32_t now_ms, std::uint8_t member_words) noexcept
{
    // now_ms is not read here: the reply window is armed when the call finishes going out

    if (!mConfigured)
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "Ale2GLinkStation: configure() first"};
    }

    if (mState != Ale2GLinkState::idle)
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "Ale2GLinkStation: an exchange is already in progress"};
    }

    if (net_size == 0U)
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "Ale2GLinkStation: net size must be at least one slot"};
    }

    // The acknowledgment goes to the NET address (A.5.5.4.2.3), so the net address is the peer for
    // the whole exchange: members answer in their slots, but the caller acknowledges the net.
    if (!set_peer(net_address).is_ok())
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "Ale2GLinkStation: net address must be 1..15 characters"};
    }

    // A star net call is an individual-call-shaped frame to the net address, concluded TIS
    // (A.5.5.4.2.1).
    const ::modem::common::Status built = ale_build_individual_call(mOutgoing, net_address, own_address(), mTiming.scanning_words, Ale2GWordType::tis);

    if (!built.is_ok())
    {
        mPeerLength = 0U;
        return built;
    }

    // Twrn sizes the collection window (A.5.5.4.1.3): num_slots = net_size, a uniform member and
    // caller address length, no response message section.
    const std::size_t caller_words = ale_address_words(mOwnLength);
    const std::size_t member = (member_words == 0U) ? 1U : member_words;
    mReplyWaitMs = ale_tw_to_ms(ale_wait_for_reply_tw_uniform(net_size, caller_words, 0U, member));
    mOneToManyCall = true;
    mCollectResponders = false; // the net acknowledgment goes to the net address, not the members (A.5.5.4.2.3)
    mResponderCount = 0U;
    mReplyHeard = false;
    mState = Ale2GLinkState::calling;
    return Ale2GLinkEvent{Ale2GLinkAction::transmit, Ale2GLinkAbort::none};
}

::modem::common::Result<Ale2GLinkEvent> Ale2GLinkStation::begin_group_call(std::span<const std::string_view> destinations, [[maybe_unused]] std::uint32_t now_ms) noexcept
{
    // now_ms is not read here: the reply window is armed when the call finishes going out

    if (!mConfigured)
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "Ale2GLinkStation: configure() first"};
    }

    if (mState != Ale2GLinkState::idle)
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "Ale2GLinkStation: an exchange is already in progress"};
    }

    // A scanning THRU/REP call over the unique first words, then the leading call (the full list
    // sent twice, TO-led with a TO-after-TO becoming REP), concluded TIS to link (A.5.5.4.3).
    // ale_build_group_call validates the member list and enforces the A.5.5.4.3 caps.
    const ::modem::common::Status built = ale_build_group_call(mOutgoing, destinations, own_address(), mTiming.scanning_words, Ale2GWordType::tis);

    if (!built.is_ok())
    {
        return built;
    }

    // Twrn sizes the collection window (A.5.5.4.1.3): one slot per member, each widened by that
    // member's own address length (A.5.5.4.1.2) - the star-group timing of A.5.5.4.3.7 - plus slot
    // zero, so Twrn = Tswt(members + 1). No response message section. The sum covers every member, so
    // it does not depend on which member answers in which slot.
    const std::size_t caller_words = ale_address_words(mOwnLength);
    std::array<std::size_t, ale_max_group_address_words> member_words{};
    const std::size_t member_count = (destinations.size() < member_words.size()) ? destinations.size() : member_words.size();

    for (std::size_t index = 0U; index < member_count; ++index)
    {
        member_words[index] = ale_address_words(destinations[index].size());
    }

    mReplyWaitMs = ale_tw_to_ms(ale_slot_wait_tw(destinations.size() + 1U, caller_words, 0U, std::span<const std::size_t>{member_words.data(), member_count}));
    mPeerLength = 0U; // no single peer; the members that answer are collected as responders
    mOneToManyCall = true;
    mCollectResponders = true; // gather the members that answer and acknowledge that subset (A.5.5.4.5)
    mResponderCount = 0U;
    mReplyHeard = false;
    mState = Ale2GLinkState::calling;
    return Ale2GLinkEvent{Ale2GLinkAction::transmit, Ale2GLinkAbort::none};
}

// State handlers
// 50K view: evaluate a concluded frame for the current exchange.
// Detailed view: on_frame refreshes response obligations and peer reports before
// dispatch. Each handler keeps its own addressing, conclusion and transition rules;
// the acknowledgment handler owns the one-response retry admission, not its timer.
// 5th-grade view: first read the frame, then apply the rule for what the station
// is waiting for. A frame for another station cannot advance this exchange.
Ale2GLinkEvent Ale2GLinkStation::idle_frame(const Ale2GReceivedFrame& frame, std::uint32_t now_ms) noexcept
{
    if (!addressed_to_us(frame))
    {
        return Ale2GLinkEvent{}; // someone else's exchange, or a sounding
    }

    // An AllCall (global @?@ or selective @A@) asks every station that hears it to
    // STOP AND LISTEN and NOT respond (A.5.5.4.4). Handled before the invites-response
    // gate below: unlike a sounding it is ADDRESSED to this station, and its broadcast is meant
    // to be received even when concluded TWAS. Signal the caller to stop scanning and
    // read the frame, record the broadcaster as the peer, and never transmit.
    {
        const Ale2GAddressKind called_kind = ale_classify_address(frame.destination()->view());

        if ((called_kind == Ale2GAddressKind::global_allcall) || (called_kind == Ale2GAddressKind::selective_allcall))
        {
            const Ale2GFrameElement* broadcaster = frame.origin();

            // The broadcast is received whoever sent it. A broadcaster address too
            // long to hold leaves peer() empty (set_peer clears it) and the event
            // says why, rather than naming an earlier broadcaster.
            if (usable(broadcaster) && !set_peer(broadcaster->view()).is_ok())
            {
                return Ale2GLinkEvent{Ale2GLinkAction::stop_and_listen, Ale2GLinkAbort::unusable_address};
            }

            return Ale2GLinkEvent{Ale2GLinkAction::stop_and_listen, Ale2GLinkAbort::none};
        }
    }

    if (!frame.invites_response)
    {
        // TWAS rejects responses (A.5.2.3.3). Answering anyway is how a station
        // ends up replying to every sounding on the channel.
        return Ale2GLinkEvent{};
    }

    // A GROUP call (A.5.5.4.3) lists several members, and a member answers in a slot
    // DERIVED from the addresses after its own in the leading call (A.5.5.4.3.4) - never
    // in the immediate three-way handshake. The assembler marks a group frame by its THRU
    // scanning-call words, by a REP that leads a member, or by two different whole
    // addresses. It is handled before the individual path below, so a member that also
    // happens to be the frame's longest-complete destination is still slotted, not
    // answered at once.
    if (frame.group_call)
    {
        const Ale2GFrameElement* group_origin = frame.origin();

        if (!usable(group_origin))
        {
            return Ale2GLinkEvent{Ale2GLinkAction::aborted, Ale2GLinkAbort::unusable_address};
        }

        return begin_group_response(frame, group_origin->view(), now_ms);
    }

    const Ale2GFrameElement* origin = frame.origin();
    const std::string_view called = frame.destination()->view();

    // An INDIVIDUAL call to one of the local addresses gets the immediate three-way
    // handshake, answered as the address that was called (so a caller links to the
    // address it dialled).
    const std::string_view respond_as = individual_self_match(called);

    if (respond_as.empty())
    {
        // Not a direct individual call. A call to a NET this station belongs to is answered in
        // the local assigned slot (A.5.5.4.2); an AnyCall or a wildcard call addressed to
        // this station is answered in a random slot (A.5.5.4.5/.6). (Group calls were already
        // routed to begin_group_response above.) Anything else pertinent is an AllCall
        // wanting no reply - recognised, and left silent.
        const NetMembership* net = net_for(called);
        const Ale2GAddressKind kind = ale_classify_address(called);
        const bool anycall_or_wildcard =
            (kind == Ale2GAddressKind::global_anycall) || (kind == Ale2GAddressKind::selective_anycall) || (kind == Ale2GAddressKind::double_selective_anycall) || (kind == Ale2GAddressKind::wildcard);

        if ((net == nullptr) && !anycall_or_wildcard)
        {
            return Ale2GLinkEvent{};
        }

        if (!usable(origin))
        {
            return Ale2GLinkEvent{Ale2GLinkAction::aborted, Ale2GLinkAbort::unusable_address};
        }

        return (net != nullptr) ? begin_slotted_response(*net, origin->view(), now_ms) : begin_anycall_response(origin->view(), now_ms, frame.aqc);
    }

    if (!usable(origin) || !set_peer(origin->view()).is_ok())
    {
        // Called, but the receiver could not read by whom - so there is nobody to answer.
        // Reported rather than dropped: "unreadable caller" and "no caller" are
        // different things to an operator watching a channel.
        return Ale2GLinkEvent{Ale2GLinkAction::aborted, Ale2GLinkAbort::unusable_address};
    }

    // An AQC-ALE call (A.5.8) is answered with the AQC response and, later, latches on
    // the AQC acknowledgment, which is conclusion-only (A.5.8.2.2). The frame variant
    // decided by the assembler carries the exchange from here to the awaiting_ack case.
    mAqcExchange = frame.aqc;
    // ADMISSION INITIALIZES THE EXCHANGE KIND: this is an ordinary inbound
    // individual exchange whatever an earlier, abandoned one-to-many call
    // left behind (review P2 - the stale flag wrongly refused linked AMD).
    mOneToManyCall = false;
    mCollectResponders = false;

    // The response concludes TIS: it still needs the caller's acknowledgment.
    // A.5.4.2: the report rides in the handshake, so it goes on the RESPONSE.
    // AQC replies carry a conclusion section only (A.5.8.2.2) and have nowhere
    // to put one, so an AQC exchange answers the request by not answering it.
    std::array<std::uint32_t, owed_message_capacity> owed_words{};
    const std::size_t owed_count = compose_owed_message(owed_words);
    const ::modem::common::Status response = mAqcExchange ? aqc_build_reply(mOutgoing, peer(), respond_as, Ale2GWordType::tis)
                                                          : ale_build_reply_words(mOutgoing, peer(), respond_as, Ale2GWordType::tis, std::span<const std::uint32_t>{owed_words.data(), owed_count});

    if (!response.is_ok())
    {
        mPeerLength = 0U;
        return Ale2GLinkEvent{Ale2GLinkAction::aborted, Ale2GLinkAbort::unusable_address};
    }

    // RECORD the identity this response goes out as, exactly as the slotted
    // paths do: a station called on one of its additional self addresses
    // answered AS that address, and everything it sends on the resulting
    // link - a linked message above all - must keep identifying as the
    // address the peer actually linked to, or the peer's strict
    // from_our_peer match drops it. `respond_as` is one of the local
    // configured addresses, so it always fits.
    mRespondAsLength = respond_as.size();

    for (std::size_t index = 0U; index < respond_as.size(); ++index)
    {
        mRespondAs[index] = respond_as[index];
    }

    mSlotted = false; // an immediate individual response, not a slotted one
    mState = Ale2GLinkState::responding;
    return Ale2GLinkEvent{Ale2GLinkAction::transmit, Ale2GLinkAbort::none};
}

Ale2GLinkEvent Ale2GLinkStation::response_frame(const Ale2GReceivedFrame& frame) noexcept
{
    // The destination may have lost its last word (destination_is_truncated_self);
    // from_our_peer is what limits that relaxation, so it stays in front of it.
    if (!from_our_peer(frame) || !(addressed_to_us(frame) || destination_is_truncated_self(frame)))
    {
        return Ale2GLinkEvent{};
    }

    if (!frame.invites_response)
    {
        // the peer answered, but with a conclusion that disallows the acknowledgment
        // the handshake needs. A.5.5 aborts on a wrong conclusion.
        return abort(Ale2GLinkAbort::wrong_conclusion);
    }

    // THE REPORT THEY ASKED FOR GOES IN THE ACKNOWLEDGMENT, because when this station is the
    // caller it is the only leg left. A.5.4.2 says the answer comes "in the handshake":
    // the response leg above is the CALLED station's answer, and this is the CALLER's.
    // Without it a peer that sets KA1 in its response is answered with silence.
    //
    // on_frame has already read the admitted response's report. Use that
    // request when composing the acknowledgment, rather than discarding it
    // merely because this station is the caller.
    //
    // AN AQC ACKNOWLEDGMENT CANNOT CARRY ONE: it is the conclusion section only
    // (A.5.8.2.2), so there is nowhere to put a message section. The request is then
    // dropped rather than forced into a frame that has no room for it, and mLqaOwed is
    // cleared either way so a later exchange cannot inherit a stale debt.
    // Read KA1 from this admitted response; the earlier debt flag excludes
    // shortened destinations accepted by the handshake checks above.
    read_owed(frame);
    std::array<std::uint32_t, owed_message_capacity> owed_words{};
    const std::size_t owed_count = compose_owed_message(owed_words);

    // The acknowledgment concludes TWAS: it ends the exchange. An AQC acknowledgment is
    // the conclusion section ONLY (A.5.8.2.2); a baseline one is TO peer + conclusion.
    const ::modem::common::Status ack = mAqcExchange ? aqc_build_ack(mOutgoing, own_address(), Ale2GWordType::twas)
                                                     : ale_build_reply_words(mOutgoing, peer(), own_address(), Ale2GWordType::twas, std::span<const std::uint32_t>{owed_words.data(), owed_count});

    if (!ack.is_ok())
    {
        return abort(Ale2GLinkAbort::unusable_address);
    }

    mState = Ale2GLinkState::acknowledging;
    return Ale2GLinkEvent{Ale2GLinkAction::transmit, Ale2GLinkAbort::none};
}

Ale2GLinkEvent Ale2GLinkStation::acknowledgment_frame(const Ale2GReceivedFrame& frame, std::uint32_t now_ms) noexcept
{
    // A baseline acknowledgment is addressed to this station (TO the local address) and from the peer.
    // An AQC acknowledgment is the conclusion section ONLY (A.5.8.2.2) - no TO word, so
    // it has no destination and addressed_to_us() cannot hold; accept it on the weaker
    // "concluded, from the peer" test instead. from_our_peer() still checks the sender.
    // A BASELINE ACKNOWLEDGMENT CAN LOSE ITS LAST ADDRESS WORD TOO, and the called
    // station has even less recourse than the caller: it has already transmitted its
    // response and has nothing left to repeat.
    if (!from_our_peer(frame) || (!mAqcExchange && !addressed_to_us(frame) && !destination_is_truncated_self(frame)))
    {
        return Ale2GLinkEvent{};
    }

    // A scanning re-call means the caller missed our response. Permit one
    // retransmission, then wait for its ACK. Clear the old receive timer before
    // TX; completion starts one full configured window whether or not the host
    // ticks while transmitting. Further re-calls cannot buy another retry.
    if (has_scanning_call(frame))
    {
        if (mResponseRetried)
        {
            return Ale2GLinkEvent{};
        }
        mResponseRetried = true;
        mDeadlineArmed = false;
        mState = Ale2GLinkState::responding;
        return Ale2GLinkEvent{Ale2GLinkAction::transmit, Ale2GLinkAbort::none};
    }

    // With the expected peer and destination established above, an
    // unscanned conclusion is the acknowledgment. Accept TIS or TWAS here:
    // responding to a TIS acknowledgment as another call would prevent
    // this station from entering the link and prolong the handshake.
    enter_linked(now_ms);
    return Ale2GLinkEvent{Ale2GLinkAction::linked, Ale2GLinkAbort::none};
}

Ale2GLinkEvent Ale2GLinkStation::reply_frame(const Ale2GReceivedFrame& frame) noexcept
{
    // Collecting slotted replies to the local one-to-many call (A.5.5.4). A reply is
    // addressed to this station and invites the local acknowledgment. An AnyCall COLLECTS its responders
    // and acknowledges the subset it heard (A.5.5.4.5): one individually, several with a
    // group address. A net call already holds the net address as its peer, which is what
    // it acknowledges (A.5.5.4.2.3), so it only notes that a reply arrived.
    if (addressed_to_us(frame) && frame.invites_response)
    {
        const Ale2GFrameElement* responder = frame.origin();

        if (usable(responder))
        {
            mReplyHeard = true;

            if (mCollectResponders)
            {
                note_responder(responder->view());

                // peer() tracks the first responder too, so the single-responder ack and
                // the peer() accessor agree. A responder address too long to hold is left
                // out, as note_responder leaves it out of the acknowledged subset: the peer
                // stays empty for a later responder, and if none can be held by Twrn the
                // call aborts with unusable_address (on_tick). The event reports it now.
                if ((mPeerLength == 0U) && !set_peer(responder->view()).is_ok())
                {
                    return Ale2GLinkEvent{Ale2GLinkAction::none, Ale2GLinkAbort::unusable_address};
                }
            }
        }
    }

    return Ale2GLinkEvent{};
}

Ale2GLinkEvent Ale2GLinkStation::linked_frame(const Ale2GReceivedFrame& frame, std::uint32_t now_ms) noexcept
{
    // A TERMINATION FROM the peer ENDS THE LINK (A.5.5.3.5). Ignoring one - which is what
    // happened before - left this station holding a link the other end had already
    // dropped: busy, scanning nothing, sounding nothing, and refusing calls for no
    // reason. A TWAS from the peer addressed to this station is that termination.
    if (addressed_to_us(frame) && from_our_peer(frame) && !frame.invites_response)
    {
        release();
        return Ale2GLinkEvent{};
    }

    // TRAFFIC FROM THE PEER KEEPS THE LINK ALIVE (A.5.5.3.5.2, A.5.2.4.12). A frame addressed
    // to this station, or to the in-link address `?@?` every linked member answers to, and
    // concluded TIS restarts Twa: an AMD, a handshake, or the bare keep-alive
    // "to-?@?, to-?@?, tis-TALKINGMEMBER". It does not renegotiate the link.
    if (addressed_to_us(frame) && from_our_peer(frame))
    {
        note_activity(now_ms);
    }

    // Anything ELSE on the channel does not renegotiate an established link.
    return Ale2GLinkEvent{};
}

// NOLINTBEGIN(bugprone-branch-clone): the states that ignore a frame keep one branch each, with the reason for each.
Ale2GLinkEvent Ale2GLinkStation::on_frame(const Ale2GReceivedFrame& frame, std::uint32_t now_ms) noexcept
{
    // An unconcluded frame states no intent: the conclusion is what says whether an
    // answer is wanted, and A.5.5 has the called station wait for it before responding.
    if (!mConfigured || !frame.concluded)
    {
        return Ale2GLinkEvent{};
    }

    // Armed from any concluded frame this station is about to act on, and cleared when the response
    // that carries the report goes out. Deliberately set before the addressing checks
    // below return: a frame that is not for this station never reaches a response, so an owed report
    // from it would never be sent - and would otherwise still be owed when a later call
    // arrived, attaching somebody else's request to the wrong handshake.
    mLqaOwed = false;
    mCapabilitiesOwed = false;
    mVersionOwed = false;

    if (addressed_to_us(frame))
    {
        read_owed(frame);
    }

    // AND KEEP WHAT THEY TOLD this station, which used to be decoded and thrown away: the same word that
    // carries KA1 carries the peer's own BER, SINAD and multipath. Kept for ANY frame, not only
    // one addressed to this station, because a report overheard on a channel is still a measurement of
    // that channel - the application chooses whether an overheard one counts.
    mPeerReportValid = find_lqa_report(frame, mPeerReport);
    // The same for a capabilities report: the peer's statement about itself, kept for any whole one.
    mPeerCapabilitiesValid = find_peer_capabilities(frame, mPeerCapabilities);

    switch (mState)
    {
    case Ale2GLinkState::idle:
        return idle_frame(frame, now_ms);
    case Ale2GLinkState::awaiting_response:
        return response_frame(frame);
    case Ale2GLinkState::awaiting_ack:
        return acknowledgment_frame(frame, now_ms);
    case Ale2GLinkState::awaiting_replies:
        return reply_frame(frame);
    case Ale2GLinkState::linked:
        return linked_frame(frame, now_ms);
    case Ale2GLinkState::awaiting_slot:
        // Keep the assigned reply slot; other responses cannot advance it.
        return Ale2GLinkEvent{};
    case Ale2GLinkState::calling:
    case Ale2GLinkState::responding:
    case Ale2GLinkState::acknowledging:
        // Transmitting. Half-duplex: nothing is being heard.
        return Ale2GLinkEvent{};
    }

    return Ale2GLinkEvent{};
}

// NOLINTEND(bugprone-branch-clone)

void Ale2GLinkStation::arm_acknowledgment_deadline(std::uint32_t now_ms) noexcept
{
    // The initial response and its single permitted retry each get a complete receive
    // window after TX finishes. A retry disarms the preceding window when admitted.
    // A slotted response waits Twan (A.5.5.4.1); an individual one uses the configured
    // acknowledgment window. Addition wraps on the caller's uint32 clock.
    if (!mDeadlineArmed)
    {
        mDeadlineMs = now_ms + (mSlotted ? mSlottedAckWindowMs : mTiming.acknowledgment_window_ms);
        mDeadlineArmed = true;
        mReplyArriving = false;
    }
}

bool Ale2GLinkStation::leads_reply_to_us(std::uint32_t word24) const noexcept
{
    if (ale_word_type(word24) != Ale2GWordType::to)
    {
        return false;
    }

    // The response to a call is sent to the address the call concluded with, and the
    // acknowledgment of a response to the address the response concluded with.
    const std::string_view address = ((mState == Ale2GLinkState::awaiting_ack) && (mRespondAsLength > 0U)) ? respond_as() : own_address();

    for (std::size_t index = 0U; index < ale_characters_per_word; ++index)
    {
        const char expected = (index < address.size()) ? address[index] : ale_address_fill;

        if (ale_word_character(word24, index) != expected)
        {
            return false;
        }
    }

    return true;
}

bool Ale2GLinkStation::note_reply_word(std::uint32_t word24, std::uint32_t now_ms) noexcept
{
    const bool waiting = (mState == Ale2GLinkState::awaiting_response) || (mState == Ale2GLinkState::awaiting_ack);

    if (!waiting || !mDeadlineArmed || mSlotted || mOneToManyCall || mAqcExchange)
    {
        return false;
    }

    // The wait that ran out stays run out: a word reported after it starts nothing, and on_tick()
    // aborts. Before the first word that is the window; after it, the last word's own wait.
    if (ale_tick_reached(now_ms, mDeadlineMs))
    {
        return false;
    }

    if (!mReplyArriving)
    {
        if (!leads_reply_to_us(word24))
        {
            return false;
        }

        mReplyArriving = true;
        mReplyLimitMs = now_ms + ale_max_reply_ms;

        // From its first word the reply has the limit and nothing longer. A window that was set
        // longer than the limit ends at the limit too: it was the wait for a reply to start, and
        // one has started. From here on the deadline is never later than the limit.
        if (ale_tick_reached(mDeadlineMs, mReplyLimitMs))
        {
            mDeadlineMs = mReplyLimitMs;
        }
    }

    // A word holds the wait only ever later: one early in the window leaves the window standing.
    // And never past the limit, whatever the word wait is set to. now_ms is before the deadline,
    // and the deadline is not after the limit, so the time left to the limit is ahead of now_ms:
    // the smaller of it and the word wait is added, and the sum cannot pass the limit.
    const std::uint32_t left_ms = mReplyLimitMs - now_ms;
    const std::uint32_t held_until_ms = now_ms + std::min(mTiming.reply_word_wait_ms, left_ms);

    if (ale_tick_reached(held_until_ms, mDeadlineMs))
    {
        mDeadlineMs = held_until_ms;
    }

    return true;
}

void Ale2GLinkStation::enter_linked(std::uint32_t now_ms) noexcept
{
    mState = Ale2GLinkState::linked;
    mDeadlineArmed = false;
    mResponseRetried = false;
    mActivityArmed = false;
    note_activity(now_ms);
}

bool Ale2GLinkStation::activity_expired(std::uint32_t now_ms) const noexcept
{
    // A linked message between send_linked_message() and its completion is traffic in progress:
    // the link cannot end under it. Its completion restarts the timer; if the host cancels it
    // instead, nothing went out and the deadline that already passed ends the link on the next tick.
    return mActivityArmed && !mTerminating && !mMessaging && (mState == Ale2GLinkState::linked) && ale_tick_reached(now_ms, mActivityDeadlineMs);
}

bool Ale2GLinkStation::note_link_traffic(std::string_view peer_address, std::uint32_t now_ms) noexcept
{
    if ((mState != Ale2GLinkState::linked) || mTerminating || (mPeerLength == 0U) || (peer_address != peer()))
    {
        return false;
    }

    // The deadline only moves later. A host reports from its own sources (a radio's PTT line, a
    // data modem), and such a report can carry a time before the last frame counted here.
    if (!mActivityArmed || ale_tick_reached(now_ms + mTiming.wait_for_activity_ms, mActivityDeadlineMs))
    {
        note_activity(now_ms);
    }

    return true;
}

void Ale2GLinkStation::note_activity(std::uint32_t now_ms) noexcept
{
    // Twa (A.5.5.3.5.2) runs while the station is linked and is restarted by any traffic sent or
    // received. A configured 0 is the operator's "disabled": the link then ends only by a
    // termination. The addition wraps with the caller's 32-bit clock like every deadline here.
    if ((mState == Ale2GLinkState::linked) && (mTiming.wait_for_activity_ms != 0U))
    {
        mActivityDeadlineMs = now_ms + mTiming.wait_for_activity_ms;
        mActivityArmed = true;
    }
}

Ale2GLinkEvent Ale2GLinkStation::on_transmit_complete(std::uint32_t now_ms) noexcept
{
    // A TERMINATION IS THE LAST THING AN EXCHANGE SENDS, so the link drops now that it has
    // left rather than when it was queued. Checked before the state switch because the state
    // is still `linked` while the terminator is on the air, and that state means something
    // quite different for every other transmission.
    if (mTerminating)
    {
        mTerminating = false;
        release();
        return Ale2GLinkEvent{};
    }

    // A LINKED MESSAGE FINISHED GOING OUT: transmitted is the whole claim (no delivery,
    // no read - there is no per-message acknowledgment short of the ARQ orderwires). The
    // station simply remains linked; nothing is armed and nothing retries here. Checked
    // like the terminator, before the state switch, because the state is still `linked`.
    // A cancelled message cannot reach this: cancel_linked_message() cleared the flag.
    if (mMessaging)
    {
        mMessaging = false;
        note_activity(now_ms); // what this station sends is traffic (A.5.5.3.5.2)
        return Ale2GLinkEvent{Ale2GLinkAction::message_sent, Ale2GLinkAbort::none};
    }

    switch (mState)
    {
    case Ale2GLinkState::calling:
        // An individual call waits for the one response; a one-to-many (AnyCall) call collects
        // slotted replies until Twrn before acknowledging the subset heard (A.5.5.4.5).
        mState = mOneToManyCall ? Ale2GLinkState::awaiting_replies : Ale2GLinkState::awaiting_response;
        mDeadlineMs = now_ms + (mOneToManyCall ? mReplyWaitMs : mTiming.response_window_ms);
        mDeadlineArmed = true;
        mReplyArriving = false;
        return Ale2GLinkEvent{};

    case Ale2GLinkState::responding:
        mState = Ale2GLinkState::awaiting_ack;
        arm_acknowledgment_deadline(now_ms);
        return Ale2GLinkEvent{};

    case Ale2GLinkState::acknowledging:
        enter_linked(now_ms);
        return Ale2GLinkEvent{Ale2GLinkAction::linked, Ale2GLinkAbort::none};

    case Ale2GLinkState::idle:
    case Ale2GLinkState::awaiting_response:
    case Ale2GLinkState::awaiting_replies:
    case Ale2GLinkState::awaiting_slot:
    case Ale2GLinkState::awaiting_ack:
    case Ale2GLinkState::linked:
        return Ale2GLinkEvent{};
    }

    return Ale2GLinkEvent{};
}

Ale2GLinkEvent Ale2GLinkStation::transmit_slotted_response() noexcept
{
    // the local TDMA slot has arrived (A.5.5.4.1): transmit the slotted response now, as the local
    // net-member address. Disarm the slot-wait timer first so on_transmit_complete arms the
    // wait-for-ack (Twan) instead of keeping the slot deadline. An AQC slotted response uses the
    // AQC reply builder so an AQC AnyCall is answered in kind (A.5.8.2.5).
    mDeadlineArmed = false;

    // The slotted leg is a response too, so the same rule applies. NOTE the slot
    // arithmetic: a message section adds Trw per word to every slot (A.5.5.4.1.2), and
    // the width used here does not account for one - so a report is attached only when
    // the caller asked, which is also when a conforming caller has widened the slots.
    const std::uint32_t slotted_lqa = (mLqaOwed && !mAqcExchange) ? ale_build_lqa_word(mLqaReport) : 0U;
    mLqaOwed = false;
    mCapabilitiesOwed = false; // a slotted response is timed for the LQA word at most
    mVersionOwed = false;
    const ::modem::common::Status slotted =
        mAqcExchange ? aqc_build_reply(mOutgoing, peer(), respond_as(), Ale2GWordType::tis) : ale_build_reply(mOutgoing, peer(), respond_as(), Ale2GWordType::tis, slotted_lqa);

    if (!slotted.is_ok())
    {
        return abort(Ale2GLinkAbort::unusable_address);
    }

    mState = Ale2GLinkState::responding;
    return Ale2GLinkEvent{Ale2GLinkAction::transmit, Ale2GLinkAbort::none};
}

// 50K view: Service protocol deadlines even when no new received frame arrives.
// Detailed view: Dispatch according to the current exchange state. Reply and
// acknowledgment waits have their own bounds; a scheduled response waits for its
// slot. Linked inactivity produces a local link-ended event rather than silently
// leaving the application in a linked state. Use the same wrap-safe millisecond
// timeline as on_frame() and on_transmit_complete().
// 5th-grade view: Lack of incoming data is still an event when a wait expires.
// Keep calling this method so the station can finish or abandon the exchange.
Ale2GLinkEvent Ale2GLinkStation::on_tick(std::uint32_t now_ms) noexcept
{
    // Twa: a link that has carried no traffic for the configured time is over (A.5.5.3.5.2). The
    // station leaves it without sending anything, because the standard only recommends a
    // termination there; an application can call terminate_link() before this fires.
    // A termination already on the air is left to finish, since release() follows it.
    if (activity_expired(now_ms))
    {
        release();
        return Ale2GLinkEvent{Ale2GLinkAction::link_ended, Ale2GLinkAbort::none};
    }

    // Deadlines compare wrap-safe (ale_tick_reached): a plain `now >= deadline` is a latent
    // 49.7-day bug on the free-running 32-bit millisecond timer embedded targets really have.
    if (!mDeadlineArmed || !ale_tick_reached(now_ms, mDeadlineMs))
    {
        return Ale2GLinkEvent{};
    }

    if (mState == Ale2GLinkState::awaiting_response)
    {
        return abort(Ale2GLinkAbort::response_timeout);
    }

    if (mState == Ale2GLinkState::awaiting_ack)
    {
        return abort(Ale2GLinkAbort::acknowledgment_timeout);
    }

    if (mState == Ale2GLinkState::awaiting_replies)
    {
        // Twrn elapsed (A.5.5.4): the reply-collection window is over. If nobody replied, the call
        // failed like an unanswered individual call. Otherwise acknowledge, concluding TIS to link:
        // several AnyCall responders get a single GROUP acknowledgment (A.5.5.4.5); one responder,
        // or a net call (which acknowledges the net address itself, A.5.5.4.2.3), gets the ordinary
        // reply - and that reply keeps its leading redundant word (Tlrw).
        mDeadlineArmed = false;

        if (!mReplyHeard)
        {
            return abort(Ale2GLinkAbort::response_timeout);
        }

        ::modem::common::Status acknowledged = ::modem::common::Status::success();

        if (mCollectResponders && (mResponderCount > 1U))
        {
            std::array<std::string_view, ale_max_group_first_words> views{};

            for (std::uint8_t index = 0U; index < mResponderCount; ++index)
            {
                views[index] = std::string_view{mResponders[index].text.data(), mResponders[index].length};
            }

            acknowledged = ale_build_group_reply(mOutgoing, std::span<const std::string_view>{views.data(), mResponderCount}, own_address(), Ale2GWordType::tis);
        }
        else
        {
            acknowledged = ale_build_reply(mOutgoing, peer(), own_address(), Ale2GWordType::tis);
        }

        if (!acknowledged.is_ok())
        {
            return abort(Ale2GLinkAbort::unusable_address);
        }

        mState = Ale2GLinkState::acknowledging;
        return Ale2GLinkEvent{Ale2GLinkAction::transmit, Ale2GLinkAbort::none};
    }

    if (mState == Ale2GLinkState::awaiting_slot)
    {
        return transmit_slotted_response();
    }

    mDeadlineArmed = false;
    return Ale2GLinkEvent{};
}

} // namespace modem::m141
