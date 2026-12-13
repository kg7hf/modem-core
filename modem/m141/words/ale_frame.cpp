// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#include "modem/m141/words/ale_frame.hpp"

#include "modem/m141/fec/word_coding.hpp"
#include "modem/m141/words/ale_address.hpp"

// =============================================================================
// ale_frame.cpp - building the standard's frame structures
// =============================================================================
// See ale_frame.hpp for the section layout and the clauses. Two rules are worth
// restating where they are implemented:
//
//  1. Extended addressing (A.5.2.3.2) alternates word types after the lead word:
//     lead, DATA, REP, DATA, REP - at most five words / fifteen characters. REP
//     "duplicates the previous preamble with a changed data field", which is exactly
//     what an address continuation is, and DATA "extends the data field of the
//     previous word"; alternating them keeps a long address unambiguous.
//
//  2. The conclusion is what makes a frame a call or a sounding, not the words
//     before it: TIS invites a response, TWAS rejects one (A.5.2.3.3), and a
//     sounding (A.5.3) is nothing but a repeated conclusion.
// =============================================================================

namespace modem::m141
{
::modem::common::Status Ale2GFrame::add_word(std::uint32_t word24) noexcept
{
    if (mCount >= ale_max_frame_words)
    {
        return ::modem::common::Status{::modem::common::StatusCode::buffer_too_small, "Ale2GFrame: frame word capacity exceeded"};
    }

    mWords[mCount] = word24 & ale_word_mask;
    ++mCount;
    return ::modem::common::Status::success();
}

::modem::common::Status Ale2GFrame::add(Ale2GWordType type, std::string_view characters) noexcept
{
    if (characters.size() != ale_characters_per_word)
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "Ale2GFrame: a word carries exactly three characters"};
    }

    return add_word(ale_pack_word(type, characters[0], characters[1], characters[2]));
}

::modem::common::Status Ale2GFrame::add_address(Ale2GWordType lead, std::string_view address) noexcept
{
    if (address.empty() || (address.size() > ale_max_address_characters))
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "Ale2GFrame: address is 1..15 characters"};
    }

    const std::size_t words_needed = (address.size() + ale_characters_per_word - 1U) / ale_characters_per_word;

    if (words_needed > ale_max_address_words)
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "Ale2GFrame: address exceeds five words"};
    }

    for (std::size_t word = 0U; word < words_needed; ++word)
    {
        std::array<char, ale_characters_per_word> characters{};

        for (std::size_t position = 0U; position < ale_characters_per_word; ++position)
        {
            const std::size_t index = (word * ale_characters_per_word) + position;
            characters[position] = (index < address.size()) ? address[index] : ale_address_fill;
        }

        // A.5.2.3.2: lead, then DATA, REP, DATA, REP.
        Ale2GWordType type = lead;

        if (word != 0U)
        {
            type = ((word % 2U) == 1U) ? Ale2GWordType::data : Ale2GWordType::rep;
        }

        const ::modem::common::Status status = add(type, std::string_view{characters.data(), characters.size()});

        if (!status.is_ok())
        {
            return status;
        }
    }

    return ::modem::common::Status::success();
}

std::size_t ale_scanning_call_words(std::size_t scan_period_ms) noexcept
{
    const std::size_t words = (scan_period_ms + ale_redundant_word_ms - 1U) / ale_redundant_word_ms;
    return (words == 0U) ? 1U : words;
}

::modem::common::Status ale_build_sounding(Ale2GFrame& frame, Ale2GWordType conclusion, std::string_view own_address, std::size_t repeats) noexcept
{
    if (!ale_is_conclusion(conclusion))
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_build_sounding: conclusion must be TIS or TWAS"};
    }

    if (repeats == 0U)
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_build_sounding: repeats must be positive"};
    }

    frame.clear();

    for (std::size_t repetition = 0U; repetition < repeats; ++repetition)
    {
        const ::modem::common::Status status = frame.add_address(conclusion, own_address);

        if (!status.is_ok())
        {
            return status;
        }
    }

    return ::modem::common::Status::success();
}

namespace
{

// The LEADING CALL: two complete repetitions of the whole called address.
//
// A.5.8.2.2 states AQC-ALE's difference from standard ALE: "In the Leading Call section of
// the Call and Response, the address shall appears once instead of twice." The Response is
// named beside the Call, so basic ALE sends the whole address TWICE in both. Table A-XV:
// "Call time: Tc = Ta (one or more whole addresses as required)" and "Leading call time:
// Tlc = 2 Tc". Annex B spells it out: "Leading call time, composed of two complete
// repetitions of Tc, which contains the whole address(es)".
//
// BOTH repetitions lead with TO, and deliberately NOT with REP. The group and star-net
// builders in this file turn a TO that would follow another TO into a REP, and that rule
// DOES NOT GENERALISE: REP means "another member" only inside a group call. The assembler
// gates it on exactly that (Ale2GFrameAssembler's group_member_lead requires
// mCurrent.group_call). Outside a group call a REP arriving where a DATA continuation
// is due is a LOST-WORD signal, so the second repetition does not repeat the address, it
// breaks it: the destination comes out as "ABC" with complete() false and chain_broken set,
// usable() rejects it, and the responder cannot match its peer. A focused link test
// checks that both leading repetitions use TO and retain the complete destination.
//
// TO after TO is what the assembler collapses into one destination with repeats == 2, which
// is the behaviour the reply already relied on for its single doubled word.
[[nodiscard]] ::modem::common::Status add_leading_call(Ale2GFrame& frame, std::string_view address) noexcept
{
    for (std::size_t pass = 0U; pass < 2U; ++pass)
    {
        const ::modem::common::Status status = frame.add_address(Ale2GWordType::to, address);

        if (!status.is_ok())
        {
            return status;
        }
    }

    return ::modem::common::Status{};
}

// The group leading call (A.5.5.4.3.2) and the group acknowledgment's leading call (A.5.5.4.3.6)
// are the same thing: the full address list, in the order given, sent TWICE. Each address leads
// with TO, but a TO that would follow another TO becomes a REP, and a TO following any other word
// stays TO. The second pass opens by the same rule: after a multi-word address it is a TO, after a
// single TO-led word it is a REP.
[[nodiscard]] ::modem::common::Status add_group_leading_call(Ale2GFrame& frame, std::span<const std::string_view> destinations) noexcept
{
    bool previous_was_to = false;

    for (std::size_t pass = 0U; pass < 2U; ++pass)
    {
        for (const std::string_view address : destinations)
        {
            const Ale2GWordType lead = previous_was_to ? Ale2GWordType::rep : Ale2GWordType::to;
            const ::modem::common::Status status = frame.add_address(lead, address);

            if (!status.is_ok())
            {
                return status;
            }

            // The address ended on a TO only if it is a single word led by TO; a multi-word
            // address ends on DATA/REP, and a single word led by REP ends on REP.
            const std::size_t words_needed = (address.size() + ale_characters_per_word - 1U) / ale_characters_per_word;
            previous_was_to = (words_needed == 1U) && (lead == Ale2GWordType::to);
        }
    }

    return ::modem::common::Status{};
}

// The message section's CMD/DATA/REP chain, three characters per word, a partial
// final word padded with SPACE to match ale_encode_amd (A.5.7.2.3). The receiver
// preserves the wire bytes verbatim, padding included; AMD carries no length
// field. CMD first, then DATA, REP, DATA, REP - the SAME alternation add_address
// uses, and for the same reason: Table A-VIII says DATA "cannot follow itself".
[[nodiscard]] ::modem::common::Status add_orderwire_section(Ale2GFrame& frame, std::string_view orderwire) noexcept
{
    for (std::size_t offset = 0U; offset < orderwire.size(); offset += ale_characters_per_word)
    {
        std::array<char, ale_characters_per_word> characters{};

        for (std::size_t position = 0U; position < ale_characters_per_word; ++position)
        {
            const std::size_t index = offset + position;
            characters[position] = (index < orderwire.size()) ? orderwire[index] : ' ';
        }

        const std::size_t continuation = offset / ale_characters_per_word;
        Ale2GWordType type = Ale2GWordType::cmd;

        if (continuation != 0U)
        {
            type = ((continuation % 2U) == 1U) ? Ale2GWordType::data : Ale2GWordType::rep;
        }

        const ::modem::common::Status status = frame.add(type, std::string_view{characters.data(), characters.size()});

        if (!status.is_ok())
        {
            return status;
        }
    }

    return ::modem::common::Status{};
}

} // namespace

::modem::common::Status ale_build_reply(Ale2GFrame& frame, std::string_view destination, std::string_view origin, Ale2GWordType conclusion, std::uint32_t message_word) noexcept
{
    if (message_word == 0U)
    {
        return ale_build_reply_words(frame, destination, origin, conclusion, std::span<const std::uint32_t>{});
    }

    return ale_build_reply_words(frame, destination, origin, conclusion, std::span<const std::uint32_t>{&message_word, 1U});
}

::modem::common::Status ale_build_reply_words(Ale2GFrame& frame, std::string_view destination, std::string_view origin, Ale2GWordType conclusion, std::span<const std::uint32_t> message_words) noexcept
{
    if (!ale_is_conclusion(conclusion))
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_build_reply: conclusion must be TIS or TWAS"};
    }

    if (destination.empty() || origin.empty())
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_build_reply: addresses must not be empty"};
    }

    frame.clear();

    // Leading call: the WHOLE caller address, TWICE (R3-09). See add_leading_call. No
    // scanning call - the peer is already stopped and listening.
    //
    // A.5.5.3.3 fixes the CONTENT: the "TO address" in the response "shall be identical to
    // the caller's address from the conclusion of the call frame". A.5.8.2.2 fixes the COUNT
    // by naming AQC-ALE as the exception that sends it once instead of twice.
    //
    // WHAT THIS REPLACED, and why the old reasoning was wrong: this used to send a hand-built
    // copy of only the address's FIRST word, then the whole address once, on the stated
    // grounds that A.4.2.3 caps "response and acknowledgment <= 3 redundant words". That
    // citation does not hold. A.4.2.3's lettered items are the linking-probability TEST
    // conditions - they measure from "the start of UUT rf transmission" and add "simulator
    // delay time", against table A-II - not a protocol limit on responses. With the whole
    // address repeated, a one-word address still gives three words; a two-word address gives
    // six instead of five, and the second word stops having only one look under fading.
    const ::modem::common::Status leading = add_leading_call(frame, destination);

    if (!leading.is_ok())
    {
        return leading;
    }

    // THE MESSAGE SECTION GOES HERE, between the address and the conclusion (A.5.6).
    // Zero means none, which is every caller but the LQA report.
    //
    // NOTHING ADDRESSES THE CALLER AGAIN HERE. Before R3-09 this function sent one word of
    // the address and then the whole address, so a third add_address was what put the
    // destination in the frame. add_leading_call above now sends the whole address twice,
    // which is the entire call section, and a third repetition would make the response
    // malformed: the assembler collapses the passes into one destination with repeats == 2,
    // and a third pass leaves a trailing TO where the conclusion is due.
    for (const std::uint32_t message_word : message_words)
    {
        const ::modem::common::Status message = frame.add_word(message_word);

        if (!message.is_ok())
        {
            return message;
        }
    }

    return frame.add_address(conclusion, origin);
}

::modem::common::Status ale_build_reply_message(Ale2GFrame& frame, std::string_view destination, std::string_view origin, std::string_view orderwire, Ale2GWordType conclusion) noexcept
{
    if (!ale_is_conclusion(conclusion))
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_build_reply_message: conclusion must be TIS or TWAS"};
    }

    if (destination.empty() || origin.empty())
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_build_reply_message: addresses must not be empty"};
    }

    if (orderwire.empty())
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_build_reply_message: orderwire must not be empty"};
    }

    // The reply shape with a message woven in: leading call only (the whole
    // destination twice, R3-09 - no scanning call, the peer is linked or already
    // stopped and listening), then the CMD/DATA chain, then the conclusion. Every
    // failure leaves the frame EMPTY for the same reason ale_build_message clears:
    // a partial frame here would be a transmission that is wrong rather than absent.
    frame.clear();
    ::modem::common::Status status = add_leading_call(frame, destination);

    if (status.is_ok())
    {
        status = add_orderwire_section(frame, orderwire);
    }

    if (status.is_ok())
    {
        status = frame.add_address(conclusion, origin);
    }

    if (!status.is_ok())
    {
        frame.clear();
        return status;
    }

    return ::modem::common::Status::success();
}

::modem::common::Status ale_build_individual_call(Ale2GFrame& frame, std::string_view destination, std::string_view origin, std::size_t scanning_words, Ale2GWordType conclusion,
                                                  std::uint32_t message_word) noexcept
{
    if (!ale_is_conclusion(conclusion))
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_build_individual_call: conclusion must be TIS or TWAS"};
    }

    if (destination.empty() || origin.empty())
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_build_individual_call: addresses must not be empty"};
    }

    if (scanning_words == 0U)
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_build_individual_call: scanning call must be at least one word"};
    }

    frame.clear();
    // Scanning call: the TO FIRST WORD repeated to outlast the receivers' scan period.
    const std::size_t first_word_characters = (destination.size() < ale_characters_per_word) ? destination.size() : ale_characters_per_word;
    std::array<char, ale_characters_per_word> first_word{};

    for (std::size_t position = 0U; position < ale_characters_per_word; ++position)
    {
        first_word[position] = (position < first_word_characters) ? destination[position] : ale_address_fill;
    }

    for (std::size_t repetition = 0U; repetition < scanning_words; ++repetition)
    {
        const ::modem::common::Status status = frame.add(Ale2GWordType::to, std::string_view{first_word.data(), first_word.size()});

        if (!status.is_ok())
        {
            return status;
        }
    }

    // Leading call: the WHOLE destination address, TWICE (R3-09). See add_leading_call.
    const ::modem::common::Status status = add_leading_call(frame, destination);

    if (!status.is_ok())
    {
        return status;
    }

    // Conclusion: the local address, inviting (TIS) or rejecting (TWAS) a response.
    // THE MESSAGE SECTION, between the leading call and the conclusion (A.5.6). Zero means
    // none, which is every caller but an LQA request. It goes HERE rather than after the
    // conclusion because the first CMD word is what ends the calling cycle and opens the
    // message section; past the conclusion it would be a different frame entirely.
    if (message_word != 0U)
    {
        const ::modem::common::Status message = frame.add_word(message_word);

        if (!message.is_ok())
        {
            return message;
        }
    }

    return frame.add_address(conclusion, origin);
}

::modem::common::Status ale_build_message(Ale2GFrame& frame, std::string_view destination, std::string_view origin, std::string_view orderwire, std::size_t scanning_words,
                                          Ale2GWordType conclusion) noexcept
{
    if (orderwire.empty())
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_build_message: orderwire must not be empty"};
    }

    // EVERY FAILURE BELOW MUST LEAVE THE FRAME EMPTY, and that is not a formality.
    // This builder is the only one that populates the caller's frame BEFORE it can
    // fail: `ale_build_individual_call` fills it completely, and the message words are
    // then woven in. An early return that left the frame as it found it would hand back
    // a complete, valid-looking individual call with the message section silently
    // missing - a transmission that is wrong rather than absent. The sibling builders
    // all clear first and so cannot produce this; this one has to clear on the way out.
    const auto fail = [&frame](::modem::common::Status status) noexcept
    {
        frame.clear();
        return status;
    };
    // Calling cycle + leading call, then the message section, then the conclusion.
    // Build the call WITHOUT its conclusion first, then insert the message.
    ::modem::common::Status status = ale_build_individual_call(frame, destination, origin, scanning_words, conclusion);

    if (!status.is_ok())
    {
        return fail(status);
    }

    // Rebuild so the CMD/DATA words land between the leading call and the conclusion:
    // the first CMD is what ends the calling cycle and opens the message section.
    Ale2GFrame rebuilt{};
    const auto words = frame.words();
    const std::size_t conclusion_words = (origin.size() + ale_characters_per_word - 1U) / ale_characters_per_word;
    const std::size_t call_words = words.size() - conclusion_words;

    for (std::size_t index = 0U; index < call_words; ++index)
    {
        status = rebuilt.add_word(words[index]);

        if (!status.is_ok())
        {
            return fail(status);
        }
    }

    // Message section: the CMD/DATA/REP chain, shared with the reply-shaped
    // builder (add_orderwire_section holds the alternation rule and its story).
    status = add_orderwire_section(rebuilt, orderwire);

    if (!status.is_ok())
    {
        return fail(status);
    }

    for (std::size_t index = call_words; index < words.size(); ++index)
    {
        status = rebuilt.add_word(words[index]);

        if (!status.is_ok())
        {
            return fail(status);
        }
    }

    frame = rebuilt;
    return ::modem::common::Status::success();
}

::modem::common::Status ale_build_allcall(Ale2GFrame& frame, std::string_view broadcast_address, std::string_view origin, std::size_t scanning_words, Ale2GWordType conclusion) noexcept
{
    const Ale2GAddressKind kind = ale_classify_address(broadcast_address);

    if ((kind != Ale2GAddressKind::global_allcall) && (kind != Ale2GAddressKind::selective_allcall))
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_build_allcall: address must be a global or selective AllCall"};
    }

    // Structurally an individual call to the AllCall address (A.5.5.4.4: the exclusive member of
    // the scanning and leading call, only in TO words).
    return ale_build_individual_call(frame, broadcast_address, origin, scanning_words, conclusion);
}

::modem::common::Status ale_build_anycall(Ale2GFrame& frame, std::string_view broadcast_address, std::string_view origin, std::size_t scanning_words, Ale2GWordType conclusion) noexcept
{
    const Ale2GAddressKind kind = ale_classify_address(broadcast_address);

    if ((kind != Ale2GAddressKind::global_anycall) && (kind != Ale2GAddressKind::selective_anycall) && (kind != Ale2GAddressKind::double_selective_anycall))
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_build_anycall: address must be a global/selective AnyCall"};
    }

    return ale_build_individual_call(frame, broadcast_address, origin, scanning_words, conclusion);
}

::modem::common::Status ale_build_group_call(Ale2GFrame& frame, std::span<const std::string_view> destinations, std::string_view origin, std::size_t scanning_words, Ale2GWordType conclusion) noexcept
{
    if (!ale_is_conclusion(conclusion))
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_build_group_call: conclusion must be TIS or TWAS"};
    }

    if (destinations.empty())
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_build_group_call: at least one destination is required"};
    }

    if (origin.empty() || (origin.size() > ale_max_address_characters))
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_build_group_call: origin is 1..15 characters"};
    }

    if (scanning_words == 0U)
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_build_group_call: scanning call must be at least one word"};
    }

    // First pass: validate members and derive the unique first words and the total word count,
    // both of which the standard caps (A.5.5.4.3).
    std::array<std::array<char, ale_characters_per_word>, ale_max_group_first_words> unique_first{};
    std::size_t unique_count = 0U;
    std::size_t total_words = 0U;

    for (const std::string_view address : destinations)
    {
        if (address.empty() || (address.size() > ale_max_address_characters))
        {
            return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_build_group_call: each destination is 1..15 characters"};
        }

        total_words += (address.size() + ale_characters_per_word - 1U) / ale_characters_per_word;

        std::array<char, ale_characters_per_word> first{};

        for (std::size_t position = 0U; position < ale_characters_per_word; ++position)
        {
            first[position] = (position < address.size()) ? address[position] : ale_address_fill;
        }

        bool seen = false;

        for (std::size_t index = 0U; index < unique_count; ++index)
        {
            if (unique_first[index] == first)
            {
                seen = true;
                break;
            }
        }

        if (!seen)
        {
            if (unique_count >= ale_max_group_first_words)
            {
                return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_build_group_call: more than five unique first words"};
            }

            unique_first[unique_count] = first;
            ++unique_count;
        }
    }

    if (total_words > ale_max_group_address_words)
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_build_group_call: group addresses exceed twelve words"};
    }

    frame.clear();
    // Any failure below leaves the frame empty rather than a valid-looking partial call.
    const auto fail = [&frame](::modem::common::Status status) noexcept
    {
        frame.clear();
        return status;
    };

    // Scanning call (A.5.5.4.3.1): the unique first words in rotation, alternating THRU / REP.
    for (std::size_t index = 0U; index < scanning_words; ++index)
    {
        const Ale2GWordType preamble = ((index % 2U) == 0U) ? Ale2GWordType::thru : Ale2GWordType::rep;
        const std::array<char, ale_characters_per_word>& word = unique_first[index % unique_count];
        const ::modem::common::Status status = frame.add(preamble, std::string_view{word.data(), word.size()});

        if (!status.is_ok())
        {
            return fail(status);
        }
    }

    // Leading call (A.5.5.4.3.2): the full address list, sent twice. The order on the air is the
    // order given; each responder's slot comes from the addresses AFTER its own (A.5.5.4.3.4).
    const ::modem::common::Status leading = add_group_leading_call(frame, destinations);

    if (!leading.is_ok())
    {
        return fail(leading);
    }

    // Conclusion (A.5.2.5): the caller, inviting (TIS) or rejecting (TWAS) responses.
    const ::modem::common::Status concluded = frame.add_address(conclusion, origin);

    if (!concluded.is_ok())
    {
        return fail(concluded);
    }

    return ::modem::common::Status::success();
}

::modem::common::Status ale_build_group_reply(Ale2GFrame& frame, std::span<const std::string_view> destinations, std::string_view origin, Ale2GWordType conclusion) noexcept
{
    if (!ale_is_conclusion(conclusion))
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_build_group_reply: conclusion must be TIS or TWAS"};
    }

    if (destinations.empty())
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_build_group_reply: at least one destination is required"};
    }

    if (origin.empty() || (origin.size() > ale_max_address_characters))
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_build_group_reply: origin is 1..15 characters"};
    }

    // The acknowledgment obeys the same address bounds as the group call (A.5.5.4.3): at most
    // ale_max_group_first_words unique first words and ale_max_group_address_words address words in
    // total, which also keeps the two passes below inside the frame's word capacity.
    std::array<std::array<char, ale_characters_per_word>, ale_max_group_first_words> unique_first{};
    std::size_t unique_count = 0U;
    std::size_t total_words = 0U;

    for (const std::string_view address : destinations)
    {
        if (address.empty() || (address.size() > ale_max_address_characters))
        {
            return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_build_group_reply: each destination is 1..15 characters"};
        }

        total_words += (address.size() + ale_characters_per_word - 1U) / ale_characters_per_word;

        std::array<char, ale_characters_per_word> first{};

        for (std::size_t position = 0U; position < ale_characters_per_word; ++position)
        {
            first[position] = (position < address.size()) ? address[position] : ale_address_fill;
        }

        bool seen = false;

        for (std::size_t index = 0U; index < unique_count; ++index)
        {
            if (unique_first[index] == first)
            {
                seen = true;
                break;
            }
        }

        if (!seen)
        {
            if (unique_count >= ale_max_group_first_words)
            {
                return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_build_group_reply: more than five unique first words"};
            }

            unique_first[unique_count] = first;
            ++unique_count;
        }
    }

    if (total_words > ale_max_group_address_words)
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_build_group_reply: group addresses exceed twelve words"};
    }

    frame.clear();
    // Any failure below leaves the frame empty rather than a valid-looking partial acknowledgment.
    const auto fail = [&frame](::modem::common::Status status) noexcept
    {
        frame.clear();
        return status;
    };

    // Leading call (A.5.5.4.3.6): "the full addresses of the stations addressed, sent twice, using
    // the same syntax as in the call (A.5.5.4.3.2)". So this is the group call's own leading call:
    // each address led by TO, a TO that would follow another TO becoming REP, the whole list twice.
    // There is no scanning call, because the responders have already stopped and are listening, and
    // no THRU, because the standard puts THRU only in a group scanning call (A.5.5.4.3.1). A receiver
    // that missed nothing still tells a REP-led member from a lost DATA word by the spacing of the
    // words (see the assembler's `group_call` handling), which is how a compliant radio's own
    // acknowledgment is read. Before core review R3-02 this frame was one THRU and one pass.
    const ::modem::common::Status leading = add_group_leading_call(frame, destinations);

    if (!leading.is_ok())
    {
        return fail(leading);
    }

    // Conclusion (A.5.2.5): the local address, concluding TIS to link the acknowledged responders or
    // TWAS to reject them.
    const ::modem::common::Status concluded = frame.add_address(conclusion, origin);

    if (!concluded.is_ok())
    {
        return fail(concluded);
    }

    return ::modem::common::Status::success();
}

::modem::common::Status ale_build_null_call(Ale2GFrame& frame, std::size_t scanning_words) noexcept
{
    if (scanning_words == 0U)
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "ale_build_null_call: scanning call must be at least one word"};
    }

    frame.clear();

    // A null call is a calling cycle of TO `@@@` and nothing else - no leading call distinct from the
    // scanning call (the null address is one word, so its first word IS the whole address) and NO
    // conclusion (A.5.2.4.11: the null address is calling-cycle only, never a conclusion). The frame
    // is deliberately unconcluded and addressed to nobody, so every receiver ignores it.
    for (std::size_t repetition = 0U; repetition < scanning_words; ++repetition)
    {
        const ::modem::common::Status status = frame.add(Ale2GWordType::to, ale_null_address);

        if (!status.is_ok())
        {
            frame.clear();
            return status;
        }
    }

    return ::modem::common::Status::success();
}

::modem::common::Result<std::size_t> ale_encode_frame(const Ale2GFrame& frame, std::span<std::uint8_t> symbols) noexcept
{
    const std::size_t required = frame.symbol_count();

    if (symbols.size() < required)
    {
        return ::modem::common::Status{::modem::common::StatusCode::buffer_too_small, "ale_encode_frame: symbol buffer too small"};
    }

    std::size_t written = 0U;

    for (const std::uint32_t word : frame.words())
    {
        const Ale2GEncodedWord encoded = ale_encode_word(word);

        for (const std::uint8_t symbol : encoded.symbols)
        {
            symbols[written] = symbol;
            ++written;
        }
    }

    return written;
}

} // namespace modem::m141
