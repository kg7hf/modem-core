// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#include "modem/m141/aqc/aqc_frame.hpp"

#include "modem/m141/aqc/aqc_de.hpp"

#include <array>

// =============================================================================
// aqc_frame.cpp
// =============================================================================
// The AQC core linking frames (A.5.8.2). Each builder clears the frame and, on any
// failure, leaves it empty rather than a valid-looking partial - the same contract the
// baseline builders keep.
// =============================================================================

namespace modem::m141
{
namespace
{

[[nodiscard]] constexpr bool is_conclusion(Ale2GWordType type) noexcept
{
    return (type == Ale2GWordType::tis) || (type == Ale2GWordType::twas);
}

} // namespace

::modem::common::Status aqc_add_address(Ale2GFrame& frame, std::string_view address, Ale2GWordType first_preamble, std::uint32_t de_first, std::uint32_t de_part2) noexcept
{
    if (address.empty() || (address.size() > aqc_max_address_characters))
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "aqc_add_address: address is 1..6 characters"};
    }

    // Every character must map to an AQC ordinal (table A-XXXVI); reject anything else rather
    // than silently packing it as ordinal 0.
    for (const char character : address)
    {
        if (aqc_char_ordinal(character) == aqc_no_ordinal)
        {
            return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "aqc_add_address: illegal AQC address character"};
        }
    }

    std::uint32_t first = 0U;
    std::uint32_t second = 0U;

    // A three-character Table A-XI special/broadcast pattern (AllCall @?@ / @A@, AnyCall @@? / @@A /
    // @AB, null @@@, in-link) is sent as that SAME pattern in BOTH words (A.5.8.1.4.4/.5, figures
    // A-55/A-56) - its '@'/'?' are positional, not fill. An ordinary individual/wildcard address is
    // '@'-stuffed to six characters and split across the two words (A.5.8.1.3.4).
    const Ale2GAddressKind kind = ale_classify_address(address);
    const bool special = (address.size() == aqc_chars_per_word) && (kind != Ale2GAddressKind::individual) && (kind != Ale2GAddressKind::wildcard) && (kind != Ale2GAddressKind::invalid);

    if (special)
    {
        first = aqc_pack_chars(address[0], address[1], address[2]);
        second = first;
    }
    else
    {
        std::array<char, aqc_max_address_characters> stuffed{};

        for (std::size_t index = 0U; index < aqc_max_address_characters; ++index)
        {
            stuffed[index] = (index < address.size()) ? address[index] : aqc_stuff_character;
        }

        first = aqc_pack_chars(stuffed[0], stuffed[1], stuffed[2]);
        second = aqc_pack_chars(stuffed[3], stuffed[4], stuffed[5]);
    }

    const ::modem::common::Status led = frame.add_word(aqc_pack_word(first_preamble, first, de_first));

    if (!led.is_ok())
    {
        return led;
    }

    return frame.add_word(aqc_pack_word(aqc_part2, second, de_part2));
}

::modem::common::Status aqc_build_call(Ale2GFrame& frame, std::string_view target, std::string_view source, std::size_t scanning_words, Ale2GWordType conclusion) noexcept
{
    if (!is_conclusion(conclusion))
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "aqc_build_call: conclusion must be TIS or TWAS"};
    }

    if (scanning_words == 0U)
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "aqc_build_call: calling cycle must be at least one word"};
    }

    frame.clear();
    const auto fail = [&frame](::modem::common::Status status) noexcept
    {
        frame.clear();
        return status;
    };

    // Calling cycle: the target repeated, each TO word carrying DE(2) = the number of TO words
    // still to come in the calling cycle (this one included), counting down to 1 at the last so a
    // scanning receiver detects the end without a last-word timeout. PART2 carries DE(3)
    // undeclared traffic: no resource was selected (table A-XXXIX).
    for (std::size_t index = 0U; index < scanning_words; ++index)
    {
        const ::modem::common::Status status = aqc_add_address(frame, target, Ale2GWordType::to, aqc_de_countdown(scanning_words - index), aqc_de3_resource(Ale2GAqcResource::undeclared));

        if (!status.is_ok())
        {
            return fail(status);
        }
    }

    // Conclusion: the source, concluded TIS (invites) or TWAS (rejects). DE(1) "no data available"
    // on the conclusion word (A.5.8.1.5.1); DE(4) explicitly reports no local-noise data.
    const ::modem::common::Status concluded = aqc_add_address(frame, source, conclusion, aqc_de_no_data, aqc_de4_no_data);

    if (!concluded.is_ok())
    {
        return fail(concluded);
    }

    return ::modem::common::Status::success();
}

::modem::common::Status aqc_build_reply(Ale2GFrame& frame, std::string_view caller, std::string_view responder, Ale2GWordType conclusion) noexcept
{
    if (!is_conclusion(conclusion))
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "aqc_build_reply: conclusion must be TIS or TWAS"};
    }

    frame.clear();
    const auto fail = [&frame](::modem::common::Status status) noexcept
    {
        frame.clear();
        return status;
    };

    // TO the caller (DE(2) = 0: not a calling cycle), then the conclusion as the responder. DE(5)
    // BER stays zero with its spare bit clear; DE(6)=15 declares no measurement and
    // instructs the receiver to ignore DE(5) (A.5.8.1.5.5/.6, table A-XLII).
    const ::modem::common::Status addressed = aqc_add_address(frame, caller, Ale2GWordType::to, 0U, aqc_de3_resource(Ale2GAqcResource::undeclared));

    if (!addressed.is_ok())
    {
        return fail(addressed);
    }

    const ::modem::common::Status concluded = aqc_add_address(frame, responder, conclusion, 0U, aqc_de6_no_measurement);

    if (!concluded.is_ok())
    {
        return fail(concluded);
    }

    return ::modem::common::Status::success();
}

::modem::common::Status aqc_build_ack(Ale2GFrame& frame, std::string_view source, Ale2GWordType conclusion) noexcept
{
    if (!is_conclusion(conclusion))
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "aqc_build_ack: conclusion must be TIS or TWAS"};
    }

    frame.clear();

    // The acknowledgment is the conclusion section only (A.5.8.2.2). As in the
    // response, DE(6)=15 makes the unmeasured DE(5) irrelevant; keep its spare bit zero.
    const ::modem::common::Status concluded = aqc_add_address(frame, source, conclusion, 0U, aqc_de6_no_measurement);

    if (!concluded.is_ok())
    {
        frame.clear();
        return concluded;
    }

    return ::modem::common::Status::success();
}

::modem::common::Status aqc_build_sounding(Ale2GFrame& frame, std::string_view source, std::size_t address_pairs) noexcept
{
    if (address_pairs == 0U)
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "aqc_build_sounding: sounding must be at least one word"};
    }

    frame.clear();
    const auto fail = [&frame](::modem::common::Status status) noexcept
    {
        frame.clear();
        return status;
    };

    // The source repeated as TWAS / PART2 pairs, each TWAS carrying DE(7) = the number of TIS/TWAS
    // words still to come (A.5.8.1.5.7), counting down to 1. DE(4) on PART2 reports no local-noise data.
    for (std::size_t index = 0U; index < address_pairs; ++index)
    {
        const ::modem::common::Status status = aqc_add_address(frame, source, Ale2GWordType::twas, aqc_de_countdown(address_pairs - index), aqc_de4_no_data);

        if (!status.is_ok())
        {
            return fail(status);
        }
    }

    return ::modem::common::Status::success();
}

::modem::common::Status aqc_build_allcall_probe(Ale2GFrame& frame, std::string_view allcall_address, std::string_view source, std::size_t scanning_words, Ale2GWordType conclusion) noexcept
{
    const Ale2GAddressKind kind = ale_classify_address(allcall_address);

    if ((kind != Ale2GAddressKind::global_allcall) && (kind != Ale2GAddressKind::selective_allcall))
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "aqc_build_allcall_probe: not an AllCall address"};
    }

    return aqc_build_call(frame, allcall_address, source, scanning_words, conclusion);
}

::modem::common::Status aqc_build_anycall_probe(Ale2GFrame& frame, std::string_view anycall_address, std::string_view source, std::size_t scanning_words, Ale2GWordType conclusion) noexcept
{
    const Ale2GAddressKind kind = ale_classify_address(anycall_address);

    if ((kind != Ale2GAddressKind::global_anycall) && (kind != Ale2GAddressKind::selective_anycall) && (kind != Ale2GAddressKind::double_selective_anycall))
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "aqc_build_anycall_probe: not an AnyCall address"};
    }

    return aqc_build_call(frame, anycall_address, source, scanning_words, conclusion);
}

::modem::common::Status aqc_build_starnet_probe(Ale2GFrame& frame, std::string_view starnet_address, std::string_view source, std::size_t scanning_words, Ale2GWordType conclusion) noexcept
{
    // A StarNet address is an ordinary (individual-shaped) net address the members share; reject a
    // broadcast/wildcard pattern, which is not a StarNet target (A.5.8.2.3).
    const Ale2GAddressKind kind = ale_classify_address(starnet_address);

    if ((kind != Ale2GAddressKind::individual) && (kind != Ale2GAddressKind::wildcard))
    {
        return ::modem::common::Status{::modem::common::StatusCode::invalid_argument, "aqc_build_starnet_probe: StarNet needs an ordinary address"};
    }

    return aqc_build_call(frame, starnet_address, source, scanning_words, conclusion);
}

} // namespace modem::m141
