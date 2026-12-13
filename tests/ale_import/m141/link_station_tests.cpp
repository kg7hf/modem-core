// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// Link-station tests: the A.5.5 three-way handshake.
//
// Two things are worth more than the rest here.
//
// The first is the pair of tests that require this station to STAY OFF THE AIR - for a
// sounding, for a call to someone else, for a TWAS-concluded call, and for a caller
// whose address did not reassemble. A protocol bug that transmits when it should not is
// worse than one that fails to link: it puts a station on a shared channel during
// somebody else's exchange, and a station that answers TWAS answers every sounding it
// hears.
//
// The second is the full-stack test at the end, which links two stations through the
// real transmitter, the real receiver and the real frame assembler rather than through
// hand-built structs. It is the only test here that would notice if the handshake were
// correct but unreachable.

#include "modem/m141/aqc/aqc_frame.hpp"
#include "modem/m141/aqc/aqc_frame_assembler.hpp"
#include "modem/m141/aqc/aqc_word.hpp"
#include "modem/m141/link/link_station.hpp"
#include "modem/m141/modulation/tone_synth.hpp"
#include "modem/m141/orderwire/ale_capabilities.hpp"
#include "modem/m141/orderwire/ale_lqa.hpp"
#include "modem/m141/profiles/ale_2g_profile.hpp"
#include "modem/m141/rx/frame_assembler.hpp"
#include "modem/m141/rx/receiver.hpp"
#include "modem/m141/words/ale_frame.hpp"
#include "modem/m141/words/ale_word.hpp"
#include "tests/ale_import/m141/ale_2g_test_support.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <tuple>
#include <vector>

namespace modem_test
{

using ::modem::common::Result;
using ::modem::m141::Ale2GAqcFrameAssembler;
using ::modem::m141::Ale2GFrame;
using ::modem::m141::Ale2GFrameAssembler;
using ::modem::m141::Ale2GFrameElement;
using ::modem::m141::Ale2GLinkAbort;
using ::modem::m141::Ale2GLinkAction;
using ::modem::m141::Ale2GLinkEvent;
using ::modem::m141::Ale2GLinkState;
using ::modem::m141::Ale2GLinkStation;
using ::modem::m141::Ale2GReceivedFrame;
using ::modem::m141::Ale2GReceivedWord;
using ::modem::m141::Ale2GReceiveReport;
using ::modem::m141::Ale2GWordType;
using ::modem::m141::ale_address_fill;
using ::modem::m141::ale_anycall_slot_wait_tw;
using ::modem::m141::ale_anycall_slot_width_tw;
using ::modem::m141::ale_anycall_slots;
using ::modem::m141::ale_build_anycall;
using ::modem::m141::ale_build_group_call;
using ::modem::m141::ale_build_group_reply;
using ::modem::m141::ale_build_individual_call;
using ::modem::m141::ale_build_null_call;
using ::modem::m141::ale_build_reply;
using ::modem::m141::ale_build_sounding;
using ::modem::m141::ale_default_amplitude;
using ::modem::m141::ale_default_reply_window_ms;
using ::modem::m141::ale_default_scan_channels;
using ::modem::m141::ale_default_scanning_words;
using ::modem::m141::ale_encode_frame;
using ::modem::m141::ale_global_allcall_address;
using ::modem::m141::ale_global_anycall_address;
using ::modem::m141::ale_max_call_redundant_words;
using ::modem::m141::ale_max_net_memberships;
using ::modem::m141::ale_max_self_addresses;
using ::modem::m141::ale_maximum_call_ms;
using ::modem::m141::ale_null_address;
using ::modem::m141::ale_pack_word;
using ::modem::m141::ale_receive;
using ::modem::m141::ale_redundant_word_ms;
using ::modem::m141::ale_render_symbols;
using ::modem::m141::ale_samples_per_symbol;
using ::modem::m141::ale_scan_period_ms;
using ::modem::m141::ale_scanning_call_words_for_channels;
using ::modem::m141::ale_slot_wait_tw;
using ::modem::m141::ale_slot_wait_tw_uniform;
using ::modem::m141::ale_symbols_per_word;
using ::modem::m141::ale_tw_to_ms;
using ::modem::m141::ale_wait_for_ack_tw_uniform;
using ::modem::m141::ale_wait_for_reply_tw_uniform;
using ::modem::m141::aqc_build_ack;
using ::modem::m141::aqc_build_anycall_probe;
using ::modem::m141::aqc_build_call;
using ::modem::m141::aqc_is_address_word;

namespace
{

using namespace modem::m141;

// Run a built frame through the assembler at the real on-air word spacing. Tests
// therefore never hand-build an Ale2GReceivedFrame - they build what the transmitter
// would build and let the reassembler produce it, so a change in either is caught.
[[nodiscard]] Ale2GReceivedFrame assemble(const Ale2GFrame& built) noexcept
{
    Ale2GFrameAssembler assembler{};
    std::size_t symbol = 100U;

    for (const std::uint32_t value : built.words())
    {
        Ale2GReceivedWord received{};
        received.word = value;
        received.symbol_index = symbol;
        symbol += ale_symbols_per_word;
        std::ignore = assembler.add(received);
    }

    std::ignore = assembler.flush();

    return assembler.completed();
}

// The same, but the long way round: render the frame to 48 kHz audio, demodulate it,
// and reassemble what comes back out.
[[nodiscard]] Ale2GReceivedFrame transmit_and_receive(const Ale2GFrame& built) noexcept
{
    std::vector<std::uint8_t> symbols(built.symbol_count(), 0U);

    if (!ale_encode_frame(built, symbols).has_value())
    {
        return Ale2GReceivedFrame{};
    }

    constexpr std::size_t lead = 4U * ale_samples_per_symbol;
    std::vector<float> audio(lead + (symbols.size() * ale_samples_per_symbol) + lead, 0.0F);
    const std::span<float> body{audio.data() + lead, symbols.size() * ale_samples_per_symbol};

    if (!ale_render_symbols(symbols, ale_default_amplitude, body).has_value())
    {
        return Ale2GReceivedFrame{};
    }

    std::vector<Ale2GReceivedWord> words(256U);
    const Result<Ale2GReceiveReport> report = ale_receive(audio, words);

    if (!report.has_value())
    {
        return Ale2GReceivedFrame{};
    }

    Ale2GFrameAssembler assembler{};

    for (std::size_t index = 0U; index < report.value().words_written; ++index)
    {
        std::ignore = assembler.add(words[index]);
    }

    std::ignore = assembler.flush();

    return assembler.completed();
}

// Run a built AQC frame through the AQC assembler at the real on-air word spacing.
[[nodiscard]] Ale2GReceivedFrame aqc_assemble(const Ale2GFrame& built) noexcept
{
    Ale2GAqcFrameAssembler assembler{};
    std::size_t symbol = 100U;

    for (const std::uint32_t value : built.words())
    {
        Ale2GReceivedWord received{};
        received.word = value;
        received.symbol_index = symbol;
        symbol += ale_symbols_per_word;
        std::ignore = assembler.add(received);
    }

    std::ignore = assembler.flush();
    return assembler.completed();
}

// TO[to], concluded TIS by a COMPLETE 21-character address (TIS ABC, DATA DEF, REP GHI, ... REP
// STU). The assembler reassembles it whole - an element holds up to 128 characters - but no
// address may exceed 15 (A.5.2.3.2), so a station cannot hold it as its peer.
[[nodiscard]] bool build_long_origin(Ale2GFrame& frame, std::string_view to) noexcept
{
    return frame.add_address(Ale2GWordType::to, to).is_ok() && frame.add_word(ale_pack_word(Ale2GWordType::tis, 'A', 'B', 'C')).is_ok() &&
           frame.add_word(ale_pack_word(Ale2GWordType::data, 'D', 'E', 'F')).is_ok() && frame.add_word(ale_pack_word(Ale2GWordType::rep, 'G', 'H', 'I')).is_ok() &&
           frame.add_word(ale_pack_word(Ale2GWordType::data, 'J', 'K', 'L')).is_ok() && frame.add_word(ale_pack_word(Ale2GWordType::rep, 'M', 'N', 'O')).is_ok() &&
           frame.add_word(ale_pack_word(Ale2GWordType::data, 'P', 'Q', 'R')).is_ok() && frame.add_word(ale_pack_word(Ale2GWordType::rep, 'S', 'T', 'U')).is_ok();
}

// Report the re-call and acknowledgment at their actual redundant-word spacing.
// A batched frame at an arbitrary timestamp hides expiration during the retry TX.
void test_response_retry(bool tick_during_tx, bool acknowledge, std::uint32_t now_ms) noexcept
{
    Ale2GFrame call{};
    CHECK(ale_build_individual_call(call, "BRAVO", "KG7HF", ale_default_scanning_words, Ale2GWordType::tis).is_ok());
    const Ale2GReceivedFrame call_frame = assemble(call);
    Ale2GLinkStation bravo{};
    Ale2GLinkTiming timing{};
    timing.acknowledgment_window_ms = 7000U;
    CHECK(bravo.configure("BRAVO", timing).is_ok());
    CHECK(bravo.on_frame(call_frame, now_ms).action == Ale2GLinkAction::transmit);
    const std::uint32_t response_ms = static_cast<std::uint32_t>(bravo.outgoing().word_count()) * ale_redundant_word_ms;
    now_ms += ale_tune_time_ms + response_ms;
    std::ignore = bravo.on_transmit_complete(now_ms);
    now_ms += 3000U;

    for (const std::uint32_t word : call.words())
    {
        now_ms += ale_redundant_word_ms;
        CHECK(bravo.note_reply_word(word, now_ms));
        CHECK(bravo.on_tick(now_ms).action == Ale2GLinkAction::none);
    }

    now_ms += 400U; // silence closes the received re-call
    CHECK(bravo.on_frame(call_frame, now_ms).action == Ale2GLinkAction::transmit);
    CHECK(bravo.state() == Ale2GLinkState::responding);
    if (tick_during_tx)
    {
        CHECK(bravo.on_tick(now_ms + ale_tune_time_ms + (response_ms / 2U)).action == Ale2GLinkAction::none);
        CHECK(bravo.state() == Ale2GLinkState::responding);
    }
    now_ms += ale_tune_time_ms + response_ms;
    std::ignore = bravo.on_transmit_complete(now_ms);
    CHECK(bravo.on_tick(now_ms + 1U).action == Ale2GLinkAction::none);
    CHECK(bravo.state() == Ale2GLinkState::awaiting_ack);

    if (acknowledge)
    {
        Ale2GFrame ack{};
        CHECK(ale_build_reply(ack, "BRAVO", "KG7HF", Ale2GWordType::twas).is_ok());
        now_ms += ale_tune_time_ms;
        for (const std::uint32_t word : ack.words())
        {
            now_ms += ale_redundant_word_ms;
            CHECK(bravo.note_reply_word(word, now_ms));
            CHECK(bravo.on_tick(now_ms).action == Ale2GLinkAction::none);
        }
        CHECK(bravo.on_frame(assemble(ack), now_ms + 400U).action == Ale2GLinkAction::linked);
        bravo.release();
    }
    else
    {
        // Further completed re-calls cannot restart TX or create another ACK window.
        CHECK(bravo.on_frame(call_frame, now_ms + 100U).action == Ale2GLinkAction::none);
        CHECK(bravo.state() == Ale2GLinkState::awaiting_ack);
        CHECK(bravo.on_tick(now_ms + timing.acknowledgment_window_ms - 1U).action == Ale2GLinkAction::none);
        const Ale2GLinkEvent expired = bravo.on_tick(now_ms + timing.acknowledgment_window_ms);
        CHECK(expired.action == Ale2GLinkAction::aborted);
        CHECK(expired.abort_reason == Ale2GLinkAbort::acknowledgment_timeout);
    }
    // Both release and timeout retire the retry allowance with the exchange.
    CHECK(bravo.on_frame(call_frame, now_ms + 10000U).action == Ale2GLinkAction::transmit);
    std::ignore = bravo.on_transmit_complete(now_ms + 13000U);
    CHECK(bravo.on_frame(call_frame, now_ms + 14000U).action == Ale2GLinkAction::transmit);
}

} // namespace

void run_ale_2g_link_station_tests() noexcept
{
    // --- The complete three-way handshake, both stations --------------------------
    {
        Ale2GLinkStation alpha{};
        Ale2GLinkStation bravo{};
        CHECK(alpha.configure("KG7HF").is_ok());
        CHECK(bravo.configure("BRAVO").is_ok());
        CHECK(alpha.state() == Ale2GLinkState::idle);
        // Leg 1: the call.
        const Result<Ale2GLinkEvent> call = alpha.begin_call("BRAVO", 0U);
        CHECK(call.has_value());
        CHECK(call.value().action == Ale2GLinkAction::transmit);
        CHECK(alpha.state() == Ale2GLinkState::calling);
        const Ale2GReceivedFrame call_frame = assemble(alpha.outgoing());
        CHECK(alpha.on_transmit_complete(2000U).action == Ale2GLinkAction::none);
        CHECK(alpha.state() == Ale2GLinkState::awaiting_response);
        // Leg 2: the response.
        const Ale2GLinkEvent heard = bravo.on_frame(call_frame, 2000U);
        CHECK(heard.action == Ale2GLinkAction::transmit);
        CHECK(bravo.state() == Ale2GLinkState::responding);
        CHECK(bravo.peer() == std::string_view{"KG7HF"});
        const Ale2GReceivedFrame response_frame = assemble(bravo.outgoing());
        CHECK(bravo.on_transmit_complete(3000U).action == Ale2GLinkAction::none);
        CHECK(bravo.state() == Ale2GLinkState::awaiting_ack);
        // Leg 3: the acknowledgment.
        const Ale2GLinkEvent response = alpha.on_frame(response_frame, 3000U);
        CHECK(response.action == Ale2GLinkAction::transmit);
        CHECK(alpha.state() == Ale2GLinkState::acknowledging);
        const Ale2GReceivedFrame ack_frame = assemble(alpha.outgoing());
        CHECK(alpha.on_transmit_complete(4000U).action == Ale2GLinkAction::linked);
        CHECK(alpha.is_linked());
        CHECK(alpha.peer() == std::string_view{"BRAVO"});
        const Ale2GLinkEvent acknowledged = bravo.on_frame(ack_frame, 4000U);
        CHECK(acknowledged.action == Ale2GLinkAction::linked);
        CHECK(bravo.is_linked());
        CHECK(bravo.peer() == std::string_view{"KG7HF"});
    }
    // --- THE CALLER ANSWERS IN ITS ACKNOWLEDGMENT (A.5.4.2) -----------------------
    // When WE call, the acknowledgment is the only leg left, so a peer that sets KA1 in its
    // RESPONSE can only be answered there. Regression scenario:
    // KM4CZU's response carried KA1 and our acknowledgment carried nothing.
    {
        Ale2GLinkStation alpha{};
        CHECK(alpha.configure("KG7HF").is_ok());
        CHECK(alpha.begin_call("BRAVO", 0U).has_value());
        std::ignore = alpha.on_transmit_complete(1000U); // arms the reply window; nothing to do but wait

        // What the application measured off their response, exactly as the station sets it
        // before handing the frame over.
        Ale2GLqaReport mine{};
        mine.ber = 6U;
        alpha.set_lqa_report(mine);

        // Their response: addressed to us, asking for a report, inviting our acknowledgment.
        Ale2GFrame response{};
        CHECK(response.add_address(Ale2GWordType::to, "KG7HF").is_ok());
        Ale2GLqaReport theirs{};
        theirs.report_requested = true;
        theirs.ber = 4U;
        theirs.sinad = 5U;
        CHECK(response.add_word(ale_build_lqa_word(theirs)).is_ok());
        CHECK(response.add_address(Ale2GWordType::tis, "BRAVO").is_ok());

        CHECK(alpha.on_frame(assemble(response), 2000U).action == Ale2GLinkAction::transmit);
        CHECK(alpha.state() == Ale2GLinkState::acknowledging);
        // we read their figures
        CHECK(alpha.has_peer_lqa_report());
        CHECK(alpha.peer_lqa_report().ber == 4U);
        CHECK(alpha.peer_lqa_report().sinad == 5U);

        bool answered = false;

        for (const std::uint32_t word : alpha.outgoing().words())
        {
            if (ale_is_lqa_word(word))
            {
                answered = true;
                CHECK(ale_lqa_word_report(word).ber == 6U);
                // KA1 clear: the handshake ends here, so asking back would ask for a frame
                // that can no longer arrive.
                CHECK(!ale_lqa_word_report(word).report_requested);
            }
        }

        CHECK(answered);
        CHECK(!alpha.lqa_report_owed()); // cleared by the frame that carried it
    }
    // --- THE VERSION AND CAPABILITIES FUNCTIONS (A.5.6.6, mandatory) ---------------
    // A call or a response asking 'v' 'c' 'q' gets a capabilities report in the handshake, and 'v' 's'
    // gets the version as an AMD message. The words are read off outgoing() and, for the report, decoded
    // the way a peer would.
    {
        // The words of what a station is about to send, as a vector so a case can search them.
        const auto sent = [](const Ale2GLinkStation& station) noexcept
        {
            std::vector<std::uint32_t> words{};

            for (const std::uint32_t word : station.outgoing().words())
            {
                words.push_back(word);
            }

            return words;
        };
        // The report a word list carries, if it carries one: the CMD word and the five words after it.
        const auto report_of = [](const std::vector<std::uint32_t>& words, Ale2GCapabilities& out) noexcept
        {
            for (std::size_t index = 0U; (index + ale_capabilities_report_words) <= words.size(); ++index)
            {
                if (ale_is_capabilities_report_word(words[index]))
                {
                    const Result<Ale2GCapabilities> decoded = ale_decode_capabilities_report(std::span<const std::uint32_t>{words.data() + index, ale_capabilities_report_words});
                    out = decoded.has_value() ? decoded.value() : Ale2GCapabilities{};
                    return decoded.has_value();
                }
            }

            return false;
        };
        // The AMD text a word list carries after a CMD word that is neither an LQA nor a 'v' word.
        const auto amd_of = [](const std::vector<std::uint32_t>& words) noexcept
        {
            std::string text{};

            for (std::size_t index = 0U; index < words.size(); ++index)
            {
                if ((ale_word_type(words[index]) == Ale2GWordType::cmd) && !ale_is_lqa_word(words[index]) && !ale_is_capabilities_report_word(words[index]))
                {
                    text += ale_word_character(words[index], 0U);
                    text += ale_word_character(words[index], 1U);
                    text += ale_word_character(words[index], 2U);

                    for (std::size_t next = index + 1U; (next < words.size()) && ((ale_word_type(words[next]) == Ale2GWordType::data) || (ale_word_type(words[next]) == Ale2GWordType::rep)); ++next)
                    {
                        text += ale_word_character(words[next], 0U);
                        text += ale_word_character(words[next], 1U);
                        text += ale_word_character(words[next], 2U);
                    }

                    return text;
                }
            }

            return text;
        };
        // A call to BRAVO from KG7HF carrying `words` as its message section.
        const auto call_with = [](std::span<const std::uint32_t> words) noexcept
        {
            Ale2GFrame call{};
            CHECK(call.add_address(Ale2GWordType::to, "BRAVO").is_ok());

            for (const std::uint32_t word : words)
            {
                CHECK(call.add_word(word).is_ok());
            }

            CHECK(call.add_address(Ale2GWordType::tis, "KG7HF").is_ok());
            return call;
        };

        // A station that sets nothing still answers, with what it can state for itself.
        {
            Ale2GLinkStation bravo{};
            CHECK(bravo.configure("BRAVO").is_ok());
            const std::array<std::uint32_t, 2U> asks{ale_build_capabilities_query_word(), ale_build_version_query_word(Ale2GVersionQuery{ale_version_component_firmware, ale_version_format_amd})};
            CHECK(bravo.on_frame(assemble(call_with(asks)), 1000U).action == Ale2GLinkAction::transmit);
            CHECK(!bravo.capabilities_report_owed()); // cleared by the frame that carried it
            CHECK(!bravo.version_report_owed());

            const std::vector<std::uint32_t> response = sent(bravo);
            Ale2GCapabilities reported{};
            CHECK(report_of(response, reported));
            CHECK(reported.protocols == ale_vap_accepting_amd);
            CHECK(reported.polling == ale_pp_lqa_report);
            CHECK(reported.activity_timeout == 5U); // Twa 30 s
            CHECK(reported.scan_rate == 0U);        // nothing the library can claim to know
            CHECK(amd_of(response).starts_with("MODEM-CORE ALE 2G"));
        }
        // What the application set is what goes out, verbatim; and the caller reads it back.
        {
            Ale2GLinkStation bravo{};
            CHECK(bravo.configure("BRAVO").is_ok());
            Ale2GCapabilities mine{};
            mine.scan_rate = 2U;
            mine.channels_scanned = 12U;
            mine.max_tune_time = 40U;
            mine.protocols = ale_vap_accepting_allcalls | ale_vap_accepting_amd | ale_vap_accepting_dtm;
            mine.time_exchange = ale_lpt_passive_acquisition;
            mine.scheduling = ale_sch_do_not_respond;
            bravo.set_capabilities(mine);
            CHECK(bravo.set_version_text("FW 1.2 HW A").is_ok());
            const std::array<std::uint32_t, 2U> asks{ale_build_version_query_word(Ale2GVersionQuery{}), ale_build_capabilities_query_word()};
            CHECK(bravo.on_frame(assemble(call_with(asks)), 1000U).action == Ale2GLinkAction::transmit);

            const std::vector<std::uint32_t> response = sent(bravo);
            Ale2GCapabilities reported{};
            CHECK(report_of(response, reported));
            CHECK(reported == mine);
            CHECK(amd_of(response).starts_with("FW 1.2 HW A"));

            // The caller's side: the response goes through the assembler and the report comes out of it.
            Ale2GLinkStation alpha{};
            CHECK(alpha.configure("KG7HF").is_ok());
            CHECK(alpha.begin_call("BRAVO", 0U).has_value());
            std::ignore = alpha.on_transmit_complete(500U);
            CHECK(alpha.on_frame(assemble(bravo.outgoing()), 2000U).action == Ale2GLinkAction::transmit);
            CHECK(alpha.has_peer_capabilities());
            CHECK(alpha.peer_capabilities() == mine);
        }
        // A call that asks nothing gets nothing extra, and nothing is invented for the caller.
        {
            Ale2GLinkStation bravo{};
            CHECK(bravo.configure("BRAVO").is_ok());
            CHECK(bravo.on_frame(assemble(call_with(std::span<const std::uint32_t>{})), 1000U).action == Ale2GLinkAction::transmit);
            const std::vector<std::uint32_t> response = sent(bravo);
            Ale2GCapabilities reported{};
            CHECK(!report_of(response, reported));
            CHECK(amd_of(response).empty());

            Ale2GLinkStation alpha{};
            CHECK(alpha.configure("KG7HF").is_ok());
            CHECK(alpha.begin_call("BRAVO", 0U).has_value());
            std::ignore = alpha.on_transmit_complete(500U);
            CHECK(alpha.on_frame(assemble(bravo.outgoing()), 2000U).action == Ale2GLinkAction::transmit);
            CHECK(!alpha.has_peer_capabilities());
        }
        // A version request that accepts only DTM or DBM is not answered as AMD; one that names no
        // format at all is.
        {
            Ale2GLinkStation bravo{};
            CHECK(bravo.configure("BRAVO").is_ok());
            const std::array<std::uint32_t, 1U> dtm_only{ale_build_version_query_word(Ale2GVersionQuery{ale_version_component_firmware, ale_version_format_dtm | ale_version_format_dbm})};
            CHECK(bravo.on_frame(assemble(call_with(dtm_only)), 1000U).action == Ale2GLinkAction::transmit);
            CHECK(amd_of(sent(bravo)).empty());
            CHECK(!bravo.version_report_owed());
        }
        {
            Ale2GLinkStation bravo{};
            CHECK(bravo.configure("BRAVO").is_ok());
            const std::array<std::uint32_t, 1U> any_format{ale_build_version_query_word(Ale2GVersionQuery{ale_version_component_firmware, 0U})};
            CHECK(bravo.on_frame(assemble(call_with(any_format)), 1000U).action == Ale2GLinkAction::transmit);
            CHECK(amd_of(sent(bravo)).starts_with("MODEM-CORE ALE 2G"));
        }
        // The LQA word, the report and the version ride in ONE message section, in that order.
        {
            Ale2GLinkStation bravo{};
            CHECK(bravo.configure("BRAVO").is_ok());
            Ale2GLqaReport mine{};
            mine.ber = 3U;
            bravo.set_lqa_report(mine);
            Ale2GLqaReport request{};
            request.report_requested = true;
            const std::array<std::uint32_t, 3U> asks{ale_build_lqa_word(request), ale_build_capabilities_query_word(), ale_build_version_query_word(Ale2GVersionQuery{})};
            CHECK(bravo.on_frame(assemble(call_with(asks)), 1000U).action == Ale2GLinkAction::transmit);
            const std::vector<std::uint32_t> response = sent(bravo);
            std::size_t lqa_at = response.size();
            std::size_t report_at = response.size();

            for (std::size_t index = 0U; index < response.size(); ++index)
            {
                if (ale_is_lqa_word(response[index]))
                {
                    lqa_at = index;
                }
                else if (ale_is_capabilities_report_word(response[index]))
                {
                    report_at = index;
                }
            }

            CHECK(lqa_at < report_at);
            CHECK(report_at < response.size());
            CHECK(ale_lqa_word_report(response[lqa_at]).ber == 3U);
            CHECK(amd_of(response).starts_with("MODEM-CORE ALE 2G"));
            CHECK(response.size() <= ale_max_frame_words);
        }
        // The worst case still fits a frame: 15-character addresses on both sides and a 90-character
        // version, with the LQA word and the report beside it.
        {
            Ale2GLinkStation bravo{};
            CHECK(bravo.configure("ABCDEFGHIJKLMNO").is_ok());
            const std::string version(90U, 'V');
            CHECK(bravo.set_version_text(version).is_ok());
            Ale2GFrame call{};
            CHECK(call.add_address(Ale2GWordType::to, "ABCDEFGHIJKLMNO").is_ok());
            Ale2GLqaReport request{};
            request.report_requested = true;
            CHECK(call.add_word(ale_build_lqa_word(request)).is_ok());
            CHECK(call.add_word(ale_build_capabilities_query_word()).is_ok());
            CHECK(call.add_word(ale_build_version_query_word(Ale2GVersionQuery{})).is_ok());
            CHECK(call.add_address(Ale2GWordType::tis, "PQRSTUVWXYZ0123").is_ok());
            CHECK(bravo.on_frame(assemble(call), 1000U).action == Ale2GLinkAction::transmit);
            const std::vector<std::uint32_t> response = sent(bravo);
            Ale2GCapabilities reported{};
            CHECK(report_of(response, reported));
            CHECK(amd_of(response).starts_with(version));
            CHECK(response.size() <= ale_max_frame_words);
        }
        // THE CALLER ANSWERS IN ITS ACKNOWLEDGMENT, like the LQA report: a response that asks gets the
        // answer on the leg that is left.
        {
            Ale2GLinkStation alpha{};
            CHECK(alpha.configure("KG7HF").is_ok());
            Ale2GCapabilities mine{};
            mine.channels_scanned = 7U;
            alpha.set_capabilities(mine);
            CHECK(alpha.begin_call("BRAVO", 0U).has_value());
            std::ignore = alpha.on_transmit_complete(500U);

            Ale2GFrame response{};
            CHECK(response.add_address(Ale2GWordType::to, "KG7HF").is_ok());
            CHECK(response.add_word(ale_build_capabilities_query_word()).is_ok());
            CHECK(response.add_address(Ale2GWordType::tis, "BRAVO").is_ok());
            CHECK(alpha.on_frame(assemble(response), 2000U).action == Ale2GLinkAction::transmit);
            Ale2GCapabilities reported{};
            CHECK(report_of(sent(alpha), reported));
            CHECK(reported == mine);
            CHECK(!alpha.capabilities_report_owed());
        }
        // A report that lost a word is not read: a field out of a damaged chain would state a capability
        // the peer never reported.
        {
            const std::array<std::uint32_t, ale_capabilities_report_words> report = ale_encode_capabilities_report(Ale2GCapabilities{});
            Ale2GFrame response{};
            CHECK(response.add_address(Ale2GWordType::to, "KG7HF").is_ok());

            for (std::size_t index = 0U; index < 4U; ++index) // CMD and three of the five DATA words
            {
                CHECK(response.add_word(report[index]).is_ok());
            }

            CHECK(response.add_address(Ale2GWordType::tis, "BRAVO").is_ok());
            Ale2GLinkStation alpha{};
            CHECK(alpha.configure("KG7HF").is_ok());
            CHECK(alpha.begin_call("BRAVO", 0U).has_value());
            std::ignore = alpha.on_transmit_complete(500U);
            std::ignore = alpha.on_frame(assemble(response), 2000U);
            CHECK(!alpha.has_peer_capabilities());
        }
        // The version text is checked: AMD characters only, and not empty.
        {
            Ale2GLinkStation bravo{};
            CHECK(bravo.configure("BRAVO").is_ok());
            CHECK(!bravo.set_version_text("").is_ok());
            CHECK(!bravo.set_version_text("lower case").is_ok());
            CHECK(!bravo.set_version_text(std::string(91U, 'V')).is_ok());
            CHECK(bravo.set_version_text(std::string(90U, 'V')).is_ok());
        }
    }
    // --- LINK TERMINATION ON THE AIR (A.5.5.3.5, the R3-04 gap) -------------------
    // release() is a LOCAL reset: it forgets the link here and leaves the peer still linked.
    // A station that never terminates stays linked until its process stops, and a linked
    // station scans nothing and sounds nothing - which is how this was noticed on the air.
    // A small helper, because three cases below all need a linked station.
    const auto linked_caller = [](Ale2GLinkStation& station) noexcept // assemble is a free function, nothing to capture
    {
        CHECK(station.configure("KG7HF").is_ok());
        CHECK(station.begin_call("BRAVO", 0U).has_value());
        std::ignore = station.on_transmit_complete(1000U);
        Ale2GFrame response{};
        CHECK(response.add_address(Ale2GWordType::to, "KG7HF").is_ok());
        CHECK(response.add_address(Ale2GWordType::tis, "BRAVO").is_ok());
        CHECK(station.on_frame(assemble(response), 2000U).action == Ale2GLinkAction::transmit);
        CHECK(station.on_transmit_complete(3000U).action == Ale2GLinkAction::linked);
        CHECK(station.is_linked());
    };
    {
        Ale2GLinkStation alpha{};
        linked_caller(alpha);

        const Result<Ale2GLinkEvent> ending = alpha.terminate_link();
        CHECK(ending.has_value());
        CHECK(ending.value().action == Ale2GLinkAction::transmit);
        // STILL LINKED while the terminator is on the air: releasing when it was merely queued
        // would let this station accept a fresh call before the peer had heard the ending.
        CHECK(alpha.is_linked());

        const std::span<const std::uint32_t> words = alpha.outgoing().words();
        CHECK(!words.empty());
        CHECK(::modem::m141::ale_word_type(words.front()) == Ale2GWordType::to);
        // THE CONCLUSION OPENS WITH TWAS AND CONTINUES IN DATA WORDS. KG7HF is 5 characters, so
        // it is TWAS[KG7] DATA[HF@] and the LAST word is a continuation - asserting on words.back()
        // is wrong for every address longer than three characters, which is most of them.
        bool concluded = false;

        for (const std::uint32_t word : words)
        {
            if (::modem::m141::ale_word_type(word) == Ale2GWordType::twas)
            {
                concluded = true;
            }
        }

        CHECK(concluded);

        for (const std::uint32_t word : words)
        {
            CHECK(!ale_is_lqa_word(word)); // a termination carries no orderwire
        }

        std::ignore = alpha.on_transmit_complete(4000U);
        CHECK(!alpha.is_linked()); // dropped once it has actually gone out
        CHECK(alpha.state() == Ale2GLinkState::idle);
    }
    // --- a termination from the PEER ends it too ---------------------------------
    {
        Ale2GLinkStation alpha{};
        linked_caller(alpha);

        Ale2GFrame ending{};
        CHECK(ending.add_address(Ale2GWordType::to, "KG7HF").is_ok());
        CHECK(ending.add_address(Ale2GWordType::twas, "BRAVO").is_ok());
        std::ignore = alpha.on_frame(assemble(ending), 5000U);
        CHECK(!alpha.is_linked());
        CHECK(alpha.state() == Ale2GLinkState::idle);
    }
    // --- a TWAS from a STRANGER does not end our link ----------------------------
    // An established link is not renegotiated by whatever else is on the channel.
    {
        Ale2GLinkStation alpha{};
        linked_caller(alpha);

        Ale2GFrame stranger{};
        CHECK(stranger.add_address(Ale2GWordType::to, "KG7HF").is_ok());
        CHECK(stranger.add_address(Ale2GWordType::twas, "OTHER").is_ok());
        std::ignore = alpha.on_frame(assemble(stranger), 5000U);
        CHECK(alpha.is_linked());
    }
    // --- terminate_link needs a link ---------------------------------------------
    {
        Ale2GLinkStation idle{};
        CHECK(idle.configure("KG7HF").is_ok());
        CHECK(!idle.terminate_link().has_value());
    }
    // --- THEIR INITIATION, END TO END: they call us asking for LQA, link, then hang up ---
    // The whole inbound direction in one exchange, because the pieces were only ever tested
    // one frame at a time. It also pins a real ambiguity: THEIR ACKNOWLEDGMENT AND THEIR
    // TERMINATION ARE THE SAME FRAME - TO us, concluded TWAS. Nothing in the words tells them
    // apart; only our state does. In awaiting_ack a TWAS LINKS, in linked the same TWAS ENDS it.
    // Get that wrong and a station either never links or never lets go.
    {
        Ale2GLinkStation us{};
        CHECK(us.configure("KG7HF").is_ok());

        // What we measured off their call, set before on_frame as the station does.
        Ale2GLqaReport mine{};
        mine.ber = ale_lqa_ber_code_for_votes(2U);
        us.set_lqa_report(mine);

        // THEIR CALL, asking for a report (KA1) and inviting our response.
        Ale2GFrame call{};
        CHECK(call.add_address(Ale2GWordType::to, "KG7HF").is_ok());
        Ale2GLqaReport request{};
        request.report_requested = true;
        request.ber = 9U;
        request.sinad = 14U;
        CHECK(call.add_word(ale_build_lqa_word(request)).is_ok());
        CHECK(call.add_address(Ale2GWordType::tis, "BRAVO").is_ok());

        CHECK(us.on_frame(assemble(call), 1000U).action == Ale2GLinkAction::transmit);
        CHECK(us.state() == Ale2GLinkState::responding);
        CHECK(us.peer() == std::string_view{"BRAVO"});
        // their figures reached us, not just their request bit
        CHECK(us.has_peer_lqa_report());
        CHECK(us.peer_lqa_report().ber == 9U);
        CHECK(us.peer_lqa_report().sinad == 14U);

        // OUR RESPONSE CARRIES THE REPORT THEY ASKED FOR.
        bool reported = false;

        for (const std::uint32_t word : us.outgoing().words())
        {
            if (ale_is_lqa_word(word))
            {
                reported = true;
                CHECK(ale_lqa_word_report(word).ber == ale_lqa_ber_code_for_votes(2U));
                CHECK(!ale_lqa_word_report(word).report_requested); // our KA1 is our own question
            }
        }

        CHECK(reported);
        CHECK(!us.lqa_report_owed()); // cleared by the frame that carried it
        std::ignore = us.on_transmit_complete(2000U);

        // THEIR ACKNOWLEDGMENT: TO us, concluded TWAS. This LINKS.
        Ale2GFrame ack{};
        CHECK(ack.add_address(Ale2GWordType::to, "KG7HF").is_ok());
        CHECK(ack.add_address(Ale2GWordType::twas, "BRAVO").is_ok());
        CHECK(us.on_frame(assemble(ack), 3000U).action == Ale2GLinkAction::linked);
        CHECK(us.is_linked());

        // THEIR TERMINATION: the SAME frame again. This ENDS it.
        Ale2GFrame ending{};
        CHECK(ending.add_address(Ale2GWordType::to, "KG7HF").is_ok());
        CHECK(ending.add_address(Ale2GWordType::twas, "BRAVO").is_ok());
        std::ignore = us.on_frame(assemble(ending), 4000U);
        CHECK(!us.is_linked());
        CHECK(us.state() == Ale2GLinkState::idle);

        // AND WE CAN TAKE THE NEXT ONE. The point of hanging up: a station that holds a dead
        // link answers nobody. A different caller, and nothing of BRAVO's exchange survives.
        Ale2GLqaReport next{};
        next.ber = 1U;
        us.set_lqa_report(next);
        Ale2GFrame again{};
        CHECK(again.add_address(Ale2GWordType::to, "KG7HF").is_ok());
        CHECK(again.add_address(Ale2GWordType::tis, "OTHER").is_ok());
        CHECK(us.on_frame(assemble(again), 5000U).action == Ale2GLinkAction::transmit);
        CHECK(us.peer() == std::string_view{"OTHER"});
        CHECK(!us.has_peer_lqa_report()); // BRAVO's figures do not leak into OTHER's exchange
    }
    // --- A RESPONSE WHOSE ADDRESS LOST ITS LAST WORD -
    // KM4CZU answered our call, carrying the LQA report we had asked for, and its destination
    // arrived as KG7 instead of KG7HF. A 4-6 character address travels as a lead word plus a
    // DATA continuation; lose the continuation and what is left is a 3-character address that
    // reads perfectly complete - no chain_broken, no truncation, nothing to test. The frame was
    // dropped without a word and the station sat in awaiting_response until the operator stopped
    // it. The response leg has no retry in A.5.5, so one lost word cost the whole link.
    {
        Ale2GLinkStation alpha{};
        CHECK(alpha.configure("KG7HF").is_ok());
        CHECK(alpha.begin_call("BRAVO", 0U).has_value());
        std::ignore = alpha.on_transmit_complete(1000U);

        Ale2GFrame response{};
        CHECK(response.add_address(Ale2GWordType::to, "KG7").is_ok()); // KG7HF, one word short
        CHECK(response.add_address(Ale2GWordType::tis, "BRAVO").is_ok());

        CHECK(alpha.on_frame(assemble(response), 2000U).action == Ale2GLinkAction::transmit);
        CHECK(alpha.state() == Ale2GLinkState::acknowledging);
        CHECK(alpha.on_transmit_complete(3000U).action == Ale2GLinkAction::linked);
        CHECK(alpha.is_linked());
    }
    // THE PEER IS WHAT MAKES THAT SAFE. The same truncated destination from a station we did
    // not call is still ignored: from_our_peer() stands in front of the relaxation at both call
    // sites, so it can never widen WHO we answer - only how much of our own address had to
    // survive the channel.
    {
        Ale2GLinkStation alpha{};
        CHECK(alpha.configure("KG7HF").is_ok());
        CHECK(alpha.begin_call("BRAVO", 0U).has_value());
        std::ignore = alpha.on_transmit_complete(1000U);

        Ale2GFrame intruder{};
        CHECK(intruder.add_address(Ale2GWordType::to, "KG7").is_ok());
        CHECK(intruder.add_address(Ale2GWordType::tis, "OTHER").is_ok());
        CHECK(alpha.on_frame(assemble(intruder), 2000U).action == Ale2GLinkAction::none);
        CHECK(alpha.state() == Ale2GLinkState::awaiting_response);
    }
    // A PREFIX OF SOMEBODY ELSE'S ADDRESS IS NOT OURS, whoever sends it.
    {
        Ale2GLinkStation alpha{};
        CHECK(alpha.configure("KG7HF").is_ok());
        CHECK(alpha.begin_call("BRAVO", 0U).has_value());
        std::ignore = alpha.on_transmit_complete(1000U);

        Ale2GFrame other{};
        CHECK(other.add_address(Ale2GWordType::to, "KG8").is_ok());
        CHECK(other.add_address(Ale2GWordType::tis, "BRAVO").is_ok());
        CHECK(alpha.on_frame(assemble(other), 2000U).action == Ale2GLinkAction::none);
        CHECK(alpha.state() == Ale2GLinkState::awaiting_response);
    }
    // AND NEITHER IS A PARTIAL WORD. Losing a word leaves a WHOLE number of words behind, so
    // KG7H cannot have come from losing one; accepting it would be accepting a different
    // station's address that merely starts like ours.
    {
        Ale2GLinkStation alpha{};
        CHECK(alpha.configure("KG7HF").is_ok());
        CHECK(alpha.begin_call("BRAVO", 0U).has_value());
        std::ignore = alpha.on_transmit_complete(1000U);

        Ale2GFrame partial{};
        CHECK(partial.add_address(Ale2GWordType::to, "KG7H").is_ok());
        CHECK(partial.add_address(Ale2GWordType::tis, "BRAVO").is_ok());
        CHECK(alpha.on_frame(assemble(partial), 2000U).action == Ale2GLinkAction::none);
        CHECK(alpha.state() == Ale2GLinkState::awaiting_response);
    }
    // THE ACKNOWLEDGMENT LEG TOO, where the CALLED station has even less recourse: it has
    // already transmitted its response and has nothing left to repeat.
    {
        Ale2GLinkStation bravo{};
        CHECK(bravo.configure("KG7HF").is_ok());

        Ale2GFrame call{};
        CHECK(call.add_address(Ale2GWordType::to, "KG7HF").is_ok());
        CHECK(call.add_address(Ale2GWordType::tis, "ALPHA").is_ok());
        CHECK(bravo.on_frame(assemble(call), 1000U).action == Ale2GLinkAction::transmit);
        std::ignore = bravo.on_transmit_complete(2000U);
        CHECK(bravo.state() == Ale2GLinkState::awaiting_ack);

        Ale2GFrame ack{};
        CHECK(ack.add_address(Ale2GWordType::to, "KG7").is_ok());
        CHECK(ack.add_address(Ale2GWordType::twas, "ALPHA").is_ok());
        CHECK(bravo.on_frame(assemble(ack), 3000U).action == Ale2GLinkAction::linked);
        CHECK(bravo.is_linked());
    }
    // AN IDLE STATION IS UNMOVED. The relaxation lives on the handshake legs only, where a
    // peer and a window of our own making already pin the exchange. A call to KG7 arriving out
    // of the blue is a call to KG7, and we are KG7HF.
    {
        Ale2GLinkStation us{};
        CHECK(us.configure("KG7HF").is_ok());

        Ale2GFrame call{};
        CHECK(call.add_address(Ale2GWordType::to, "KG7").is_ok());
        CHECK(call.add_address(Ale2GWordType::tis, "BRAVO").is_ok());
        CHECK(us.on_frame(assemble(call), 1000U).action == Ale2GLinkAction::none);
        CHECK(us.state() == Ale2GLinkState::idle);
    }
    // --- WE ASK: a call carries a CMD LQA word with KA1 set (A.5.4.2) --------------
    // The counterpart of the test below. Answering was implemented first because a station
    // on the air asked us and we said nothing; this is the half that lets us ask, which is
    // what makes a bidirectional LQA possible at all. The question and our own figures are
    // one word, so a station asks by setting report_requested on the report it would send.
    {
        Ale2GLinkStation station{};
        CHECK(station.configure("KG7HF").is_ok());
        Ale2GLqaReport ours{};
        ours.report_requested = true;
        ours.ber = ale_lqa_ber_code_for_votes(3U);
        ours.sinad = 9U;
        station.set_lqa_report(ours);

        const Result<Ale2GLinkEvent> call = station.begin_call("BRAVO", 0U);
        CHECK(call.has_value());
        CHECK(call.value().action == Ale2GLinkAction::transmit);

        const std::span<const std::uint32_t> words = station.outgoing().words();
        std::size_t at = words.size();

        for (std::size_t index = 0U; index < words.size(); ++index)
        {
            if (ale_is_lqa_word(words[index]))
            {
                at = index;
            }
        }

        CHECK(at < words.size());
        const Ale2GLqaReport asked = ale_lqa_word_report(words[at]);
        CHECK(asked.report_requested);                      // KA1: answer me
        CHECK(asked.ber == ale_lqa_ber_code_for_votes(3U)); // and our own figures ride along
        CHECK(asked.sinad == 9U);
        // A.5.6 PUTS THE MESSAGE SECTION BEFORE THE CONCLUSION, so the word after it opens the
        // conclusion. Past the conclusion the same word would be a different frame entirely.
        CHECK(at + 1U < words.size());
        CHECK(::modem::m141::ale_word_type(words[at + 1U]) == Ale2GWordType::tis);
    }
    // --- a station that does not ask sends a bare call ----------------------------
    // The default must be unchanged: every caller that existed before this could not ask, and
    // an unasked-for LQA word in a call is a request we never meant to make.
    {
        Ale2GLinkStation station{};
        CHECK(station.configure("KG7HF").is_ok());
        CHECK(station.begin_call("BRAVO", 0U).has_value());

        for (const std::uint32_t word : station.outgoing().words())
        {
            CHECK(!ale_is_lqa_word(word));
        }
    }
    // --- a message and an LQA request cannot share one message section ------------
    // Refused rather than resolved: dropping either one would send a call that looks like
    // what was asked for and is not.
    {
        Ale2GLinkStation station{};
        CHECK(station.configure("KG7HF").is_ok());
        Ale2GLqaReport ours{};
        ours.report_requested = true;
        station.set_lqa_report(ours);
        CHECK(!station.begin_call("BRAVO", 0U, "HELLO").has_value());
        // and the refusal leaves the station able to call properly afterwards
        CHECK(station.begin_call("BRAVO", 0U).has_value());
    }
    // --- WE LEARN: the peer's figures are kept, not discarded ---------------------
    // Before this they were decoded and thrown away - only the KA1 bit was ever read, so the
    // measurement a peer sent us reached nothing. Their numbers describe the OTHER direction,
    // how they hear US, which is why they are handed out separately from LQA memory.
    {
        Ale2GLinkStation station{};
        CHECK(station.configure("KG7HF").is_ok());

        Ale2GFrame reported{};
        CHECK(reported.add_address(Ale2GWordType::to, "KG7HF").is_ok());
        Ale2GLqaReport theirs{};
        theirs.ber = 2U;
        theirs.sinad = 21U;
        theirs.multipath = 3U;
        CHECK(reported.add_word(ale_build_lqa_word(theirs)).is_ok());
        CHECK(reported.add_address(Ale2GWordType::tis, "BRAVO").is_ok());
        std::ignore = station.on_frame(assemble(reported), 1000U);

        CHECK(station.has_peer_lqa_report());
        CHECK(station.peer_lqa_report().ber == 2U);
        CHECK(station.peer_lqa_report().sinad == 21U);
        CHECK(station.peer_lqa_report().multipath == 3U);
        CHECK(!station.peer_lqa_report().report_requested);
    }
    // --- and a frame with no report says so --------------------------------------
    {
        Ale2GLinkStation station{};
        CHECK(station.configure("KG7HF").is_ok());
        Ale2GFrame plain{};
        CHECK(plain.add_address(Ale2GWordType::to, "KG7HF").is_ok());
        CHECK(plain.add_address(Ale2GWordType::tis, "BRAVO").is_ok());
        std::ignore = station.on_frame(assemble(plain), 1000U);
        CHECK(!station.has_peer_lqa_report());
    }
    // --- A call asking for LQA is answered with an LQA report (A.5.4.2) -----------
    // "when the control bit KA1 is set to 1, the receiving station shall respond with an
    // LQA report in the handshake". Heard on the air before it was implemented: N5PWU
    // uses the observed over-air frame shape that must be accepted.
    {
        Ale2GLinkStation station{};
        CHECK(station.configure("KG7HF").is_ok());
        Ale2GLqaReport mine{};
        mine.ber = ale_lqa_ber_code_for_votes(4U);
        mine.sinad = 12U;
        station.set_lqa_report(mine);

        Ale2GFrame call{};
        CHECK(call.add_address(Ale2GWordType::to, "KG7HF").is_ok());
        Ale2GLqaReport request{};
        request.report_requested = true;
        CHECK(call.add_word(ale_build_lqa_word(request)).is_ok());
        CHECK(call.add_address(Ale2GWordType::tis, "BRAVO").is_ok());

        CHECK(station.on_frame(assemble(call), 1000U).action == Ale2GLinkAction::transmit);
        // Cleared by the response that carries it, so a later call cannot inherit it.
        CHECK(!station.lqa_report_owed());

        bool carried = false;

        for (const std::uint32_t word : station.outgoing().words())
        {
            if (ale_is_lqa_word(word))
            {
                carried = true;
                const Ale2GLqaReport sent = ale_lqa_word_report(word);
                CHECK(sent.ber == ale_lqa_ber_code_for_votes(4U));
                CHECK(sent.sinad == 12U);
                CHECK(sent.multipath == ale_lqa_mp_not_measured);
                // KA1 on OUR report is our own question, not an echo of theirs.
                CHECK(!sent.report_requested);
            }
        }

        CHECK(carried);
    }
    // --- a call that does NOT ask gets no report ----------------------------------
    {
        Ale2GLinkStation station{};
        CHECK(station.configure("KG7HF").is_ok());
        Ale2GLqaReport mine{};
        mine.ber = 7U;
        station.set_lqa_report(mine);

        Ale2GFrame call{};
        CHECK(call.add_address(Ale2GWordType::to, "KG7HF").is_ok());
        Ale2GLqaReport silent{};
        silent.report_requested = false;
        CHECK(call.add_word(ale_build_lqa_word(silent)).is_ok());
        CHECK(call.add_address(Ale2GWordType::tis, "BRAVO").is_ok());

        CHECK(station.on_frame(assemble(call), 1000U).action == Ale2GLinkAction::transmit);
        CHECK(!station.lqa_report_owed());

        for (const std::uint32_t word : station.outgoing().words())
        {
            CHECK(!ale_is_lqa_word(word));
        }
    }
    // --- somebody else's request does not arm ours --------------------------------
    // The flag is set from a frame addressed to us only. Otherwise a request overheard on
    // one channel would attach itself to the next handshake with a different station.
    {
        Ale2GLinkStation station{};
        CHECK(station.configure("KG7HF").is_ok());

        Ale2GFrame elsewhere{};
        CHECK(elsewhere.add_address(Ale2GWordType::to, "OTHER").is_ok());
        Ale2GLqaReport request{};
        request.report_requested = true;
        CHECK(elsewhere.add_word(ale_build_lqa_word(request)).is_ok());
        CHECK(elsewhere.add_address(Ale2GWordType::tis, "BRAVO").is_ok());

        CHECK(station.on_frame(assemble(elsewhere), 1000U).action == Ale2GLinkAction::none);
        CHECK(!station.lqa_report_owed());
    }
    // --- The conclusions each leg carries (A.5.2.3.3) ------------------------------
    {
        Ale2GLinkStation alpha{};
        CHECK(alpha.configure("KG7HF").is_ok());
        CHECK(alpha.begin_call("BRAVO", 0U).has_value());
        // The call invites an answer.
        const Ale2GReceivedFrame call_frame = assemble(alpha.outgoing());
        CHECK(call_frame.invites_response);
        CHECK(call_frame.destination()->view() == std::string_view{"BRAVO"});
        CHECK(call_frame.origin()->view() == std::string_view{"KG7HF"});
        Ale2GLinkStation bravo{};
        CHECK(bravo.configure("BRAVO").is_ok());
        CHECK(bravo.on_frame(call_frame, 0U).action == Ale2GLinkAction::transmit);
        // The response invites the acknowledgment, and carries no scanning call.
        const Ale2GReceivedFrame response_frame = assemble(bravo.outgoing());
        CHECK(response_frame.invites_response);
        // The leading call repeats the WHOLE caller address (Tlc = 2 Tc; A.5.8.2.2 names
        // AQC-ALE as the exception that sends it once), so the assembler collapses two
        // copies into one destination seen twice.
        CHECK(response_frame.destination()->repeats == 2U);
        std::ignore = bravo.on_transmit_complete(1000U);
        std::ignore = alpha.on_transmit_complete(1000U);
        CHECK(alpha.on_frame(response_frame, 1000U).action == Ale2GLinkAction::transmit);
        // The acknowledgment rejects one: the exchange is over.
        const Ale2GReceivedFrame ack_frame = assemble(alpha.outgoing());
        CHECK(!ack_frame.invites_response);
    }
    // --- THE LEADING CALL REPEATS WITH TO, AND A REP WOULD NOT MEAN A REPEAT -------
    // Figure A-30 draws the response as TO[SAM] TO[SAM] TIS[JOE]: the caller's address
    // twice, both led by TO. This locks the TO, because the group and star-net builders
    // turn a TO following a TO into a REP and that rule is group-only. A REP that follows a
    // single TO-led word with no word missing between them leads a NEW address (A.5.5.4.3.2),
    // so the assembler reads a REP repeat as a group call of two addresses, and the responder
    // would wait for a slot instead of answering at once. Both halves are asserted, so a later
    // tidy that "simplifies" the second TO into a REP fails here, with the reason written down.
    {
        Ale2GFrame correct{};
        CHECK(ale_build_reply(correct, "ABC", "XYZ", Ale2GWordType::tis).is_ok());
        const auto words = correct.words();
        CHECK(words.size() == 3U);
        CHECK(ale_word_type(words[0]) == Ale2GWordType::to);
        CHECK(ale_word_type(words[1]) == Ale2GWordType::to); // NOT rep: see above
        const Ale2GReceivedFrame good = assemble(correct);
        CHECK(good.destination() != nullptr);
        CHECK(good.destination()->view() == std::string_view{"ABC"});

        // The shape that was tried and rejected, kept as the counter-example.
        Ale2GFrame with_rep{};
        CHECK(with_rep.add_address(Ale2GWordType::to, "ABC").is_ok());
        CHECK(with_rep.add_address(Ale2GWordType::rep, "ABC").is_ok());
        CHECK(with_rep.add_address(Ale2GWordType::tis, "XYZ").is_ok());
        const Ale2GReceivedFrame broken = assemble(with_rep);
        CHECK(broken.destination() != nullptr);
        CHECK(broken.destination()->view() == std::string_view{"ABC"}); // NOT "ABCABC"
        // A REP that follows a single TO-led word with no word missing leads a new address
        // (A.5.5.4.3.2), so the assembler reads this frame as a group call of two addresses. A
        // responder would then wait for a slot instead of answering at once, which is just as wrong
        // for an individual response as a broken chain was.
        CHECK(broken.group_call);
        CHECK(broken.concluded); // the conclusion still lands
    }
    // --- STAY OFF THE AIR: a sounding must never be answered -----------------------
    // A sounding is a unilateral TWAS with no addressee (A.5.3). A station that answers
    // it transmits over every sounding on the channel.
    {
        Ale2GFrame sounding{};
        CHECK(ale_build_sounding(sounding, Ale2GWordType::twas, "BRAVO", 6U).is_ok());
        const Ale2GReceivedFrame frame = assemble(sounding);
        CHECK(frame.is_sounding());
        Ale2GLinkStation station{};
        CHECK(station.configure("KG7HF").is_ok());
        CHECK(station.on_frame(frame, 0U).action == Ale2GLinkAction::none);
        CHECK(station.state() == Ale2GLinkState::idle);
        CHECK(station.outgoing().word_count() == 0U);
    }
    // --- STAY OFF THE AIR: a TIS sounding is still not addressed to us ------------
    {
        Ale2GFrame sounding{};
        CHECK(ale_build_sounding(sounding, Ale2GWordType::tis, "BRAVO", 6U).is_ok());
        const Ale2GReceivedFrame frame = assemble(sounding);
        CHECK(frame.invites_response);         // TIS does invite - but there is no addressee
        CHECK(frame.destination() == nullptr); // which is the only reason this stays silent
        Ale2GLinkStation station{};
        CHECK(station.configure("KG7HF").is_ok());
        CHECK(station.on_frame(frame, 0U).action == Ale2GLinkAction::none);
        CHECK(station.state() == Ale2GLinkState::idle);
        CHECK(station.outgoing().word_count() == 0U);
    }
    // --- STAY OFF THE AIR: someone else's call ------------------------------------
    {
        Ale2GFrame call{};
        CHECK(ale_build_individual_call(call, "CHARLIE", "BRAVO", 3U, Ale2GWordType::tis).is_ok());
        const Ale2GReceivedFrame frame = assemble(call);
        Ale2GLinkStation station{};
        CHECK(station.configure("KG7HF").is_ok());
        CHECK(station.on_frame(frame, 0U).action == Ale2GLinkAction::none);
        CHECK(station.state() == Ale2GLinkState::idle);
    }
    // --- STAY OFF THE AIR: a call to us concluded TWAS ----------------------------
    // Addressed to us, but TWAS rejects responses (A.5.2.3.3).
    {
        Ale2GFrame call{};
        CHECK(ale_build_individual_call(call, "KG7HF", "BRAVO", 3U, Ale2GWordType::twas).is_ok());
        const Ale2GReceivedFrame frame = assemble(call);
        CHECK(frame.destination()->view() == std::string_view{"KG7HF"});
        CHECK(!frame.invites_response);
        Ale2GLinkStation station{};
        CHECK(station.configure("KG7HF").is_ok());
        CHECK(station.on_frame(frame, 0U).action == Ale2GLinkAction::none);
        CHECK(station.state() == Ale2GLinkState::idle);
    }
    // --- STAY OFF THE AIR: a call whose destination chain is broken ---------------
    // A call that merely STARTS like our address is not a call to us. Answering one
    // would put this station on the air for another station's exchange.
    {
        Ale2GFrameAssembler assembler{};
        std::size_t symbol = 100U;
        const auto feed = [&assembler, &symbol](std::uint32_t value) noexcept
        {
            Ale2GReceivedWord received{};
            received.word = value;
            received.symbol_index = symbol;
            symbol += ale_symbols_per_word;
            std::ignore = assembler.add(received);
        };
        // TO[KG7] then REP where DATA was due: the chain is broken at "KG7", which is a
        // prefix of our address KG7HF.
        feed(ale_pack_word(Ale2GWordType::to, 'K', 'G', '7'));
        feed(ale_pack_word(Ale2GWordType::rep, 'H', 'F', ale_address_fill));
        feed(ale_pack_word(Ale2GWordType::tis, 'B', 'R', 'A'));
        std::ignore = assembler.flush();
        Ale2GLinkStation station{};
        CHECK(station.configure("KG7HF").is_ok());
        CHECK(station.on_frame(assembler.completed(), 0U).action == Ale2GLinkAction::none);
        CHECK(station.state() == Ale2GLinkState::idle);
    }
    // --- AN ORIGIN CHAIN CUT AT THE END: the case no check can see -----------------
    // BRAVO's address is five characters, so its conclusion is TIS[BRA] + DATA[VO@].
    // Lose that trailing DATA to a fade with nothing after it and the alternation never
    // disagrees: chain_broken stays false and the element reports complete() for the
    // three characters "BRA". It is indistinguishable, from the words alone, from a
    // station whose address really is BRA.
    //
    // This is NOT created by the one-Trw completion rule - the old four-word rule reached
    // the same truncated frame, 1176 ms later. It is a property of the address chain.
    //
    // What must hold is that the truncation cannot make us accept the WRONG station: a
    // later genuine frame from BRAVO must not satisfy a peer adopted as "BRA".
    {
        Ale2GFrameAssembler assembler{};
        std::size_t symbol = 100U;
        const auto feed = [&assembler, &symbol](std::uint32_t value) noexcept
        {
            Ale2GReceivedWord received{};
            received.word = value;
            received.symbol_index = symbol;
            symbol += ale_symbols_per_word;
            std::ignore = assembler.add(received);
        };
        // A complete call to us, concluded by a TIS whose second address word never came.
        feed(ale_pack_word(Ale2GWordType::to, 'K', 'G', '7'));
        feed(ale_pack_word(Ale2GWordType::data, 'H', 'F', ale_address_fill));
        feed(ale_pack_word(Ale2GWordType::tis, 'B', 'R', 'A'));
        std::ignore = assembler.flush();

        const Ale2GReceivedFrame& truncated = assembler.completed();
        const Ale2GFrameElement* origin = truncated.origin();
        CHECK(origin != nullptr);
        // The point of the probe: it looks complete, and it is short.
        CHECK(origin->complete());
        CHECK(origin->view() == std::string_view{"BRA"});

        Ale2GLinkStation station{};
        CHECK(station.configure("KG7HF").is_ok());
        const Ale2GLinkEvent answered = station.on_frame(truncated, 0U);
        CHECK(answered.action == Ale2GLinkAction::transmit);
        CHECK(station.peer() == std::string_view{"BRA"});

        // Now the REAL BRAVO acknowledges, naming itself in full. It must not be taken for
        // the peer we adopted: an exact comparison is what keeps "BRA" from counting as
        // "BRAVO", and this is the assertion that locks it.
        Ale2GFrameAssembler second{};
        std::size_t ack_symbol = 100U;
        const auto feed_ack = [&second, &ack_symbol](std::uint32_t value) noexcept
        {
            Ale2GReceivedWord received{};
            received.word = value;
            received.symbol_index = ack_symbol;
            ack_symbol += ale_symbols_per_word;
            std::ignore = second.add(received);
        };
        feed_ack(ale_pack_word(Ale2GWordType::to, 'K', 'G', '7'));
        feed_ack(ale_pack_word(Ale2GWordType::data, 'H', 'F', ale_address_fill));
        feed_ack(ale_pack_word(Ale2GWordType::tis, 'B', 'R', 'A'));
        feed_ack(ale_pack_word(Ale2GWordType::data, 'V', 'O', ale_address_fill));
        std::ignore = second.flush();
        CHECK(second.completed().origin() != nullptr);
        CHECK(second.completed().origin()->view() == std::string_view{"BRAVO"});

        std::ignore = station.on_transmit_complete(0U);
        const Ale2GLinkEvent on_ack = station.on_frame(second.completed(), 0U);
        CHECK(on_ack.action != Ale2GLinkAction::linked);
        CHECK(!station.is_linked());
    }
    // --- Called by a station we cannot identify: reported, and not answered --------
    {
        Ale2GFrameAssembler assembler{};
        std::size_t symbol = 100U;
        const auto feed = [&assembler, &symbol](std::uint32_t value) noexcept
        {
            Ale2GReceivedWord received{};
            received.word = value;
            received.symbol_index = symbol;
            symbol += ale_symbols_per_word;
            std::ignore = assembler.add(received);
        };
        feed(ale_pack_word(Ale2GWordType::to, 'K', 'G', '7'));
        feed(ale_pack_word(Ale2GWordType::data, 'H', 'F', ale_address_fill));
        feed(ale_pack_word(Ale2GWordType::tis, 'B', 'R', 'A'));
        feed(ale_pack_word(Ale2GWordType::rep, 'V', 'O', ale_address_fill)); // DATA was due
        std::ignore = assembler.flush();
        Ale2GLinkStation station{};
        CHECK(station.configure("KG7HF").is_ok());
        const Ale2GLinkEvent event = station.on_frame(assembler.completed(), 0U);
        CHECK(event.action == Ale2GLinkAction::aborted);
        CHECK(event.abort_reason == Ale2GLinkAbort::unusable_address);
        CHECK(station.state() == Ale2GLinkState::idle);
    }
    // --- Nobody answers the call --------------------------------------------------
    {
        Ale2GLinkStation alpha{};
        CHECK(alpha.configure("KG7HF").is_ok());
        CHECK(alpha.begin_call("BRAVO", 0U).has_value());
        std::ignore = alpha.on_transmit_complete(1000U);
        CHECK(alpha.on_tick(1000U + ale_default_reply_window_ms - 1U).action == Ale2GLinkAction::none);
        CHECK(alpha.state() == Ale2GLinkState::awaiting_response);
        const Ale2GLinkEvent expired = alpha.on_tick(1000U + ale_default_reply_window_ms);
        CHECK(expired.action == Ale2GLinkAction::aborted);
        CHECK(expired.abort_reason == Ale2GLinkAbort::response_timeout);
        CHECK(alpha.state() == Ale2GLinkState::idle);
        CHECK(alpha.peer().empty());
    }
    // --- We answer, and the caller never acknowledges ------------------------------
    {
        Ale2GFrame call{};
        CHECK(ale_build_individual_call(call, "BRAVO", "KG7HF", 3U, Ale2GWordType::tis).is_ok());
        Ale2GLinkStation bravo{};
        CHECK(bravo.configure("BRAVO").is_ok());
        CHECK(bravo.on_frame(assemble(call), 0U).action == Ale2GLinkAction::transmit);
        std::ignore = bravo.on_transmit_complete(1000U);
        const Ale2GLinkEvent expired = bravo.on_tick(1000U + ale_default_reply_window_ms);
        CHECK(expired.action == Ale2GLinkAction::aborted);
        CHECK(expired.abort_reason == Ale2GLinkAbort::acknowledgment_timeout);
        CHECK(bravo.state() == Ale2GLinkState::idle);
    }
    // --- A response with the wrong conclusion aborts (A.5.5) ----------------------
    {
        Ale2GLinkStation alpha{};
        CHECK(alpha.configure("KG7HF").is_ok());
        CHECK(alpha.begin_call("BRAVO", 0U).has_value());
        std::ignore = alpha.on_transmit_complete(1000U);
        // BRAVO answers, but concludes TWAS - refusing the acknowledgment the handshake
        // requires.
        Ale2GFrame bad{};
        CHECK(ale_build_reply(bad, "KG7HF", "BRAVO", Ale2GWordType::twas).is_ok());
        const Ale2GLinkEvent event = alpha.on_frame(assemble(bad), 1500U);
        CHECK(event.action == Ale2GLinkAction::aborted);
        CHECK(event.abort_reason == Ale2GLinkAbort::wrong_conclusion);
        CHECK(alpha.state() == Ale2GLinkState::idle);
    }
    // --- A reply from the wrong station is ignored, not acted on -------------------
    {
        Ale2GLinkStation alpha{};
        CHECK(alpha.configure("KG7HF").is_ok());
        CHECK(alpha.begin_call("BRAVO", 0U).has_value());
        std::ignore = alpha.on_transmit_complete(1000U);
        Ale2GFrame interloper{};
        CHECK(ale_build_reply(interloper, "KG7HF", "CHARLIE", Ale2GWordType::tis).is_ok());
        CHECK(alpha.on_frame(assemble(interloper), 1500U).action == Ale2GLinkAction::none);
        CHECK(alpha.state() == Ale2GLinkState::awaiting_response); // still waiting for BRAVO
    }
    // A missed response gets one retry, with the same ACK window regardless of ticks
    // during TX. Exercise both a received ACK and an unanswered retry across clock wrap.
    for (const bool tick_during_tx : {false, true})
    {
        for (const bool acknowledge : {false, true})
        {
            test_response_retry(tick_during_tx, acknowledge, 0U);
            test_response_retry(tick_during_tx, acknowledge, 0xFFFFF000U);
        }
    }
    // Releasing while a retry awaits its ACK must restore the next exchange's allowance.
    // No enter_linked() or timeout reset may hide a missing release() reset here.
    {
        Ale2GFrame call{};
        CHECK(ale_build_individual_call(call, "BRAVO", "KG7HF", 3U, Ale2GWordType::tis).is_ok());
        const Ale2GReceivedFrame call_frame = assemble(call);
        Ale2GLinkStation bravo{};
        CHECK(bravo.configure("BRAVO").is_ok());
        CHECK(bravo.on_frame(call_frame, 0U).action == Ale2GLinkAction::transmit);
        std::ignore = bravo.on_transmit_complete(1000U);
        CHECK(bravo.on_frame(call_frame, 1500U).action == Ale2GLinkAction::transmit);
        std::ignore = bravo.on_transmit_complete(2500U);
        CHECK(bravo.state() == Ale2GLinkState::awaiting_ack);
        bravo.release();
        CHECK(bravo.state() == Ale2GLinkState::idle);
        CHECK(bravo.on_frame(call_frame, 3000U).action == Ale2GLinkAction::transmit);
        std::ignore = bravo.on_transmit_complete(4000U);
        CHECK(bravo.on_frame(call_frame, 4500U).action == Ale2GLinkAction::transmit);
        CHECK(bravo.state() == Ale2GLinkState::responding);
    }
    // --- The millisecond counter wraps, and the timeout still fires correctly ------
    // A free-running 32-bit millisecond timer wraps every 49.7 days. A plain
    // `now >= deadline` breaks across that boundary; the signed-difference comparison
    // does not. Worth locking, because the bug is invisible for seven weeks at a time.
    {
        constexpr std::uint32_t near_wrap = 0xFFFFF000U;
        Ale2GLinkStation alpha{};
        CHECK(alpha.configure("KG7HF").is_ok());
        CHECK(alpha.begin_call("BRAVO", near_wrap).has_value());
        std::ignore = alpha.on_transmit_complete(near_wrap);
        // The deadline is past the wrap: near_wrap + ~5 s overflows to a SMALL number.
        const std::uint32_t deadline = near_wrap + ale_default_reply_window_ms;
        CHECK(deadline < near_wrap); // the arithmetic really did wrap
        CHECK(alpha.on_tick(deadline - 1U).action == Ale2GLinkAction::none);
        CHECK(alpha.state() == Ale2GLinkState::awaiting_response);
        CHECK(alpha.on_tick(deadline).action == Ale2GLinkAction::aborted);
    }
    // --- The DEFAULT configuration against the three REAL budgets -----------------
    // This block previously asserted `call.duration_ms() <= ale_maximum_call_ms`, i.e.
    // that the whole frame fits in Tc = 12 Trw. That is not what Tc bounds. Table A-XV
    // (printed p.118) defines it as "Maximum call time limit, based on 12-word maximum,
    // whole addresses IN Tlc" - the address pass inside the LEADING call. The scanning
    // call is a separate term: Tcc = Tsc + Tlc, and Tsc must EXCEED the scan period.
    // Reading Tc as a whole-frame ceiling is what kept the old six-word default looking
    // conformant while it was a third of the length it needed to be.
    {
        Ale2GFrame call{};
        CHECK(ale_build_individual_call(call, "BRAVO", "KG7HF", ale_default_scanning_words, Ale2GWordType::tis).is_ok());
        // 1. Tc bounds the addressed part - leading call plus conclusion - not the
        //    scanning call that precedes it.
        CHECK(call.word_count() > ale_default_scanning_words);
        const std::size_t addressed_words = call.word_count() - ale_default_scanning_words;
        CHECK((addressed_words * ale_redundant_word_ms) <= ale_maximum_call_ms);
        // 2. A.5.2.5.1: the scanning call must outlast the scan period Ts = C x Tdrw.
        //    For the default five channels that is 3920 ms, and the standard's own
        //    worked example (A.5.3) says at least 12 Trw = 4704 ms.
        CHECK((ale_default_scanning_words * ale_redundant_word_ms) > ale_scan_period_ms(ale_default_scan_channels));
        CHECK(ale_default_scanning_words == 12U);
        CHECK((ale_default_scanning_words * ale_redundant_word_ms) == 4704U);
        // 3. A.4.2.3 caps the whole call at 23 redundant words.
        CHECK(call.word_count() <= ale_max_call_redundant_words);
        // The old reasoning, kept as a regression: sizing against the 200 ms minimum
        // DWELL instead of the 784 ms Tdrw gives six words for ten channels, which is
        // shorter than a five-channel scan period. It must never be the default again.
        CHECK(ale_scanning_call_words_for_channels(10U) > 6U);
        CHECK((6U * ale_redundant_word_ms) < ale_scan_period_ms(5U));
        // The limit is NOT universal, and the test says so rather than implying it: a
        // maximal 15-character address needs five words each way, so with the default
        // scanning call the frame runs past Tc. Recorded, not silently tolerated.
        Ale2GFrame longest{};
        CHECK(ale_build_individual_call(longest, "ABCDEFGHIJKLMNO", "ABCDEFGHIJKLMNO", ale_default_scanning_words, Ale2GWordType::tis).is_ok());
        CHECK(longest.duration_ms() > ale_maximum_call_ms);
    }
    // --- Guards on begin_call -----------------------------------------------------
    {
        Ale2GLinkStation unconfigured{};
        CHECK(!unconfigured.begin_call("BRAVO", 0U).has_value());
        Ale2GLinkStation station{};
        CHECK(!station.configure("").is_ok());
        CHECK(!station.configure("0123456789ABCDEFG").is_ok()); // past the 15-character limit
        CHECK(station.configure("KG7HF").is_ok());
        CHECK(!station.begin_call("", 0U).has_value());
        CHECK(station.begin_call("BRAVO", 0U).has_value());
        CHECK(!station.begin_call("CHARLIE", 0U).has_value()); // an exchange is in progress
        station.release();
        CHECK(station.state() == Ale2GLinkState::idle);
        CHECK(station.begin_call("CHARLIE", 0U).has_value());
    }
    // --- An established link is not renegotiated by channel traffic ---------------
    {
        Ale2GLinkStation bravo{};
        CHECK(bravo.configure("BRAVO").is_ok());
        Ale2GFrame call{};
        CHECK(ale_build_individual_call(call, "BRAVO", "KG7HF", 3U, Ale2GWordType::tis).is_ok());
        CHECK(bravo.on_frame(assemble(call), 0U).action == Ale2GLinkAction::transmit);
        std::ignore = bravo.on_transmit_complete(1000U);
        Ale2GFrame ack{};
        CHECK(ale_build_reply(ack, "BRAVO", "KG7HF", Ale2GWordType::twas).is_ok());
        CHECK(bravo.on_frame(assemble(ack), 1500U).action == Ale2GLinkAction::linked);
        CHECK(bravo.is_linked());
        Ale2GFrame other{};
        CHECK(ale_build_individual_call(other, "BRAVO", "CHARLIE", 3U, Ale2GWordType::tis).is_ok());
        CHECK(bravo.on_frame(assemble(other), 2000U).action == Ale2GLinkAction::none);
        CHECK(bravo.is_linked());
        CHECK(bravo.peer() == std::string_view{"KG7HF"});
    }
    // --- FULL STACK: two stations link through the real modem ---------------------
    // Every frame goes out as 48 kHz audio and comes back through ale_receive and the
    // frame assembler. This is the test that would catch a handshake that is correct on
    // paper but unreachable in practice.
    {
        Ale2GLinkStation alpha{};
        Ale2GLinkStation bravo{};
        CHECK(alpha.configure("KG7HF").is_ok());
        CHECK(bravo.configure("BRAVO").is_ok());
        const Result<Ale2GLinkEvent> call = alpha.begin_call("BRAVO", 0U);
        CHECK(call.has_value());
        const Ale2GReceivedFrame call_frame = transmit_and_receive(alpha.outgoing());
        CHECK(call_frame.concluded);
        CHECK(call_frame.destination() != nullptr);
        CHECK(call_frame.destination()->view() == std::string_view{"BRAVO"});
        CHECK(call_frame.origin()->view() == std::string_view{"KG7HF"});
        std::ignore = alpha.on_transmit_complete(5000U);
        CHECK(bravo.on_frame(call_frame, 5000U).action == Ale2GLinkAction::transmit);
        const Ale2GReceivedFrame response_frame = transmit_and_receive(bravo.outgoing());
        CHECK(response_frame.destination()->view() == std::string_view{"KG7HF"});
        CHECK(response_frame.origin()->view() == std::string_view{"BRAVO"});
        std::ignore = bravo.on_transmit_complete(8000U);
        CHECK(alpha.on_frame(response_frame, 8000U).action == Ale2GLinkAction::transmit);
        const Ale2GReceivedFrame ack_frame = transmit_and_receive(alpha.outgoing());
        CHECK(!ack_frame.invites_response);
        CHECK(alpha.on_transmit_complete(11000U).action == Ale2GLinkAction::linked);
        CHECK(bravo.on_frame(ack_frame, 11000U).action == Ale2GLinkAction::linked);
        CHECK(alpha.is_linked());
        CHECK(bravo.is_linked());
        CHECK(alpha.peer() == std::string_view{"BRAVO"});
        CHECK(bravo.peer() == std::string_view{"KG7HF"});
    }
    // --- A call to one of our ADDITIONAL own addresses is answered, as that address ---
    // A station may hold several of its own callsigns (A.5.2.4.10). A call to any of them
    // links, and the response identifies as the address that was CALLED - so the caller
    // links to the address it dialled, not to some other name.
    {
        Ale2GLinkStation station{};
        CHECK(station.configure("KG7HF").is_ok());
        CHECK(station.add_self_address("ALPHA").is_ok());
        Ale2GFrame call{};
        CHECK(ale_build_individual_call(call, "ALPHA", "BRAVO", 3U, Ale2GWordType::tis).is_ok());
        const Ale2GLinkEvent heard = station.on_frame(assemble(call), 0U);
        CHECK(heard.action == Ale2GLinkAction::transmit);
        CHECK(station.state() == Ale2GLinkState::responding);
        CHECK(station.peer() == std::string_view{"BRAVO"});
        const Ale2GReceivedFrame response = assemble(station.outgoing());
        CHECK(response.origin()->view() == std::string_view{"ALPHA"}); // not the primary KG7HF
        // The handshake completes on ALPHA: the ack is addressed to ALPHA, and links us.
        std::ignore = station.on_transmit_complete(1000U);
        CHECK(station.state() == Ale2GLinkState::awaiting_ack);
        Ale2GFrame ack{};
        CHECK(ale_build_reply(ack, "ALPHA", "BRAVO", Ale2GWordType::twas).is_ok());
        CHECK(station.on_frame(assemble(ack), 1500U).action == Ale2GLinkAction::linked);
        CHECK(station.is_linked());
        CHECK(station.peer() == std::string_view{"BRAVO"});
    }
    // --- Adding a second address does not disturb the primary handshake ---------------
    {
        Ale2GLinkStation station{};
        CHECK(station.configure("KG7HF").is_ok());
        CHECK(station.add_self_address("ALPHA").is_ok());
        Ale2GFrame call{};
        CHECK(ale_build_individual_call(call, "KG7HF", "BRAVO", 3U, Ale2GWordType::tis).is_ok());
        const Ale2GReceivedFrame frame = assemble(call);
        CHECK(station.on_frame(frame, 0U).action == Ale2GLinkAction::transmit);
        CHECK(assemble(station.outgoing()).origin()->view() == std::string_view{"KG7HF"});
    }
    // --- A wildcard call that matches us gets a slotted (random-slot) response (A.5.5.4.6) -----
    // A.5.5.4.6 routes a wildcard call's TIS responses through the AnyCall protocol: a random
    // slot, answering as our own address (never the wildcard). One-word caller here, so our
    // two-word KG7HF fits the response envelope.
    {
        Ale2GLinkStation station{};
        CHECK(station.configure("KG7HF").is_ok());
        station.seed_random(12345U);
        Ale2GFrame call{};
        CHECK(ale_build_individual_call(call, "KG7H?", "BOB", 3U, Ale2GWordType::tis).is_ok());
        const Ale2GReceivedFrame frame = assemble(call);
        CHECK(frame.destination()->view() == std::string_view{"KG7H?"});
        CHECK(station.on_frame(frame, 0U).action == Ale2GLinkAction::none);
        CHECK(station.state() == Ale2GLinkState::awaiting_slot);
        CHECK(station.peer() == std::string_view{"BOB"});
        // The random slot is 1..16, so the wait is within [1,16] * 20 Tw.
        const std::uint32_t min_ms = ale_tw_to_ms(ale_anycall_slot_wait_tw(1U, ale_anycall_slot_width_tw));
        const std::uint32_t max_ms = ale_tw_to_ms(ale_anycall_slot_wait_tw(ale_anycall_slots, ale_anycall_slot_width_tw));
        CHECK(station.on_tick(min_ms - 1U).action == Ale2GLinkAction::none); // slot >= 1
        CHECK(station.on_tick(max_ms).action == Ale2GLinkAction::transmit);  // slot <= 16
        // The response goes out as our own address, to the caller - the wildcard is never sent.
        const Ale2GReceivedFrame response = assemble(station.outgoing());
        CHECK(response.origin()->view() == std::string_view{"KG7HF"});
        CHECK(response.destination()->view() == std::string_view{"BOB"});
    }
    // --- An AllCall is recognised, never answered, and reported as stop-and-listen (A.5.5.4.4) ---
    // "An AllCall requests all stations hearing it to stop and listen, but not respond." The
    // station signals stop_and_listen so the caller can receive the broadcast, records the
    // broadcaster as the peer, stays off the air, and does not link.
    {
        Ale2GLinkStation station{};
        CHECK(station.configure("KG7HF").is_ok());
        Ale2GFrame call{};
        CHECK(ale_build_individual_call(call, ale_global_allcall_address, "BRAVO", 3U, Ale2GWordType::tis).is_ok());
        const Ale2GLinkEvent event = station.on_frame(assemble(call), 0U);
        CHECK(event.action == Ale2GLinkAction::stop_and_listen);
        CHECK(station.peer() == std::string_view{"BRAVO"}); // the broadcaster is recorded
        CHECK(station.state() == Ale2GLinkState::idle);     // recognised, but no link and no slot
        CHECK(station.outgoing().word_count() == 0U);       // and never answered
    }
    // --- An AllCall from an address too long to hold: still received and never answered, and ----
    // peer() is EMPTY with the reason unusable_address - it does not go on naming the broadcaster
    // heard before.
    {
        Ale2GLinkStation station{};
        CHECK(station.configure("KG7HF").is_ok());
        Ale2GFrame first{};
        CHECK(ale_build_individual_call(first, ale_global_allcall_address, "BRAVO", 3U, Ale2GWordType::tis).is_ok());
        CHECK(station.on_frame(assemble(first), 0U).action == Ale2GLinkAction::stop_and_listen);
        CHECK(station.peer() == std::string_view{"BRAVO"});
        Ale2GFrame call{};
        CHECK(build_long_origin(call, ale_global_allcall_address));
        const Ale2GReceivedFrame heard = assemble(call);
        CHECK(heard.origin()->complete() && (heard.origin()->view().size() == 21U));
        const Ale2GLinkEvent event = station.on_frame(heard, 1000U);
        CHECK(event.action == Ale2GLinkAction::stop_and_listen);
        CHECK(event.abort_reason == Ale2GLinkAbort::unusable_address);
        CHECK(station.peer().empty());
        CHECK(station.state() == Ale2GLinkState::idle);
        CHECK(station.outgoing().word_count() == 0U);
    }
    // --- A selective AllCall stops-and-listens only the stations whose suffix it names ----------
    // @F@ selects addresses ending in 'F' (A.5.2.4.7); a TWAS AllCall still stops-and-listens
    // (it is addressed, unlike a sounding). A station whose suffix does not match ignores it.
    {
        Ale2GLinkStation match{};
        CHECK(match.configure("KG7HF").is_ok()); // ends in 'F'
        Ale2GFrame call{};
        CHECK(ale_build_individual_call(call, "@F@", "BRAVO", 3U, Ale2GWordType::twas).is_ok());
        CHECK(match.on_frame(assemble(call), 0U).action == Ale2GLinkAction::stop_and_listen);
        CHECK(match.outgoing().word_count() == 0U);

        Ale2GLinkStation miss{};
        CHECK(miss.configure("KG7HA").is_ok()); // ends in 'A', not 'F'
        Ale2GFrame other{};
        CHECK(ale_build_individual_call(other, "@F@", "BRAVO", 3U, Ale2GWordType::twas).is_ok());
        CHECK(miss.on_frame(assemble(other), 0U).action == Ale2GLinkAction::none);
    }
    // --- Caller-side AnyCall: broadcast, collect a slotted reply, acknowledge, link (A.5.5.4.5) --
    {
        Ale2GLinkStation sam{};
        CHECK(sam.configure("SAM").is_ok());
        // Originating an AnyCall is a one-to-many caller flow: no single peer up front.
        const Result<Ale2GLinkEvent> call = sam.begin_call(ale_global_anycall_address, 0U);
        CHECK(call.has_value());
        CHECK(call.value().action == Ale2GLinkAction::transmit);
        CHECK(sam.state() == Ale2GLinkState::calling);
        CHECK(sam.peer().empty());
        CHECK(assemble(sam.outgoing()).destination()->view() == std::string_view{"@@?"}); // an AnyCall on the air
        // Sent - now collect slotted replies until Twrn.
        CHECK(sam.on_transmit_complete(1000U).action == Ale2GLinkAction::none);
        CHECK(sam.state() == Ale2GLinkState::awaiting_replies);
        // Responder JOE replies in its slot (TO[SAM] TIS[JOE]); we keep it as the one to ack.
        Ale2GFrame reply{};
        CHECK(ale_build_reply(reply, "SAM", "JOE", Ale2GWordType::tis).is_ok());
        CHECK(sam.on_frame(assemble(reply), 2000U).action == Ale2GLinkAction::none);
        CHECK(sam.peer() == std::string_view{"JOE"});
        // Nothing fires before Twrn; at Twrn the acknowledgment goes out.
        const std::uint32_t twrn = ale_tw_to_ms(ale_anycall_slot_wait_tw(ale_anycall_slots + 1U, ale_anycall_slot_width_tw));
        CHECK(sam.on_tick(1000U + twrn - 1U).action == Ale2GLinkAction::none);
        CHECK(sam.state() == Ale2GLinkState::awaiting_replies);
        const Ale2GLinkEvent fire = sam.on_tick(1000U + twrn);
        CHECK(fire.action == Ale2GLinkAction::transmit);
        CHECK(sam.state() == Ale2GLinkState::acknowledging);
        // The ack names JOE, concluded TIS to maintain the link (A.5.5.4.5).
        const Ale2GReceivedFrame ack = assemble(sam.outgoing());
        CHECK(ack.destination()->view() == std::string_view{"JOE"});
        CHECK(ack.origin()->view() == std::string_view{"SAM"});
        CHECK(ack.invites_response);
        CHECK(sam.on_transmit_complete(1000U + twrn + 500U).action == Ale2GLinkAction::linked);
        CHECK(sam.is_linked());
    }
    // --- Caller-side AnyCall: a responder address too long to hold is reported as it is heard ---
    // and left out of the acknowledged subset; with nobody else to acknowledge, the call aborts
    // with unusable_address at Twrn (somebody answered - not a response timeout).
    {
        Ale2GLinkStation sam{};
        CHECK(sam.configure("SAM").is_ok());
        CHECK(sam.begin_call(ale_global_anycall_address, 0U).has_value());
        CHECK(sam.on_transmit_complete(1000U).action == Ale2GLinkAction::none);
        Ale2GFrame reply{};
        CHECK(build_long_origin(reply, "SAM"));
        const Ale2GLinkEvent heard = sam.on_frame(assemble(reply), 2000U);
        CHECK(heard.action == Ale2GLinkAction::none);
        CHECK(heard.abort_reason == Ale2GLinkAbort::unusable_address);
        CHECK(sam.peer().empty());
        CHECK(sam.state() == Ale2GLinkState::awaiting_replies);
        const std::uint32_t twrn = ale_tw_to_ms(ale_anycall_slot_wait_tw(ale_anycall_slots + 1U, ale_anycall_slot_width_tw));
        const Ale2GLinkEvent fire = sam.on_tick(1000U + twrn);
        CHECK(fire.action == Ale2GLinkAction::aborted);
        CHECK(fire.abort_reason == Ale2GLinkAbort::unusable_address);
        CHECK(sam.state() == Ale2GLinkState::idle);
    }
    // --- Caller-side AnyCall: several responders get ONE group acknowledgment (A.5.5.4.5) ------
    {
        Ale2GLinkStation sam{};
        CHECK(sam.configure("SAM").is_ok());
        CHECK(sam.begin_call(ale_global_anycall_address, 0U).has_value());
        CHECK(sam.on_transmit_complete(1000U).action == Ale2GLinkAction::none);
        CHECK(sam.state() == Ale2GLinkState::awaiting_replies);
        // Two responders answer in their slots. Both are collected; peer() tracks the first heard.
        Ale2GFrame joe{};
        CHECK(ale_build_reply(joe, "SAM", "JOE", Ale2GWordType::tis).is_ok());
        CHECK(sam.on_frame(assemble(joe), 2000U).action == Ale2GLinkAction::none);
        CHECK(sam.peer() == std::string_view{"JOE"});
        Ale2GFrame max{};
        CHECK(ale_build_reply(max, "SAM", "MAX", Ale2GWordType::tis).is_ok());
        CHECK(sam.on_frame(assemble(max), 2100U).action == Ale2GLinkAction::none);
        CHECK(sam.state() == Ale2GLinkState::awaiting_replies);
        // A re-heard responder is not collected twice: JOE again changes nothing.
        CHECK(sam.on_frame(assemble(joe), 2200U).action == Ale2GLinkAction::none);
        // At Twrn the acknowledgment fires as a GROUP reply naming both, concluded TIS.
        const std::uint32_t twrn = ale_tw_to_ms(ale_anycall_slot_wait_tw(ale_anycall_slots + 1U, ale_anycall_slot_width_tw));
        const Ale2GLinkEvent fire = sam.on_tick(1000U + twrn);
        CHECK(fire.action == Ale2GLinkAction::transmit);
        CHECK(sam.state() == Ale2GLinkState::acknowledging);
        // The station's ack is exactly the group reply for the collected subset {JOE, MAX} - not the
        // individual Tlrw reply to one of them (that would double word[0] instead of naming MAX).
        Ale2GFrame expected{};
        const std::array<std::string_view, 2U> subset{"JOE", "MAX"};
        CHECK(ale_build_group_reply(expected, std::span<const std::string_view>{subset}, "SAM", Ale2GWordType::tis).is_ok());
        const auto sent = sam.outgoing().words();
        const auto want = expected.words();
        CHECK(sent.size() == want.size());
        CHECK(sent.size() == 5U); // [TO JOE][REP MAX] twice, then [TIS SAM]: the call's own syntax (A.5.5.4.3.6)
        bool identical = sent.size() == want.size();
        for (std::size_t index = 0U; identical && (index < sent.size()); ++index)
        {
            identical = sent[index] == want[index];
        }
        CHECK(identical);
        // The on-air frame reassembles as a GROUP frame whose members are BOTH JOE and MAX, so each
        // responder can find itself in the acknowledgment. It carries no THRU; the assembler reads the
        // REP-led MAX as a new member because no word is missing before it.
        const Ale2GReceivedFrame ack = assemble(sam.outgoing());
        CHECK(ack.group_call);
        std::array<const Ale2GFrameElement*, 4U> members{};
        const std::size_t member_count = ack.group_members(std::span<const Ale2GFrameElement*>{members});
        CHECK(member_count == 2U);
        CHECK(members[0]->view() == std::string_view{"JOE"});
        CHECK(members[1]->view() == std::string_view{"MAX"});
        CHECK(sam.on_transmit_complete(1000U + twrn + 500U).action == Ale2GLinkAction::linked);
        CHECK(sam.is_linked());
    }
    // --- Caller-side AnyCall with no reply times out at Twrn like an unanswered call -----------
    {
        Ale2GLinkStation sam{};
        CHECK(sam.configure("SAM").is_ok());
        CHECK(sam.begin_call(ale_global_anycall_address, 0U).has_value());
        CHECK(sam.on_transmit_complete(1000U).action == Ale2GLinkAction::none);
        CHECK(sam.state() == Ale2GLinkState::awaiting_replies);
        const std::uint32_t twrn = ale_tw_to_ms(ale_anycall_slot_wait_tw(ale_anycall_slots + 1U, ale_anycall_slot_width_tw));
        const Ale2GLinkEvent timeout = sam.on_tick(1000U + twrn);
        CHECK(timeout.action == Ale2GLinkAction::aborted);
        CHECK(timeout.abort_reason == Ale2GLinkAbort::response_timeout);
        CHECK(sam.state() == Ale2GLinkState::idle);
    }
    // --- Caller-side net call: broadcast to the net, collect a member reply, ack the NET, link --
    // A.5.5.4.2.1/.2.3: the call is individual-call-shaped to the net address; members answer in
    // their slots; the caller acknowledges the NET address (not each member), TIS to link.
    {
        Ale2GLinkStation sam{};
        CHECK(sam.configure("SAM").is_ok());
        const Result<Ale2GLinkEvent> call = sam.begin_net_call("NET1", 1U, 0U);
        CHECK(call.has_value());
        CHECK(call.value().action == Ale2GLinkAction::transmit);
        CHECK(sam.state() == Ale2GLinkState::calling);
        CHECK(sam.peer() == std::string_view{"NET1"}); // the net is the peer we will acknowledge
        CHECK(assemble(sam.outgoing()).destination()->view() == std::string_view{"NET1"});
        CHECK(sam.on_transmit_complete(1000U).action == Ale2GLinkAction::none);
        CHECK(sam.state() == Ale2GLinkState::awaiting_replies);
        // Member ABC answers SAM in its slot (TO[SAM] TIS[ABC]).
        Ale2GFrame reply{};
        CHECK(ale_build_reply(reply, "SAM", "ABC", Ale2GWordType::tis).is_ok());
        CHECK(sam.on_frame(assemble(reply), 1500U).action == Ale2GLinkAction::none);
        CHECK(sam.peer() == std::string_view{"NET1"}); // peer stays the net, not the member
        const std::uint32_t twrn = ale_tw_to_ms(ale_wait_for_reply_tw_uniform(1U, 1U, 0U, 1U));
        const Ale2GLinkEvent fire = sam.on_tick(1000U + twrn);
        CHECK(fire.action == Ale2GLinkAction::transmit);
        CHECK(sam.state() == Ale2GLinkState::acknowledging);
        // The acknowledgment names the NET address (A.5.5.4.2.3), concluded TIS to link.
        const Ale2GReceivedFrame ack = assemble(sam.outgoing());
        CHECK(ack.destination()->view() == std::string_view{"NET1"});
        CHECK(ack.origin()->view() == std::string_view{"SAM"});
        CHECK(ack.invites_response);
        CHECK(sam.on_transmit_complete(1000U + twrn + 500U).action == Ale2GLinkAction::linked);
        CHECK(sam.is_linked());
        CHECK(sam.peer() == std::string_view{"NET1"});
    }
    // --- An AnyCall is answered in a random slot, then links on the ack (A.5.5.4.5) -----------
    {
        Ale2GLinkStation station{};
        CHECK(station.configure("KG7HF").is_ok());
        station.seed_random(777U);
        Ale2GFrame call{};
        CHECK(ale_build_anycall(call, ale_global_anycall_address, "BOB", 3U, Ale2GWordType::tis).is_ok());
        CHECK(station.on_frame(assemble(call), 0U).action == Ale2GLinkAction::none);
        CHECK(station.state() == Ale2GLinkState::awaiting_slot);
        const std::uint32_t max_ms = ale_tw_to_ms(ale_anycall_slot_wait_tw(ale_anycall_slots, ale_anycall_slot_width_tw));
        CHECK(station.on_tick(max_ms).action == Ale2GLinkAction::transmit);
        CHECK(assemble(station.outgoing()).origin()->view() == std::string_view{"KG7HF"});
        std::ignore = station.on_transmit_complete(max_ms);
        CHECK(station.state() == Ale2GLinkState::awaiting_ack);
        // A TIS acknowledgment keeps the link (A.5.5.4.5).
        Ale2GFrame ack{};
        CHECK(ale_build_reply(ack, "KG7HF", "BOB", Ale2GWordType::tis).is_ok());
        CHECK(station.on_frame(assemble(ack), max_ms + 100U).action == Ale2GLinkAction::linked);
        CHECK(station.is_linked());
    }
    // --- An AnyCall responder stays silent when its own address will not fit the envelope ------
    // A.5.5.4.5: a responder self address must be <= 5 words minus twice the caller's. A two-word
    // caller leaves room for only a one-word responder, so our two-word KG7HF cannot answer.
    {
        Ale2GLinkStation station{};
        CHECK(station.configure("KG7HF").is_ok()); // two words
        Ale2GFrame call{};
        CHECK(ale_build_anycall(call, ale_global_anycall_address, "BRAVO", 3U, Ale2GWordType::tis).is_ok());
        CHECK(station.on_frame(assemble(call), 0U).action == Ale2GLinkAction::none);
        CHECK(station.state() == Ale2GLinkState::idle); // recognised, but too long to respond
    }
    // --- Group responder slots follow Figure A-35 (A.5.5.4.3.4, A.5.5.4.3.7) ------------------
    // JOE calls BOB, EDGAR, SAMUEL, in that order on the air. A responder's slot is 1 plus the
    // number of addresses AFTER its own in the leading call, so SAMUEL, the last address, answers
    // first. The standard works the numbers (A.5.5.4.3.7): SAMUEL Tswt = 14 Tw, EDGAR 14 + 17 = 31
    // Tw, BOB 48 Tw, and JOE acknowledges after 62 Tw. The expected values are the standard's
    // literals, not a call to the slot arithmetic that the code under test also uses.
    {
        struct Responder
        {
            std::string_view name;
            std::size_t slot_wait_tw;
        };

        const std::array<Responder, 3U> responders{{{"SAMUEL", 14U}, {"EDGAR", 31U}, {"BOB", 48U}}};
        const std::array<std::string_view, 3U> group{"BOB", "EDGAR", "SAMUEL"};
        Ale2GFrame call{};
        CHECK(ale_build_group_call(call, std::span<const std::string_view>{group}, "JOE", 6U, Ale2GWordType::tis).is_ok());
        const Ale2GReceivedFrame heard = assemble(call);
        CHECK(heard.group_call);

        for (const Responder& responder : responders)
        {
            Ale2GLinkStation station{};
            CHECK(station.configure(responder.name).is_ok());
            // Recognised as a member: the slotted response is set up, nothing on the air yet.
            CHECK(station.on_frame(heard, 1000U).action == Ale2GLinkAction::none);
            CHECK(station.state() == Ale2GLinkState::awaiting_slot);
            CHECK(station.peer() == std::string_view{"JOE"});
            const std::uint32_t slot_wait = ale_tw_to_ms(responder.slot_wait_tw);
            CHECK(station.on_tick(1000U + slot_wait - 1U).action == Ale2GLinkAction::none);
            CHECK(station.state() == Ale2GLinkState::awaiting_slot);
            const Ale2GLinkEvent fire = station.on_tick(1000U + slot_wait);
            CHECK(fire.action == Ale2GLinkAction::transmit);
            CHECK(station.state() == Ale2GLinkState::responding);
            // The response addresses the caller, as the member (concluded TIS to link).
            const Ale2GReceivedFrame response = assemble(station.outgoing());
            CHECK(response.destination()->view() == std::string_view{"JOE"});
            CHECK(response.origin()->view() == responder.name);
            CHECK(response.invites_response);
        }

        // JOE's own wait before the acknowledgment is Tswt(NS + 1) = 62 Tw: one more slot after BOB's.
        const std::array<std::size_t, 3U> slot_order_words{2U, 2U, 1U}; // SAMUEL, EDGAR, BOB
        CHECK(ale_slot_wait_tw(4U, 1U, 0U, std::span<const std::size_t>{slot_order_words}) == 62U);
    }
    // --- Group responder: EDGAR links on the acknowledgment (A.5.5.4.3.6) ----------------------
    {
        Ale2GLinkStation edgar{};
        CHECK(edgar.configure("EDGAR").is_ok());
        const std::array<std::string_view, 3U> group{"BOB", "EDGAR", "SAMUEL"};
        Ale2GFrame call{};
        CHECK(ale_build_group_call(call, std::span<const std::string_view>{group}, "JOE", 6U, Ale2GWordType::tis).is_ok());
        CHECK(edgar.on_frame(assemble(call), 1000U).action == Ale2GLinkAction::none);
        const std::uint32_t slot_wait = ale_tw_to_ms(31U);
        CHECK(edgar.on_tick(1000U + slot_wait).action == Ale2GLinkAction::transmit);
        CHECK(edgar.on_transmit_complete(1000U + slot_wait + 10U).action == Ale2GLinkAction::none);
        CHECK(edgar.state() == Ale2GLinkState::awaiting_ack);
        // JOE acknowledges (TO[EDGAR] TIS[JOE]) and the link is up.
        Ale2GFrame ack{};
        CHECK(ale_build_reply(ack, "EDGAR", "JOE", Ale2GWordType::tis).is_ok());
        CHECK(edgar.on_frame(assemble(ack), 1000U + slot_wait + 100U).action == Ale2GLinkAction::linked);
        CHECK(edgar.is_linked());
    }
    // --- A station not named in a group call recognises it but stays silent ------------------
    {
        Ale2GLinkStation zulu{};
        CHECK(zulu.configure("ZULU").is_ok());
        const std::array<std::string_view, 3U> group{"BOB", "EDGAR", "SAMUEL"};
        Ale2GFrame call{};
        CHECK(ale_build_group_call(call, std::span<const std::string_view>{group}, "JOE", 6U, Ale2GWordType::tis).is_ok());
        CHECK(zulu.on_frame(assemble(call), 0U).action == Ale2GLinkAction::none);
        CHECK(zulu.state() == Ale2GLinkState::idle); // not a member - no slot, no response
    }
    // --- The group wait for the acknowledgment (Twan) is the caller's Twrn plus Tdrw -----------
    // A.5.5.4.1.3 and A.5.5.4.3.4: a responder that heard the whole list holds Twan for every
    // slot. Figure A-35: Tswt(4) = 62 Tw, plus Tdrw (6 Tw) = 68 Tw after its own transmission.
    {
        Ale2GLinkStation edgar{};
        CHECK(edgar.configure("EDGAR").is_ok());
        const std::array<std::string_view, 3U> group{"BOB", "EDGAR", "SAMUEL"};
        Ale2GFrame call{};
        CHECK(ale_build_group_call(call, std::span<const std::string_view>{group}, "JOE", 6U, Ale2GWordType::tis).is_ok());
        CHECK(edgar.on_frame(assemble(call), 0U).action == Ale2GLinkAction::none);
        const std::uint32_t slot_wait = ale_tw_to_ms(31U);
        CHECK(edgar.on_tick(slot_wait).action == Ale2GLinkAction::transmit);
        CHECK(edgar.on_transmit_complete(slot_wait).action == Ale2GLinkAction::none);
        const std::uint32_t twan = ale_tw_to_ms(68U);
        CHECK(edgar.on_tick(slot_wait + twan - 1U).action == Ale2GLinkAction::none);
        const Ale2GLinkEvent gave_up = edgar.on_tick(slot_wait + twan);
        CHECK(gave_up.action == Ale2GLinkAction::aborted);
        CHECK(gave_up.abort_reason == Ale2GLinkAbort::acknowledgment_timeout);
    }
    // --- A late arrival still derives its slot, and defaults Twan (A.5.5.4.3.4) ----------------
    // The station tuned in after the scanning call and the first address, so it never saw the group
    // size. "To have received its own address it must also have received the addresses that
    // followed", so the slot is right; Twan is the default, the longest possible group call of twelve
    // one-word addresses: Tswt(13) + Tdrw for a one-word caller.
    {
        const std::array<std::string_view, 3U> group{"BOB", "EDGAR", "SAMUEL"};
        Ale2GFrame call{};
        CHECK(ale_build_group_call(call, std::span<const std::string_view>{group}, "JOE", 6U, Ale2GWordType::tis).is_ok());
        // Six scanning words, then TO[BOB] REP[EDG] DATA[AR@]. Join at TO[SAM], the third address.
        const auto words = call.words();
        Ale2GFrameAssembler assembler{};
        Ale2GReceivedWord received{};
        received.symbol_index = 100U;

        for (std::size_t index = 9U; index < words.size(); ++index)
        {
            received.word = words[index];
            std::ignore = assembler.add(received);
            received.symbol_index += ale_symbols_per_word;
        }

        CHECK(assembler.flush());
        const Ale2GReceivedFrame late = assembler.completed();
        CHECK(late.group_call);
        CHECK(!late.group_scanned);

        const std::array<std::size_t, 12U> twelve{1U, 1U, 1U, 1U, 1U, 1U, 1U, 1U, 1U, 1U, 1U, 1U};
        const std::size_t default_twan_tw = ale_slot_wait_tw(13U, 1U, 0U, std::span<const std::size_t>{twelve}) + ale_tdrw_tw;

        struct Late
        {
            std::string_view name;
            std::size_t slot_wait_tw;
        };

        for (const Late& member : {Late{"SAMUEL", 14U}, Late{"EDGAR", 31U}, Late{"BOB", 48U}})
        {
            Ale2GLinkStation station{};
            CHECK(station.configure(member.name).is_ok());
            CHECK(station.on_frame(late, 0U).action == Ale2GLinkAction::none);
            CHECK(station.state() == Ale2GLinkState::awaiting_slot);
            const std::uint32_t slot_wait = ale_tw_to_ms(member.slot_wait_tw);
            CHECK(station.on_tick(slot_wait - 1U).action == Ale2GLinkAction::none);
            CHECK(station.on_tick(slot_wait).action == Ale2GLinkAction::transmit);
            CHECK(station.on_transmit_complete(slot_wait).action == Ale2GLinkAction::none);
            const std::uint32_t twan = ale_tw_to_ms(default_twan_tw);
            CHECK(station.on_tick(slot_wait + twan - 1U).action == Ale2GLinkAction::none);
            CHECK(station.on_tick(slot_wait + twan).action == Ale2GLinkAction::aborted);
        }
    }
    // --- Group caller: broadcast, collect several members, group-acknowledge, link (A.5.5.4.3) --
    {
        Ale2GLinkStation joe{};
        CHECK(joe.configure("JOE").is_ok());
        const std::array<std::string_view, 3U> group{"BOB", "EDGAR", "SAMUEL"};
        const Result<Ale2GLinkEvent> call = joe.begin_group_call(std::span<const std::string_view>{group}, 0U);
        CHECK(call.has_value());
        CHECK(call.value().action == Ale2GLinkAction::transmit);
        CHECK(joe.state() == Ale2GLinkState::calling);
        CHECK(joe.peer().empty()); // one-to-many: no single peer up front
        // What went on the air is a group call listing the members.
        const Ale2GReceivedFrame out = assemble(joe.outgoing());
        CHECK(out.group_call);
        CHECK(out.group_scanned); // the scanning call went out with it
        CHECK(joe.on_transmit_complete(1000U).action == Ale2GLinkAction::none);
        CHECK(joe.state() == Ale2GLinkState::awaiting_replies);
        // SAMUEL and EDGAR answer in their slots (BOB does not). Both are collected.
        Ale2GFrame s{};
        CHECK(ale_build_reply(s, "JOE", "SAMUEL", Ale2GWordType::tis).is_ok());
        CHECK(joe.on_frame(assemble(s), 2000U).action == Ale2GLinkAction::none);
        Ale2GFrame e{};
        CHECK(ale_build_reply(e, "JOE", "EDGAR", Ale2GWordType::tis).is_ok());
        CHECK(joe.on_frame(assemble(e), 2100U).action == Ale2GLinkAction::none);
        // At Twrn = Tswt(members + 1) = Tswt(4) = 62 Tw the group acknowledgment fires (the star-group
        // timing of A.5.5.4.3.7: caller JOE one word, members two/two/one words).
        const std::uint32_t twrn = ale_tw_to_ms(62U);
        CHECK(joe.on_tick(1000U + twrn - 1U).action == Ale2GLinkAction::none);
        const Ale2GLinkEvent fire = joe.on_tick(1000U + twrn);
        CHECK(fire.action == Ale2GLinkAction::transmit);
        CHECK(joe.state() == Ale2GLinkState::acknowledging);
        // The ack is a group reply naming the subset that answered (SAMUEL, EDGAR), not BOB.
        const Ale2GReceivedFrame ack = assemble(joe.outgoing());
        CHECK(ack.group_call);
        CHECK(!ack.group_scanned); // an acknowledgment has no scanning call
        std::array<const Ale2GFrameElement*, 4U> members{};
        const std::size_t member_count = ack.group_members(std::span<const Ale2GFrameElement*>{members});
        CHECK(member_count == 2U);
        CHECK(members[0]->view() == std::string_view{"SAMUEL"});
        CHECK(members[1]->view() == std::string_view{"EDGAR"});
        CHECK(joe.on_transmit_complete(1000U + twrn + 500U).action == Ale2GLinkAction::linked);
        CHECK(joe.is_linked());
    }
    // --- Full group handshake: caller + three responders link end-to-end through the assembler --
    // The strongest group test, on Figure A-35's own call: JOE group-calls BOB, EDGAR, SAMUEL; each
    // parses the call, answers in its derived slot (SAMUEL 14 Tw, EDGAR 31 Tw, BOB 48 Tw); JOE
    // collects all three and group-acknowledges at 62 Tw; each responder reads the acknowledgment,
    // a leading call sent twice with no THRU, finds its own address in it and links. No hand-built
    // frames. The acknowledgment's second pass opens with REP[SAMUEL], because it follows TO[BOB].
    {
        Ale2GLinkStation joe{};
        Ale2GLinkStation bob{};
        Ale2GLinkStation edgar{};
        Ale2GLinkStation samuel{};
        CHECK(joe.configure("JOE").is_ok());
        CHECK(bob.configure("BOB").is_ok());
        CHECK(edgar.configure("EDGAR").is_ok());
        CHECK(samuel.configure("SAMUEL").is_ok());

        const std::array<std::string_view, 3U> group{"BOB", "EDGAR", "SAMUEL"};
        CHECK(joe.begin_group_call(std::span<const std::string_view>{group}, 0U).has_value());
        const Ale2GReceivedFrame call = assemble(joe.outgoing());
        CHECK(joe.on_transmit_complete(100U).action == Ale2GLinkAction::none);
        CHECK(joe.state() == Ale2GLinkState::awaiting_replies);

        Ale2GLinkStation* const responders[] = {&samuel, &edgar, &bob};
        const std::size_t slot_tw[] = {14U, 31U, 48U};

        for (std::size_t index = 0U; index < 3U; ++index)
        {
            Ale2GLinkStation& responder = *responders[index];
            CHECK(responder.on_frame(call, 100U).action == Ale2GLinkAction::none);
            CHECK(responder.state() == Ale2GLinkState::awaiting_slot);
            const std::uint32_t wait = ale_tw_to_ms(slot_tw[index]);
            CHECK(responder.on_tick(100U + wait).action == Ale2GLinkAction::transmit);
            const Ale2GReceivedFrame reply = assemble(responder.outgoing());
            CHECK(responder.on_transmit_complete(100U + wait).action == Ale2GLinkAction::none);
            CHECK(responder.state() == Ale2GLinkState::awaiting_ack);
            CHECK(joe.on_frame(reply, 100U + wait).action == Ale2GLinkAction::none);
        }

        // At Twrn JOE group-acknowledges all three; each responder links on it.
        const std::uint32_t twrn = ale_tw_to_ms(62U);
        CHECK(joe.on_tick(100U + twrn).action == Ale2GLinkAction::transmit);
        const Ale2GReceivedFrame group_ack = assemble(joe.outgoing());
        CHECK(group_ack.group_call);
        CHECK(joe.on_transmit_complete(100U + twrn).action == Ale2GLinkAction::linked);
        CHECK(joe.is_linked());

        for (Ale2GLinkStation* const responder : responders)
        {
            CHECK(responder->on_frame(group_ack, 100U + twrn + 50U).action == Ale2GLinkAction::linked);
            CHECK(responder->is_linked());
        }
    }
    // --- begin_group_call guards: unconfigured, busy, and an over-cap member list --------------
    {
        Ale2GLinkStation unconfigured{};
        const std::array<std::string_view, 1U> one{"BOB"};
        CHECK(!unconfigured.begin_group_call(std::span<const std::string_view>{one}, 0U).has_value());
        Ale2GLinkStation joe{};
        CHECK(joe.configure("JOE").is_ok());
        CHECK(joe.begin_group_call(std::span<const std::string_view>{one}, 0U).has_value());
        CHECK(!joe.begin_group_call(std::span<const std::string_view>{one}, 0U).has_value()); // busy
        // Six unique first words exceeds the A.5.5.4.3 cap; ale_build_group_call rejects it.
        Ale2GLinkStation kilo{};
        CHECK(kilo.configure("KILO").is_ok());
        const std::array<std::string_view, 6U> six{"AA", "BB", "CC", "DD", "EE", "FF"};
        CHECK(!kilo.begin_group_call(std::span<const std::string_view>{six}, 0U).has_value());
        CHECK(kilo.state() == Ale2GLinkState::idle);
    }
    // --- A null call (TO @@@, no conclusion) is addressed to nobody and never answered ----------
    {
        Ale2GLinkStation station{};
        CHECK(station.configure("KG7HF").is_ok());
        Ale2GFrame nullcall{};
        CHECK(ale_build_null_call(nullcall, 4U).is_ok());
        // Ignored twice over: it carries no conclusion, and @@@ pertains to no station.
        CHECK(station.on_frame(assemble(nullcall), 0U).action == Ale2GLinkAction::none);
        CHECK(station.state() == Ale2GLinkState::idle);
    }
    // --- A null @@@ member is an EMPTY group slot: it consumes a slot but draws no response ------
    // Group call BOB, @@@, SAMUEL from JOE. BOB is first on the air, so two addresses follow it and
    // its slot is 3: SAMUEL answers in slot 1, nobody in slot 2 (the @@@ slot, A.5.5.4.3), BOB in
    // slot 3. The empty slot is one word long, so BOB's wait counts SAMUEL (2 words) and @@@ (1).
    {
        Ale2GLinkStation bob{};
        CHECK(bob.configure("BOB").is_ok());
        const std::array<std::string_view, 3U> group{"BOB", ale_null_address, "SAMUEL"};
        Ale2GFrame call{};
        CHECK(ale_build_group_call(call, std::span<const std::string_view>{group}, "JOE", 6U, Ale2GWordType::tis).is_ok());
        const Ale2GReceivedFrame heard = assemble(call);
        CHECK(heard.group_call);
        // The empty slot survives in the ordered member list.
        std::array<const Ale2GFrameElement*, 8U> members{};
        const std::size_t count = heard.group_members(std::span<const Ale2GFrameElement*>{members});
        CHECK(count == 3U);
        CHECK(members[0]->view() == std::string_view{"BOB"});
        CHECK(members[1]->view() == std::string_view{"@@@"}); // preserved, not stripped to fill
        CHECK(members[2]->view() == std::string_view{"SAMUEL"});
        CHECK(bob.on_frame(heard, 500U).action == Ale2GLinkAction::none);
        CHECK(bob.state() == Ale2GLinkState::awaiting_slot);
        const std::array<std::size_t, 2U> preceding{2U, 1U}; // slot 1 SAMUEL two words, slot 2 @@@ one word
        const std::uint32_t slot_wait = ale_tw_to_ms(ale_slot_wait_tw(3U, 1U, 0U, std::span<const std::size_t>{preceding}));
        CHECK(bob.on_tick(500U + slot_wait - 1U).action == Ale2GLinkAction::none);
        CHECK(bob.on_tick(500U + slot_wait).action == Ale2GLinkAction::transmit);
        CHECK(assemble(bob.outgoing()).origin()->view() == std::string_view{"BOB"});
    }
    // --- A station named by no member (only the @@@ slot could "match") stays silent ------------
    {
        Ale2GLinkStation zzz{};
        CHECK(zzz.configure("ZZZ").is_ok());
        const std::array<std::string_view, 3U> group{"BOB", ale_null_address, "SAMUEL"};
        Ale2GFrame call{};
        CHECK(ale_build_group_call(call, std::span<const std::string_view>{group}, "JOE", 6U, Ale2GWordType::tis).is_ok());
        CHECK(zzz.on_frame(assemble(call), 0U).action == Ale2GLinkAction::none);
        CHECK(zzz.state() == Ale2GLinkState::idle); // @@@ pertains to no one
    }
    // --- The wait-for-activity timer drops an idle link (A.5.5.3.5.2) ---------------------------
    // "If no voice, data, or control traffic is sent or received by a station within a preset time
    // limit for activity (Twa), the ALE controller shall automatically ... terminate the linked
    // state ... and return to the available state." Twa is 30 s by default (Table A-XV) and the
    // operator can disable it. Each case brings a responder up the ordinary way: a call to it, its
    // response, the caller's acknowledgment.
    {
        const auto link_up = [](Ale2GLinkStation& station, std::uint32_t at_ms) noexcept
        {
            Ale2GFrame call{};
            CHECK(ale_build_individual_call(call, "BOB", "JOE", 3U, Ale2GWordType::tis).is_ok());
            CHECK(station.on_frame(assemble(call), at_ms).action == Ale2GLinkAction::transmit);
            CHECK(station.on_transmit_complete(at_ms).action == Ale2GLinkAction::none);
            Ale2GFrame ack{};
            CHECK(ale_build_reply(ack, "BOB", "JOE", Ale2GWordType::tis).is_ok());
            CHECK(station.on_frame(assemble(ack), at_ms + 500U).action == Ale2GLinkAction::linked);
            CHECK(station.is_linked());
        };
        constexpr std::uint32_t twa_ms = 30000U;

        // The default is the standard's 30 s, counted from the moment the link came up.
        {
            Ale2GLinkStation bob{};
            CHECK(bob.configure("BOB").is_ok());
            link_up(bob, 1000U);
            CHECK(bob.on_tick(1500U + twa_ms - 1U).action == Ale2GLinkAction::none);
            CHECK(bob.is_linked());
            const Ale2GLinkEvent ended = bob.on_tick(1500U + twa_ms);
            CHECK(ended.action == Ale2GLinkAction::link_ended);
            CHECK(bob.state() == Ale2GLinkState::idle);
            CHECK(bob.peer().empty());
            CHECK(bob.on_tick(1500U + twa_ms + 1U).action == Ale2GLinkAction::none); // reported once
        }
        // A traffic frame from the peer, to the in-link address, restarts the timer: the keep-alive
        // "to-?@?, to-?@?, tis-TALKINGMEMBER" of A.5.2.4.12.
        {
            Ale2GLinkStation bob{};
            CHECK(bob.configure("BOB").is_ok());
            link_up(bob, 1000U);
            Ale2GFrame keep_alive{};
            CHECK(ale_build_reply(keep_alive, "?@?", "JOE", Ale2GWordType::tis).is_ok());
            CHECK(bob.on_frame(assemble(keep_alive), 21500U).action == Ale2GLinkAction::none);
            CHECK(bob.is_linked());
            CHECK(bob.on_tick(21500U + twa_ms - 1U).action == Ale2GLinkAction::none);
            CHECK(bob.on_tick(21500U + twa_ms).action == Ale2GLinkAction::link_ended);
        }
        // The same frame from a station that is not the peer is not this link's traffic.
        {
            Ale2GLinkStation bob{};
            CHECK(bob.configure("BOB").is_ok());
            link_up(bob, 1000U);
            Ale2GFrame stranger{};
            CHECK(ale_build_reply(stranger, "?@?", "MAX", Ale2GWordType::tis).is_ok());
            CHECK(bob.on_frame(assemble(stranger), 21500U).action == Ale2GLinkAction::none);
            CHECK(bob.on_tick(1500U + twa_ms).action == Ale2GLinkAction::link_ended);
        }
        // A frame to the in-link address concluded TWAS says the peer left the link (A.5.2.4.12).
        {
            Ale2GLinkStation bob{};
            CHECK(bob.configure("BOB").is_ok());
            link_up(bob, 1000U);
            Ale2GFrame leaving{};
            CHECK(ale_build_reply(leaving, "?@?", "JOE", Ale2GWordType::twas).is_ok());
            CHECK(bob.on_frame(assemble(leaving), 5000U).action == Ale2GLinkAction::none);
            CHECK(bob.state() == Ale2GLinkState::idle);
        }
        // What this station sends is traffic too: a linked message restarts the timer when it has gone out.
        {
            Ale2GLinkStation bob{};
            CHECK(bob.configure("BOB").is_ok());
            link_up(bob, 1000U);
            CHECK(bob.send_linked_message("HELLO").has_value());
            CHECK(bob.on_transmit_complete(12000U).action == Ale2GLinkAction::message_sent);
            CHECK(bob.on_tick(12000U + twa_ms - 1U).action == Ale2GLinkAction::none);
            CHECK(bob.on_tick(12000U + twa_ms).action == Ale2GLinkAction::link_ended);
        }
        // The operator can disable it: a configured 0 never ends the link.
        {
            Ale2GLinkTiming timing{};
            timing.wait_for_activity_ms = 0U;
            Ale2GLinkStation bob{};
            CHECK(bob.configure("BOB", timing).is_ok());
            link_up(bob, 1000U);
            CHECK(bob.on_tick(1500U + (100U * twa_ms)).action == Ale2GLinkAction::none);
            CHECK(bob.is_linked());
        }
        // A link set up as the caller counts from the end of the acknowledgment that went out.
        {
            Ale2GLinkStation joe{};
            CHECK(joe.configure("JOE").is_ok());
            CHECK(joe.begin_call("BOB", 0U).has_value());
            CHECK(joe.on_transmit_complete(1000U).action == Ale2GLinkAction::none);
            Ale2GFrame response{};
            CHECK(ale_build_reply(response, "JOE", "BOB", Ale2GWordType::tis).is_ok());
            CHECK(joe.on_frame(assemble(response), 2000U).action == Ale2GLinkAction::transmit);
            CHECK(joe.on_transmit_complete(3000U).action == Ale2GLinkAction::linked);
            CHECK(joe.on_tick(3000U + twa_ms - 1U).action == Ale2GLinkAction::none);
            CHECK(joe.on_tick(3000U + twa_ms).action == Ale2GLinkAction::link_ended);
        }

        // --- Traffic the host reports (note_link_traffic) -----------------------------------------
        // Voice and data on the linked channel are traffic too (A.5.5.3.5.2) and this class cannot
        // see them. A report for the linked peer restarts the timer and sends nothing.
        {
            Ale2GLinkStation bob{};
            CHECK(bob.configure("BOB").is_ok());
            link_up(bob, 1000U);
            CHECK(bob.note_link_traffic("JOE", 21500U));
            CHECK(bob.is_linked());
            CHECK(!bob.linked_message_pending());
            CHECK(bob.on_tick(1500U + twa_ms).action == Ale2GLinkAction::none); // the first deadline is gone
            CHECK(bob.on_tick(21500U + twa_ms - 1U).action == Ale2GLinkAction::none);
            CHECK(bob.on_tick(21500U + twa_ms).action == Ale2GLinkAction::link_ended);
            // The link is over: a report that arrives late names no link and starts no timer.
            CHECK(!bob.note_link_traffic("JOE", 21500U + twa_ms + 1U));
            CHECK(bob.state() == Ale2GLinkState::idle);
            CHECK(bob.on_tick(21500U + (3U * twa_ms)).action == Ale2GLinkAction::none);
        }
        // A report for any other station is refused and the link keeps its deadline. The address is
        // compared as peer() spells it.
        {
            Ale2GLinkStation bob{};
            CHECK(bob.configure("BOB").is_ok());
            link_up(bob, 1000U);
            CHECK(!bob.note_link_traffic("MAX", 21500U));
            CHECK(!bob.note_link_traffic("JO", 21500U));
            CHECK(!bob.note_link_traffic("joe", 21500U));
            CHECK(!bob.note_link_traffic("", 21500U));
            CHECK(bob.on_tick(1500U + twa_ms - 1U).action == Ale2GLinkAction::none);
            CHECK(bob.on_tick(1500U + twa_ms).action == Ale2GLinkAction::link_ended);
        }
        // Before the link is up there is nothing to keep alive: idle, and each handshake state.
        {
            Ale2GLinkStation bob{};
            CHECK(bob.configure("BOB").is_ok());
            CHECK(!bob.note_link_traffic("JOE", 500U)); // idle
            Ale2GFrame call{};
            CHECK(ale_build_individual_call(call, "BOB", "JOE", 3U, Ale2GWordType::tis).is_ok());
            CHECK(bob.on_frame(assemble(call), 1000U).action == Ale2GLinkAction::transmit);
            CHECK(!bob.note_link_traffic("JOE", 1100U)); // responding
            CHECK(bob.on_transmit_complete(1200U).action == Ale2GLinkAction::none);
            CHECK(bob.state() == Ale2GLinkState::awaiting_ack);
            CHECK(!bob.note_link_traffic("JOE", 1300U)); // awaiting the acknowledgment
            // The refused reports armed nothing: the handshake fails by its own window, not by Twa.
            const Ale2GLinkEvent expired = bob.on_tick(1200U + (10U * twa_ms));
            CHECK(expired.action == Ale2GLinkAction::aborted);
            CHECK(expired.abort_reason == Ale2GLinkAbort::acknowledgment_timeout);

            Ale2GLinkStation joe{};
            CHECK(joe.configure("JOE").is_ok());
            CHECK(joe.begin_call("BOB", 0U).has_value());
            CHECK(!joe.note_link_traffic("BOB", 100U)); // calling
            CHECK(joe.on_transmit_complete(1000U).action == Ale2GLinkAction::none);
            CHECK(!joe.note_link_traffic("BOB", 1100U)); // awaiting the response
        }
        // A station sending its termination is leaving: the report is refused, and the link is
        // dropped when the termination has gone out.
        {
            Ale2GLinkStation bob{};
            CHECK(bob.configure("BOB").is_ok());
            link_up(bob, 1000U);
            CHECK(bob.terminate_link().has_value());
            CHECK(!bob.note_link_traffic("JOE", 2000U));
            CHECK(bob.on_transmit_complete(3000U).action == Ale2GLinkAction::none);
            CHECK(bob.state() == Ale2GLinkState::idle);
        }
        // With the timer disabled the report is still recognized as the link's, and starts no timer.
        {
            Ale2GLinkTiming timing{};
            timing.wait_for_activity_ms = 0U;
            Ale2GLinkStation bob{};
            CHECK(bob.configure("BOB", timing).is_ok());
            link_up(bob, 1000U);
            CHECK(bob.note_link_traffic("JOE", 5000U));
            CHECK(!bob.note_link_traffic("MAX", 5000U));
            CHECK(bob.on_tick(5000U + (100U * twa_ms)).action == Ale2GLinkAction::none);
            CHECK(bob.is_linked());
        }
        // A report never shortens the link. One stamped before the last frame counted is accepted
        // and the deadline stays where that frame put it.
        {
            Ale2GLinkStation bob{};
            CHECK(bob.configure("BOB").is_ok());
            link_up(bob, 1000U);
            Ale2GFrame keep_alive{};
            CHECK(ale_build_reply(keep_alive, "?@?", "JOE", Ale2GWordType::tis).is_ok());
            CHECK(bob.on_frame(assemble(keep_alive), 21500U).action == Ale2GLinkAction::none);
            CHECK(bob.note_link_traffic("JOE", 10000U));
            CHECK(bob.on_tick(10000U + twa_ms).action == Ale2GLinkAction::none);
            CHECK(bob.on_tick(21500U + twa_ms - 1U).action == Ale2GLinkAction::none);
            CHECK(bob.on_tick(21500U + twa_ms).action == Ale2GLinkAction::link_ended);
        }
        // The clock wraps between the report and its deadline, and the deadline still holds.
        {
            constexpr std::uint32_t near_wrap = 0xFFFFF000U;
            Ale2GLinkStation bob{};
            CHECK(bob.configure("BOB").is_ok());
            link_up(bob, near_wrap - 20000U);
            CHECK(bob.note_link_traffic("JOE", near_wrap));
            const std::uint32_t deadline = near_wrap + twa_ms;
            CHECK(deadline < near_wrap);                                                            // the arithmetic really did wrap
            CHECK(bob.on_tick(near_wrap - 20000U + 500U + twa_ms).action == Ale2GLinkAction::none); // the first deadline, past the wrap too
            CHECK(bob.on_tick(deadline - 1U).action == Ale2GLinkAction::none);
            CHECK(bob.on_tick(deadline).action == Ale2GLinkAction::link_ended);
        }

        // --- A linked message of this station that is pending holds the link ----------------------
        // The deadline passes between send_linked_message() and its completion. The message is
        // traffic in progress: the link does not end under it, and the completion restarts the timer.
        {
            Ale2GLinkStation bob{};
            CHECK(bob.configure("BOB").is_ok());
            link_up(bob, 1000U);
            CHECK(bob.send_linked_message("HELLO").has_value());
            CHECK(bob.on_tick(1500U + twa_ms).action == Ale2GLinkAction::none);
            CHECK(bob.on_tick(1500U + twa_ms + 2000U).action == Ale2GLinkAction::none);
            CHECK(bob.is_linked());
            CHECK(bob.linked_message_pending());
            CHECK(bob.on_transmit_complete(1500U + twa_ms + 3000U).action == Ale2GLinkAction::message_sent);
            CHECK(bob.on_tick(1500U + (2U * twa_ms) + 3000U - 1U).action == Ale2GLinkAction::none);
            CHECK(bob.on_tick(1500U + (2U * twa_ms) + 3000U).action == Ale2GLinkAction::link_ended);
        }
        // A message withdrawn before it was sent was never traffic. The deadline that passed while
        // it was pending ends the link on the next tick.
        {
            Ale2GLinkStation bob{};
            CHECK(bob.configure("BOB").is_ok());
            link_up(bob, 1000U);
            CHECK(bob.send_linked_message("HELLO").has_value());
            CHECK(bob.on_tick(1500U + twa_ms + 2000U).action == Ale2GLinkAction::none);
            CHECK(bob.cancel_linked_message().is_ok());
            CHECK(bob.on_tick(1500U + twa_ms + 2001U).action == Ale2GLinkAction::link_ended);
            CHECK(bob.state() == Ale2GLinkState::idle);
        }
    }
    // --- A REPLY THAT IS STILL ARRIVING (note_reply_word) -----------------------------
    // The standard times the wait for a reply to its START (A.5.5.3.2, A.5.5.3.3). on_frame() has
    // a frame only when it is complete, so a reply longer than the window is lost unless the host
    // reports its words as they arrive. Every case here runs on the clock a receiver would give:
    // one word each Trw, a tick every 10 ms between them.
    {
        constexpr std::uint32_t word_ms = ale_redundant_word_ms;
        constexpr std::uint32_t window_ms = ale_default_reply_window_ms;
        constexpr std::uint32_t hold_ms = ale_default_reply_word_wait_ms;
        constexpr std::uint32_t call_end_ms = 1000U;
        constexpr std::uint32_t first_word_ms = call_end_ms + ale_tune_time_ms + word_ms; // the peer turned around, and one word is in

        // KG7HF has called BRAVO, and the call left the air at call_end_ms.
        const auto has_called = [](Ale2GLinkStation& station) noexcept
        {
            CHECK(station.begin_call("BRAVO", 0U).has_value());
            CHECK(station.on_transmit_complete(call_end_ms).action == Ale2GLinkAction::none);
            CHECK(station.state() == Ale2GLinkState::awaiting_response);
        };
        // A frame from `from` to `to` whose message section asks for the capabilities and the
        // version, and for an LQA report when with_lqa is set.
        const auto asking = [](std::string_view to, std::string_view from, bool with_lqa) noexcept
        {
            Ale2GFrame frame{};
            CHECK(frame.add_address(Ale2GWordType::to, to).is_ok());

            if (with_lqa)
            {
                Ale2GLqaReport request{};
                request.report_requested = true;
                CHECK(frame.add_word(ale_build_lqa_word(request)).is_ok());
            }

            CHECK(frame.add_word(ale_build_capabilities_query_word()).is_ok());
            CHECK(frame.add_word(ale_build_version_query_word(Ale2GVersionQuery{})).is_ok());
            CHECK(frame.add_address(Ale2GWordType::tis, from).is_ok());
            return frame;
        };
        // BRAVO's response to a call from KG7HF that asked for all three: the long reply.
        const auto long_response = [&asking]() noexcept
        {
            Ale2GLinkStation bravo{};
            CHECK(bravo.configure("BRAVO").is_ok());
            CHECK(bravo.on_frame(assemble(asking("BRAVO", "KG7HF", true)), 0U).action == Ale2GLinkAction::transmit);
            return bravo.outgoing();
        };
        // The first `count` words of `frame` reach `station`, the first at `first_ms` and one each
        // Trw after it, with a tick every 10 ms from `from_ms` on that must do nothing. Every word
        // must be counted. Returns the time of the last word.
        const auto hear = [](Ale2GLinkStation& station, const Ale2GFrame& frame, std::size_t count, std::uint32_t from_ms, std::uint32_t first_ms) noexcept
        {
            std::uint32_t now_ms = from_ms;
            std::uint32_t word_at_ms = first_ms;
            std::size_t heard = 0U;

            for (const std::uint32_t word : frame.words())
            {
                if (heard == count)
                {
                    break;
                }

                for (; now_ms < word_at_ms; now_ms += 10U)
                {
                    CHECK(station.on_tick(now_ms).action == Ale2GLinkAction::none);
                }

                CHECK(station.note_reply_word(word, word_at_ms));
                word_at_ms += word_ms;
                ++heard;
            }

            return word_at_ms - word_ms;
        };

        const Ale2GFrame response = long_response();
        const std::size_t response_words = response.words().size();
        CHECK(response_words == 19U);
        CHECK((ale_tune_time_ms + (::modem::common::narrow<std::uint32_t>(response_words) * word_ms)) > window_ms); // or the cases show nothing

        // A host that reports no words has the window as it was: it runs to the end of the reply,
        // and the long response is still on the air when it closes.
        {
            Ale2GLinkStation alpha{};
            CHECK(alpha.configure("KG7HF").is_ok());
            has_called(alpha);
            CHECK(alpha.on_tick(call_end_ms + window_ms - 1U).action == Ale2GLinkAction::none);
            const Ale2GLinkEvent expired = alpha.on_tick(call_end_ms + window_ms);
            CHECK(expired.action == Ale2GLinkAction::aborted);
            CHECK(expired.abort_reason == Ale2GLinkAbort::response_timeout);
        }
        // With its words reported the same response is waited for to its end, and its answers are read.
        {
            Ale2GLinkStation alpha{};
            CHECK(alpha.configure("KG7HF").is_ok());
            has_called(alpha);
            const std::uint32_t last_word_ms = hear(alpha, response, response_words, call_end_ms, first_word_ms);
            CHECK(last_word_ms > (call_end_ms + window_ms));
            CHECK(alpha.on_tick(last_word_ms + word_ms).action == Ale2GLinkAction::none); // the frame's end is being decided
            CHECK(alpha.on_frame(assemble(response), last_word_ms).action == Ale2GLinkAction::transmit);
            CHECK(alpha.has_peer_lqa_report());
            CHECK(alpha.has_peer_capabilities());
            CHECK(alpha.on_transmit_complete(last_word_ms + 3000U).action == Ale2GLinkAction::linked);
        }
        // The responder's wait for the acknowledgment is the same wait. BRAVO answered a plain
        // call; the acknowledgment answers a response that asked, so it is the long frame.
        {
            Ale2GLinkStation alpha{};
            CHECK(alpha.configure("KG7HF").is_ok());
            has_called(alpha);
            CHECK(alpha.on_frame(assemble(asking("KG7HF", "BRAVO", false)), 2000U).action == Ale2GLinkAction::transmit);
            const Ale2GFrame acknowledgment = alpha.outgoing();
            const std::size_t acknowledgment_words = acknowledgment.words().size();
            CHECK(acknowledgment_words == 18U);

            Ale2GFrame call{};
            CHECK(ale_build_individual_call(call, "BRAVO", "KG7HF", 3U, Ale2GWordType::tis).is_ok());

            Ale2GLinkStation silent{}; // no words reported: the window as it was
            CHECK(silent.configure("BRAVO").is_ok());
            CHECK(silent.on_frame(assemble(call), 500U).action == Ale2GLinkAction::transmit);
            CHECK(silent.on_transmit_complete(call_end_ms).action == Ale2GLinkAction::none);
            CHECK(silent.on_tick(call_end_ms + window_ms - 1U).action == Ale2GLinkAction::none);
            const Ale2GLinkEvent expired = silent.on_tick(call_end_ms + window_ms);
            CHECK(expired.action == Ale2GLinkAction::aborted);
            CHECK(expired.abort_reason == Ale2GLinkAbort::acknowledgment_timeout);

            Ale2GLinkStation bravo{};
            CHECK(bravo.configure("BRAVO").is_ok());
            CHECK(bravo.on_frame(assemble(call), 500U).action == Ale2GLinkAction::transmit);
            CHECK(bravo.on_transmit_complete(call_end_ms).action == Ale2GLinkAction::none);
            CHECK(bravo.state() == Ale2GLinkState::awaiting_ack);
            const std::uint32_t last_word_ms = hear(bravo, acknowledgment, acknowledgment_words, call_end_ms, first_word_ms);
            CHECK(last_word_ms > (call_end_ms + window_ms));
            CHECK(bravo.on_frame(assemble(acknowledgment), last_word_ms).action == Ale2GLinkAction::linked);
            CHECK(bravo.has_peer_capabilities());
        }
        // A reply whose words stop is given up one word wait after its last word, with the timeout
        // of the state. Twelve words end after the window, so it is the word wait that closes.
        {
            Ale2GLinkStation alpha{};
            CHECK(alpha.configure("KG7HF").is_ok());
            has_called(alpha);
            const std::uint32_t last_word_ms = hear(alpha, response, 12U, call_end_ms, first_word_ms);
            CHECK(last_word_ms > (call_end_ms + window_ms));
            CHECK(alpha.on_tick(last_word_ms + hold_ms - 1U).action == Ale2GLinkAction::none);
            const Ale2GLinkEvent expired = alpha.on_tick(last_word_ms + hold_ms);
            CHECK(expired.action == Ale2GLinkAction::aborted);
            CHECK(expired.abort_reason == Ale2GLinkAbort::response_timeout);
            CHECK(!alpha.note_reply_word(response.words().front(), last_word_ms + hold_ms + 1U)); // idle

            // The next wait starts clean: a word from the middle of a frame does not open it.
            has_called(alpha);
            CHECK(!alpha.note_reply_word(response.words().back(), call_end_ms + 100U));
        }
        // The wait only moves later. A reply that starts early and stops leaves the window standing.
        {
            Ale2GLinkStation alpha{};
            CHECK(alpha.configure("KG7HF").is_ok());
            has_called(alpha);
            const std::uint32_t last_word_ms = hear(alpha, response, 3U, call_end_ms, call_end_ms + word_ms);
            CHECK(alpha.on_tick(last_word_ms + hold_ms).action == Ale2GLinkAction::none);
            CHECK(alpha.on_tick(call_end_ms + window_ms - 1U).action == Ale2GLinkAction::none);
            CHECK(alpha.on_tick(call_end_ms + window_ms).action == Ale2GLinkAction::aborted);
        }
        // Only the start of a reply to this station opens the wait: a TO word with the first three
        // characters of the address the reply goes to. Other words on the channel do not, however
        // many of them there are, and the window closes when it always did.
        {
            Ale2GLinkStation alpha{};
            CHECK(alpha.configure("KG7HF").is_ok());
            has_called(alpha);
            Ale2GFrame other{};
            CHECK(other.add_address(Ale2GWordType::to, "CHARLIE").is_ok());
            CHECK(other.add_address(Ale2GWordType::tis, "KG7HF").is_ok());

            for (std::uint32_t at_ms = first_word_ms; at_ms < (call_end_ms + window_ms); at_ms += word_ms)
            {
                for (const std::uint32_t word : other.words())
                {
                    CHECK(!alpha.note_reply_word(word, at_ms)); // TO CHA, RLI, E@@, and TIS KG7, HF@
                }

                CHECK(!alpha.note_reply_word(response.words().back(), at_ms));
            }

            CHECK(alpha.on_tick(call_end_ms + window_ms - 1U).action == Ale2GLinkAction::none);
            CHECK(alpha.on_tick(call_end_ms + window_ms).action == Ale2GLinkAction::aborted);
        }
        // An address shorter than a word is compared with its fill characters.
        {
            Ale2GFrame to_ab{};
            CHECK(to_ab.add_address(Ale2GWordType::to, "AB").is_ok());
            Ale2GFrame to_abc{};
            CHECK(to_abc.add_address(Ale2GWordType::to, "ABC").is_ok());
            Ale2GLinkStation ab{};
            CHECK(ab.configure("AB").is_ok());
            has_called(ab);
            CHECK(!ab.note_reply_word(to_abc.words().front(), first_word_ms));
            CHECK(ab.note_reply_word(to_ab.words().front(), first_word_ms));
        }
        // The start has to come inside the window. A reply that starts at its end starts too late.
        {
            Ale2GLinkStation alpha{};
            CHECK(alpha.configure("KG7HF").is_ok());
            has_called(alpha);
            CHECK(!alpha.note_reply_word(response.words().front(), call_end_ms + window_ms));
            CHECK(alpha.on_tick(call_end_ms + window_ms).action == Ale2GLinkAction::aborted);
        }
        // A channel that never falls silent holds the wait for the longest frame and no longer: the
        // wait ends ale_max_reply_ms after the first word, and no word moves it past that.
        {
            constexpr std::uint32_t limit_ms = first_word_ms + ale_max_reply_ms;
            Ale2GLinkStation alpha{};
            CHECK(alpha.configure("KG7HF").is_ok());
            has_called(alpha);
            CHECK(alpha.note_reply_word(response.words().front(), first_word_ms));
            std::uint32_t last_counted_ms = first_word_ms;

            for (std::uint32_t at_ms = first_word_ms + word_ms; at_ms < (first_word_ms + (2U * ale_max_reply_ms)); at_ms += word_ms)
            {
                const bool counted = alpha.note_reply_word(response.words().back(), at_ms);
                CHECK(counted == (at_ms < limit_ms));

                if (counted)
                {
                    CHECK(alpha.on_tick(at_ms).action == Ale2GLinkAction::none);
                    last_counted_ms = at_ms;
                }
            }

            // The last word counted is the 64th of a frame, one word time before the limit. Its own
            // word wait would end later than the limit, and the limit is what stands.
            CHECK(last_counted_ms == (limit_ms - word_ms));
            CHECK((last_counted_ms + hold_ms) > limit_ms);
            CHECK(alpha.state() == Ale2GLinkState::awaiting_response); // nothing ticked it past the end yet
            CHECK(alpha.on_tick(limit_ms - 1U).action == Ale2GLinkAction::none);
            const Ale2GLinkEvent ended = alpha.on_tick(limit_ms);
            CHECK(ended.action == Ale2GLinkAction::aborted);
            CHECK(ended.abort_reason == Ale2GLinkAbort::response_timeout);
        }
        // A word in the last millisecond before the limit is counted and buys nothing past it.
        {
            constexpr std::uint32_t limit_ms = first_word_ms + ale_max_reply_ms;
            Ale2GLinkStation alpha{};
            CHECK(alpha.configure("KG7HF").is_ok());
            has_called(alpha);
            CHECK(alpha.note_reply_word(response.words().front(), first_word_ms));

            for (std::uint32_t at_ms = first_word_ms + word_ms; at_ms < limit_ms; at_ms += word_ms)
            {
                CHECK(alpha.note_reply_word(response.words().back(), at_ms));
            }

            CHECK(alpha.note_reply_word(response.words().back(), limit_ms - 1U));
            CHECK(alpha.on_tick(limit_ms - 1U).action == Ale2GLinkAction::none);
            CHECK(!alpha.note_reply_word(response.words().back(), limit_ms));
            CHECK(alpha.on_tick(limit_ms).action == Ale2GLinkAction::aborted);
        }
        // The limit does not depend on the word wait. A word wait longer than the limit itself ends
        // at the limit from the first word on, and a word wait of the whole clock range adds nothing.
        for (const std::uint32_t wide_wait_ms : {60000U, 0x7FFFFFFFU, 0xFFFFFFFFU})
        {
            constexpr std::uint32_t limit_ms = first_word_ms + ale_max_reply_ms;
            Ale2GLinkTiming timing{};
            timing.reply_word_wait_ms = wide_wait_ms;
            Ale2GLinkStation alpha{};
            CHECK(alpha.configure("KG7HF", timing).is_ok());
            has_called(alpha);
            CHECK(alpha.note_reply_word(response.words().front(), first_word_ms));
            CHECK(alpha.on_tick(call_end_ms + window_ms).action == Ale2GLinkAction::none); // held past the window
            CHECK(alpha.note_reply_word(response.words().back(), first_word_ms + word_ms));
            CHECK(alpha.note_reply_word(response.words().back(), limit_ms - word_ms));
            CHECK(alpha.on_tick(limit_ms - 1U).action == Ale2GLinkAction::none);
            CHECK(!alpha.note_reply_word(response.words().back(), limit_ms));
            CHECK(alpha.on_tick(limit_ms).action == Ale2GLinkAction::aborted);
        }
        // The responder's wait for the acknowledgment has the same limit.
        {
            Ale2GLinkTiming timing{};
            timing.reply_word_wait_ms = 60000U;
            Ale2GLinkStation bravo{};
            CHECK(bravo.configure("BRAVO", timing).is_ok());
            Ale2GFrame call{};
            CHECK(ale_build_individual_call(call, "BRAVO", "KG7HF", 3U, Ale2GWordType::tis).is_ok());
            CHECK(bravo.on_frame(assemble(call), 0U).action == Ale2GLinkAction::transmit);
            CHECK(bravo.on_transmit_complete(call_end_ms).action == Ale2GLinkAction::none);
            CHECK(bravo.state() == Ale2GLinkState::awaiting_ack);
            Ale2GFrame acknowledgment{};
            CHECK(ale_build_reply(acknowledgment, "BRAVO", "KG7HF", Ale2GWordType::tis).is_ok());
            CHECK(bravo.note_reply_word(acknowledgment.words().front(), first_word_ms));
            CHECK(bravo.on_tick(first_word_ms + ale_max_reply_ms - 1U).action == Ale2GLinkAction::none);
            const Ale2GLinkEvent ended = bravo.on_tick(first_word_ms + ale_max_reply_ms);
            CHECK(ended.action == Ale2GLinkAction::aborted);
            CHECK(ended.abort_reason == Ale2GLinkAbort::acknowledgment_timeout);
        }
        // Where no individual reply is waited for, nothing is counted and nothing changes: idle, a
        // call still on the air, a link, a one-to-many call, an AQC call.
        {
            const std::uint32_t lead = response.words().front();
            Ale2GLinkStation alpha{};
            CHECK(alpha.configure("KG7HF").is_ok());
            CHECK(!alpha.note_reply_word(lead, 100U)); // idle
            CHECK(alpha.begin_call("BRAVO", 0U).has_value());
            CHECK(!alpha.note_reply_word(lead, 100U)); // calling
            CHECK(alpha.on_transmit_complete(call_end_ms).action == Ale2GLinkAction::none);
            Ale2GFrame plain{};
            CHECK(ale_build_reply(plain, "KG7HF", "BRAVO", Ale2GWordType::tis).is_ok());
            CHECK(alpha.on_frame(assemble(plain), 2000U).action == Ale2GLinkAction::transmit);
            CHECK(!alpha.note_reply_word(lead, 2100U)); // acknowledging
            CHECK(alpha.on_transmit_complete(3000U).action == Ale2GLinkAction::linked);
            CHECK(!alpha.note_reply_word(lead, 3100U)); // linked

            Ale2GLinkStation anycall{};
            CHECK(anycall.configure("KG7HF").is_ok());
            CHECK(anycall.begin_call("@@?", 0U).has_value());
            CHECK(anycall.on_transmit_complete(call_end_ms).action == Ale2GLinkAction::none);
            CHECK(anycall.state() == Ale2GLinkState::awaiting_replies);
            CHECK(!anycall.note_reply_word(lead, first_word_ms));

            Ale2GLinkStation aqc{};
            CHECK(aqc.configure("KG7HF").is_ok());
            CHECK(aqc.begin_aqc_call("BRAVO", 0U).has_value());
            CHECK(aqc.on_transmit_complete(call_end_ms).action == Ale2GLinkAction::none);
            CHECK(aqc.state() == Ale2GLinkState::awaiting_response);
            CHECK(!aqc.note_reply_word(lead, first_word_ms));
            CHECK(aqc.on_tick(call_end_ms + window_ms).action == Ale2GLinkAction::aborted);
        }
        // The word wait is the host's to widen, for a receiver that hands words over late, and it
        // cannot be zero.
        {
            Ale2GLinkTiming timing{};
            timing.reply_word_wait_ms = 0U;
            Ale2GLinkStation refused{};
            CHECK(!refused.configure("KG7HF", timing).is_ok());

            timing.reply_word_wait_ms = 2000U;
            Ale2GLinkStation alpha{};
            CHECK(alpha.configure("KG7HF", timing).is_ok());
            has_called(alpha);
            const std::uint32_t last_word_ms = hear(alpha, response, 12U, call_end_ms, first_word_ms);
            CHECK(alpha.on_tick(last_word_ms + 1999U).action == Ale2GLinkAction::none);
            CHECK(alpha.on_tick(last_word_ms + 2000U).action == Ale2GLinkAction::aborted);
        }
        // The clock wraps inside the reply, and the wait still holds and still closes.
        {
            constexpr std::uint32_t near_wrap = 0xFFFFF000U;
            Ale2GLinkStation alpha{};
            CHECK(alpha.configure("KG7HF").is_ok());
            CHECK(alpha.begin_call("BRAVO", 0U).has_value());
            CHECK(alpha.on_transmit_complete(near_wrap).action == Ale2GLinkAction::none);
            std::uint32_t at_ms = near_wrap + ale_tune_time_ms + word_ms;

            for (const std::uint32_t word : response.words())
            {
                CHECK(alpha.note_reply_word(word, at_ms));
                CHECK(alpha.on_tick(at_ms + word_ms - 1U).action == Ale2GLinkAction::none);
                at_ms += word_ms;
            }

            const std::uint32_t last_word_ms = at_ms - word_ms;
            CHECK(last_word_ms < near_wrap); // the arithmetic really did wrap
            CHECK(alpha.on_tick(last_word_ms + hold_ms - 1U).action == Ale2GLinkAction::none);
            CHECK(alpha.on_tick(last_word_ms + hold_ms).action == Ale2GLinkAction::aborted);
        }
        // The limit itself across the wrap: the first word is heard before the clock wraps and the
        // limit lies after it. With a word wait longer than the limit the wait ends at the limit.
        {
            constexpr std::uint32_t near_wrap = 0xFFFFF000U;
            constexpr std::uint32_t first_ms = near_wrap + ale_tune_time_ms + word_ms;
            constexpr std::uint32_t limit_ms = first_ms + ale_max_reply_ms;
            CHECK(limit_ms < first_ms); // the limit really is past the wrap
            Ale2GLinkTiming timing{};
            timing.reply_word_wait_ms = 60000U;
            Ale2GLinkStation alpha{};
            CHECK(alpha.configure("KG7HF", timing).is_ok());
            CHECK(alpha.begin_call("BRAVO", 0U).has_value());
            CHECK(alpha.on_transmit_complete(near_wrap).action == Ale2GLinkAction::none);
            CHECK(alpha.note_reply_word(response.words().front(), first_ms));

            for (std::uint32_t passed_ms = word_ms; passed_ms < ale_max_reply_ms; passed_ms += word_ms)
            {
                CHECK(alpha.note_reply_word(response.words().back(), first_ms + passed_ms));
                CHECK(alpha.on_tick(first_ms + passed_ms).action == Ale2GLinkAction::none);
            }

            CHECK(alpha.on_tick(limit_ms - 1U).action == Ale2GLinkAction::none);
            CHECK(!alpha.note_reply_word(response.words().back(), limit_ms));
            CHECK(alpha.on_tick(limit_ms).action == Ale2GLinkAction::aborted);
        }
        // A window set longer than the limit. Until a reply starts it stands as set. From the first
        // word of a reply the wait ends at the limit, which is earlier than the window: the caller's
        // wait for the response and the responder's wait for the acknowledgment alike, and with the
        // limit past the wrap of the clock.
        for (const std::uint32_t call_end : {call_end_ms, 0xFFFFF000U})
        {
            constexpr std::uint32_t long_window_ms = 60000U;
            const std::uint32_t first_ms = call_end + ale_tune_time_ms + word_ms;
            const std::uint32_t limit_ms = first_ms + ale_max_reply_ms;
            Ale2GLinkTiming timing{};
            timing.response_window_ms = long_window_ms;
            timing.acknowledgment_window_ms = long_window_ms;
            CHECK(ale_max_reply_ms < long_window_ms); // or the case shows nothing

            Ale2GLinkStation unheard{}; // no word: the window as set
            CHECK(unheard.configure("KG7HF", timing).is_ok());
            CHECK(unheard.begin_call("BRAVO", 0U).has_value());
            CHECK(unheard.on_transmit_complete(call_end).action == Ale2GLinkAction::none);
            CHECK(unheard.on_tick(limit_ms).action == Ale2GLinkAction::none);
            CHECK(unheard.on_tick(call_end + long_window_ms - 1U).action == Ale2GLinkAction::none);
            CHECK(unheard.on_tick(call_end + long_window_ms).action == Ale2GLinkAction::aborted);

            Ale2GLinkStation alpha{};
            CHECK(alpha.configure("KG7HF", timing).is_ok());
            CHECK(alpha.begin_call("BRAVO", 0U).has_value());
            CHECK(alpha.on_transmit_complete(call_end).action == Ale2GLinkAction::none);
            CHECK(!alpha.note_reply_word(response.words().back(), first_ms - word_ms)); // not a start
            CHECK(alpha.note_reply_word(response.words().front(), first_ms));

            for (std::uint32_t passed_ms = word_ms; passed_ms < ale_max_reply_ms; passed_ms += word_ms)
            {
                CHECK(alpha.note_reply_word(response.words().back(), first_ms + passed_ms));
                CHECK(alpha.on_tick(first_ms + passed_ms).action == Ale2GLinkAction::none);
            }

            CHECK(alpha.on_tick(limit_ms - 1U).action == Ale2GLinkAction::none);
            CHECK(!alpha.note_reply_word(response.words().back(), limit_ms));
            const Ale2GLinkEvent ended = alpha.on_tick(limit_ms);
            CHECK(ended.action == Ale2GLinkAction::aborted);
            CHECK(ended.abort_reason == Ale2GLinkAbort::response_timeout);

            // One word and then silence: the wait ends at the limit, where the long window was cut.
            Ale2GLinkStation once{};
            CHECK(once.configure("KG7HF", timing).is_ok());
            CHECK(once.begin_call("BRAVO", 0U).has_value());
            CHECK(once.on_transmit_complete(call_end).action == Ale2GLinkAction::none);
            CHECK(once.note_reply_word(response.words().front(), first_ms));
            CHECK(once.on_tick(first_ms + hold_ms).action == Ale2GLinkAction::none);
            CHECK(once.on_tick(limit_ms - 1U).action == Ale2GLinkAction::none);
            CHECK(once.on_tick(limit_ms).action == Ale2GLinkAction::aborted);

            Ale2GLinkStation bravo{};
            CHECK(bravo.configure("BRAVO", timing).is_ok());
            Ale2GFrame call{};
            CHECK(ale_build_individual_call(call, "BRAVO", "KG7HF", 3U, Ale2GWordType::tis).is_ok());
            CHECK(bravo.on_frame(assemble(call), call_end - 500U).action == Ale2GLinkAction::transmit);
            CHECK(bravo.on_transmit_complete(call_end).action == Ale2GLinkAction::none);
            CHECK(bravo.state() == Ale2GLinkState::awaiting_ack);
            Ale2GFrame acknowledgment{};
            CHECK(ale_build_reply(acknowledgment, "BRAVO", "KG7HF", Ale2GWordType::tis).is_ok());
            CHECK(bravo.note_reply_word(acknowledgment.words().front(), first_ms));

            for (std::uint32_t passed_ms = word_ms; passed_ms < ale_max_reply_ms; passed_ms += word_ms)
            {
                CHECK(bravo.note_reply_word(acknowledgment.words().back(), first_ms + passed_ms));
            }

            CHECK(bravo.on_tick(limit_ms - 1U).action == Ale2GLinkAction::none);
            const Ale2GLinkEvent gave_up = bravo.on_tick(limit_ms);
            CHECK(gave_up.action == Ale2GLinkAction::aborted);
            CHECK(gave_up.abort_reason == Ale2GLinkAbort::acknowledgment_timeout);
        }
        // A frame and a tick in the same turn: the frame is given first and decides. That holds at
        // the very end of the wait too, at the last word's wait and at the limit, so a reply whose
        // frame is complete in the turn the wait runs out is not lost to the tick after it.
        {
            Ale2GLinkStation alpha{};
            CHECK(alpha.configure("KG7HF").is_ok());
            has_called(alpha);
            const std::uint32_t last_word_ms = hear(alpha, response, response_words, call_end_ms, first_word_ms);
            const std::uint32_t turn_ms = last_word_ms + hold_ms; // the wait runs out in this turn
            CHECK(alpha.on_frame(assemble(response), turn_ms).action == Ale2GLinkAction::transmit);
            CHECK(alpha.on_tick(turn_ms).action == Ale2GLinkAction::none);
            CHECK(alpha.state() == Ale2GLinkState::acknowledging);

            constexpr std::uint32_t limit_ms = first_word_ms + ale_max_reply_ms;
            Ale2GLinkStation late{};
            CHECK(late.configure("KG7HF").is_ok());
            has_called(late);
            CHECK(late.note_reply_word(response.words().front(), first_word_ms));

            for (std::uint32_t at_ms = first_word_ms + word_ms; at_ms < limit_ms; at_ms += word_ms)
            {
                CHECK(late.note_reply_word(response.words().back(), at_ms));
            }

            CHECK(late.on_frame(assemble(response), limit_ms).action == Ale2GLinkAction::transmit);
            CHECK(late.on_tick(limit_ms).action == Ale2GLinkAction::none);
            CHECK(late.state() == Ale2GLinkState::acknowledging);
        }
    }
    // --- add_self_address: guards and capacity ---------------------------------------
    {
        Ale2GLinkStation unconfigured{};
        CHECK(!unconfigured.add_self_address("ALPHA").is_ok()); // configure() first
        Ale2GLinkStation station{};
        CHECK(station.configure("KG7HF").is_ok());
        CHECK(!station.add_self_address("").is_ok());
        CHECK(!station.add_self_address("0123456789ABCDEFG").is_ok()); // 17 > 15
        for (std::size_t index = 0U; index < ale_max_self_addresses; ++index)
        {
            // 'AD0'..'AD9', 'BD0'..: distinct for every slot of the table, however large it is.
            const std::array<char, 3U> text{static_cast<char>('A' + (index / 10U)), 'D', static_cast<char>('0' + (index % 10U))};
            CHECK(station.add_self_address(std::string_view{text.data(), text.size()}).is_ok());
        }
        CHECK(!station.add_self_address("XTRA").is_ok()); // the set is full
        CHECK((ale_max_self_addresses + 1U) >= 20U);      // the primary and the others: the standard's 20
        // A reconfigure resets identity to the primary alone.
        CHECK(station.configure("KG7HF").is_ok());
        CHECK(station.add_self_address("ALPHA").is_ok());
    }
    // --- A net call is answered in the assigned slot, as the member address (A.5.5.4.2) --------
    {
        Ale2GLinkStation station{};
        CHECK(station.configure("KG7HF").is_ok());
        // Net NET1: this station is member ABC in slot 1 of a one-member net (uniform, one word).
        CHECK(station.add_net_membership("NET1", "ABC", 1U, 1U).is_ok());
        // A net call is structurally an individual call to the net address (A.5.5.4.2.1).
        Ale2GFrame call{};
        CHECK(ale_build_individual_call(call, "NET1", "BOB", 3U, Ale2GWordType::tis).is_ok());
        // Recognised, but not answered immediately - the station waits for its slot.
        CHECK(station.on_frame(assemble(call), 0U).action == Ale2GLinkAction::none);
        CHECK(station.state() == Ale2GLinkState::awaiting_slot);
        CHECK(station.peer() == std::string_view{"BOB"});
        CHECK(station.outgoing().word_count() == 0U);

        // The slot-wait is Tswt(1) for a one-word caller and member = 14 Tw.
        const std::uint32_t tswt_ms = ale_tw_to_ms(ale_slot_wait_tw_uniform(1U, 1U, 0U, 1U));
        CHECK(station.on_tick(tswt_ms - 1U).action == Ale2GLinkAction::none); // slot not reached
        CHECK(station.state() == Ale2GLinkState::awaiting_slot);
        const Ale2GLinkEvent fired = station.on_tick(tswt_ms); // slot reached
        CHECK(fired.action == Ale2GLinkAction::transmit);
        CHECK(station.state() == Ale2GLinkState::responding);
        // The response identifies as the member address ABC, addressed to the caller BOB.
        const Ale2GReceivedFrame response = assemble(station.outgoing());
        CHECK(response.destination()->view() == std::string_view{"BOB"});
        CHECK(response.origin()->view() == std::string_view{"ABC"});

        std::ignore = station.on_transmit_complete(tswt_ms);
        CHECK(station.state() == Ale2GLinkState::awaiting_ack);
        // The caller acknowledges the member address; the station links.
        Ale2GFrame ack{};
        CHECK(ale_build_reply(ack, "ABC", "BOB", Ale2GWordType::twas).is_ok());
        CHECK(station.on_frame(assemble(ack), tswt_ms + 100U).action == Ale2GLinkAction::linked);
        CHECK(station.is_linked());
        CHECK(station.peer() == std::string_view{"BOB"});
    }
    // --- The net acknowledgment timer is Twan, not the individual window ----------------------
    {
        Ale2GLinkStation station{};
        CHECK(station.configure("KG7HF").is_ok());
        CHECK(station.add_net_membership("NET1", "ABC", 1U, 1U).is_ok());
        Ale2GFrame call{};
        CHECK(ale_build_individual_call(call, "NET1", "BOB", 3U, Ale2GWordType::tis).is_ok());
        std::ignore = station.on_frame(assemble(call), 0U);
        const std::uint32_t tswt_ms = ale_tw_to_ms(ale_slot_wait_tw_uniform(1U, 1U, 0U, 1U));
        std::ignore = station.on_tick(tswt_ms); // fire the slotted response
        std::ignore = station.on_transmit_complete(tswt_ms);
        CHECK(station.state() == Ale2GLinkState::awaiting_ack);
        // Twan = Twrn + Tdrw for a one-member net: no ack before it, abort after it.
        const std::uint32_t twan_ms = ale_tw_to_ms(ale_wait_for_ack_tw_uniform(1U, 1U, 0U, 1U));
        CHECK(station.on_tick(tswt_ms + twan_ms - 1U).action == Ale2GLinkAction::none);
        const Ale2GLinkEvent expired = station.on_tick(tswt_ms + twan_ms);
        CHECK(expired.action == Ale2GLinkAction::aborted);
        CHECK(expired.abort_reason == Ale2GLinkAbort::acknowledgment_timeout);
    }
    // --- A DIRECT call to a member's own address is immediate, not slotted --------------------
    {
        Ale2GLinkStation station{};
        CHECK(station.configure("KG7HF").is_ok());
        CHECK(station.add_net_membership("NET1", "ABC", 1U, 1U).is_ok());
        Ale2GFrame call{};
        CHECK(ale_build_individual_call(call, "ABC", "BOB", 3U, Ale2GWordType::tis).is_ok());
        // Straight to responding - a call to the individual member address is a one-to-one call.
        CHECK(station.on_frame(assemble(call), 0U).action == Ale2GLinkAction::transmit);
        CHECK(station.state() == Ale2GLinkState::responding);
        CHECK(assemble(station.outgoing()).origin()->view() == std::string_view{"ABC"});
    }
    // --- A net call to a net we do not belong to is ignored -----------------------------------
    {
        Ale2GLinkStation station{};
        CHECK(station.configure("KG7HF").is_ok());
        Ale2GFrame call{};
        CHECK(ale_build_individual_call(call, "NET1", "BOB", 3U, Ale2GWordType::tis).is_ok());
        CHECK(station.on_frame(assemble(call), 0U).action == Ale2GLinkAction::none);
        CHECK(station.state() == Ale2GLinkState::idle);
    }
    // --- add_net_membership: guards -----------------------------------------------------------
    {
        Ale2GLinkStation unconfigured{};
        CHECK(!unconfigured.add_net_membership("NET1", "ABC", 1U, 1U).is_ok()); // configure() first
        Ale2GLinkStation station{};
        CHECK(station.configure("KG7HF").is_ok());
        CHECK(!station.add_net_membership("", "ABC", 1U, 1U).is_ok());     // empty net address
        CHECK(!station.add_net_membership("NET1", "", 1U, 1U).is_ok());    // empty member
        CHECK(!station.add_net_membership("NET1", "ABC", 0U, 1U).is_ok()); // slot 0
        CHECK(!station.add_net_membership("NET1", "ABC", 2U, 1U).is_ok()); // slot > net_size
        for (std::size_t index = 0U; index < ale_max_net_memberships; ++index)
        {
            const std::array<char, 3U> text{static_cast<char>('A' + (index / 10U)), 'T', static_cast<char>('0' + (index % 10U))};
            CHECK(station.add_net_membership(std::string_view{text.data(), text.size()}, "ABC", 1U, 1U).is_ok());
        }
        CHECK(!station.add_net_membership("XTRA", "ABC", 1U, 1U).is_ok()); // the set is full
    }
    // --- AQC-ALE (A.5.8): receive a unit call, answer with AQC, latch on the AQC ack ----------
    {
        Ale2GLinkStation responder{};
        CHECK(responder.configure("TGT").is_ok());

        // An AQC unit call to us, from SRC (A.5.8.2.1). Reassembled through the AQC assembler, so a
        // change in either the builder or the AQC parse is caught.
        Ale2GFrame call{};
        CHECK(aqc_build_call(call, "TGT", "SRC", 4U, Ale2GWordType::tis).is_ok());
        const Ale2GReceivedFrame call_frame = aqc_assemble(call);
        CHECK(call_frame.aqc);

        const Ale2GLinkEvent to_call = responder.on_frame(call_frame, 0U);
        CHECK(to_call.action == Ale2GLinkAction::transmit);
        CHECK(responder.state() == Ale2GLinkState::responding);
        CHECK(responder.peer() == "SRC");

        // The response must itself be AQC (A.5.8.2.2): TO the caller, concluded TIS as us.
        for (const std::uint32_t word : responder.outgoing().words())
        {
            CHECK(aqc_is_address_word(word));
        }
        const Ale2GReceivedFrame response = aqc_assemble(responder.outgoing());
        CHECK((response.destination() != nullptr) && (response.destination()->view() == "SRC"));
        CHECK((response.origin() != nullptr) && (response.origin()->view() == "TGT"));
        CHECK(response.invites_response);

        const Ale2GLinkEvent sent = responder.on_transmit_complete(100U);
        CHECK(sent.action == Ale2GLinkAction::none);
        CHECK(responder.state() == Ale2GLinkState::awaiting_ack);

        // The AQC acknowledgment is the conclusion section ONLY (A.5.8.2.2): no TO word, so it is
        // not "addressed to us" - the relaxed awaiting_ack gate accepts it on "concluded, from our
        // peer" and the link latches.
        Ale2GFrame ack{};
        CHECK(aqc_build_ack(ack, "SRC", Ale2GWordType::twas).is_ok());
        const Ale2GReceivedFrame ack_frame = aqc_assemble(ack);
        CHECK(ack_frame.destination() == nullptr);

        const Ale2GLinkEvent linked = responder.on_frame(ack_frame, 200U);
        CHECK(linked.action == Ale2GLinkAction::linked);
        CHECK(responder.is_linked());
    }
    // --- AQC-ALE: a baseline (non-AQC) conclusion-only frame must NOT latch a baseline exchange -
    {
        // Guard the relaxed gate: it must fire ONLY for an AQC exchange. A baseline responder
        // awaiting a baseline ack must still require the TO word (addressed_to_us), so a stray
        // conclusion-only frame from the peer does not spuriously link it.
        Ale2GLinkStation responder{};
        CHECK(responder.configure("BRAVO").is_ok());
        Ale2GFrame call{};
        CHECK(ale_build_individual_call(call, "BRAVO", "KG7HF", 3U, Ale2GWordType::tis).is_ok());
        CHECK(responder.on_frame(assemble(call), 0U).action == Ale2GLinkAction::transmit);
        CHECK(responder.on_transmit_complete(100U).action == Ale2GLinkAction::none);
        CHECK(responder.state() == Ale2GLinkState::awaiting_ack);

        // A sounding-shaped conclusion-only frame from the peer (no TO): a baseline exchange must
        // not accept it as the acknowledgment.
        Ale2GFrame sounding{};
        CHECK(ale_build_sounding(sounding, Ale2GWordType::twas, "KG7HF", 4U).is_ok());
        const Ale2GLinkEvent ignored = responder.on_frame(assemble(sounding), 200U);
        CHECK(ignored.action == Ale2GLinkAction::none);
        CHECK(responder.state() == Ale2GLinkState::awaiting_ack); // still waiting, not linked
    }
    // --- AQC-ALE origination: a full two-station unit handshake to LINKED (A.5.8.2.1/.2) ----------
    {
        Ale2GLinkStation caller{};
        Ale2GLinkStation responder{};
        CHECK(caller.configure("SRC").is_ok());
        CHECK(responder.configure("TGT").is_ok());

        // Leg 1: the caller originates an AQC unit call.
        const Result<Ale2GLinkEvent> call = caller.begin_aqc_call("TGT", 0U);
        CHECK(call.has_value() && (call.value().action == Ale2GLinkAction::transmit));
        const Ale2GReceivedFrame call_frame = aqc_assemble(caller.outgoing());
        CHECK(call_frame.aqc);
        for (const std::uint32_t word : caller.outgoing().words())
        {
            CHECK(aqc_is_address_word(word)); // the call is AQC, not baseline
        }
        CHECK(caller.on_transmit_complete(100U).action == Ale2GLinkAction::none);
        CHECK(caller.state() == Ale2GLinkState::awaiting_response);

        // Leg 2: the responder answers with an AQC response.
        const Ale2GLinkEvent to_call = responder.on_frame(call_frame, 100U);
        CHECK(to_call.action == Ale2GLinkAction::transmit);
        CHECK(responder.state() == Ale2GLinkState::responding);
        const Ale2GReceivedFrame response = aqc_assemble(responder.outgoing());
        CHECK((response.destination() != nullptr) && (response.destination()->view() == "SRC"));
        CHECK(responder.on_transmit_complete(200U).action == Ale2GLinkAction::none);
        CHECK(responder.state() == Ale2GLinkState::awaiting_ack);

        // Leg 3: the caller acknowledges (AQC ack = conclusion section only) and links.
        const Ale2GLinkEvent to_response = caller.on_frame(response, 200U);
        CHECK(to_response.action == Ale2GLinkAction::transmit);
        CHECK(caller.state() == Ale2GLinkState::acknowledging);
        const Ale2GReceivedFrame ack = aqc_assemble(caller.outgoing());
        CHECK(ack.destination() == nullptr); // conclusion-only (A.5.8.2.2)
        CHECK(caller.on_transmit_complete(300U).action == Ale2GLinkAction::linked);
        CHECK(caller.is_linked());

        // The responder latches on the conclusion-only AQC acknowledgment.
        const Ale2GLinkEvent responder_linked = responder.on_frame(ack, 300U);
        CHECK(responder_linked.action == Ale2GLinkAction::linked);
        CHECK(responder.is_linked());
    }
    // --- AQC-ALE AnyCall: answered in a slot with an AQC response (A.5.8.2.5) --------------------
    {
        Ale2GLinkStation station{};
        CHECK(station.configure("KG7HF").is_ok());
        station.seed_random(777U);

        Ale2GFrame anycall{};
        CHECK(aqc_build_anycall_probe(anycall, "@@?", "SRC", 3U).is_ok()); // global AnyCall
        const Ale2GReceivedFrame heard = aqc_assemble(anycall);
        CHECK(heard.aqc);
        CHECK(station.on_frame(heard, 0U).action == Ale2GLinkAction::none); // slotted: nothing yet
        CHECK(station.state() == Ale2GLinkState::awaiting_slot);

        const std::uint32_t slot_max = ale_tw_to_ms(ale_anycall_slot_wait_tw(ale_anycall_slots, ale_anycall_slot_width_tw));
        CHECK(station.on_tick(slot_max).action == Ale2GLinkAction::transmit);

        // The slotted response is AQC (built with the AQC reply builder), answering as us to SRC.
        for (const std::uint32_t word : station.outgoing().words())
        {
            CHECK(aqc_is_address_word(word));
        }
        const Ale2GReceivedFrame response = aqc_assemble(station.outgoing());
        CHECK((response.destination() != nullptr) && (response.destination()->view() == "SRC"));
        CHECK((response.origin() != nullptr) && (response.origin()->view() == "KG7HF"));
    }
    // --- Regression: an aborted AQC exchange must not relax a later BASELINE slotted exchange -----
    // The AQC awaiting_ack gate drops the addressed_to_us check (the AQC ack is conclusion-only).
    // That relaxation must NOT leak: after an AQC exchange aborts, a later baseline slotted (AnyCall)
    // exchange must still require a frame addressed to us. The slotted-responder paths never set the
    // AQC-exchange flag, so abort() (and the slotted begins) must clear it, or a stale value here
    // would let any frame from the peer spuriously latch or re-fire the station.
    {
        Ale2GLinkStation station{};
        CHECK(station.configure("KG7HF").is_ok());
        station.seed_random(777U);

        // 1) An AQC individual call to us -> AQC response -> awaiting_ack (sets the AQC-exchange flag).
        Ale2GFrame aqc_call{};
        CHECK(aqc_build_call(aqc_call, "KG7HF", "SRC", 4U, Ale2GWordType::tis).is_ok());
        CHECK(station.on_frame(aqc_assemble(aqc_call), 0U).action == Ale2GLinkAction::transmit);
        CHECK(station.on_transmit_complete(100U).action == Ale2GLinkAction::none);
        CHECK(station.state() == Ale2GLinkState::awaiting_ack);

        // 2) No acknowledgment -> the exchange aborts, which must clear the AQC-exchange flag.
        const std::uint32_t abort_at = 100U + ale_default_reply_window_ms;
        CHECK(station.on_tick(abort_at).action == Ale2GLinkAction::aborted);
        CHECK(station.state() == Ale2GLinkState::idle);

        // 3) A BASELINE AnyCall for us -> slotted response -> awaiting_ack (baseline exchange).
        Ale2GFrame anycall{};
        CHECK(ale_build_anycall(anycall, ale_global_anycall_address, "BOB", 3U, Ale2GWordType::tis).is_ok());
        CHECK(station.on_frame(assemble(anycall), abort_at + 10U).action == Ale2GLinkAction::none);
        CHECK(station.state() == Ale2GLinkState::awaiting_slot);
        const std::uint32_t slot_fire = abort_at + 10U + ale_tw_to_ms(ale_anycall_slot_wait_tw(ale_anycall_slots, ale_anycall_slot_width_tw));
        CHECK(station.on_tick(slot_fire).action == Ale2GLinkAction::transmit);
        CHECK(station.on_transmit_complete(slot_fire).action == Ale2GLinkAction::none);
        CHECK(station.state() == Ale2GLinkState::awaiting_ack);

        // 4) A sounding from our peer BOB is NOT addressed to us. With the flag correctly cleared the
        // gate still requires addressed_to_us, so the sounding is ignored and the station neither
        // latches nor re-transmits. A stale flag would relax the gate and act on it.
        Ale2GFrame sounding{};
        CHECK(ale_build_sounding(sounding, Ale2GWordType::twas, "BOB", 4U).is_ok());
        const Ale2GLinkEvent to_sounding = station.on_frame(assemble(sounding), slot_fire + 50U);
        CHECK(to_sounding.action == Ale2GLinkAction::none);
        CHECK(station.state() == Ale2GLinkState::awaiting_ack);
        CHECK(!station.is_linked());
    }
}

} // namespace modem_test
