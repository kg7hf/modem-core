// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// Ale2GStation facade tests: a full handshake driven end-to-end through the facade's audio
// path (encode -> render -> process_audio -> events), plus received-message delivery and link
// quality. This exercises the whole composition the facade owns - receive stream, assembler,
// idle flush, link FSM - and the event/query model a UI drives it by.

#include "modem/m141/modulation/tone_synth.hpp"
#include "modem/m141/orderwire/ale_capabilities.hpp"
#include "modem/m141/orderwire/ale_lqa.hpp"
#include "modem/m141/profiles/ale_2g_profile.hpp"
#include "modem/m141/rx/frame_assembler.hpp"
#include "modem/m141/station/ale_station.hpp"
#include "modem/m141/words/ale_frame.hpp"
#include "tests/ale_import/m141/ale_2g_test_support.hpp"

#include <cstdint>
#include <span>
#include <tuple>
#include <vector>

namespace modem_test
{

using ::modem::m141::Ale2GCallType;
using ::modem::m141::Ale2GFrame;
using ::modem::m141::Ale2GFrameAssembler;
using ::modem::m141::Ale2GHalfloopKey;
using ::modem::m141::Ale2GLinkAbort;
using ::modem::m141::Ale2GLinkQuality;
using ::modem::m141::Ale2GLinkState;
using ::modem::m141::Ale2GLinkTiming;
using ::modem::m141::Ale2GLpApplicationLevel;
using ::modem::m141::Ale2GLpConfig;
using ::modem::m141::Ale2GLpSeedFields;
using ::modem::m141::Ale2GReceivedFrame;
using ::modem::m141::Ale2GReceivedWord;
using ::modem::m141::Ale2GStation;
using ::modem::m141::Ale2GStationEvent;
using ::modem::m141::Ale2GStationEventType;
using ::modem::m141::Ale2GWordType;
using ::modem::m141::ale_audio_sample_rate_hz;
using ::modem::m141::ale_build_individual_call;
using ::modem::m141::ale_default_amplitude;
using ::modem::m141::ale_encode_frame;
using ::modem::m141::ale_frame_gap_words;
using ::modem::m141::ale_global_allcall_address;
using ::modem::m141::ale_lp_pi_seconds;
using ::modem::m141::ale_lp_unprotect_frame;
using ::modem::m141::ale_lqa_votes_per_word;
using ::modem::m141::ale_pack_word;
using ::modem::m141::ale_redundant_word_ms;
using ::modem::m141::ale_render_symbols;
using ::modem::m141::ale_samples_per_symbol;
using ::modem::m141::ale_symbols_per_word;

namespace
{

using namespace modem::m141;

// One gap's worth of silence flushes an in-progress frame (matches the facade's idle flush).
constexpr std::uint32_t station_idle_ms{ale_frame_gap_words * ale_redundant_word_ms};

// Generous link windows so the ~1.6 s idle-flush delay on each leg never trips a timeout in a
// stepped test.
[[nodiscard]] Ale2GLinkTiming patient_timing() noexcept
{
    Ale2GLinkTiming timing{};
    timing.response_window_ms = 60000U;
    timing.acknowledgment_window_ms = 60000U;
    return timing;
}

// Render a built frame to 48 kHz audio, with lead/trail silence so acquisition has room.
[[nodiscard]] std::vector<float> render(const Ale2GFrame& built) noexcept
{
    std::vector<std::uint8_t> symbols(built.symbol_count(), 0U);

    if (!ale_encode_frame(built, symbols).has_value())
    {
        return {};
    }

    const std::size_t lead = 4U * ale_samples_per_symbol;
    std::vector<float> audio(lead + (symbols.size() * ale_samples_per_symbol) + lead, 0.0F);
    const std::span<float> body{audio.data() + lead, symbols.size() * ale_samples_per_symbol};
    std::ignore = ale_render_symbols(symbols, ale_default_amplitude, body);
    return audio;
}

// Silence, fed as audio, in blocks the size a live station uses. This is how time passes
// for a station whose only clock is its audio position: not by adding to a number.
//
// `block_samples` is deliberately not one big span. The clock rounds a word's time forward
// to the end of the block that carried it, so the block size is the quantisation, and a
// test that fed one enormous block would hide it.
void advance(Ale2GStation& station, std::uint32_t milliseconds, std::size_t block_samples = 4096U) noexcept
{
    const std::size_t total = (static_cast<std::size_t>(milliseconds) * ale_audio_sample_rate_hz.hertz()) / 1000U;
    const std::vector<float> quiet(block_samples, 0.0F);

    for (std::size_t fed = 0U; fed < total; fed += block_samples)
    {
        const std::size_t count = std::min(block_samples, total - fed);
        station.process_audio(std::span<const float>{quiet.data(), count});
    }

    station.on_tick();
}

// The samples a rendered frame occupies, which is what on_transmit_complete needs: a
// transmission costs air time, and the clock has to account for it.
[[nodiscard]] std::size_t played(const Ale2GFrame& frame) noexcept
{
    return frame.symbol_count() * ale_samples_per_symbol;
}

// Deliver a frame to a station over audio, then feed enough silence for it to be declared
// over. The silence is real audio now, so this is the path a live station takes.
void deliver(Ale2GStation& station, const Ale2GFrame& frame) noexcept
{
    const std::vector<float> audio = render(frame);
    station.process_audio(std::span<const float>{audio.data(), audio.size()});
    advance(station, station_idle_ms + 1U);
}

// Drain the next event of a given type; returns false if the next event is something else or none.
[[nodiscard]] bool next_is(Ale2GStation& station, Ale2GStationEventType type, Ale2GStationEvent& out) noexcept
{
    return station.next_event(out) && (out.type == type);
}

// A frame arriving the way a live host receives it: in blocks, with a tick after each block, so the
// link's timers run while the frame is still on the air. deliver() gives the whole frame in one
// call and ticks afterwards, which no window can close on.
void deliver_live(Ale2GStation& station, const Ale2GFrame& frame, std::size_t block_samples = 4096U) noexcept
{
    const std::vector<float> audio = render(frame);

    for (std::size_t fed = 0U; fed < audio.size(); fed += block_samples)
    {
        const std::size_t count = std::min(block_samples, audio.size() - fed);
        station.process_audio(std::span<const float>{audio.data() + fed, count});
        station.on_tick();
    }

    const std::vector<float> quiet(block_samples, 0.0F);
    const std::size_t total = (static_cast<std::size_t>(station_idle_ms + 1U) * ale_audio_sample_rate_hz.hertz()) / 1000U;

    for (std::size_t fed = 0U; fed < total; fed += block_samples)
    {
        station.process_audio(std::span<const float>{quiet.data(), std::min(block_samples, total - fed)});
        station.on_tick();
    }
}

// A response longer than the reply window, heard as it arrives (A.5.5.3.3). BRAVO answers a call
// that asked for an LQA report, the capabilities and the version: 19 words, 7448 ms, against the
// default window of 5036 ms. ALPHA is on the default windows. The facade reports each word it
// receives to the link station, so ALPHA waits for the frame's end, reads the answers and
// acknowledges. With the report taken out of route_word, ALPHA's call fails while the response is
// still on the air.
void test_station_long_response_is_waited_for() noexcept
{
    Ale2GStation alpha{};
    Ale2GStation bravo{};
    CHECK(alpha.open("ALPHA").is_ok());
    CHECK(bravo.open("BRAVO").is_ok());

    CHECK(alpha.begin_call("BRAVO").is_ok());
    Ale2GStationEvent event{};
    CHECK(next_is(alpha, Ale2GStationEventType::transmit, event));
    alpha.on_transmit_complete(played(alpha.outgoing())); // ALPHA now awaits the response

    // What reaches BRAVO is that call with the three requests in it.
    Ale2GFrame asking{};
    CHECK(asking.add_address(Ale2GWordType::to, "BRAVO").is_ok());
    Ale2GLqaReport request{};
    request.report_requested = true;
    CHECK(asking.add_word(ale_build_lqa_word(request)).is_ok());
    CHECK(asking.add_word(ale_build_capabilities_query_word()).is_ok());
    CHECK(asking.add_word(ale_build_version_query_word(Ale2GVersionQuery{})).is_ok());
    CHECK(asking.add_address(Ale2GWordType::tis, "ALPHA").is_ok());
    deliver(bravo, asking);
    CHECK(next_is(bravo, Ale2GStationEventType::incoming_call, event));
    CHECK(next_is(bravo, Ale2GStationEventType::message, event)); // the requests are a message section
    CHECK(next_is(bravo, Ale2GStationEventType::transmit, event));
    const Ale2GFrame response = bravo.outgoing();
    CHECK((response.words().size() * ale_redundant_word_ms) > ale_default_reply_window_ms); // or the case shows nothing

    deliver_live(alpha, response);
    CHECK(next_is(alpha, Ale2GStationEventType::message, event)); // the version text, read from the whole frame
    CHECK(event.message().find("MODEM-CORE ALE 2G") != std::string_view::npos);
    CHECK(next_is(alpha, Ale2GStationEventType::transmit, event)); // the acknowledgment, not a failed call
    CHECK(alpha.state() == Ale2GLinkState::acknowledging);
    alpha.on_transmit_complete(played(alpha.outgoing()));
    CHECK(next_is(alpha, Ale2GStationEventType::linked, event));
    CHECK(alpha.is_linked());
}

// Drive a call / response / caller-link exchange end-to-end through the facade's audio path. The
// final responder-links-on-ack leg is a streaming-receiver acquisition matter (a station holding a
// stale symbol lock cannot reliably re-acquire a short ack across a stepped, zero-silence harness;
// on a live channel the noise forces re-search) and is proven at the link-station level via the
// direct-word assembler, so it is not required here.
void test_station_call_response_link() noexcept
{
    Ale2GStation alpha{};
    Ale2GStation bravo{};
    CHECK(alpha.open("ALPHA", patient_timing()).is_ok());
    CHECK(bravo.open("BRAVO", patient_timing()).is_ok());

    // ALPHA calls BRAVO: a transmit event, and outgoing() holds the call.
    CHECK(alpha.begin_call("BRAVO").is_ok());
    Ale2GStationEvent event{};
    CHECK(next_is(alpha, Ale2GStationEventType::transmit, event));
    const Ale2GFrame call = alpha.outgoing();
    alpha.on_transmit_complete(played(call)); // ALPHA now awaits the response

    // BRAVO hears the call: an incoming-call event (individual, from ALPHA) then its response.
    deliver(bravo, call);
    CHECK(next_is(bravo, Ale2GStationEventType::incoming_call, event));
    CHECK(event.call_type == Ale2GCallType::individual);
    CHECK(event.peer() == std::string_view{"ALPHA"});
    CHECK(next_is(bravo, Ale2GStationEventType::transmit, event));
    const Ale2GFrame response = bravo.outgoing();
    bravo.on_transmit_complete(played(response)); // BRAVO now awaits the acknowledgment
    CHECK(bravo.state() == Ale2GLinkState::awaiting_ack);

    // ALPHA hears the response, acknowledges, and links on sending the ack.
    deliver(alpha, response);
    CHECK(next_is(alpha, Ale2GStationEventType::transmit, event));
    alpha.on_transmit_complete(played(alpha.outgoing()));
    CHECK(next_is(alpha, Ale2GStationEventType::linked, event));
    CHECK(alpha.is_linked());
    CHECK(alpha.peer() == std::string_view{"BRAVO"});
}

// The facade's traffic report (note_link_traffic) restarts the wait-for-activity timer at the
// audio clock. A 3 s timer keeps the audio short; the rule itself is tested at the link station.
void test_station_host_traffic_restarts_the_activity_timer() noexcept
{
    Ale2GLinkTiming timing = patient_timing();
    timing.wait_for_activity_ms = 3000U;
    Ale2GStation alpha{};
    Ale2GStation bravo{};
    CHECK(alpha.open("ALPHA", timing).is_ok());
    CHECK(bravo.open("BRAVO", patient_timing()).is_ok());
    CHECK(!alpha.note_link_traffic("BRAVO")); // not linked yet

    CHECK(alpha.begin_call("BRAVO").is_ok());
    Ale2GStationEvent event{};
    CHECK(next_is(alpha, Ale2GStationEventType::transmit, event));
    const Ale2GFrame call = alpha.outgoing();
    alpha.on_transmit_complete(played(call));
    deliver(bravo, call);
    CHECK(next_is(bravo, Ale2GStationEventType::incoming_call, event));
    CHECK(next_is(bravo, Ale2GStationEventType::transmit, event));
    const Ale2GFrame response = bravo.outgoing();
    deliver(alpha, response);
    CHECK(next_is(alpha, Ale2GStationEventType::transmit, event));
    alpha.on_transmit_complete(played(alpha.outgoing()));
    CHECK(next_is(alpha, Ale2GStationEventType::linked, event));

    // 2 s into the 3 s: a report for another station changes nothing, the peer's restarts the count.
    advance(alpha, 2000U);
    CHECK(!alpha.note_link_traffic("CHARLIE"));
    CHECK(alpha.note_link_traffic("BRAVO"));
    advance(alpha, 2000U); // 4 s after the link came up, 2 s after the report
    CHECK(alpha.is_linked());
    CHECK(!alpha.next_event(event));
    advance(alpha, 1100U); // past 3 s after the report
    CHECK(next_is(alpha, Ale2GStationEventType::link_ended, event));
    CHECK(!alpha.is_linked());
    CHECK(!alpha.note_link_traffic("BRAVO"));
}

void test_station_message_delivery() noexcept
{
    Ale2GStation alpha{};
    Ale2GStation bravo{};
    CHECK(alpha.open("ALPHA", patient_timing()).is_ok());
    CHECK(bravo.open("BRAVO", patient_timing()).is_ok());

    CHECK(alpha.begin_call("BRAVO", "HELLO").is_ok()); // a call carrying an AMD message
    Ale2GStationEvent event{};
    CHECK(next_is(alpha, Ale2GStationEventType::transmit, event));
    const Ale2GFrame call = alpha.outgoing();
    alpha.on_transmit_complete(played(call));

    deliver(bravo, call);
    // incoming call, then the delivered message text (which the link layer alone never surfaces).
    CHECK(next_is(bravo, Ale2GStationEventType::incoming_call, event));
    CHECK(next_is(bravo, Ale2GStationEventType::message, event));
    // The partial final triplet pads with SPACE, the AMD codec convention: the
    // pad is protocol fill the receiver preserves verbatim, and a literal '@'
    // in the text survives because it is no longer also the filler.
    CHECK(event.message() == std::string_view{"HELLO "});
    CHECK(bravo.received_message() == std::string_view{"HELLO "});
}

void test_station_message_padding_remainders() noexcept
{
    // One case per remainder class, plus the literal-'@' survival the old
    // address-filler padding made impossible to distinguish from fill.
    const auto round_trip = [](std::string_view sent, std::string_view received)
    {
        Ale2GStation alpha{};
        Ale2GStation bravo{};
        CHECK(alpha.open("ALPHA", patient_timing()).is_ok());
        CHECK(bravo.open("BRAVO", patient_timing()).is_ok());
        CHECK(alpha.begin_call("BRAVO", sent).is_ok());
        Ale2GStationEvent event{};
        CHECK(next_is(alpha, Ale2GStationEventType::transmit, event));
        const Ale2GFrame call = alpha.outgoing();
        alpha.on_transmit_complete(played(call));
        deliver(bravo, call);
        CHECK(next_is(bravo, Ale2GStationEventType::incoming_call, event));
        CHECK(next_is(bravo, Ale2GStationEventType::message, event));
        CHECK(event.message() == received);
    };

    round_trip("HI73", "HI73  ");  // remainder one: two pad spaces
    round_trip("HELLO", "HELLO "); // remainder two: one pad space
    round_trip("YES", "YES");      // whole triplets: no pad at all
    round_trip("CQ @", "CQ @  ");  // a literal '@' is text, never filler
}

void test_station_link_quality() noexcept
{
    Ale2GStation alpha{};
    Ale2GStation bravo{};
    CHECK(alpha.open("ALPHA", patient_timing()).is_ok());
    CHECK(bravo.open("BRAVO", patient_timing()).is_ok());

    CHECK(alpha.begin_call("BRAVO").is_ok());
    Ale2GStationEvent event{};
    CHECK(next_is(alpha, Ale2GStationEventType::transmit, event));
    const Ale2GFrame call = alpha.outgoing();

    deliver(bravo, call);
    // The received call carried a link-quality measurement (a clean rendered frame: near-perfect).
    const Ale2GLinkQuality quality = bravo.link_quality();
    CHECK(quality.valid);
    CHECK(quality.score() >= ale_lqa_votes_per_word - 4U); // clean channel: few, ideally zero, bad votes
}

// A.5.4.1.1: a word the receiver could not decode counts 48 in the frame's coarse BER. The same call is
// delivered twice, once whole and once with the audio of one interior word replaced by silence (a
// fade swallowing it), and the second must read worse by about one word in the frame's length.
void test_station_lost_word_lowers_link_quality() noexcept
{
    Ale2GFrame call{};
    CHECK(ale_build_individual_call(call, "BRAVO", "ALPHA", 3U, Ale2GWordType::tis).is_ok());

    const auto heard = [&call](bool lose_a_word) noexcept
    {
        Ale2GStation bravo{};
        CHECK(bravo.open("BRAVO", patient_timing()).is_ok());
        std::vector<float> audio = render(call);

        if (lose_a_word)
        {
            // The render puts 4 symbols of lead silence before the first word; take word 4 out.
            const std::size_t first = (4U + (4U * ale_symbols_per_word)) * ale_samples_per_symbol;
            const std::size_t count = ale_symbols_per_word * ale_samples_per_symbol;
            std::fill_n(audio.begin() + static_cast<std::ptrdiff_t>(first), count, 0.0F);
        }

        bravo.process_audio(std::span<const float>{audio.data(), audio.size()});
        advance(bravo, station_idle_ms + 1U);
        return bravo.link_quality();
    };

    const Ale2GLinkQuality whole = heard(false);
    const Ale2GLinkQuality holed = heard(true);
    CHECK(whole.valid);
    CHECK(holed.valid);
    // One lost word in a frame of nine adds about 48 / 10 = 4 or 5 votes to the mean.
    CHECK(holed.vote_disagreements >= (whole.vote_disagreements + 3U));
}

void test_station_not_for_us_is_silent() noexcept
{
    // A call to someone else produces no events and no state change.
    Ale2GStation observer{};
    CHECK(observer.open("CHARLIE", patient_timing()).is_ok());

    Ale2GFrame call{};
    CHECK(ale_build_individual_call(call, "BRAVO", "ALPHA", 3U, Ale2GWordType::tis).is_ok());
    deliver(observer, call);

    Ale2GStationEvent event{};
    CHECK(!observer.next_event(event));
    CHECK(observer.state() == Ale2GLinkState::idle);
}

// An AllCall reaches the station as an incoming call and a stop-and-listen naming the broadcaster
// (A.5.5.4.4). One whose broadcaster address is longer than any address may be (A.5.2.3.2) names
// nobody - not the broadcaster heard before - and its stop-and-listen carries unusable_address.
void test_station_allcall_broadcaster() noexcept
{
    Ale2GStation station{};
    CHECK(station.open("KG7HF", patient_timing()).is_ok());

    Ale2GFrame first{};
    CHECK(ale_build_individual_call(first, ale_global_allcall_address, "BRAVO", 3U, Ale2GWordType::tis).is_ok());
    deliver(station, first);
    Ale2GStationEvent event{};
    CHECK(next_is(station, Ale2GStationEventType::incoming_call, event));
    CHECK(event.call_type == Ale2GCallType::allcall);
    CHECK(next_is(station, Ale2GStationEventType::stop_and_listen, event));
    CHECK(event.peer() == std::string_view{"BRAVO"});
    CHECK(event.abort_reason == Ale2GLinkAbort::none);

    // Three TO @?@ words, then a COMPLETE 21-character conclusion (TIS ABC, DATA DEF, ... REP STU).
    Ale2GFrame long_call{};
    bool built = true;

    for (int copy = 0; copy < 3; ++copy)
    {
        built = built && long_call.add_word(ale_pack_word(Ale2GWordType::to, '@', '?', '@')).is_ok();
    }

    built = built && long_call.add_word(ale_pack_word(Ale2GWordType::tis, 'A', 'B', 'C')).is_ok() && long_call.add_word(ale_pack_word(Ale2GWordType::data, 'D', 'E', 'F')).is_ok() &&
            long_call.add_word(ale_pack_word(Ale2GWordType::rep, 'G', 'H', 'I')).is_ok() && long_call.add_word(ale_pack_word(Ale2GWordType::data, 'J', 'K', 'L')).is_ok() &&
            long_call.add_word(ale_pack_word(Ale2GWordType::rep, 'M', 'N', 'O')).is_ok() && long_call.add_word(ale_pack_word(Ale2GWordType::data, 'P', 'Q', 'R')).is_ok() &&
            long_call.add_word(ale_pack_word(Ale2GWordType::rep, 'S', 'T', 'U')).is_ok();
    CHECK(built);

    // A second of quiet line between the two broadcasts, as on the air. Without it this stepped
    // harness does not reassemble the second frame (the re-acquisition limit noted above
    // test_station_call_response_link).
    constexpr std::uint32_t quiet_line_ms = 1000U;
    advance(station, quiet_line_ms);
    CHECK(!station.next_event(event));

    deliver(station, long_call);
    CHECK(next_is(station, Ale2GStationEventType::incoming_call, event));
    CHECK(event.peer().empty());
    CHECK(next_is(station, Ale2GStationEventType::stop_and_listen, event));
    CHECK(event.peer().empty());
    CHECK(event.abort_reason == Ale2GLinkAbort::unusable_address);
    CHECK(station.state() == Ale2GLinkState::idle);
}

constexpr Ale2GHalfloopKey lp_test_key = {0x2B, 0x7E, 0x15, 0x16, 0x28, 0xAE, 0xD2, 0xA6, 0xAB, 0xF7, 0x15, 0x88, 0x09, 0xCF, 0x4F, 0x3C};

[[nodiscard]] Ale2GLpSeedFields lp_base_tod() noexcept
{
    Ale2GLpSeedFields fields{};
    fields.month = 5U;
    fields.day = 8U;
    fields.coarse_minutes = (15U * 60U) + 57U;
    fields.fine_seconds = 34U;
    fields.frequency_hz = 1755000U;
    return fields;
}

// Reassemble a frame's words as the receiver would, to inspect an outgoing frame's identity.
[[nodiscard]] Ale2GReceivedFrame station_reassemble(std::span<const std::uint32_t> words) noexcept
{
    Ale2GFrameAssembler assembler{};
    std::size_t symbol = 100U;
    for (const std::uint32_t value : words)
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

// A CONCLUDED frame completes one Trw after its last word, and NOT before.
//
// This is the measured defect, not a tidy-up: with the four-word rule a response was
// complete on the air 1363 ms before the caller's timeout and was not recognised until the
// millisecond the caller gave up (two stations on one audio cable; -205 ms margin, +971 ms
// at one Trw). Nothing in the suite pinned the threshold, so this test exists to make a
// future "simplification" back to one constant fail here rather than on the air.
void test_station_concluded_frame_completes_in_one_word_time() noexcept
{
    Ale2GStation alpha{};
    Ale2GStation bravo{};
    CHECK(alpha.open("ALPHA", patient_timing()).is_ok());
    CHECK(bravo.open("BRAVO", patient_timing()).is_ok());

    CHECK(alpha.begin_call("BRAVO").is_ok());
    Ale2GStationEvent event{};
    CHECK(next_is(alpha, Ale2GStationEventType::transmit, event));
    const Ale2GFrame call = alpha.outgoing();
    alpha.on_transmit_complete(played(call));

    // The audio alone, without advancing the clock: the frame is complete on the air but no
    // silence has yet been observed, so nothing may be delivered.
    const std::vector<float> audio = render(call);
    bravo.process_audio(std::span<const float>{audio.data(), audio.size()});
    CHECK(!bravo.next_event(event));

    // Short of one Trw, still nothing: the rule is a word time, not "immediately".
    advance(bravo, ale_redundant_word_ms - 1U);
    CHECK(!bravo.next_event(event));

    // Past one Trw, the call arrives - WITHOUT waiting ale_frame_gap_words word times.
    advance(bravo, 2U);
    CHECK(next_is(bravo, Ale2GStationEventType::incoming_call, event));
    CHECK(event.peer() == std::string_view{"ALPHA"});
}

// An UNCONCLUDED frame keeps the long tolerance, because a missing word may be a fade
// rather than the end of the transmission. Shortening this would cut one faded
// transmission into two, which is the risk the fix above has to not create.
void test_station_unconcluded_frame_keeps_the_fade_tolerance() noexcept
{
    Ale2GStation alpha{};
    Ale2GStation bravo{};
    CHECK(alpha.open("ALPHA", patient_timing()).is_ok());
    CHECK(bravo.open("BRAVO", patient_timing()).is_ok());

    CHECK(alpha.begin_call("BRAVO").is_ok());
    Ale2GStationEvent event{};
    CHECK(next_is(alpha, Ale2GStationEventType::transmit, event));
    const Ale2GFrame call = alpha.outgoing();
    alpha.on_transmit_complete(played(call));

    // Feed only the FIRST FEW WORDS - the fade case, cut well before the conclusion.
    //
    // Not "the frame minus its last word": the conclusion of a call to a 5-character address
    // is itself two words (TIS[ALP] then DATA[HA@]), so dropping one word leaves the TIS
    // standing and the frame IS concluded, with an incomplete origin chain. That case is
    // handled by completing it - the old four-word rule reached the same incomplete frame,
    // only 1176 ms later, so nothing is lost by not waiting. Here we want a frame with no
    // conclusion at all, so we keep three words and the lead-in silence render() adds.
    const std::vector<float> audio = render(call);
    const std::size_t word_samples = ale_symbols_per_word * ale_samples_per_symbol;
    const std::size_t lead_samples = 4U * ale_samples_per_symbol;
    const std::size_t truncated = lead_samples + (3U * word_samples);
    CHECK(audio.size() > truncated);
    bravo.process_audio(std::span<const float>{audio.data(), truncated});

    // One Trw of silence must NOT end it: the next word may still be coming.
    advance(bravo, ale_redundant_word_ms + 1U);
    CHECK(!bravo.next_event(event));

    // Nor at half the gap.
    advance(bravo, (ale_frame_gap_words / 2U) * ale_redundant_word_ms);
    CHECK(!bravo.next_event(event));

    // What this test does NOT assert, and why: at the full gap the frame is flushed, but a
    // frame with no conclusion carries no caller identity, so the facade has no incoming call
    // to report and emits nothing. That silence is correct, and it is the same before and
    // after this change - so the observable property worth checking is the one above: a frame
    // that might still be arriving is not cut short.
    advance(bravo, ale_frame_gap_words * ale_redundant_word_ms);
    CHECK(!bravo.next_event(event));
}

// A tail word reported LATE is still part of the frame.
//
// The receiver emits a word some way after the audio that carried it - it needs the whole
// word, plus look-ahead, before it can decide. Measured from the REPORT, one Trw can expire
// while the last word of a transmission is still in the pipeline, and then the frame
// completes without it. That is not hypothetical: it cost a link on a noiseless cable,
// where the responder heard this station's KG7HF as "KG7" and correctly replied to "KG7",
// which is not our address.
//
// Counting samples instead makes the threshold mean one Trw of silence ON THE AIR. The
// frame's last word is then kept however late the decoder got round to announcing it, and
// the identity arrives whole - which is what this asserts.
void test_station_late_reported_tail_word_is_kept() noexcept
{
    Ale2GStation alpha{};
    Ale2GStation bravo{};
    CHECK(alpha.open("ALPHA", patient_timing()).is_ok());
    CHECK(bravo.open("BRAVO", patient_timing()).is_ok());

    CHECK(alpha.begin_call("BRAVO").is_ok());
    Ale2GStationEvent event{};
    CHECK(next_is(alpha, Ale2GStationEventType::transmit, event));
    const Ale2GFrame call = alpha.outgoing();
    alpha.on_transmit_complete(played(call));

    // Small blocks, so the last word's report lands in a block after the one that carried
    // its audio. 512 samples is a third of a symbol: no block boundary coincides with a
    // word boundary, which is the point.
    const std::vector<float> audio = render(call);
    constexpr std::size_t block = 512U;

    for (std::size_t fed = 0U; fed < audio.size(); fed += block)
    {
        const std::size_t count = std::min(block, audio.size() - fed);
        bravo.process_audio(std::span<const float>{audio.data() + fed, count});
    }

    // Exactly one Trw of silence, fed in the same small blocks.
    advance(bravo, ale_redundant_word_ms + 1U, block);

    // The call arrives, and ALPHA is ALPHA - not a prefix of it. A dropped tail word would
    // show up here as a short peer, which is precisely how the live failure presented.
    CHECK(next_is(bravo, Ale2GStationEventType::incoming_call, event));
    CHECK(event.peer() == std::string_view{"ALPHA"});
    CHECK(event.peer().size() == 5U);
}

void test_station_lp_protected_link() noexcept
{
    const Ale2GLpConfig cfg{Ale2GLpApplicationLevel::al2_unclassified_enhanced, lp_test_key, false};
    Ale2GLinkTiming timing = patient_timing();
    timing.scanning_words = 4U; // a short scanning call keeps the rendered audio small

    Ale2GStation alpha{};
    Ale2GStation bravo{};
    CHECK(alpha.open("KG7HF", timing).is_ok());
    CHECK(bravo.open("BRAVO", timing).is_ok());
    alpha.configure_lp(cfg);
    alpha.set_tod(lp_base_tod());
    bravo.configure_lp(cfg);
    bravo.set_tod(lp_base_tod());

    CHECK(alpha.begin_call("BRAVO").is_ok());
    Ale2GStationEvent event{};
    CHECK(next_is(alpha, Ale2GStationEventType::transmit, event));

    // The outgoing frame is genuinely protected: it does NOT reassemble to the plaintext call, but
    // unprotecting it with the matching key/TOD/tsc_words does.
    const auto outgoing = alpha.outgoing().words();
    CHECK(station_reassemble(outgoing).destination() == nullptr || station_reassemble(outgoing).destination()->view() != "BRAVO");

    Ale2GFrame recovered{};
    for (const std::uint32_t value : outgoing)
    {
        CHECK(recovered.add_word(value).is_ok());
    }
    ale_lp_unprotect_frame(recovered, lp_test_key, lp_base_tod(), ale_lp_pi_seconds(cfg.level), timing.scanning_words);
    const Ale2GReceivedFrame plain = station_reassemble(recovered.words());
    CHECK((plain.destination() != nullptr) && (plain.destination()->view() == "BRAVO"));
    CHECK((plain.origin() != nullptr) && (plain.origin()->view() == "KG7HF"));

    // Full audio loopback: bravo, sharing the key/TOD, decrypts the protected transmission and sees
    // the call from KG7HF. If TX were not protected (or RX not decrypting), the LP receiver would
    // decrypt plaintext into garbage and no call would arrive - so this proves both ends.
    deliver(bravo, alpha.outgoing());
    CHECK(next_is(bravo, Ale2GStationEventType::incoming_call, event));
    CHECK(event.peer() == "KG7HF");
}

// Keep both peers on one time-of-day clock while exercising normal audio block/tick
// boundaries. Receiver tracking must survive these calls within a transmission.
struct LpExchangeClock
{
    std::uint64_t samples{};
    std::uint8_t pi_seconds{};

    [[nodiscard]] Ale2GLpSeedFields tod() const noexcept
    {
        Ale2GLpSeedFields value = lp_base_tod();
        std::uint32_t seconds = (value.coarse_minutes * 60U) + value.fine_seconds + static_cast<std::uint32_t>(samples / ale_audio_sample_rate_hz.hertz());
        seconds -= seconds % pi_seconds;
        value.coarse_minutes = seconds / 60U;
        value.fine_seconds = seconds % 60U;
        return value;
    }

    void feed(Ale2GStation& station, std::span<const float> audio) noexcept
    {
        constexpr std::size_t block_samples = 512U; // smaller than a symbol; no word-aligned shortcut
        for (std::size_t fed = 0U; fed < audio.size(); fed += block_samples)
        {
            const std::size_t count = std::min(block_samples, audio.size() - fed);
            station.set_tod(tod());
            station.process_audio(audio.subspan(fed, count));
            station.on_tick();
            samples += count;
        }
    }

    void transmit(Ale2GStation& sender, Ale2GStation& recipient) noexcept
    {
        const std::vector<float> audio = render(sender.outgoing());
        sender.on_transmit_complete(audio.size());
        feed(recipient, audio);
        const std::size_t quiet_samples = (static_cast<std::size_t>(station_idle_ms + 1U) * ale_audio_sample_rate_hz.hertz()) / 1000U;
        const std::vector<float> quiet(quiet_samples, 0.0F);
        feed(recipient, quiet);
    }
};

void test_station_lp_three_leg_turnaround(Ale2GLpApplicationLevel level) noexcept
{
    const Ale2GLpConfig cfg{level, lp_test_key, false};
    Ale2GLinkTiming timing = patient_timing();
    timing.scanning_words = 4U;
    Ale2GStation alpha{};
    Ale2GStation bravo{};
    CHECK(alpha.open("KG7HF", timing).is_ok());
    CHECK(bravo.open("BRAVO", timing).is_ok());
    alpha.configure_lp(cfg);
    bravo.configure_lp(cfg);
    LpExchangeClock clock{0U, ale_lp_pi_seconds(level)};
    Ale2GStationEvent event{};

    // Successive exchanges share the original key/configuration and the advancing TOD.
    // No configure_lp() reset stands in for the production TX-to-RX transition.
    for (unsigned exchange = 0U; exchange < 2U; ++exchange)
    {
        alpha.set_tod(clock.tod());
        bravo.set_tod(clock.tod());
        CHECK(alpha.begin_call("BRAVO").is_ok());
        CHECK(next_is(alpha, Ale2GStationEventType::transmit, event));
        clock.transmit(alpha, bravo);
        CHECK(next_is(bravo, Ale2GStationEventType::incoming_call, event));
        CHECK(event.peer() == "KG7HF");
        CHECK(next_is(bravo, Ale2GStationEventType::transmit, event));
        CHECK(bravo.state() == Ale2GLinkState::responding);
        clock.transmit(bravo, alpha);
        CHECK(next_is(alpha, Ale2GStationEventType::transmit, event));
        CHECK(alpha.state() == Ale2GLinkState::acknowledging);
        clock.transmit(alpha, bravo);
        CHECK(next_is(alpha, Ale2GStationEventType::linked, event));
        CHECK(next_is(bravo, Ale2GStationEventType::linked, event));
        CHECK(alpha.is_linked());
        CHECK(bravo.is_linked());
        CHECK(!alpha.next_event(event));
        CHECK(!bravo.next_event(event));
        alpha.release();
        bravo.release();
    }
}

// Changing the time before local TX completion must survive the receive reset.
// No set_tod() or configure_lp() call is allowed between completion and this ACK.
void test_station_lp_turnaround_keeps_seed() noexcept
{
    const Ale2GLpConfig cfg{Ale2GLpApplicationLevel::al2_unclassified_enhanced, lp_test_key, false};
    Ale2GStation bravo{};
    CHECK(bravo.open("BRAVO", patient_timing()).is_ok());
    bravo.configure_lp(cfg);
    bravo.set_tod(lp_base_tod());
    Ale2GFrame call{};
    CHECK(ale_build_individual_call(call, "BRAVO", "KG7HF", 4U, Ale2GWordType::tis).is_ok());
    ale_lp_protect_frame(call, lp_test_key, lp_base_tod(), 2U, 4U);
    deliver_live(bravo, call);
    Ale2GStationEvent event{};
    CHECK(next_is(bravo, Ale2GStationEventType::incoming_call, event));
    CHECK(next_is(bravo, Ale2GStationEventType::transmit, event));

    Ale2GLpSeedFields supplied_tod = lp_base_tod();
    supplied_tod.coarse_minutes += 7U; // well outside the old acquisition window
    bravo.set_tod(supplied_tod);
    bravo.on_transmit_complete(played(bravo.outgoing()));
    Ale2GFrame ack{};
    CHECK(ale_build_reply(ack, "BRAVO", "KG7HF", Ale2GWordType::twas).is_ok());
    ale_lp_protect_frame(ack, lp_test_key, supplied_tod, 2U, 0U);
    deliver_live(bravo, ack);
    CHECK(next_is(bravo, Ale2GStationEventType::linked, event));
    CHECK(bravo.is_linked());
}

void test_station_lp_wrong_key_rejects() noexcept
{
    const Ale2GLpConfig alpha_cfg{Ale2GLpApplicationLevel::al2_unclassified_enhanced, lp_test_key, false};
    constexpr Ale2GHalfloopKey wrong_key = {0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0x99, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF};
    const Ale2GLpConfig bravo_cfg{Ale2GLpApplicationLevel::al2_unclassified_enhanced, wrong_key, false};

    Ale2GLinkTiming timing = patient_timing();
    timing.scanning_words = 4U;

    Ale2GStation alpha{};
    Ale2GStation bravo{};
    CHECK(alpha.open("KG7HF", timing).is_ok());
    CHECK(bravo.open("BRAVO", timing).is_ok());
    alpha.configure_lp(alpha_cfg);
    alpha.set_tod(lp_base_tod());
    bravo.configure_lp(bravo_cfg);
    bravo.set_tod(lp_base_tod());

    CHECK(alpha.begin_call("BRAVO").is_ok());
    Ale2GStationEvent event{};
    CHECK(next_is(alpha, Ale2GStationEventType::transmit, event));

    deliver(bravo, alpha.outgoing());
    // The wrong key cannot decrypt the protected words plausibly, so no call is delivered.
    CHECK(!bravo.next_event(event));
    CHECK(bravo.state() == Ale2GLinkState::idle);
}

} // namespace

void run_ale_2g_station_tests() noexcept
{
    test_station_call_response_link();
    test_station_long_response_is_waited_for();
    test_station_host_traffic_restarts_the_activity_timer();
    test_station_message_delivery();
    test_station_message_padding_remainders();
    test_station_link_quality();
    test_station_lost_word_lowers_link_quality();
    test_station_not_for_us_is_silent();
    test_station_allcall_broadcaster();
    test_station_concluded_frame_completes_in_one_word_time();
    test_station_unconcluded_frame_keeps_the_fade_tolerance();
    test_station_late_reported_tail_word_is_kept();
    test_station_lp_protected_link();
    test_station_lp_three_leg_turnaround(Ale2GLpApplicationLevel::al1_unclassified);
    test_station_lp_three_leg_turnaround(Ale2GLpApplicationLevel::al2_unclassified_enhanced);
    test_station_lp_turnaround_keeps_seed();
    test_station_lp_wrong_key_rejects();
}

} // namespace modem_test
