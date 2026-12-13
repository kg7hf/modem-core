// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// 2G ALE transmit render (modem/m141/modulation/ale_tx_render.hpp): a frame to the
// audio a station transmits, sized and checked against caller storage.
//
//
#include "modem/m141/modulation/ale_tx_render.hpp"
#include "modem/m141/modulation/ale_tx_render_host.hpp"
#include "modem/m141/modulation/tone_synth.hpp"
#include "modem/m141/orderwire/ale_lqa.hpp"
#include "modem/m141/profiles/ale_2g_profile.hpp"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace
{

using namespace ::modem::m141;
using ::modem::common::StatusCode;

constexpr std::size_t samples_per_word = ale_samples_per_symbol * ale_symbols_per_word;
constexpr std::size_t original_prefix = 12U;

} // namespace

TEST_CASE("A playback is exactly the encoder's symbols through the tone synthesizer", "[m141][tx-render]")
{
    Ale2GFrame frame{};
    CHECK(render_ale_playback(frame).error().code == StatusCode::invalid_argument);
    REQUIRE(ale_build_individual_call(frame, "ALPHA", "NORTH", 12U, Ale2GWordType::tis).is_ok());
    const auto native = render_ale_playback(frame);
    REQUIRE(native.has_value());
    const auto symbols = frame.symbol_count();
    REQUIRE(native.value().size() == symbols * ale_samples_per_symbol);

    std::vector<std::uint8_t> wire(symbols);
    const auto encoded = ale_encode_frame(frame, wire);
    REQUIRE(encoded.has_value());
    std::vector<float> expected(native.value().size());
    REQUIRE(ale_render_symbols(wire, ale_default_amplitude, expected).has_value());
    CHECK(std::ranges::equal(native.value(), expected));
}

TEST_CASE("An extended scanning call repeats its first word and keeps the original frame as its suffix", "[m141][tx-render]")
{
    constexpr std::string_view message = "HI PAUL@ 73";
    bool with_message{};
    SECTION("30 second directed LQA call") {}
    SECTION("35 second AMD call")
    {
        with_message = true;
    }
    Ale2GFrame frame{};
    if (with_message)
    {
        REQUIRE(ale_build_message(frame, "KM4CZU", "KG7HF", message, original_prefix, Ale2GWordType::tis).is_ok());
    }
    else
    {
        const auto lqa = ale_build_lqa_word({.report_requested = true});
        REQUIRE(ale_build_individual_call(frame, "KM4CZU", "KG7HF", original_prefix, Ale2GWordType::tis, lqa).is_ok());
    }
    CHECK_FALSE(render_ale_scanning_call(frame, 0U, 30U));
    CHECK_FALSE(render_ale_scanning_call(frame, frame.words().size(), 30U));
    CHECK_FALSE(render_ale_scanning_call(frame, original_prefix + 2U, 30U));
    CHECK_FALSE(render_ale_scanning_call(frame, original_prefix, 61U));

    const auto original = render_ale_playback(frame);
    const auto extended = render_ale_scanning_call(frame, original_prefix, with_message ? 35U : 30U);
    REQUIRE(original);
    REQUIRE(extended);
    const std::size_t prefix_words = with_message ? 90U : 77U;
    const auto samples = std::span{extended.value()};
    const auto added = (prefix_words - original_prefix) * samples_per_word;
    REQUIRE(samples.size() == added + original.value().size());
    CHECK(samples.size() == (with_message ? 100U : 84U) * samples_per_word);
    CHECK(std::ranges::equal(samples.subspan(added), original.value()));
    const auto first = std::span{original.value()}.first(samples_per_word);
    for (std::size_t offset = 0U; offset < added; offset += samples_per_word)
    {
        CHECK(std::ranges::equal(samples.subspan(offset, samples_per_word), first));
    }

    if (with_message)
    {
        Ale2GFrame maximum{};
        REQUIRE(ale_build_message(maximum, "ABCDEFGHIJKLMNO", "PQRSTUVWXYZ0123", std::string(90U, 'A'), original_prefix, Ale2GWordType::tis).is_ok());
        const auto max_audio = render_ale_scanning_call(maximum, original_prefix, 60U);
        REQUIRE(max_audio);
        CHECK(max_audio.value().size() == (154U + 45U) * samples_per_word);
    }
}

TEST_CASE("The host transmit storage holds the longest scanning call and the longest sounding", "[m141][tx-render]")
{
    // The storage is sized for a 60 second call prefix and a whole frame.
    static_assert(ale_tx_max_samples >= (ale_tx_max_scanning_prefix_words + ale_max_frame_words) * samples_per_word);
    static_assert(ale_tx_max_samples >= ale_tx_max_sounding_words * samples_per_word);
    CHECK(ale_scanning_call_words(60'000U) <= ale_tx_max_scanning_prefix_words);

    AleHostTxStorage storage;
    Ale2GFrame maximum{};
    REQUIRE(ale_build_message(maximum, "ABCDEFGHIJKLMNO", "PQRSTUVWXYZ0123", std::string(90U, 'A'), original_prefix, Ale2GWordType::tis).is_ok());

    // The call that fills the most storage, rendered into the host's own block.
    const auto call_samples = ale_scanning_call_sample_count(maximum, original_prefix, 60U);
    REQUIRE(call_samples);
    CHECK(call_samples.value() == (154U + 45U) * samples_per_word);
    const auto call = render_ale_scanning_call_into(maximum, original_prefix, 60U, storage.view());
    REQUIRE(call);
    CHECK(call.value() == call_samples.value());
    const auto reference = render_ale_scanning_call(maximum, original_prefix, 60U);
    REQUIRE(reference);
    CHECK(std::ranges::equal(storage.view().samples.first(call.value()), reference.value()));

    // The longest sounding a station accepts: sixty seconds rounded up to whole addresses.
    Ale2GFrame sounding{};
    REQUIRE(ale_build_sounding(sounding, Ale2GWordType::twas, "ABCDEFGHIJKLMNO", 1U).is_ok());
    const std::size_t address_ms = sounding.duration_ms();
    const std::size_t repetitions = (60'000U + address_ms - 1U) / address_ms;
    const auto sounded = render_ale_playback_into(sounding, repetitions, storage.view());
    REQUIRE(sounded);
    CHECK(sounded.value() == sounding.symbol_count() * repetitions * ale_samples_per_symbol);
    CHECK(sounded.value() <= ale_tx_max_samples);
}

TEST_CASE("A render that does not fit the storage is refused and writes nothing", "[m141][tx-render]")
{
    Ale2GFrame frame{};
    REQUIRE(ale_build_individual_call(frame, "ALPHA", "NORTH", 12U, Ale2GWordType::tis).is_ok());
    const auto needed = ale_playback_sample_count(frame);
    REQUIRE(needed);

    std::vector<float> samples(needed.value() - 1U, -1.0F);
    std::vector<std::uint8_t> symbols(frame.symbol_count(), 7U);
    const auto short_samples = render_ale_playback_into(frame, 1U, AleTxStorage{samples, symbols});
    REQUIRE_FALSE(short_samples);
    CHECK(short_samples.error().code == StatusCode::buffer_too_small);

    std::vector<float> all_samples(needed.value(), -1.0F);
    std::vector<std::uint8_t> short_symbols(frame.symbol_count() - 1U, 7U);
    const auto short_symbol_room = render_ale_playback_into(frame, 1U, AleTxStorage{all_samples, short_symbols});
    REQUIRE_FALSE(short_symbol_room);
    CHECK(short_symbol_room.error().code == StatusCode::buffer_too_small);

    CHECK(std::ranges::all_of(samples, [](float sample) { return sample == -1.0F; }));
    CHECK(std::ranges::all_of(all_samples, [](float sample) { return sample == -1.0F; }));
    CHECK(std::ranges::all_of(symbols, [](std::uint8_t symbol) { return symbol == 7U; }));
    CHECK(std::ranges::all_of(short_symbols, [](std::uint8_t symbol) { return symbol == 7U; }));
}

TEST_CASE("A sounding repeats its address chain to fill the operator's duration", "[m141][tx-render]")
{
    Ale2GFrame sounding{};
    REQUIRE(ale_build_sounding(sounding, Ale2GWordType::twas, "ABCDEFGHIJKLMNO", 1U).is_ok());
    const std::size_t address_ms = sounding.duration_ms();
    REQUIRE(address_ms != 0U);

    for (const std::uint32_t seconds : {ale_min_sounding_duration_s, ale_default_sounding_duration_s, ale_max_sounding_duration_s})
    {
        const auto repetitions = ale_sounding_repetitions(sounding, seconds);
        REQUIRE(repetitions);
        const std::size_t target_ms = std::size_t{seconds} * 1000U;
        // Whole repetitions, at least the target, and less than one repetition over it.
        CHECK(repetitions.value() * address_ms >= target_ms);
        CHECK((repetitions.value() - 1U) * address_ms < target_ms);
        CHECK(render_ale_playback_into(sounding, repetitions.value(), AleHostTxStorage{}.view()));
    }

    CHECK(ale_sounding_repetitions(sounding, ale_min_sounding_duration_s - 1U).error().code == StatusCode::invalid_argument);
    CHECK(ale_sounding_repetitions(sounding, ale_max_sounding_duration_s + 1U).error().code == StatusCode::invalid_argument);
    CHECK(ale_sounding_repetitions(Ale2GFrame{}, ale_default_sounding_duration_s).error().code == StatusCode::invalid_argument);
}
