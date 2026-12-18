// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// 2G ALE receive path (modem/m141/rx/reception_decoder.hpp): accepted words and
// audio to described receptions. These checks exercise the portable decoder;
// each host tests its own receive-service integration separately.
#include "modem/m141/rx/reception_decoder.hpp"

#include "modem/common/convert.hpp"
#include "modem/m141/fec/word_coding.hpp"
#include "modem/m141/modulation/tone_synth.hpp"
#include "modem/m141/orderwire/ale_lqa.hpp"
#include "modem/m141/orderwire/ale_orderwire.hpp"
#include "modem/m141/rx/symbol_timing.hpp"
#include "modem/m141/rx/tone_detector.hpp"
#include "modem/m141/rx/word_tracker.hpp"
#include "modem/m141/words/ale_frame.hpp"
#include "modem/m141/words/ale_word.hpp"
#include "tests/ale_import/support/test_channel.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <optional>
#include <random>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace
{

using namespace ::modem::m141;
using ::modem::common::Status;
using ::modem::common::StatusCode;

constexpr std::size_t word_samples = ale_symbols_per_word * ale_samples_per_symbol;

// Receptions and discontinuities in arrival order, and every deliverable frame.
class Capture final : public Ale2GReceptionSink
{
public:
    struct Entry
    {
        bool discontinuity{};
        Ale2GReceptionKind kind{};
        Ale2GSamplePosition position{};
        std::string origin{};
        std::string destination{};
        Ale2GReceptionDetails detail{};
    };

    explicit Capture(bool accept_recovered = false) noexcept : mAcceptRecovered{accept_recovered} {}

    [[nodiscard]] Status on_reception(const Ale2GReception& reception) noexcept override
    {
        if (reception.deliverable)
        {
            if (delivered_count < delivered.size())
            {
                delivered.at(delivered_count) = *reception.frame;
            }
            ++delivered_count;
        }

        if (count == entries.size())
        {
            return {StatusCode::internal_error, "Test capture overflow"};
        }

        auto& entry = entries.at(count++);
        entry.kind = reception.kind;
        entry.position = reception.end;
        entry.origin = std::string{reception.origin_address};
        entry.destination = std::string{reception.destination_address};
        entry.detail = *reception.details;
        return Status::success();
    }

    [[nodiscard]] Status on_discontinuity(Ale2GSamplePosition next) noexcept override
    {
        if (count == entries.size())
        {
            return {StatusCode::internal_error, "Test capture overflow"};
        }

        auto& entry = entries.at(count++);
        entry.discontinuity = true;
        entry.position = next;
        return Status::success();
    }

    [[nodiscard]] bool accept_recovered_leading_repeat() const noexcept override { return mAcceptRecovered; }

    std::array<Entry, 4U> entries{};
    std::size_t count{};
    std::array<Ale2GReceivedFrame, 8U> delivered{};
    std::size_t delivered_count{};

private:
    bool mAcceptRecovered{};
};

// A tolerant sink for whole-session replays: counts receptions, keeps deliverable frames.
class DeliveryCounter final : public Ale2GReceptionSink
{
public:
    [[nodiscard]] Status on_reception(const Ale2GReception& reception) noexcept override
    {
        ++count;
        if (reception.deliverable)
        {
            if (delivered_count < delivered.size())
            {
                delivered.at(delivered_count) = *reception.frame;
            }
            ++delivered_count;
        }
        return Status::success();
    }
    [[nodiscard]] Status on_discontinuity(Ale2GSamplePosition) noexcept override { return Status::success(); }
    [[nodiscard]] bool accept_recovered_leading_repeat() const noexcept override { return true; }

    std::size_t count{};
    std::array<Ale2GReceivedFrame, 8U> delivered{};
    std::size_t delivered_count{};
};

class WordFeeder
{
public:
    explicit WordFeeder(Ale2GReceptionFramer& framer) noexcept : mFramer{framer} {}

    void word(std::uint32_t word, std::uint8_t vote_disagreements = 0U, std::optional<Ale2GToneSnr> tone_snr = {}) noexcept
    {
        Ale2GReceivedWord accepted{};
        accepted.word = word;
        accepted.symbol_index = mNextSymbol;
        accepted.vote_disagreements = vote_disagreements;
        accepted.tone_snr = tone_snr;
        mFramer.accept_word(accepted, {1U, mNextSymbol * ale_samples_per_symbol});
        mNextSymbol += ale_symbols_per_word;
    }

    // Time passes with nothing delivered: a word the receiver could not decode.
    void skip(std::size_t words) noexcept { mNextSymbol += words * ale_symbols_per_word; }

private:
    Ale2GReceptionFramer& mFramer;
    std::size_t mNextSymbol{ale_symbols_per_word};
};

[[nodiscard]] std::vector<float> rendered_burst(const Ale2GFrame& frame)
{
    std::vector<std::uint8_t> symbols(frame.symbol_count(), 0U);
    const auto encoded = ale_encode_frame(frame, symbols);
    REQUIRE(encoded.has_value());
    std::vector<float> audio(encoded.value() * ale_samples_per_symbol, 0.0F);
    REQUIRE(ale_render_symbols(std::span{symbols}.first(encoded.value()), ale_default_amplitude, audio).has_value());
    return audio;
}

// Live-sized blocks, as a station's capture path delivers them.
void feed_decoder(Ale2GReceptionDecoder& decoder, std::span<const float> samples)
{
    while (!samples.empty())
    {
        const auto take = std::min<std::size_t>(samples.size(), 480U);
        REQUIRE(decoder.process_audio(samples.first(take)).is_ok());
        samples = samples.subspan(take);
    }
}

void drain(Ale2GReceptionDecoder& decoder)
{
    const std::vector<float> quiet(2U * Ale2GReceptionDecoder::sample_rate_hz, 0.0F);
    feed_decoder(decoder, quiet);
}

struct ExchangeDeliveries
{
    std::size_t messages{};     // TIS frames carrying the AMD, addressed BRAVO
    std::size_t terminations{}; // TWAS frames addressed BRAVO from NORTH
    std::size_t others{};
};

[[nodiscard]] ExchangeDeliveries count_deliveries(std::span<const Ale2GReceivedFrame> frames)
{
    ExchangeDeliveries counted{};
    for (const auto& frame : frames)
    {
        const auto* origin = frame.origin();
        const auto* destination = frame.destination();
        const bool addressed = origin != nullptr && origin->view() == "NORTH" && destination != nullptr && destination->view() == "BRAVO";
        if (addressed && origin->type == Ale2GWordType::tis && frame.has_message)
        {
            ++counted.messages;
        }
        else if (addressed && origin->type == Ale2GWordType::twas)
        {
            ++counted.terminations;
        }
        else
        {
            ++counted.others;
        }
    }
    return counted;
}

[[nodiscard]] ExchangeDeliveries exchange_with_turnaround(std::size_t quiet_ms)
{
    Capture capture{true};
    Ale2GReceptionDecoder decoder;
    REQUIRE(decoder.open(capture).is_ok());

    Ale2GFrame message{};
    REQUIRE(ale_build_reply_message(message, "BRAVO", "NORTH", "LINKED HELLO", Ale2GWordType::tis).is_ok());
    Ale2GFrame termination{};
    REQUIRE(ale_build_reply(termination, "BRAVO", "NORTH", Ale2GWordType::twas).is_ok());

    feed_decoder(decoder, rendered_burst(message));
    const std::vector<float> gap(quiet_ms * (Ale2GReceptionDecoder::sample_rate_hz / 1000U), 0.0F);
    feed_decoder(decoder, gap);
    feed_decoder(decoder, rendered_burst(termination));
    drain(decoder);
    REQUIRE(decoder.finish().is_ok());
    return count_deliveries(std::span{capture.delivered}.first(std::min(capture.delivered_count, capture.delivered.size())));
}

// Deterministic white noise at a channel's own level, and a repeated sounding
// entered after its start, the way a scan lands on a sounding already in progress.
[[nodiscard]] std::vector<float> channel_noise(std::size_t samples, float rms, std::uint32_t seed)
{
    std::mt19937 generator{seed};
    std::normal_distribution<float> normal{0.0F, rms};
    std::vector<float> audio(samples);
    for (auto& sample : audio)
    {
        sample = normal(generator);
    }
    return audio;
}

[[nodiscard]] std::vector<float> sounding_in_progress(float amplitude_scale, float noise_rms, std::uint32_t seed)
{
    Ale2GFrame sounding{};
    REQUIRE(ale_build_sounding(sounding, Ale2GWordType::twas, "KG7HFSTATION", 3U).is_ok());
    auto burst = rendered_burst(sounding);
    // The scan lands one word into the transmission: no quiet of its own before the words.
    burst.erase(burst.begin(), burst.begin() + static_cast<std::ptrdiff_t>(word_samples));
    auto audio = channel_noise(burst.size() + 2U * Ale2GReceptionDecoder::sample_rate_hz, noise_rms, seed);
    for (std::size_t index = 0U; index < burst.size(); ++index)
    {
        audio[index] += burst[index] * amplitude_scale;
    }
    return audio;
}

[[nodiscard]] std::optional<Ale2GEstimatedSnr> sounding_snr(const Capture& capture)
{
    for (std::size_t index = 0U; index < std::min(capture.count, capture.entries.size()); ++index)
    {
        const auto& entry = capture.entries.at(index);
        if (entry.detail.conclusion == Ale2GConclusion::twas && entry.detail.estimated_snr)
        {
            return entry.detail.estimated_snr;
        }
    }
    return std::nullopt;
}

// Raw little-endian mono int16 at 48 kHz, fed in chunk_size blocks.
void feed_recording(Ale2GReceptionDecoder& decoder, const char* path, std::size_t chunk_size, std::size_t* total = nullptr)
{
    std::ifstream raw{path, std::ios::binary};
    REQUIRE(raw.is_open());
    std::array<char, Ale2GReceptionDecoder::maximum_input_samples * 2U> bytes{};
    std::array<float, Ale2GReceptionDecoder::maximum_input_samples> samples{};
    std::size_t sample_total = 0U;
    while (raw)
    {
        raw.read(bytes.data(), static_cast<std::streamsize>(chunk_size * 2U));
        const auto count = static_cast<std::size_t>(raw.gcount());
        REQUIRE(count % 2U == 0U);
        const auto sample_count = count / 2U;
        for (std::size_t sample = 0U; sample < sample_count; ++sample)
        {
            const auto low = std::bit_cast<unsigned char>(bytes.at(sample * 2U));
            const auto high = std::bit_cast<unsigned char>(bytes.at(sample * 2U + 1U));
            const auto packed = static_cast<std::uint16_t>(low + high * 256U);
            samples.at(sample) = static_cast<float>(std::bit_cast<std::int16_t>(packed)) / 32768.0F;
        }
        REQUIRE(decoder.process_audio(std::span{samples}.first(sample_count)).is_ok());
        sample_total += sample_count;
    }
    if (total != nullptr)
    {
        *total = sample_total;
    }
}

// Independent phase-by-phase Goertzel reference. Unlike the sliding DFT search,
// this visits one complete phase at a time and counts the windows it actually sees.
[[nodiscard]] Ale2GTimingEstimate reference_timing(std::span<const float> audio, std::size_t first)
{
    Ale2GTimingEstimate best{0U, -1.0F};
    for (std::size_t phase = 0U; phase < ale_samples_per_symbol; ++phase)
    {
        double total = 0.0;
        std::size_t count = 0U;
        for (std::size_t start = first + phase; start + ale_samples_per_symbol <= audio.size(); start += ale_samples_per_symbol)
        {
            Ale2GToneEnergies energies{};
            REQUIRE(ale_detect_tones(audio.subspan(start, ale_samples_per_symbol), energies).is_ok());
            total += ::modem::common::widen<double>(energies.dominance());
            ++count;
        }
        const float score = count == 0U ? -1.0F : ::modem::common::to_real(total / ::modem::common::as_double(count));
        if (score > best.dominance)
        {
            best = {(first + phase) % ale_samples_per_symbol, score};
        }
    }
    return best;
}

} // namespace

TEST_CASE("ALE timing keeps phase means at an anchored start and incomplete tail", "[m141][reception][timing]")
{
    constexpr std::size_t lead = 905U;
    constexpr std::array<std::uint8_t, 12U> symbols{0U, 3U, 6U, 1U, 4U, 7U, 2U, 5U, 0U, 3U, 6U, 1U};
    std::vector<float> audio(lead + symbols.size() * ale_samples_per_symbol, 0.0F);
    REQUIRE(ale_render_symbols(symbols, 0.5F, std::span{audio}.subspan(lead)).has_value());
    const auto noise = channel_noise(audio.size(), 0.01F, 0x4242U);
    for (std::size_t index = 0U; index < audio.size(); ++index)
    {
        audio[index] += noise[index];
    }
    // The first active block is block two. The live search backs off one block,
    // so its sweep begins at 384, while the recording search begins at zero.
    for (const std::size_t trim : {0U, 1U, 137U, 383U})
    {
        CAPTURE(trim);
        const auto present = std::span<const float>{audio}.first(audio.size() - trim);
        const auto recording = ale_search_recording_timing(present, false);
        const auto reference_recording = reference_timing(present, 0U);
        CHECK(recording.offset == reference_recording.offset);
        CHECK(recording.dominance == Catch::Approx(reference_recording.dominance).margin(0.0001F));
        const auto live = ale_search_symbol_timing(present, false);
        const auto reference_live = reference_timing(present, ale_samples_per_symbol);
        CHECK(live.offset == reference_live.offset);
        CHECK(live.dominance == Catch::Approx(reference_live.dominance).margin(0.0001F));
    }
}

TEST_CASE("ALE timing keeps short-input and first-phase tie behavior", "[m141][reception][timing]")
{
    const std::array<float, 2U * ale_samples_per_symbol + 1U> silence{};
    for (const std::size_t samples : {0U, 1U, 383U, 384U, 385U, 767U, 768U, 769U})
    {
        for (const bool remove_background : {false, true})
        {
            CAPTURE(samples, remove_background);
            const auto audio = std::span{silence}.first(samples);
            const auto recording = ale_search_recording_timing(audio, remove_background);
            const auto live = ale_search_symbol_timing(audio, remove_background);
            CHECK(recording.offset == 0U);
            CHECK(recording.dominance == 0.0F);
            CHECK(live.offset == 0U);
            CHECK(live.dominance == 0.0F);
        }
    }
}

// Change two copies of bit 2 in half A and optionally bit 25 in half
// B's inverted checks. Both the vote and the soft sum need correction.
TEST_CASE("ALE acquisition confirms a corrected word with the start of its repeat", "[m141][reception][alignment]")
{
    auto address = ale_pack_word(Ale2GWordType::to, 'A', 'B', 'C');
    auto tones = ale_encode_word(address).symbols;
    std::array<Ale2GToneEnergies, 2U * ale_symbols_per_word> burst{};
    const auto repeat = [&]
    {
        for (std::size_t i = 0U; i < burst.size(); ++i)
        {
            burst[i].energy.fill(1.0F);
            burst[i].energy[tones[i % ale_symbols_per_word]] = 8.0F;
        }
    };
    const auto corrupt = [&](std::size_t bit)
    {
        for (std::size_t copy = 0U; copy < 2U; ++copy)
        {
            const auto pos = bit + copy * ale_frame_bit_count;
            const auto i = pos / ale_bits_per_symbol;
            burst[i].energy[tones[i]] = 0.5F;
            burst[i].energy[tones[i] ^ (4U >> (pos % ale_bits_per_symbol))] = 9.0F;
        }
    };

    const auto check = [&](std::size_t first_push, unsigned errors_b, std::size_t lead = 0U)
    {
        for (const auto engine : {Ale2GEngine::hard, Ale2GEngine::soft, Ale2GEngine::soft_cross_word})
        {
            CAPTURE(engine, first_push, errors_b, lead);
            Ale2GWordTracker tracker{};
            tracker.configure({.engine = engine, .remove_tone_background = false});
            Ale2GReceivedWord word{};
            for (std::size_t i = 0U; i < lead; ++i)
            {
                REQUIRE_FALSE(tracker.push({}, word));
            }
            for (std::size_t push = 1U; push <= burst.size(); ++push)
            {
                const bool emitted = tracker.push(burst[push - 1U], word);
                REQUIRE(emitted == (push == first_push || push == 98U));
                CHECK(tracker.in_ranking_period() == (push >= 49U && push < 97U));
                if (push == first_push)
                {
                    CHECK(word.word == address);
                    CHECK(word.symbol_index == lead + 48U);
                    CHECK(word.errors_a == 1U);
                    CHECK(word.errors_b == errors_b);
                    CHECK(word.symbol_mismatches == 2U + 2U * errors_b);
                }
            }
            CHECK(word.word == address);
            CHECK(word.symbol_index == lead + 97U);
        }
    };

    repeat();
    corrupt(2U);
    check(66U, 0U);
    corrupt(25U);
    check(66U, 1U);

    // Push 97 can land exactly on the original grace boundary, never past it.
    constexpr auto latest = ale_stream_acquire_symbols - 97U;
    check(66U, 1U, latest);
    check(97U, 1U, latest + 1U);

    // The first 16 fresh tones account for only 48 bits. Check the
    // stuff bit in the next tone, including the exact 75 percent tie.
    auto& last = burst[65U].energy;
    const auto opposite = tones[16U] ^ 4U;
    last[opposite] = 5.99F;
    check(66U, 1U);
    last[opposite] = 6.0F;
    check(97U, 1U);
    last[opposite] = 9.0F;
    check(97U, 1U);
    last.fill(0.0F);
    check(97U, 1U);

    // Keep the two terminators together even with a clear repeat.
    for (const auto type : {Ale2GWordType::twas, Ale2GWordType::tis})
    {
        address = ale_pack_word(type, 'A', 'B', 'C');
        tones = ale_encode_word(address).symbols;
        repeat();
        corrupt(2U);
        corrupt(25U);
        check(97U, 1U);
    }
}

// One common mistake leaves the real word one tone short of a perfect
// match. Several valid rotations have only six misses. Push a quiet
// tail so ranking cannot replace the word with a cleaner repeat.
TEST_CASE("ALE acquisition measures a close rotation on the contiguous overlap", "[m141][reception][alignment]")
{
    constexpr auto a0f = ale_pack_word(Ale2GWordType::to, 'A', '0', 'F');
    constexpr auto short_to = ale_pack_word(Ale2GWordType::to, 'A', '4', '@');
    constexpr auto ddj = ale_pack_word(Ale2GWordType::to, 'D', 'D', 'J');
    constexpr auto z1c = ale_pack_word(Ale2GWordType::to, 'Z', '1', 'C');
    constexpr auto hbm = ale_pack_word(Ale2GWordType::to, 'H', 'B', 'M');
    constexpr auto narrow = ale_pack_word(Ale2GWordType::to, '3', 'N', 'J');
    using Window = std::array<Ale2GToneEnergies, ale_symbols_per_word>;
    const auto make_window = [](std::uint32_t address)
    {
        Window window{};
        const auto tones = ale_encode_word(address).symbols;
        for (std::size_t i = 0U; i < window.size(); ++i)
        {
            window[i].energy.fill(1.0F);
            window[i].energy[tones[i]] = 8.0F;
        }
        window[1].energy[tones[1]] = 7.0F;
        window[2].energy[tones[2] ^ 1U] = 9.0F;
        return window;
    };

    for (const auto engine : {Ale2GEngine::hard, Ale2GEngine::soft, Ale2GEngine::soft_cross_word})
    {
        const auto check = [engine](const Window& window, std::uint32_t expected, bool early)
        {
            CAPTURE(engine, expected, early);
            Ale2GWordTracker tracker{};
            tracker.configure({.engine = engine, .remove_tone_background = false});
            Ale2GReceivedWord word{};
            constexpr auto last = ale_symbols_per_word - 1U;
            const auto due = early ? last : 2U * last;
            for (std::size_t i = 0U; i <= 2U * last; ++i)
            {
                const auto symbol = i <= last ? window[i] : Ale2GToneEnergies{};
                REQUIRE(tracker.push(symbol, word) == (i == due));
                CHECK(tracker.in_ranking_period() == (i >= last && i < 2U * last));
            }
            CHECK(word.word == expected);
            CHECK(word.symbol_index == last);
            CHECK(word.symbol_mismatches == 1U);
        };
        check(make_window(a0f), a0f, true);
        check(make_window(short_to), short_to, true);
        check(make_window(ddj), ddj, true);

        // A second cut on the seven-miss boundary keeps the word
        // in ranking, whether it appears before or after the six.
        check(make_window(hbm), hbm, false);
        check(make_window(z1c), z1c, false);

        // Both aliases beat the shifted tones. One is FROM and the
        // other is TO with a control character in the address.
        check(make_window(0x942E6DU), 0x942E6DU, false);
        check(make_window(0x5248B0U), 0x5248B0U, false);

        // A0F and its cut at 15 differ at 7, 23, 24, 39 and 40.
        // The mean peak is eight. Only the last four differences count
        // towards the overlap lead. A tie at 16 must wait.
        const auto rival = ale_encode_word(0x941A11U).symbols;
        auto close = make_window(a0f);
        for (const auto i : {23U, 24U, 39U, 40U})
        {
            close[i].energy[rival[i - 15U]] = 4.0F;
        }
        check(close, a0f, false);
        close[23].energy[rival[8]] = 3.75F;
        check(close, a0f, true);
        close[7].energy[rival[41]] = 6.0F;
        check(close, a0f, false);

        // 3NJ has just one distinguishing tone after the cut at 24.
        // Even a single large peak cannot establish the alignment.
        auto spike = make_window(narrow);
        spike[36].energy[ale_encode_word(narrow).symbols[36]] = 32.0F;
        check(spike, narrow, false);
    }
}

TEST_CASE("ALE word receptions preserve full addresses and typed AMD and LQA", "[m141][reception]")
{
    Capture capture;
    Ale2GReceptionFramer framer;
    framer.bind(capture);
    WordFeeder feed{framer};
    feed.word(ale_pack_word(Ale2GWordType::to, 'F', 'O', 'R'), 2U);
    feed.word(ale_pack_word(Ale2GWordType::data, 'E', 'I', 'G'), 2U);
    feed.word(ale_pack_word(Ale2GWordType::rep, 'N', '@', '@'), 2U);
    std::array<std::uint32_t, 2U> amd{};
    const auto encoded = ale_encode_amd("AB@CD@", amd);
    REQUIRE(encoded.has_value());
    REQUIRE(encoded.value() == amd.size());
    for (const auto word : amd)
    {
        feed.word(word, 2U);
    }

    const auto report_word = ale_build_lqa_word({.report_requested = true, .ber = 7U});
    feed.word(report_word, 2U);
    const auto unsupported = ale_pack_word(Ale2GWordType::cmd, 'v', 'c', 'q');
    feed.word(unsupported, 2U);
    feed.word(ale_pack_word(Ale2GWordType::tis, 'N', 'O', 'R'), 2U);
    feed.word(ale_pack_word(Ale2GWordType::data, 'T', 'H', '@'), 2U);
    framer.flush();

    REQUIRE(framer.status().is_ok());
    REQUIRE(capture.count == 1U);
    const auto& frame = capture.entries.front();
    CHECK(frame.kind == Ale2GReceptionKind::call);
    CHECK(frame.origin == "NORTH");
    CHECK(frame.destination == "FOREIGN");
    CHECK(frame.detail.conclusion == Ale2GConclusion::tis);
    CHECK(frame.detail.invites_response);
    CHECK(frame.detail.origin_complete);
    CHECK(frame.detail.destination_complete);
    REQUIRE(frame.detail.local_quality.has_value());
    CHECK(frame.detail.local_quality->mean_vote_disagreements == 2U);
    CHECK(frame.detail.local_quality->word_count == 9U);
    REQUIRE(frame.detail.command_count == 3U);
    const auto& message = frame.detail.commands.at(0U);
    CHECK(message.kind == Ale2GCommandKind::amd);
    CHECK(message.valid);
    CHECK(std::string_view{message.text.data()} == "AB@CD@");
    const auto& report = frame.detail.commands.at(1U);
    CHECK(report.kind == Ale2GCommandKind::lqa);
    CHECK(report.valid);
    CHECK(report.raw_word == report_word);
    REQUIRE(report.peer_lqa.has_value());
    CHECK(report.peer_lqa->report_requested);
    CHECK(report.peer_lqa->ber_code == 7U);
    CHECK_FALSE(report.peer_lqa->sinad_db.has_value());
    CHECK_FALSE(report.peer_lqa->multipath_ms.has_value());
    const auto& unknown = frame.detail.commands.at(2U);
    CHECK(unknown.kind == Ale2GCommandKind::unknown);
    CHECK_FALSE(unknown.valid);
    CHECK(unknown.raw_word == unsupported);
}

TEST_CASE("A missing AMD word cannot turn a longer message into valid shorter text", "[m141][reception][amd]")
{
    // A peer can start with DATA or REP. Neither the phase of the first
    // continuation nor the final TIS can prove that all triplets arrived.
    enum class Loss : std::uint8_t
    {
        none,
        first_triplet_after_cmd,
        final_triplet,
        two_consecutive
    };
    for (const auto first : {Ale2GWordType::data, Ale2GWordType::rep})
    {
        for (const auto loss : {Loss::none, Loss::first_triplet_after_cmd, Loss::final_triplet, Loss::two_consecutive})
        {
            CAPTURE(first, loss);
            Capture capture{true};
            Ale2GReceptionFramer framer;
            framer.bind(capture);
            WordFeeder feed{framer};
            feed.word(ale_pack_word(Ale2GWordType::to, 'A', 'B', 'C'));
            feed.skip(1U); // A missing scan repeat does not spoil a later message.
            feed.word(ale_pack_word(Ale2GWordType::to, 'A', 'B', 'C'));
            feed.word(ale_pack_word(Ale2GWordType::cmd, 'Q', 'S', 'Y'));
            if (loss == Loss::first_triplet_after_cmd)
            {
                feed.skip(1U);
            }
            else
            {
                feed.word(ale_pack_word(first, ' ', '1', '4'));
            }
            if (loss == Loss::final_triplet)
            {
                feed.skip(1U); // Last continuation lost before the conclusion.
            }
            else
            {
                const auto next = first == Ale2GWordType::data ? Ale2GWordType::rep : Ale2GWordType::data;
                if (loss == Loss::two_consecutive)
                {
                    feed.skip(2U); // Two lost words preserve the alternation.
                }
                feed.word(ale_pack_word(next, '2', '8', '5'));
            }
            feed.word(ale_pack_word(Ale2GWordType::tis, 'K', 'G', '7'));
            framer.flush();
            REQUIRE(framer.status().is_ok());
            REQUIRE(capture.count == 1U);
            const auto& event = capture.entries.front();
            REQUIRE(event.detail.command_count == 1U);
            const auto& command = event.detail.commands.front();
            CHECK(command.kind == Ale2GCommandKind::amd);
            CHECK(command.valid == (loss == Loss::none));
            CHECK(event.detail.chain_broken == (loss != Loss::none));
            CHECK(event.kind == (loss == Loss::none ? Ale2GReceptionKind::call : Ale2GReceptionKind::partial_frame));
            CHECK(capture.delivered_count == (loss == Loss::none ? 1U : 0U));
            if (loss == Loss::none)
            {
                CHECK(std::string_view{command.text.data()} == "QSY 14285");
            }
        }
    }
}

TEST_CASE("A word the receiver could not decode counts 48 in the frame's coarse BER (A.5.4.1.1)", "[m141][reception][ber]")
{
    // A.5.4.1.1: a word with an uncorrectable half has its non-unanimous votes discarded and 48 added
    // to the total in their place. The receiver never delivers such a word, so it shows only as a
    // spacing of more than one word period between two accepted words of the same transmission.
    const auto call_with_gap = [](std::size_t missing_words) -> Ale2GLocalQuality
    {
        Capture capture;
        Ale2GReceptionFramer framer;
        framer.bind(capture);
        WordFeeder feed{framer};
        feed.word(ale_pack_word(Ale2GWordType::to, 'B', 'R', 'A'), 2U);
        feed.word(ale_pack_word(Ale2GWordType::data, 'V', 'O', '@'), 2U);
        feed.word(ale_pack_word(Ale2GWordType::to, 'B', 'R', 'A'), 2U);
        feed.word(ale_pack_word(Ale2GWordType::data, 'V', 'O', '@'), 2U);
        feed.skip(missing_words);
        feed.word(ale_pack_word(Ale2GWordType::tis, 'K', 'G', '7'), 2U);
        feed.word(ale_pack_word(Ale2GWordType::data, 'H', 'F', '@'), 2U);
        framer.flush();
        REQUIRE(capture.count == 1U);
        REQUIRE(capture.entries.front().detail.local_quality.has_value());
        return *capture.entries.front().detail.local_quality;
    };

    // Six accepted words at 2 votes each and nothing lost: the mean is 2, as before.
    const Ale2GLocalQuality whole = call_with_gap(0U);
    CHECK(whole.mean_vote_disagreements == 2U);
    CHECK(whole.word_count == 6U);
    CHECK(whole.missed_word_count == 0U);

    // One word lost: (6 x 2 + 48) / 7 = 8, and the count of decoded words does not change.
    const Ale2GLocalQuality one_lost = call_with_gap(1U);
    CHECK(one_lost.word_count == 6U);
    CHECK(one_lost.missed_word_count == 1U);
    CHECK(one_lost.mean_vote_disagreements == 8U);

    // Three lost: (6 x 2 + 3 x 48) / 9 = 17.
    const Ale2GLocalQuality three_lost = call_with_gap(3U);
    CHECK(three_lost.missed_word_count == 3U);
    CHECK(three_lost.mean_vote_disagreements == 17U);
}

TEST_CASE("Silence between two transmissions is not a lost word", "[m141][reception][ber]")
{
    // A spacing wider than the frame gap ends the transmission, so the next frame starts clean: its
    // mean is its own words', and the gap before it costs nothing.
    Capture capture;
    Ale2GReceptionFramer framer;
    framer.bind(capture);
    WordFeeder feed{framer};
    feed.word(ale_pack_word(Ale2GWordType::twas, 'K', 'G', '7'), 4U);
    feed.word(ale_pack_word(Ale2GWordType::twas, 'K', 'G', '7'), 4U);
    feed.skip(ale_frame_gap_words + 4U);
    feed.word(ale_pack_word(Ale2GWordType::twas, 'K', 'G', '7'), 6U);
    feed.word(ale_pack_word(Ale2GWordType::twas, 'K', 'G', '7'), 6U);
    framer.flush();
    REQUIRE(capture.count == 2U);
    REQUIRE(capture.entries[0].detail.local_quality.has_value());
    REQUIRE(capture.entries[1].detail.local_quality.has_value());
    CHECK(capture.entries[0].detail.local_quality->mean_vote_disagreements == 4U);
    CHECK(capture.entries[0].detail.local_quality->missed_word_count == 0U);
    CHECK(capture.entries[1].detail.local_quality->mean_vote_disagreements == 6U);
    CHECK(capture.entries[1].detail.local_quality->missed_word_count == 0U);
}

TEST_CASE("ALE reception estimates SNR from symbol-weighted linear powers", "[m141][reception]")
{
    Capture capture;
    Ale2GReceptionFramer framer;
    framer.bind(capture);
    WordFeeder feed{framer};
    const auto lead = ale_pack_word(Ale2GWordType::twas, 'K', 'G', '7');
    const auto tail = ale_pack_word(Ale2GWordType::data, 'H', 'F', '@');
    feed.word(lead, 2U, Ale2GToneSnr{.signal_plus_noise_power = 3.0, .noise_power = 1.0, .signal_symbols = 10U, .baseline_symbols = 64U});
    feed.word(tail, 4U, Ale2GToneSnr{.signal_plus_noise_power = 1.05, .noise_power = 1.0, .signal_symbols = 40U, .baseline_symbols = 32U});
    framer.flush();

    REQUIRE(capture.count == 1U);
    const auto& heard = capture.entries[0].detail;
    REQUIRE(heard.estimated_snr);
    // (10 * (3 - 1) + 40 * (1.05 - 1)) / (10 * 1 + 40 * 1).
    CHECK(heard.estimated_snr->db == Catch::Approx(10.0 * std::log10(22.0 / 50.0)));
    CHECK(heard.estimated_snr->db < 0.0);
    CHECK(heard.estimated_snr->signal_symbols == 50U);
    CHECK(heard.estimated_snr->minimum_baseline_symbols == 32U);
    REQUIRE(heard.local_quality);
    CHECK(heard.local_quality->mean_vote_disagreements == 3U);

    // A gain change retires measurement evidence even if the assembler keeps
    // a partly received address and completes that address after the change.
    feed.word(lead, 4U, Ale2GToneSnr{.signal_plus_noise_power = 3.0, .noise_power = 1.0, .signal_symbols = 10U, .baseline_symbols = 64U});
    framer.invalidate_snr_baseline();
    feed.word(tail, 6U);
    framer.flush();
    REQUIRE(capture.count == 2U);
    CHECK(capture.entries[1].kind == Ale2GReceptionKind::sounding);
    CHECK(capture.entries[1].origin == "KG7HF");
    CHECK_FALSE(capture.entries[1].detail.estimated_snr.has_value());
    REQUIRE(capture.entries[1].detail.local_quality);
    CHECK(capture.entries[1].detail.local_quality->mean_vote_disagreements == 5U);
}

TEST_CASE("A destination prefix before a gap cannot authorize a reply", "[m141][reception][addresses]")
{
    const auto check = [](std::uint32_t to, bool gap, bool deliver)
    {
        CAPTURE(to, gap, deliver);
        Capture capture;
        Ale2GReceptionFramer framer;
        framer.bind(capture);
        WordFeeder feed{framer};
        feed.word(to);
        feed.word(to);
        if (gap)
        {
            feed.skip(1U);
        }
        feed.word(ale_pack_word(Ale2GWordType::tis, 'K', 'N', '4'));
        framer.flush();

        REQUIRE(capture.count == 1U);
        CHECK(capture.entries.front().detail.destination_complete == deliver);
        CHECK(capture.delivered_count == (deliver ? 1U : 0U));
    };

    constexpr auto prefix = ale_pack_word(Ale2GWordType::to, 'N', '2', 'D');
    check(prefix, true, false); // DATA X@@ could have completed N2DX.
    check(prefix, false, true);
    check(ale_pack_word(Ale2GWordType::to, 'C', '9', '@'), true, true);
}

TEST_CASE("Recovery after an orphan requires an observed destination end", "[m141][reception][addresses]")
{
    for (const bool with_message : {false, true})
    {
        for (const bool lost_tail : {false, true})
        {
            CAPTURE(with_message, lost_tail);
            Capture capture{true};
            Ale2GReceptionFramer framer;
            framer.bind(capture);
            WordFeeder feed{framer};
            // Join on the tail of an earlier repeat. The next TO could be
            // either the whole K3X address or just the start of K3XYZ.
            feed.word(ale_pack_word(Ale2GWordType::data, 'Y', 'Z', '@'));
            feed.word(ale_pack_word(Ale2GWordType::to, 'K', '3', 'X'));
            if (lost_tail)
            {
                feed.skip(1U);
            }
            if (with_message)
            {
                feed.word(ale_pack_word(Ale2GWordType::cmd, 'Q', 'S', 'Y'));
            }
            feed.word(ale_pack_word(Ale2GWordType::tis, 'N', '5', 'P'));
            framer.flush();

            REQUIRE(capture.count == 1U);
            const auto& event = capture.entries.front();
            CHECK(event.kind == Ale2GReceptionKind::partial_frame);
            CHECK(event.detail.acquired_mid_chain);
            CHECK(event.destination == "K3X");
            CHECK(event.detail.destination_complete == !lost_tail);
            CHECK(capture.delivered_count == (lost_tail ? 0U : 1U));
        }
    }
}

TEST_CASE("An invalid ALE address cannot authorize delivery even after a clean call", "[m141][reception][addresses]")
{
    const auto check = [](std::uint32_t to, std::uint32_t from, bool valid_to, bool valid_from)
    {
        CAPTURE(to, from);
        Capture capture{true};
        Ale2GReceptionFramer framer;
        framer.bind(capture);
        WordFeeder feed{framer};
        feed.word(to);
        feed.word(ale_pack_word(Ale2GWordType::cmd, 'T', 'E', 'S'));
        feed.word(from);
        framer.flush();

        REQUIRE(capture.count == 1U);
        const auto& event = capture.entries.front();
        const bool complete = valid_to && valid_from;
        CHECK(event.detail.destination_complete == valid_to);
        CHECK(event.detail.origin_complete == valid_from);
        REQUIRE(event.detail.command_count == 1U);
        CHECK(event.detail.commands.front().valid == complete);
        CHECK(event.kind == (complete ? Ale2GReceptionKind::call : Ale2GReceptionKind::partial_frame));
        CHECK(capture.delivered_count == (complete ? 1U : 0U));
        CHECK(event.detail.raw_words.at(2U) == from);
    };

    constexpr auto destination = ale_pack_word(Ale2GWordType::to, 'A', 'B', 'C');
    constexpr auto origin = ale_pack_word(Ale2GWordType::tis, 'K', 'G', '7');
    check(destination, ale_pack_word(Ale2GWordType::tis, 'K', 'E', 'w'), true, false);
    check(destination, ale_pack_word(Ale2GWordType::tis, 'K', 'G', '\t'), true, false);
    check(ale_pack_word(Ale2GWordType::to, 'A', '!', 'C'), origin, false, true);
    check(ale_pack_word(Ale2GWordType::to, '@', '?', 'B'), origin, false, true);
    check(ale_pack_word(Ale2GWordType::to, 'A', '?', 'C'), origin, true, true);
    check(ale_pack_word(Ale2GWordType::to, '@', '?', '@'), origin, true, true);
    check(ale_pack_word(Ale2GWordType::to, 'Q', '@', '@'), origin, true, true);
    check(destination, origin, true, true);
}

TEST_CASE("ALE sounding and incomplete chain remain distinct across a capture gap", "[m141][reception]")
{
    Capture capture;
    Ale2GReceptionFramer framer;
    framer.bind(capture);
    WordFeeder feed{framer};
    feed.word(ale_pack_word(Ale2GWordType::twas, 'K', 'G', '7'));
    feed.word(ale_pack_word(Ale2GWordType::data, 'H', 'F', '@'));
    framer.flush();
    feed.word(ale_pack_word(Ale2GWordType::to, 'A', 'B', 'C'));
    // the DATA word that never arrived leaves a word period of silence
    feed.skip(1U);
    feed.word(ale_pack_word(Ale2GWordType::rep, 'D', 'E', 'F')); // missing DATA
    feed.word(ale_pack_word(Ale2GWordType::tis, 'K', 'G', '7'));
    constexpr Ale2GSamplePosition next{2U, 0U};
    framer.discontinuity(next);

    REQUIRE(framer.status().is_ok());
    REQUIRE(capture.count == 3U);
    const auto& sounding = capture.entries.at(0U);
    CHECK(sounding.kind == Ale2GReceptionKind::sounding);
    CHECK(sounding.detail.conclusion == Ale2GConclusion::twas);
    CHECK(sounding.origin == "KG7HF");
    CHECK_FALSE(sounding.detail.invites_response);
    const auto& partial = capture.entries.at(1U);
    CHECK(partial.kind == Ale2GReceptionKind::partial_frame);
    CHECK(partial.detail.chain_broken);
    CHECK_FALSE(partial.detail.destination_complete);
    CHECK(partial.destination == "ABC");
    const auto& gap = capture.entries.at(2U);
    CHECK(gap.discontinuity);
    CHECK(gap.position.segment == next.segment);
}

TEST_CASE("A sounding joined mid-chain is a complete sounding; a call joined mid-chain stays partial", "[m141][reception]")
{
    Capture capture;
    Ale2GReceptionFramer framer;
    framer.bind(capture);
    WordFeeder feed{framer};
    // The first word heard is the second word of a TEST1 sounding's chain.
    feed.word(ale_pack_word(Ale2GWordType::data, 'T', '1', '@'));
    for (int repeat = 0; repeat < 2; ++repeat)
    {
        feed.word(ale_pack_word(Ale2GWordType::twas, 'T', 'E', 'S'));
        feed.word(ale_pack_word(Ale2GWordType::data, 'T', '1', '@'));
    }
    framer.flush();
    // A call's lead word lost the same way: the orphan may have been its destination.
    feed.word(ale_pack_word(Ale2GWordType::data, 'D', 'E', 'F'));
    feed.word(ale_pack_word(Ale2GWordType::to, 'A', 'B', 'C'));
    feed.word(ale_pack_word(Ale2GWordType::data, 'D', 'E', 'F'));
    feed.word(ale_pack_word(Ale2GWordType::tis, 'K', 'G', '7'));
    framer.flush();

    REQUIRE(framer.status().is_ok());
    REQUIRE(capture.count == 2U);
    const auto& sounding = capture.entries.at(0U);
    CHECK(sounding.kind == Ale2GReceptionKind::sounding);
    CHECK(sounding.detail.acquired_mid_chain);
    CHECK(sounding.origin == "TEST1");
    CHECK(capture.delivered_count == 1U); // the sounding, not the call
    const auto& call = capture.entries.at(1U);
    CHECK(call.kind == Ale2GReceptionKind::partial_frame);
    CHECK(call.detail.acquired_mid_chain);
}

TEST_CASE("A sounding after quiet on the channel is a complete sounding, whatever its start phase", "[m141][reception]")
{
    // The receiver loses a burst's first word after quiet at most start phases, so
    // the frame joins mid-chain; it must still be the sounding it is. Measured on the
    // DK1 and on the PC: every TEST1 sounding after 0.2 s or more of quiet was a
    // partial frame before.
    Ale2GFrame sounding{};
    REQUIRE(ale_build_sounding(sounding, Ale2GWordType::twas, "TEST1", 3U).is_ok());
    const auto burst = rendered_burst(sounding);
    for (const std::size_t quiet_ms : {0U, 200U, 1000U, 1600U, 3000U})
    {
        INFO("quiet before the burst " << quiet_ms << " ms");
        const std::size_t quiet = quiet_ms * (Ale2GReceptionDecoder::sample_rate_hz / 1000U);
        auto audio = channel_noise(quiet + burst.size() + (2U * Ale2GReceptionDecoder::sample_rate_hz), 0.01F, 7U);
        for (std::size_t index = 0U; index < burst.size(); ++index)
        {
            audio[quiet + index] += burst[index];
        }

        Capture capture;
        Ale2GReceptionDecoder decoder;
        REQUIRE(decoder.open(capture).is_ok());
        feed_decoder(decoder, audio);
        REQUIRE(decoder.finish().is_ok());
        REQUIRE(capture.count >= 1U);
        CHECK(capture.entries.at(0U).kind == Ale2GReceptionKind::sounding);
        CHECK(capture.entries.at(0U).origin == "TEST1");
    }
}

// When the receive stream adopted a new symbol alignment it replayed
// only the window it had just searched, and cleared it. A transmission that began
// while the stream sat on an alignment taken from noise or silence therefore lost its
// first word at most start phases: the frame joined on a continuation
// (acquired_mid_chain), soundings came out partial and calls undeliverable.
namespace first_word
{

struct Result
{
    std::size_t cases{};
    std::size_t kept{};
    std::string failures{};
};

// Decode `burst` after `quiet_ms` of silence (noise_rms 0) or noise; true when the first
// reception is a complete, deliverable frame that did not join mid-chain.
[[nodiscard]] bool keeps_first_word(std::span<const float> burst, std::size_t quiet_ms, float noise_rms, std::uint32_t seed, Ale2GReceptionKind expected, std::string_view origin)
{
    const std::size_t quiet = quiet_ms * (Ale2GReceptionDecoder::sample_rate_hz / 1000U);
    const std::size_t samples = quiet + burst.size() + (2U * Ale2GReceptionDecoder::sample_rate_hz);
    auto audio = (noise_rms > 0.0F) ? channel_noise(samples, noise_rms, seed) : std::vector<float>(samples, 0.0F);
    for (std::size_t index = 0U; index < burst.size(); ++index)
    {
        audio[quiet + index] += burst[index];
    }

    Capture capture;
    Ale2GReceptionDecoder decoder;
    REQUIRE(decoder.open(capture).is_ok());
    feed_decoder(decoder, audio);
    REQUIRE(decoder.finish().is_ok());
    if (capture.count == 0U)
    {
        return false;
    }
    const auto& first = capture.entries.at(0U);
    return (first.kind == expected) && (first.origin == origin) && !first.detail.acquired_mid_chain && (capture.delivered_count >= 1U);
}

void sweep(Result& result, std::span<const float> burst, float noise_rms, std::size_t step_ms, Ale2GReceptionKind expected, std::string_view origin)
{
    for (std::size_t quiet_ms = 0U; quiet_ms <= 4000U; quiet_ms += step_ms)
    {
        ++result.cases;
        if (keeps_first_word(burst, quiet_ms, noise_rms, static_cast<std::uint32_t>(quiet_ms + 11U), expected, origin))
        {
            ++result.kept;
        }
        else
        {
            result.failures += " " + std::to_string(quiet_ms) + "ms@" + std::to_string(noise_rms);
        }
    }
}

} // namespace first_word

TEST_CASE("A sounding after quiet or noise keeps its first word at every start phase", "[m141][reception][first-word]")
{
    Ale2GFrame sounding{};
    REQUIRE(ale_build_sounding(sounding, Ale2GWordType::twas, "TEST1", 3U).is_ok());
    const auto burst = rendered_burst(sounding);
    first_word::Result result;
    for (const float noise_rms : {0.0F, 0.001F, 0.01F})
    {
        first_word::sweep(result, burst, noise_rms, 50U, Ale2GReceptionKind::sounding, "TEST1");
    }
    INFO("first word lost at:" << result.failures);
    CHECK(result.cases == 243U);
    CHECK(result.kept == result.cases);
}

TEST_CASE("A long-address sounding after noise keeps its first word at every start phase", "[m141][reception][first-word]")
{
    Ale2GFrame sounding{};
    REQUIRE(ale_build_sounding(sounding, Ale2GWordType::twas, "KG7HFSTATION", 3U).is_ok());
    const auto burst = rendered_burst(sounding);
    first_word::Result result;
    first_word::sweep(result, burst, 0.01F, 70U, Ale2GReceptionKind::sounding, "KG7HFSTATION");
    INFO("first word lost at:" << result.failures);
    CHECK(result.cases == 58U);
    CHECK(result.kept == result.cases);
}

TEST_CASE("A call after quiet or noise keeps its first word and is deliverable", "[m141][reception][first-word]")
{
    // Without its first word a call cannot be delivered (that word may be its
    // destination), so the sink here does not accept recovered leading repeats. A
    // reply is the shortest such call: TO, then FROM, then its conclusion.
    Ale2GFrame call{};
    REQUIRE(ale_build_reply(call, "KG7HF", "KG7HF1", Ale2GWordType::tis).is_ok()); // no scanning words: its first word is its destination
    const auto burst = rendered_burst(call);
    first_word::Result result;
    for (const float noise_rms : {0.0F, 0.01F})
    {
        first_word::sweep(result, burst, noise_rms, 100U, Ale2GReceptionKind::call, "KG7HF1");
    }
    INFO("first word lost at:" << result.failures);
    CHECK(result.kept == result.cases);
}

// Under fading the stream's held alignment loses score with the
// signal, and a retime on a faded window used to hand a wrong alignment the win; every
// adopt restarts word phase, which needs about as long as a three-word reply lasts, so a
// reply heard through a fade was rarely delivered. Through the test channel's two-path
// Watterson model at CCIR Poor's delay, with noise before and after as on the air.
// Engineering evidence on an unqualified model: a regression guard, not conformance.
TEST_CASE("A reply through a fading channel is delivered", "[m141][reception][fading]")
{
    Ale2GFrame reply{};
    REQUIRE(ale_build_reply(reply, "KG7HF", "KG7HF1", Ale2GWordType::tis).is_ok());
    const auto burst = rendered_burst(reply);
    const std::size_t quiet = 2U * Ale2GReceptionDecoder::sample_rate_hz;
    constexpr std::size_t trials = 40U;
    std::size_t delivered = 0U;

    for (std::uint64_t seed = 1U; seed <= trials; ++seed)
    {
        std::vector<float> audio(quiet + burst.size() + quiet, 0.0F);
        std::copy(burst.begin(), burst.end(), audio.begin() + static_cast<std::ptrdiff_t>(quiet));
        modem_test::ChannelSpec channel{};
        channel.snr_db = 11.0F;
        channel.fading = modem_test::FadingSpec{2.2F, 1.0F};
        channel.seed = seed;
        REQUIRE(modem_test::apply_channel(audio, channel).is_ok());

        Capture capture;
        Ale2GReceptionDecoder decoder;
        REQUIRE(decoder.open(capture).is_ok());
        feed_decoder(decoder, audio);
        REQUIRE(decoder.finish().is_ok());

        for (std::size_t index = 0U; index < std::min(capture.count, capture.entries.size()); ++index)
        {
            const auto& entry = capture.entries.at(index);
            if ((entry.kind == Ale2GReceptionKind::call) && (entry.origin == "KG7HF1") && (entry.destination == "KG7HF") && (capture.delivered_count >= 1U))
            {
                ++delivered;
                break;
            }
        }
    }

    // Measured over these 40 seeds: 9 before fix, 19 after it, 35 with
    // (the held alignment's decaying best, no adopt while acquiring, nudges).
    INFO("replies delivered through CCIR Poor fading at 11 dB: " << delivered << " of " << trials);
    CHECK(delivered >= 30U);
}

TEST_CASE("ALE decoder reports capture segment boundaries before accepting new samples", "[m141][reception]")
{
    Capture capture;
    Ale2GReceptionDecoder decoder;
    constexpr std::array<float, 137U> initial{};
    CHECK(decoder.process_audio(initial).code == StatusCode::unavailable);
    CHECK(decoder.open(capture, 0U).code == StatusCode::invalid_argument);
    REQUIRE(decoder.open(capture).is_ok());
    REQUIRE(decoder.process_audio(initial).is_ok());
    CHECK(decoder.notify_gap({1U, 136U}).code == StatusCode::invalid_argument);
    REQUIRE(decoder.notify_gap({1U, 500U}).is_ok());
    REQUIRE(decoder.process_audio(initial).is_ok());
    REQUIRE(decoder.notify_gap({2U, 0U}).is_ok());
    REQUIRE(decoder.process_audio(initial).is_ok());
    REQUIRE(decoder.finish().is_ok());
    REQUIRE(capture.count == 2U);
    CHECK(capture.entries.at(0U).discontinuity);
    CHECK(capture.entries.at(0U).position.sample_index == 500U);
    CHECK(capture.entries.at(1U).discontinuity);
    CHECK(capture.entries.at(1U).position.segment == 2U);
}

// Short-turnaround receive (the 530 ms unlink after a linked AMD). A station
// transmitted its linked AMD (TIS), then its unlink termination (TWAS) only
// 530 ms later. The word tracker needs three empty word slots (1176 ms) to drop
// a stale lock, so the termination's leading words were consumed at the stale
// phase and the frame never reached the protocol consumer. The framer's silence
// flush of intact addressed AMD ending in TIS releases the receive alignment, so
// the termination is acquired from its own start. The 1690 ms spacing is the
// paced control that always worked and must keep working.
TEST_CASE("A short-turnaround termination after a linked AMD is deliverable", "[m141][reception]")
{
    for (const std::size_t quiet_ms : {std::size_t{530U}, std::size_t{1690U}})
    {
        const auto delivered = exchange_with_turnaround(quiet_ms);
        INFO("quiet_ms=" << quiet_ms);
        CHECK(delivered.messages == 1U);
        CHECK(delivered.terminations == 1U);
        CHECK(delivered.others == 0U);
    }
}

TEST_CASE("A conclusion-chain fade never costs a deliverable frame", "[m141][reception]")
{
    // The conclusion lead arrives before a fade swallows the rest of the long
    // origin chain. This ordinary reply keeps the tracker alignment, and the
    // short origin heard once is still delivered.
    Capture capture{true};
    Ale2GReceptionDecoder decoder;
    REQUIRE(decoder.open(capture).is_ok());

    Ale2GFrame reply{};
    REQUIRE(ale_build_reply(reply, "BRAVO", "NORTHSTATION1", Ale2GWordType::twas).is_ok());
    auto audio = rendered_burst(reply);
    // Fade: the origin chain "NORTHSTATION1" is five words; its first two
    // survive, the rest are swallowed on the air.
    const std::size_t origin_words = 5U;
    const std::size_t fade_start = audio.size() - ((origin_words - 2U) * word_samples);
    std::fill(audio.begin() + static_cast<std::ptrdiff_t>(fade_start), audio.end(), 0.0F);

    feed_decoder(decoder, audio);
    drain(decoder);
    REQUIRE(decoder.finish().is_ok());

    // Exactly one delivery: the early-flushed frame with the short origin it
    // honestly received. Never a second deliverable frame, and never zero.
    REQUIRE(capture.delivered_count == 1U);
    const auto* origin = capture.delivered.front().origin();
    REQUIRE(origin != nullptr);
    CHECK(origin->type == Ale2GWordType::twas);
    CHECK(std::string_view{"NORTHSTATION1"}.starts_with(origin->view()));
}

TEST_CASE("A faded continuation inside a repeated sounding keeps the later clean repetition", "[m141][reception]")
{
    // The receiver keeps tracker alignment for a sounding. A one-word fade can
    // flush an earlier repetition while a later whole chain is still coming.
    // The first confirmed identity survives. The final isolated 12-character
    // repetition has no fill or following lead and must remain end-unconfirmed.
    Capture capture{true};
    Ale2GReceptionDecoder decoder;
    REQUIRE(decoder.open(capture).is_ok());

    Ale2GFrame sounding{};
    REQUIRE(ale_build_sounding(sounding, Ale2GWordType::twas, "KG7HFSTATION", 3U).is_ok());
    auto audio = rendered_burst(sounding);
    REQUIRE(audio.size() == 12U * word_samples); // three four-word chain repetitions
    // The second repetition's first DATA word fades on the air; the third is clean.
    std::fill(audio.begin() + static_cast<std::ptrdiff_t>(5U * word_samples), audio.begin() + static_cast<std::ptrdiff_t>(6U * word_samples), 0.0F);

    feed_decoder(decoder, audio);
    drain(decoder);
    REQUIRE(decoder.finish().is_ok());

    std::size_t complete_identities = 0U;
    for (std::size_t index = 0U; index < std::min(capture.count, capture.entries.size()); ++index)
    {
        const auto& entry = capture.entries.at(index);
        if (entry.detail.conclusion == Ale2GConclusion::twas && entry.detail.origin_complete && entry.origin == "KG7HFSTATION")
        {
            ++complete_identities;
        }
    }
    CHECK(complete_identities == 1U);
    REQUIRE(capture.count == 2U);
    CHECK(capture.entries.at(0U).kind == Ale2GReceptionKind::sounding);
    CHECK(capture.entries.at(1U).kind == Ale2GReceptionKind::partial_frame);
    CHECK(capture.entries.at(1U).origin == "KG7HFSTATION");
    CHECK_FALSE(capture.entries.at(1U).detail.origin_complete);
}

TEST_CASE("A sounding entered mid-burst is measured against its own channel's earlier quiet", "[m141][reception][baseline]")
{
    constexpr float quiet_a = 0.02F;
    constexpr float quiet_b = 0.08F; // a noisier channel B: 12 dB more noise
    const auto quiet = static_cast<std::size_t>(3U * Ale2GReceptionDecoder::sample_rate_hz);
    for (const float amplitude : {1.0F, 0.2F}) // a strong burst and a weak one that never dominates
    {
        INFO("burst amplitude scale " << amplitude);
        // Learn A, visit B, return to A while A's sounding is in progress.
        Capture capture;
        Ale2GReceptionDecoder decoder;
        REQUIRE(decoder.open(capture).is_ok());
        feed_decoder(decoder, channel_noise(quiet, quiet_a, 1U));
        Ale2GToneSnrBaselineSeed seed_a{};
        REQUIRE(decoder.export_snr_baseline(seed_a));
        REQUIRE(decoder.notify_gap({2U, quiet}).is_ok());
        feed_decoder(decoder, channel_noise(quiet, quiet_b, 2U));
        Ale2GToneSnrBaselineSeed seed_b{};
        REQUIRE(decoder.export_snr_baseline(seed_b));
        CHECK(seed_b.mean_block_power > 8.0 * seed_a.mean_block_power); // each channel its own quiet
        REQUIRE(decoder.notify_gap({3U, 2U * quiet}).is_ok());
        REQUIRE(decoder.import_snr_baseline(seed_a));
        Ale2GToneSnrBaselineSeed nothing_new{};
        CHECK_FALSE(decoder.export_snr_baseline(nothing_new)); // a seed is never re-exported as this visit's quiet
        feed_decoder(decoder, sounding_in_progress(amplitude, quiet_a, 3U));
        REQUIRE(decoder.finish().is_ok());
        const auto seeded = sounding_snr(capture);

        // Before: the same landing with nothing cached carries no SNR at all.
        Capture bare_capture;
        Ale2GReceptionDecoder bare;
        REQUIRE(bare.open(bare_capture).is_ok());
        feed_decoder(bare, sounding_in_progress(amplitude, quiet_a, 3U));
        REQUIRE(bare.finish().is_ok());
        CHECK_FALSE(sounding_snr(bare_capture).has_value());

        // Reference: the same burst after this visit's own quiet.
        Capture live_capture;
        Ale2GReceptionDecoder live;
        REQUIRE(live.open(live_capture).is_ok());
        feed_decoder(live, channel_noise(quiet, quiet_a, 1U));
        feed_decoder(live, sounding_in_progress(amplitude, quiet_a, 3U));
        REQUIRE(live.finish().is_ok());
        const auto reference = sounding_snr(live_capture);

        REQUIRE(seeded.has_value());
        CHECK(seeded->minimum_baseline_symbols >= 32U); // the seed's quiet evidence
        if (reference)
        {
            CHECK(std::abs(seeded->db - reference->db) < 1.5);
        }
    }
}

TEST_CASE("A baseline from another channel's noise would misstate SNR: the cache keeps them apart", "[m141][reception][baseline]")
{
    // The reason for exact keying: B's quiet imported on A reads A's burst about 12 dB low.
    const auto quiet = static_cast<std::size_t>(3U * Ale2GReceptionDecoder::sample_rate_hz);
    Capture capture_a;
    Capture capture_wrong;
    Ale2GReceptionDecoder learn;
    REQUIRE(learn.open(capture_a).is_ok());
    feed_decoder(learn, channel_noise(quiet, 0.02F, 1U));
    Ale2GToneSnrBaselineSeed seed_a{};
    REQUIRE(learn.export_snr_baseline(seed_a));
    REQUIRE(learn.notify_gap({2U, quiet}).is_ok());
    feed_decoder(learn, channel_noise(quiet, 0.08F, 2U));
    Ale2GToneSnrBaselineSeed seed_b{};
    REQUIRE(learn.export_snr_baseline(seed_b));

    Ale2GReceptionDecoder right;
    REQUIRE(right.open(capture_a).is_ok());
    REQUIRE(right.import_snr_baseline(seed_a));
    feed_decoder(right, sounding_in_progress(1.0F, 0.02F, 3U));
    REQUIRE(right.finish().is_ok());
    Ale2GReceptionDecoder wrong;
    REQUIRE(wrong.open(capture_wrong).is_ok());
    REQUIRE(wrong.import_snr_baseline(seed_b));
    feed_decoder(wrong, sounding_in_progress(1.0F, 0.02F, 3U));
    REQUIRE(wrong.finish().is_ok());
    const auto measured = sounding_snr(capture_a);
    const auto mixed = sounding_snr(capture_wrong);
    REQUIRE(measured.has_value());
    REQUIRE(mixed.has_value());
    CHECK(measured->db - mixed->db > 8.0);
}

TEST_CASE("The retained 530 ms linked-AMD capture replays whole", "[.short-turnaround-replay][m141][reception]")
{
    // The unchanged failing waveform (raw 16-bit little-endian mono 48 kHz):
    // call with AMD, acknowledgment, linked AMD, then the unlink 530 ms later.
    const auto* path = std::getenv("TERMINAL_ALE_SHORT_TURNAROUND_PCM");
    REQUIRE(path != nullptr);
    DeliveryCounter counter;
    Ale2GReceptionDecoder decoder;
    REQUIRE(decoder.open(counter).is_ok());
    feed_recording(decoder, path, 480U);
    REQUIRE(decoder.finish().is_ok());

    // Both TWAS frames from NORTH to BRAVO must be deliverable: the
    // acknowledgment and the unlink 530 ms after the linked AMD.
    std::size_t twas_frames = 0U;
    for (std::size_t index = 0U; index < std::min(counter.delivered_count, counter.delivered.size()); ++index)
    {
        const auto& frame = counter.delivered.at(index);
        const auto* origin = frame.origin();
        const auto* destination = frame.destination();
        if (origin != nullptr && origin->type == Ale2GWordType::twas && origin->view() == "NORTH" && destination != nullptr && destination->view() == "BRAVO")
        {
            ++twas_frames;
        }
    }
    CHECK(twas_frames == 2U);
}

TEST_CASE("ALE decodes the independent ION2G recording with invariant reception positions", "[.independent][m141][reception]")
{
    const auto* path = std::getenv("MODEM_ALE_ION2G_VECTOR");
    REQUIRE(path != nullptr);
    Capture large_capture;
    Capture small_capture;
    for (auto [capture, chunk] : {std::pair{&large_capture, Ale2GReceptionDecoder::maximum_input_samples}, std::pair{&small_capture, std::size_t{137U}}})
    {
        Ale2GReceptionDecoder decoder;
        REQUIRE(decoder.open(*capture).is_ok());
        std::size_t total = 0U;
        feed_recording(decoder, path, chunk, &total);
        CHECK(total == 912'000U);
        REQUIRE(decoder.finish().is_ok());
        REQUIRE(capture->count == 1U);
    }
    const auto& large = large_capture.entries.front();
    const auto& small = small_capture.entries.front();
    CHECK(large.kind == Ale2GReceptionKind::call);
    CHECK(large.origin == "KG7HF");
    CHECK(large.destination == "ABC");
    CHECK(large.detail.conclusion == Ale2GConclusion::tis);
    REQUIRE(large.detail.command_count == 2U);
    CHECK(large.detail.commands.at(0U).raw_word == 0xDDB1F1U);
    CHECK(large.detail.commands.at(0U).kind == Ale2GCommandKind::unknown);
    const auto& lqa = large.detail.commands.at(1U);
    CHECK(lqa.raw_word == 0xD87FFFU);
    CHECK(lqa.kind == Ale2GCommandKind::lqa);
    REQUIRE(lqa.peer_lqa.has_value());
    CHECK(lqa.peer_lqa->report_requested);
    CHECK_FALSE(lqa.peer_lqa->ber_code.has_value());
    CHECK_FALSE(lqa.peer_lqa->sinad_db.has_value());
    CHECK(small.kind == large.kind);
    CHECK(small.position.sample_index == large.position.sample_index);
    CHECK(small.detail.first_sample == large.detail.first_sample);
    CHECK(small.detail.raw_words == large.detail.raw_words);
    CHECK(small.origin == large.origin);
    CHECK(small.destination == large.destination);
}

TEST_CASE("An address with an unobserved tail is partial while bounded short soundings survive", "[m141][reception][address-end]")
{
    for (const auto conclusion : {Ale2GWordType::tis, Ale2GWordType::twas})
    {
        for (const std::string_view address : {"A", "AB", "HFN", "KG7HF", "N5PWU1", "ABCDEFGHI", "ABCDEFGHIJKL", "ABCDEFGHIJKLMNO"})
        {
            for (const std::size_t repeats : {1U, 2U, 12U})
            {
                CAPTURE(address, repeats);
                Capture capture;
                Ale2GReceptionFramer framer;
                framer.bind(capture);
                WordFeeder feed{framer};
                Ale2GFrame sounding{};
                REQUIRE(ale_build_sounding(sounding, conclusion, address, repeats).is_ok());
                for (const auto word : sounding.words())
                {
                    feed.word(word);
                }
                framer.flush();
                REQUIRE(capture.count == 1U);
                const bool whole = address.size() % 3U != 0U || repeats > 1U || address.size() == ale_max_address_characters;
                CHECK(capture.entries.front().origin == address);
                CHECK(capture.entries.front().detail.origin_complete == whole);
                CHECK(capture.entries.front().kind == (whole ? Ale2GReceptionKind::sounding : Ale2GReceptionKind::partial_frame));
                CHECK(capture.delivered_count == (whole ? 1U : 0U));
            }
        }
    }
}

TEST_CASE("A lost sounding tail cannot replace a complete earlier repetition", "[m141][reception][address-end]")
{
    for (const bool full_first : {false, true})
    {
        Capture capture;
        Ale2GReceptionFramer framer;
        framer.bind(capture);
        WordFeeder feed{framer};
        feed.word(ale_pack_word(Ale2GWordType::tis, 'N', '4', 'T'));
        if (full_first)
        {
            feed.word(ale_pack_word(Ale2GWordType::data, 'C', 'W', '@'));
            feed.word(ale_pack_word(Ale2GWordType::tis, 'N', '4', 'T'));
        }
        CHECK_FALSE(framer.advance({1U, 10U * word_samples}));
        REQUIRE(capture.count == 1U);
        CHECK(capture.entries.front().origin == (full_first ? "N4TCW" : "N4T"));
        CHECK(capture.entries.front().kind == (full_first ? Ale2GReceptionKind::sounding : Ale2GReceptionKind::partial_frame));
        CHECK(capture.delivered_count == (full_first ? 1U : 0U));
    }
}

TEST_CASE("A new timing origin cannot make a late conclusion certify a short destination", "[m141][reception][address-end]")
{
    // In a fade the first word arrived at 146 and the second at 343.
    // The tracker restarted between them. Its indices 97 and 130 looked
    // adjacent, turning a call to N2DX into a deliverable call to N2D.
    constexpr std::size_t first = 146U;
    constexpr auto limit = ale_symbols_per_word + ale_symbols_per_word / 2U;
    for (const std::size_t spacing : {ale_symbols_per_word, limit, limit + 1U, std::size_t{197U}})
    {
        Capture capture{true};
        Ale2GReceptionFramer framer;
        framer.bind(capture);
        Ale2GReceivedWord word{};
        word.word = ale_pack_word(Ale2GWordType::to, 'N', '2', 'D');
        word.symbol_index = 97U;
        framer.accept_word(word, {1U, first * ale_samples_per_symbol});
        word.word = ale_pack_word(Ale2GWordType::tis, 'K', 'N', '4');
        word.symbol_index = spacing <= limit ? 146U : 130U;
        framer.accept_word(word, {1U, (first + spacing) * ale_samples_per_symbol});
        framer.flush();
        if (spacing <= limit)
        {
            REQUIRE(capture.count == 1U);
            CHECK(capture.delivered_count == 1U);
            CHECK(capture.entries.front().destination == "N2D");
        }
        else
        {
            REQUIRE(capture.count == 2U);
            CHECK(capture.delivered_count == 0U);
            CHECK_FALSE(capture.entries.front().detail.destination_complete);
            CHECK(capture.entries.at(1U).destination.empty());
        }
    }
}

TEST_CASE("Missing words cannot certify repeated prefixes or splice an address", "[m141][reception][address-end]")
{
    for (const bool lost_pair : {false, true})
    {
        Capture capture;
        Ale2GReceptionFramer framer;
        framer.bind(capture);
        WordFeeder feed{framer};
        feed.word(ale_pack_word(Ale2GWordType::tis, 'N', '4', 'T'));
        feed.skip(lost_pair ? 2U : 1U);
        if (lost_pair)
        {
            feed.word(ale_pack_word(Ale2GWordType::data, 'C', 'W', '@'));
        }
        else
        {
            feed.word(ale_pack_word(Ale2GWordType::tis, 'N', '4', 'T'));
        }
        framer.flush();
        REQUIRE(capture.count == 1U);
        CHECK(capture.entries.front().kind == Ale2GReceptionKind::partial_frame);
        CHECK_FALSE(capture.entries.front().detail.origin_complete);
        CHECK(capture.delivered_count == 0U);
    }
}

TEST_CASE("Addressed replies preserve short origins without a sounding end marker", "[m141][reception][address-end]")
{
    for (const std::string_view origin : {"HFN", "KM4CZU", "KB1RGE"})
    {
        Capture capture;
        Ale2GReceptionFramer framer;
        framer.bind(capture);
        WordFeeder feed{framer};
        Ale2GFrame reply{};
        REQUIRE(ale_build_reply(reply, "KG7HF", origin, Ale2GWordType::tis).is_ok());
        for (const auto word : reply.words())
        {
            feed.word(word);
        }
        framer.flush();
        REQUIRE(capture.count == 1U);
        CHECK(capture.entries.front().origin == origin);
        CHECK(capture.entries.front().kind == Ale2GReceptionKind::call);
        CHECK(capture.entries.front().detail.origin_complete);
        CHECK(capture.delivered_count == 1U);
    }
}

TEST_CASE("A rendered sounding with its last continuation faded never publishes the prefix", "[m141][reception][address-end]")
{
    for (const auto conclusion : {Ale2GWordType::tis, Ale2GWordType::twas})
    {
        Capture capture;
        Ale2GReceptionDecoder decoder;
        REQUIRE(decoder.open(capture).is_ok());
        Ale2GFrame sounding{};
        REQUIRE(ale_build_sounding(sounding, conclusion, "N4TCW", 1U).is_ok());
        auto audio = rendered_burst(sounding);
        std::fill(audio.begin() + static_cast<std::ptrdiff_t>(word_samples), audio.end(), 0.0F);
        feed_decoder(decoder, audio);
        drain(decoder);
        REQUIRE(decoder.finish().is_ok());
        REQUIRE(capture.count == 1U);
        CHECK(capture.entries.front().origin == "N4T");
        CHECK(capture.entries.front().kind == Ale2GReceptionKind::partial_frame);
        CHECK_FALSE(capture.entries.front().detail.origin_complete);
        CHECK(capture.delivered_count == 0U);
    }
}
