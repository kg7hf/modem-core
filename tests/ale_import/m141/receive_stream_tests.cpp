// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// Streaming-receiver tests.
//
// The streaming path exists so a live radio - and a microcontroller that cannot hold a
// transmission in memory - can receive continuously. Two properties make it trustworthy
// and both are asserted here rather than argued:
//
//   CHUNK INVARIANCE. The same samples must produce the same words no matter how the
//   caller chops them up. A codec callback delivers whatever block size the driver
//   feels like, and a receiver whose output depends on that is not a receiver.
//
//   AGREEMENT WITH THE BATCH RECEIVER on real signals. The two share the timing search
//   and the whole word tracker, so they cannot drift in the decoder - but they differ
//   in WHEN timing is acquired, and that is exactly the part a test has to pin.
//
// Plus the two behaviours only the stream has: acquiring a second transmission after a
// first has ended, and staying silent on noise.

#include "modem/common/convert.hpp"
#include "modem/m141/fec/word_coding.hpp"
#include "modem/m141/modulation/tone_synth.hpp"
#include "modem/m141/profiles/ale_2g_profile.hpp"
#include "modem/m141/rx/receive_stream.hpp"
#include "modem/m141/rx/receiver.hpp"
#include "modem/m141/rx/word_tracker.hpp"
#include "modem/m141/words/ale_frame.hpp"
#include "modem/m141/words/ale_word.hpp"
#include "tests/ale_import/m141/ale_2g_test_support.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace modem_test
{

using ::modem::common::Result;
using ::modem::m141::Ale2GFrame;
using ::modem::m141::Ale2GReceivedWord;
using ::modem::m141::Ale2GReceiveOptions;
using ::modem::m141::Ale2GReceiveReport;
using ::modem::m141::Ale2GReceiveStream;
using ::modem::m141::Ale2GWordType;
using ::modem::m141::ale_build_sounding;
using ::modem::m141::ale_default_amplitude;
using ::modem::m141::ale_encode_frame;
using ::modem::m141::ale_receive;
using ::modem::m141::ale_render_symbols;
using ::modem::m141::ale_samples_per_symbol;
using ::modem::m141::ale_symbols_per_word;

namespace
{

using namespace modem::m141;

struct Collector final : Ale2GWordSink
{
    std::vector<std::uint32_t> words{};

    void on_word(const Ale2GReceivedWord& word) noexcept override { words.push_back(word.word); }
};

// Render a frame with `lead` and `tail` symbols of silence around it.
[[nodiscard]] std::vector<float> render(const Ale2GFrame& frame, std::size_t lead_symbols, std::size_t tail_symbols) noexcept
{
    std::vector<std::uint8_t> symbols(frame.symbol_count(), 0U);

    if (!ale_encode_frame(frame, symbols).has_value())
    {
        return {};
    }

    const std::size_t lead = lead_symbols * ale_samples_per_symbol;
    std::vector<float> audio(lead + (symbols.size() * ale_samples_per_symbol) + (tail_symbols * ale_samples_per_symbol), 0.0F);
    const std::span<float> body{audio.data() + lead, symbols.size() * ale_samples_per_symbol};

    if (!ale_render_symbols(symbols, ale_default_amplitude, body).has_value())
    {
        return {};
    }

    return audio;
}

// Feed `audio` to a fresh stream in blocks of exactly `chunk` samples (the last block
// may be short) and return the words it emitted.
[[nodiscard]] std::vector<std::uint32_t> stream_words(std::span<const float> audio, std::size_t chunk) noexcept
{
    Collector collector{};
    Ale2GReceiveStream stream{};

    if (!stream.open(Ale2GReceiveOptions{}, &collector).is_ok())
    {
        return {};
    }
    std::size_t position = 0U;

    while (position < audio.size())
    {
        const std::size_t take = ((audio.size() - position) < chunk) ? (audio.size() - position) : chunk;
        stream.process_audio(audio.subspan(position, take));
        position += take;
    }

    return collector.words;
}

[[nodiscard]] std::vector<std::uint32_t> batch_words(std::span<const float> audio) noexcept
{
    std::vector<Ale2GReceivedWord> received(512U);
    const Result<Ale2GReceiveReport> report = ale_receive(audio, received);
    std::vector<std::uint32_t> words{};

    if (!report.has_value())
    {
        return words;
    }

    for (std::size_t index = 0U; index < report.value().words_written; ++index)
    {
        words.push_back(received[index].word);
    }

    return words;
}

// Shorten a symbol by a quarter period in the first word. The stream
// nudges, then changes phase after the start has fallen out of raw history.
// With a fresh tracker at each change only the second word survived.
void check_first_word_retime(Ale2GEngine engine) noexcept
{
    Ale2GFrame frame{};
    CHECK(ale_build_sounding(frame, Ale2GWordType::twas, "KG7HF", 1U).is_ok());
    auto samples = render(frame, 0U, 58U);
    if (samples.empty())
    {
        CHECK(false);
        return;
    }
    const auto step = samples.begin() + 24 * ale_samples_per_symbol;
    samples.erase(step, step + ale_samples_per_symbol / 4U);
    const std::span<const float> audio{samples};
    struct Sink final : Ale2GWordSink
    {
        std::vector<Ale2GReceivedWord> words{};
        void on_word(const Ale2GReceivedWord& word) noexcept override { words.push_back(word); }
    } sink;
    Ale2GReceiveStream stream{};
    CHECK(stream.open({.engine = engine}, &sink).is_ok());
    // The SNR fence invalidates only the spanning measurement, even when
    // replay rereads pre-fence samples. A reset starts a new timeline.
    for (const bool fence : {true, false})
    {
        stream.reset();
        sink.words.clear();
        const std::size_t split = fence ? 12U * ale_samples_per_symbol : 0U;
        stream.process_audio(audio.first(split));
        if (fence)
        {
            stream.invalidate_snr_baseline();
        }
        CHECK(stream.import_snr_baseline_seed({1.0, ale_snr_minimum_baseline_blocks}));
        const std::size_t chunk = fence ? 383U : audio.size();
        for (std::size_t at = split; at < audio.size(); at += chunk)
        {
            stream.process_audio(audio.subspan(at, std::min(chunk, audio.size() - at)));
        }
        CHECK(stream.statistics().acquisitions > 1U);
        CHECK(stream.statistics().nudges > 0U);
        CHECK(stream.statistics().samples_consumed == audio.size());
        CHECK(sink.words.size() == 2U);
        if (sink.words.size() == 2U)
        {
            CHECK(sink.words[0].word == frame.words()[0]);
            CHECK(sink.words[1].word == frame.words()[1]);
            CHECK(sink.words[0].symbol_index == ale_symbols_per_word - 1U);
            CHECK(sink.words[1].symbol_index == 2U * ale_symbols_per_word - 1U);
            CHECK(sink.words[0].tone_snr.has_value() == !fence);
            CHECK(sink.words[1].tone_snr.has_value());
        }
    }
}

// Slide the second word forward by one eighth of a symbol. A receiver
// that slows its timing search on the early decision misses this nudge.
void check_early_delivery(Ale2GEngine engine) noexcept
{
    Ale2GFrame frame{};
    CHECK(ale_build_sounding(frame, Ale2GWordType::twas, "KG7HF", 1U).is_ok());
    auto samples = render(frame, 0U, 3U);
    constexpr auto first_word = ale_symbols_per_word * ale_samples_per_symbol;
    if (samples.size() < 2U * first_word)
    {
        CHECK(false);
        return;
    }
    const auto step = samples.begin() + first_word + ale_samples_per_symbol;
    samples.erase(step, step + ale_samples_per_symbol / 8U);
    const std::span<const float> audio{samples};
    Collector sink{};
    Ale2GReceiveStream stream{};
    CHECK(stream.open({.engine = engine}, &sink).is_ok());
    stream.process_audio(audio.first(first_word - 1U));
    CHECK(sink.words.empty());
    stream.process_audio(audio.subspan(first_word - 1U, 1U));
    CHECK(sink.words.size() == 1U);
    stream.process_audio(audio.subspan(first_word));
    CHECK(stream.statistics().nudges > 0U);
    CHECK(std::ranges::equal(sink.words, frame.words()));
}

// Wrap before replacing the suffix. Refuse to rewind a candidate or lock.
void check_wrapped_replay(std::uint32_t word, std::size_t damaged) noexcept
{
    Ale2GWordTracker tracker{};
    Ale2GReceivedWord received{};
    const auto symbols = ale_encode_word(word).symbols;
    const auto push_tone = [&](std::size_t index) noexcept
    {
        Ale2GToneEnergies tones{};
        const auto tone = symbols[index % ale_symbols_per_word];
        tones.energy[index < damaged ? (tone ^ 1U) : tone] = 1.0F;
        return tracker.push(tones, received);
    };
    constexpr std::size_t lead = 7U;
    constexpr std::size_t replay = ale_stream_history_symbols - 1U;
    constexpr std::size_t prefix = ale_symbols_per_word - replay;
    for (std::size_t i = 0U; i < lead; ++i)
    {
        CHECK(!tracker.push({}, received));
    }
    for (std::size_t i = 0U; i < prefix; ++i)
    {
        CHECK(!push_tone(i));
    }
    for (std::size_t i = 0U; i < replay; ++i)
    {
        CHECK(!tracker.push({}, received));
    }
    CHECK(!tracker.rewind_uncommitted(0U));
    CHECK(!tracker.rewind_uncommitted(ale_symbols_per_word));
    CHECK(tracker.rewind_uncommitted(replay));
    CHECK(tracker.symbols_seen() == lead + prefix);
    const bool exact = damaged == 0U;
    for (std::size_t i = prefix; i < ale_symbols_per_word; ++i)
    {
        CHECK(push_tone(i) == (exact && i + 1U == ale_symbols_per_word));
    }
    // One flipped bit per damaged tribit in the first copy still leaves
    // two correct votes. Only the mixed-window check rejects the sixth.
    if (damaged > ale_acquisition_maximum_mismatches / 2U)
    {
        CHECK(!tracker.acquiring());
        return;
    }
    CHECK(tracker.acquiring() == !exact);
    CHECK(tracker.locked() == exact);
    CHECK(!tracker.rewind_uncommitted(replay));
    for (std::size_t i = 0U; i < ale_symbols_per_word - 1U; ++i)
    {
        CHECK(push_tone(ale_symbols_per_word + i) == (!exact && i == ale_symbols_per_word - 2U));
    }
    CHECK(received.word == word);
    CHECK(received.symbol_index == lead + ale_symbols_per_word - 1U);
    CHECK(tracker.locked());
    CHECK(!tracker.rewind_uncommitted(replay));
    CHECK(tracker.symbols_seen() == lead + 2U * ale_symbols_per_word - 1U);
}

} // namespace

void run_ale_2g_receive_stream_tests() noexcept
{
    Ale2GFrame sounding{};
    CHECK(ale_build_sounding(sounding, Ale2GWordType::twas, "KG7HF", 10U).is_ok());
    const std::vector<float> audio = render(sounding, 6U, 12U);
    CHECK(!audio.empty());
    for (const auto engine : {Ale2GEngine::hard, Ale2GEngine::soft, Ale2GEngine::soft_cross_word})
    {
        check_first_word_retime(engine);
        check_early_delivery(engine);
    }
    check_wrapped_replay(sounding.words()[0], 0U);
    check_wrapped_replay(sounding.words()[0], 1U);
    check_wrapped_replay(sounding.words()[0], 6U);
    // --- The stream recovers the transmission ------------------------------------
    {
        const std::vector<std::uint32_t> words = stream_words(audio, 4096U);
        CHECK(!words.empty());
        // A sounding is one address chain repeated: TWAS[KG7] and DATA[HF@].
        const std::uint32_t twas = sounding.words()[0];
        const std::uint32_t data = sounding.words()[1];
        std::size_t matched = 0U;

        for (const std::uint32_t value : words)
        {
            CHECK((value == twas) || (value == data));

            if ((value == twas) || (value == data))
            {
                ++matched;
            }
        }

        CHECK(matched == words.size());
        CHECK(words.size() >= (sounding.word_count() - 2U)); // at most an edge word lost
    }
    // --- CHUNK INVARIANCE ---------------------------------------------------------
    // Every one of these chunk sizes must give the identical word sequence: sizes that
    // divide a symbol, sizes coprime with it, one sample at a time, and the whole thing
    // at once.
    {
        const std::vector<std::uint32_t> reference = stream_words(audio, 4096U);
        CHECK(!reference.empty());

        for (const std::size_t chunk :
             {std::size_t{1U}, std::size_t{7U}, std::size_t{64U}, std::size_t{383U}, std::size_t{384U}, std::size_t{385U}, std::size_t{480U}, std::size_t{1000U}, std::size_t{65536U}, audio.size()})
        {
            const std::vector<std::uint32_t> words = stream_words(audio, chunk);
            CHECK(words.size() == reference.size());

            if (words.size() == reference.size())
            {
                for (std::size_t index = 0U; index < words.size(); ++index)
                {
                    CHECK(words[index] == reference[index]);
                }
            }
        }
    }
    // --- The stream agrees with the batch receiver --------------------------------
    // They share the timing search and the whole word tracker, so the decoder cannot
    // drift; what this pins is that acquiring timing from a sliding window reaches the
    // same words as acquiring it from the whole recording at once.
    {
        const std::vector<std::uint32_t> streamed = stream_words(audio, 4096U);
        const std::vector<std::uint32_t> batched = batch_words(audio);
        CHECK(!batched.empty());
        CHECK(streamed.size() == batched.size());

        if (streamed.size() == batched.size())
        {
            for (std::size_t index = 0U; index < streamed.size(); ++index)
            {
                CHECK(streamed[index] == batched[index]);
            }
        }
    }
    // --- Noise alone emits nothing ------------------------------------------------
    // The stream has no squelch decision of its own: the tracker's discriminators are
    // what reject noise, exactly as they do in the batch path.
    {
        std::vector<float> noise(48000U * 3U, 0.0F);
        std::uint32_t state = 987654321U;

        for (float& sample : noise)
        {
            state = (state * 1664525U) + 1013904223U;
            sample = ((::modem::common::as_real((state >> 8U) & 0xFFFFU) / 32768.0F) - 1.0F) * 0.2F;
        }

        const std::vector<std::uint32_t> words = stream_words(noise, 1024U);
        CHECK(words.empty());
    }
    // --- TWO transmissions in one stream ------------------------------------------
    // The property the batch receiver does not have: after the first station stops, the
    // stream must drop its alignment and acquire the second one, whose symbol phase is
    // deliberately unrelated.
    {
        Ale2GFrame first{};
        Ale2GFrame second{};
        CHECK(ale_build_sounding(first, Ale2GWordType::twas, "KG7HF", 6U).is_ok());
        CHECK(ale_build_sounding(second, Ale2GWordType::tis, "BRAVO", 6U).is_ok());
        const std::vector<float> a = render(first, 4U, 0U);
        const std::vector<float> b = render(second, 0U, 8U);
        CHECK(!a.empty());
        CHECK(!b.empty());
        // The gap is ONE TRANSMITTER TURNAROUND (Tt, ~1 s), which is the shortest
        // silence that separates two real ALE transmissions - the two legs of a
        // handshake, or two stations taking turns. The extra 137 samples put the second
        // transmission at a symbol phase unrelated to the first (137/384 = 36 % of a
        // symbol), so this genuinely tests re-acquisition and not luck.
        //
        // THE GAP LENGTH IS LOAD-BEARING, AND THAT IS A KNOWN LIMITATION. Re-acquisition
        // is triggered by the tracker losing word lock, which takes `ale_sync_loss_words`
        // (3) failed words. A second transmission arriving SOONER than that - overlapping
        // stations, or a collision - is demodulated at the first one's stale alignment
        // for up to three words, and at a misalignment this large that can produce
        // accepted but WRONG words. Measured with an 8-symbol gap: 12 spurious words and
        // the second transmission never acquired. Recorded in the characterization; the
        // fix is symbol-timing tracking, which is also what the sample-slip
        // finding needs.
        std::vector<float> combined{};
        combined.insert(combined.end(), a.begin(), a.end());
        combined.insert(combined.end(), (3U * ale_symbols_per_word * ale_samples_per_symbol) + 137U, 0.0F);
        combined.insert(combined.end(), b.begin(), b.end());
        const std::vector<std::uint32_t> words = stream_words(combined, 2048U);
        bool saw_first = false;
        bool saw_second = false;

        for (const std::uint32_t value : words)
        {
            if (value == first.words()[0])
            {
                saw_first = true;
            }

            if (value == second.words()[0])
            {
                saw_second = true;
            }
        }

        CHECK(saw_first);
        CHECK(saw_second);

        // Both were acquired separately, and nothing spurious came out in between.
        for (const std::uint32_t value : words)
        {
            const bool known = (value == first.words()[0]) || (value == first.words()[1]) || (value == second.words()[0]) || (value == second.words()[1]);
            CHECK(known);
        }
    }
    // --- SHORT TURNAROUND: the protocol layer releases the stale alignment --------
    // The two-transmission case above documents the limitation its gap length works
    // around: a second transmission arriving inside the tracker's three-word miss
    // budget is consumed at the first one's stale alignment and its leading words are
    // lost. The layer that reassembles frames KNOWS when a transmission concluded -
    // this stream sees words, never conclusions - and release_alignment() is its
    // notice. Here the second burst follows after only 530 ms of silence, the measured
    // real failure (a peer's unlink transmitted 530 ms after its linked AMD), and the
    // release placed where the frame layer's concluded flush fires (one word of
    // silence) lets the stream acquire the second burst whole.
    {
        Ale2GFrame first{};
        Ale2GFrame second{};
        CHECK(ale_build_sounding(first, Ale2GWordType::twas, "KG7HF", 6U).is_ok());
        CHECK(ale_build_sounding(second, Ale2GWordType::tis, "BRAVO", 6U).is_ok());
        const std::vector<float> a = render(first, 4U, 0U);
        // The 137-sample lead puts the second burst at a symbol phase unrelated
        // to the first (36 % of a symbol), as in the two-transmission case.
        const std::vector<float> b = render(second, 0U, 8U);
        CHECK(!a.empty());
        CHECK(!b.empty());
        constexpr std::size_t gap_samples = 530U * 48U; // 530 ms of silence at 48 kHz
        constexpr std::size_t flush_point = ale_symbols_per_word * ale_samples_per_symbol;
        static_assert(flush_point < gap_samples); // the concluded flush fires inside the gap

        Collector collector{};
        Ale2GReceiveStream stream{};
        // Before open and while searching the release is a harmless no-op.
        stream.release_alignment();
        CHECK(stream.open(Ale2GReceiveOptions{}, &collector).is_ok());
        stream.release_alignment();
        CHECK(stream.state() == Ale2GStreamState::searching);

        stream.process_audio(a);
        const std::vector<float> first_silence(flush_point, 0.0F);
        stream.process_audio(first_silence);
        stream.release_alignment();
        CHECK(stream.state() == Ale2GStreamState::searching);
        const std::vector<float> remaining_silence((gap_samples - flush_point) + 137U, 0.0F);
        stream.process_audio(remaining_silence);
        stream.process_audio(b);

        bool saw_first = false;
        bool saw_second = false;

        for (const std::uint32_t value : collector.words)
        {
            saw_first = saw_first || (value == first.words()[0]);
            saw_second = saw_second || (value == second.words()[0]);
            const bool known = (value == first.words()[0]) || (value == first.words()[1]) || (value == second.words()[0]) || (value == second.words()[1]);
            CHECK(known); // the stale alignment produced nothing spurious either
        }

        CHECK(saw_first);
        CHECK(saw_second);
    }
    // --- Memory is fixed: a long stream costs no more than a short one ------------
    // The claim that justifies the design - nothing here buffers a transmission - is a
    // property of the type, so it is checked as one.
    {
        CHECK(sizeof(Ale2GReceiveStream) < 64U * 1024U);
    }
}

} // namespace modem_test
