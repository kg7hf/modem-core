// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// Estimated tone-band SNR tests: the quiet-baseline learner's policy
// transitions proven at block level, and the stream integration proven on
// synthesized audio with known noise. The measurement must never change what
// is decoded, never survive a fence, and never report a figure whose baseline
// could be contaminated - the two reviewer-found transitions (thaw on
// pre-freeze quiet, a weak decoded burst learning its own signal) are pinned
// here so they cannot come back.

#include "modem/common/convert.hpp"
#include "modem/m141/modulation/tone_synth.hpp"
#include "modem/m141/profiles/ale_2g_profile.hpp"
#include "modem/m141/rx/receive_stream.hpp"
#include "modem/m141/rx/receiver.hpp"
#include "modem/m141/rx/tone_snr.hpp"
#include "modem/m141/words/ale_frame.hpp"
#include <catch2/catch_test_macros.hpp>

#include <cmath>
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
using ::modem::m141::Ale2GToneEnergies;
using ::modem::m141::Ale2GToneSnr;
using ::modem::m141::Ale2GToneSnrBaseline;
using ::modem::m141::Ale2GWordSink;
using ::modem::m141::Ale2GWordType;
using ::modem::m141::ale_build_sounding;
using ::modem::m141::ale_default_amplitude;
using ::modem::m141::ale_encode_frame;
using ::modem::m141::ale_receive;
using ::modem::m141::ale_render_symbols;
using ::modem::m141::ale_samples_per_symbol;
using ::modem::m141::ale_snr_baseline_maximum_age_samples;
using ::modem::m141::ale_snr_block_ring;
using ::modem::m141::ale_snr_block_samples;
using ::modem::m141::ale_snr_freeze_lifetime_samples;
using ::modem::m141::ale_snr_thaw_word_silence_samples;
using ::modem::m141::ale_symbols_per_word;
using ::modem::m141::ale_tone_count;

namespace
{

// ---- block-level helpers ------------------------------------------------

// A quiet block: every bin equal, dominance 1/8, total power 8.
[[nodiscard]] Ale2GToneEnergies quiet_energies() noexcept
{
    Ale2GToneEnergies energies{};

    for (float& value : energies.energy)
    {
        value = 1.0F;
    }

    return energies;
}

// A tone-dominated block: dominance ~0.93.
[[nodiscard]] Ale2GToneEnergies dominated_energies() noexcept
{
    Ale2GToneEnergies energies{};

    for (float& value : energies.energy)
    {
        value = 1.0F;
    }

    energies.energy[0] = 100.0F;
    return energies;
}

struct Cursor
{
    std::uint64_t sample{};
};

void feed(Ale2GToneSnrBaseline& baseline, Cursor& cursor, const Ale2GToneEnergies& energies, std::size_t blocks) noexcept
{
    for (std::size_t index = 0U; index < blocks; ++index)
    {
        cursor.sample += ale_snr_block_samples;
        baseline.push_block(energies, cursor.sample);
    }
}

// ---- stream-level helpers -----------------------------------------------

struct SnrCollector final : Ale2GWordSink
{
    std::vector<Ale2GReceivedWord> words{};

    void on_word(const Ale2GReceivedWord& word) noexcept override { words.push_back(word); }
};

// Deterministic uniform noise in [-amplitude, amplitude] (variance a^2/3).
void add_noise(std::span<float> audio, float amplitude, std::uint32_t seed) noexcept
{
    std::uint32_t state = seed;

    for (float& sample : audio)
    {
        state = (state * 1664525U) + 1013904223U;
        sample += ((::modem::common::as_real((state >> 8U) & 0xFFFFU) / 32768.0F) - 1.0F) * amplitude;
    }
}

// A sounding with `lead` and `tail` symbols of silence around it.
[[nodiscard]] std::vector<float> render_sounding(std::size_t lead_symbols, std::size_t tail_symbols) noexcept
{
    Ale2GFrame sounding{};

    if (!ale_build_sounding(sounding, Ale2GWordType::twas, "KG7HF", 6U).is_ok())
    {
        return {};
    }

    std::vector<std::uint8_t> symbols(sounding.symbol_count(), 0U);

    if (!ale_encode_frame(sounding, symbols).has_value())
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

// Feed audio in fixed chunks; optionally fence the measurement at `fence_at`.
[[nodiscard]] std::vector<Ale2GReceivedWord> stream_words(std::span<const float> audio, std::size_t chunk, std::size_t fence_at = SIZE_MAX) noexcept
{
    SnrCollector collector{};
    Ale2GReceiveStream stream{};

    if (!stream.open(Ale2GReceiveOptions{}, &collector).is_ok())
    {
        return {};
    }

    std::size_t position = 0U;

    while (position < audio.size())
    {
        if (position == fence_at)
        {
            stream.invalidate_snr_baseline();
        }

        std::size_t take = ((audio.size() - position) < chunk) ? (audio.size() - position) : chunk;

        if ((fence_at > position) && (fence_at < (position + take)))
        {
            take = fence_at - position; // land exactly on the fence boundary
        }

        stream.process_audio(audio.subspan(position, take));
        position += take;
    }

    return collector.words;
}

[[nodiscard]] double snr_db(const Ale2GToneSnr& measurement) noexcept
{
    return 10.0 * std::log10((measurement.signal_plus_noise_power - measurement.noise_power) / measurement.noise_power);
}

} // namespace

// ---- the learner's policy transitions -------------------------------------

TEST_CASE("sustained activity freezes onto a pre-burst snapshot with the exact ratio")
{
    Ale2GToneSnrBaseline baseline{};
    Cursor cursor{};
    feed(baseline, cursor, quiet_energies(), 72U);
    REQUIRE_FALSE(baseline.frozen());
    const std::uint64_t burst_start = cursor.sample;
    feed(baseline, cursor, dominated_energies(), 8U);
    REQUIRE(baseline.frozen());

    Ale2GToneSnr out{};
    REQUIRE(baseline.measure(80.0, ale_symbols_per_word, burst_start, out));
    CHECK(out.noise_power == 8.0);
    CHECK(out.signal_plus_noise_power == 80.0);
    CHECK(out.signal_symbols == ale_symbols_per_word);
    CHECK(out.baseline_symbols >= 32U);
    CHECK(out.baseline_end_sample <= burst_start);
    CHECK((burst_start - out.baseline_end_sample) <= ale_snr_baseline_maximum_age_samples);
    CHECK(out.first_signal_sample == burst_start);
}

TEST_CASE("one dominated spike never freezes the learner")
{
    Ale2GToneSnrBaseline baseline{};
    Cursor cursor{};
    feed(baseline, cursor, quiet_energies(), 64U);
    feed(baseline, cursor, dominated_energies(), 1U);
    feed(baseline, cursor, quiet_energies(), 7U);
    CHECK_FALSE(baseline.frozen());
}

TEST_CASE("digital silence is not quiet and yields no baseline")
{
    Ale2GToneSnrBaseline baseline{};
    Cursor cursor{};
    feed(baseline, cursor, Ale2GToneEnergies{}, 80U); // zero power: never qualifies
    const std::uint64_t burst_start = cursor.sample;
    feed(baseline, cursor, dominated_energies(), 8U);
    REQUIRE(baseline.frozen());
    Ale2GToneSnr out{};
    CHECK_FALSE(baseline.measure(80.0, ale_symbols_per_word, burst_start, out));
}

TEST_CASE("the thaw demands a whole ring of post-freeze quiet")
{
    Ale2GToneSnrBaseline baseline{};
    Cursor cursor{};
    feed(baseline, cursor, quiet_energies(), 72U);
    feed(baseline, cursor, dominated_energies(), 4U);
    REQUIRE(baseline.frozen());
    // The ring still holds the pre-trigger quiet: one stray quiet block must
    // not thaw (the first reviewer finding).
    feed(baseline, cursor, quiet_energies(), 1U);
    CHECK(baseline.frozen());
    feed(baseline, cursor, quiet_energies(), 62U); // 63 post-freeze
    CHECK(baseline.frozen());
    feed(baseline, cursor, quiet_energies(), 1U); // 64 post-freeze, all quiet
    CHECK_FALSE(baseline.frozen());
}

TEST_CASE("a decoding burst never thaws the baseline")
{
    Ale2GToneSnrBaseline baseline{};
    Cursor cursor{};
    feed(baseline, cursor, quiet_energies(), 72U);
    feed(baseline, cursor, dominated_energies(), 4U);
    REQUIRE(baseline.frozen());
    baseline.note_word(cursor.sample);
    const std::uint64_t word_sample = cursor.sample;
    // A full post-freeze ring of quiet, but the word is too recent to thaw.
    feed(baseline, cursor, quiet_energies(), ale_snr_block_ring);
    CHECK((cursor.sample - word_sample) < ale_snr_thaw_word_silence_samples);
    CHECK(baseline.frozen());

    // Quiet continues past the word-silence span: now it thaws.
    while ((cursor.sample - word_sample) < ale_snr_thaw_word_silence_samples)
    {
        feed(baseline, cursor, quiet_energies(), 1U);
    }

    feed(baseline, cursor, quiet_energies(), 1U);
    CHECK_FALSE(baseline.frozen());
}

TEST_CASE("a weak decoded burst latches unknown and recovers after genuine thaw")
{
    Ale2GToneSnrBaseline baseline{};
    Cursor cursor{};
    feed(baseline, cursor, quiet_energies(), 72U);
    // The burst decodes without ever tripping dominance (the second reviewer
    // finding): the accepted word itself freezes the learner, UNKNOWN.
    baseline.note_word(cursor.sample);
    const std::uint64_t word_sample = cursor.sample;
    REQUIRE(baseline.frozen());
    Ale2GToneSnr out{};
    CHECK_FALSE(baseline.measure(80.0, ale_symbols_per_word, cursor.sample, out));

    // Genuine thaw: a post-freeze ring of quiet past the word-silence span.
    while (((cursor.sample - word_sample) < ale_snr_thaw_word_silence_samples) || baseline.frozen())
    {
        feed(baseline, cursor, quiet_energies(), 1U);
    }

    CHECK_FALSE(baseline.frozen());
    // Fresh quiet, a fresh snapshot, and a REAL burst now measures again.
    feed(baseline, cursor, quiet_energies(), 16U);
    const std::uint64_t burst_start = cursor.sample;
    feed(baseline, cursor, dominated_energies(), 8U);
    REQUIRE(baseline.frozen());
    CHECK(baseline.measure(80.0, ale_symbols_per_word, burst_start, out));
    CHECK(out.noise_power == 8.0);
}

TEST_CASE("a stale baseline is withheld and the refusal latches for the burst")
{
    Ale2GToneSnrBaseline baseline{};
    Cursor cursor{};
    feed(baseline, cursor, quiet_energies(), 72U);
    feed(baseline, cursor, dominated_energies(), 8U);
    REQUIRE(baseline.frozen());
    Ale2GToneSnr out{};
    // First accepted word far beyond the 2 s admission bound: unknown.
    const std::uint64_t late = cursor.sample + ale_snr_baseline_maximum_age_samples + ale_snr_block_samples;
    CHECK_FALSE(baseline.measure(80.0, ale_symbols_per_word, late, out));
    // And the burst stays unknown even for a word that would have been fresh.
    CHECK_FALSE(baseline.measure(80.0, ale_symbols_per_word, cursor.sample, out));
}

TEST_CASE("the freeze lifetime caps a long burst")
{
    Ale2GToneSnrBaseline baseline{};
    Cursor cursor{};
    feed(baseline, cursor, quiet_energies(), 72U);
    const std::uint64_t burst_start = cursor.sample;
    feed(baseline, cursor, dominated_energies(), 8U);
    Ale2GToneSnr out{};
    REQUIRE(baseline.measure(80.0, ale_symbols_per_word, burst_start, out));
    const std::uint64_t beyond = cursor.sample + ale_snr_freeze_lifetime_samples + ale_snr_block_samples;
    CHECK_FALSE(baseline.measure(80.0, ale_symbols_per_word, beyond, out));
}

TEST_CASE("the fence forgets everything")
{
    Ale2GToneSnrBaseline baseline{};
    Cursor cursor{};
    feed(baseline, cursor, quiet_energies(), 72U);
    const std::uint64_t burst_start = cursor.sample;
    feed(baseline, cursor, dominated_energies(), 8U);
    Ale2GToneSnr out{};
    REQUIRE(baseline.measure(80.0, ale_symbols_per_word, burst_start, out));
    baseline.invalidate();
    CHECK_FALSE(baseline.frozen());
    CHECK_FALSE(baseline.measure(80.0, ale_symbols_per_word, burst_start, out));
}

// ---- the portable baseline seed (host-owned per-channel cache) --------------

using ::modem::m141::Ale2GToneSnrBaselineSeed;
using ::modem::m141::ale_snr_minimum_baseline_blocks;

[[nodiscard]] static Ale2GToneSnrBaselineSeed trusted_seed(double mean_power = 8.0) noexcept
{
    Ale2GToneSnrBaselineSeed seed{};
    seed.mean_block_power = mean_power;
    seed.quiet_blocks = static_cast<std::uint32_t>(ale_snr_minimum_baseline_blocks);
    return seed;
}

TEST_CASE("export yields only trusted quiet with a stable observation identity")
{
    Ale2GToneSnrBaseline baseline{};
    Cursor cursor{};
    Ale2GToneSnrBaselineSeed seed{};
    // Unproven: nothing credible has been learned, nothing leaves - and an
    // imported seed is NOT exportable evidence: a revisit with no new quiet
    // refuses, so the host keeps its entry and the original age untouched.
    CHECK_FALSE(baseline.export_seed(cursor.sample, seed));
    REQUIRE(baseline.import_seed(trusted_seed()));
    CHECK_FALSE(baseline.export_seed(cursor.sample, seed));
    feed(baseline, cursor, quiet_energies(), 72U);
    // This visit's own quiet superseded the seed: the export now carries the
    // CURRENT stream's observation, never the imported one.
    REQUIRE(baseline.export_seed(cursor.sample, seed));
    CHECK(seed.mean_block_power == 8.0);
    CHECK(seed.quiet_blocks >= ale_snr_minimum_baseline_blocks);
    CHECK(seed.observed_end_sample > 0U);
    CHECK(seed.observed_end_sample <= cursor.sample);

    // Re-exporting the SAME snapshot later keeps its identity and only its
    // age grows: the host can never stamp an old observation as new.
    const auto first_identity = seed.observed_end_sample;
    const auto first_age = seed.age_samples;
    REQUIRE(baseline.export_seed(cursor.sample + 480U, seed));
    CHECK(seed.observed_end_sample == first_identity);
    CHECK(seed.age_samples == first_age + 480U);

    // Trailing NON-QUALIFYING blocks (digital silence, a muted input): the
    // 8-block snapshot cadence keeps recording, but the quiet DATA is the
    // same - the identity is the last qualifying block's end, unchanged,
    // with only the age growing (the reviewer's provenance finding).
    feed(baseline, cursor, Ale2GToneEnergies{}, 16U);
    REQUIRE(baseline.export_seed(cursor.sample, seed));
    CHECK(seed.observed_end_sample == first_identity);
    CHECK(seed.age_samples == cursor.sample - first_identity);

    // Frozen (mid-burst) refuses: a contaminated state never leaves.
    feed(baseline, cursor, dominated_energies(), 8U);
    REQUIRE(baseline.frozen());
    CHECK_FALSE(baseline.export_seed(cursor.sample, seed));
}

TEST_CASE("import is arrival-only and a refusal clears the installed seed")
{
    Ale2GToneSnrBaseline baseline{};
    Cursor cursor{};
    REQUIRE(baseline.import_seed(trusted_seed()));

    // Thin evidence is refused - the learner's own snapshot minimum is the
    // bar - and the refusal is never silent: the older seed is cleared too,
    // proven by the weak-decode path staying unknown afterwards.
    auto thin = trusted_seed();
    thin.quiet_blocks = static_cast<std::uint32_t>(ale_snr_minimum_baseline_blocks - 1U);
    CHECK_FALSE(baseline.import_seed(thin));
    baseline.note_word(cursor.sample);
    Ale2GToneSnr out{};
    CHECK_FALSE(baseline.measure(80.0, ale_symbols_per_word, cursor.sample, out));

    // Arrival-only: a frozen or word-bearing learner refuses an import.
    CHECK_FALSE(baseline.import_seed(trusted_seed()));
    baseline.invalidate();
    auto incredible = trusted_seed(0.0);
    CHECK_FALSE(baseline.import_seed(incredible));
}

TEST_CASE("a weak decoded burst measures against the seed and only the seed")
{
    // The root rule: a burst that never trips the dominance freeze may
    // never measure against this visit's live ring - its own signal is in
    // it. With an imported prior-visit seed, the weak burst's latch takes
    // the seed deliberately, at the note_word path itself.
    Ale2GToneSnrBaseline baseline{};
    Cursor cursor{};
    REQUIRE(baseline.import_seed(trusted_seed()));
    // Enough quiet that suspect snapshots ACTUALLY exist before the weak
    // freeze (review correction: with fewer than 32 blocks nothing was ever
    // recorded and the post-thaw refusal below would hold vacuously even
    // without the fix). Export works here - the quiet is still trusted.
    feed(baseline, cursor, quiet_energies(), 72U);
    {
        Ale2GToneSnrBaselineSeed before_freeze{};
        REQUIRE(baseline.export_seed(cursor.sample, before_freeze));
    }
    baseline.note_word(cursor.sample);
    REQUIRE(baseline.frozen());

    Ale2GToneSnr out{};
    REQUIRE(baseline.measure(80.0, ale_symbols_per_word, cursor.sample, out));
    CHECK(out.baseline_external);
    CHECK(out.baseline_end_sample == 0U); // no fabricated position, ever
    CHECK(out.noise_power == 8.0);
    CHECK(out.baseline_symbols == ale_snr_minimum_baseline_blocks);

    // Clearing the seed mid-burst does not swap the latched reference: the
    // burst keeps the one source it selected.
    baseline.clear_seed();
    REQUIRE(baseline.measure(80.0, ale_symbols_per_word, cursor.sample + ale_snr_block_samples, out));
    CHECK(out.baseline_external);

    // THROUGH THE THAW (the final review's P2): the weak freeze marked every
    // current-visit snapshot suspect - the burst's start was never seen - so
    // right after the thaw NOTHING may export until this visit's post-thaw
    // quiet records a fresh snapshot. Thaw lands exactly at the 98th
    // post-word quiet block (the word-silence rule; the 64-block ring and
    // its quiet criterion are met earlier).
    feed(baseline, cursor, quiet_energies(), 98U);
    REQUIRE_FALSE(baseline.frozen());
    Ale2GToneSnrBaselineSeed exported{};
    CHECK_FALSE(baseline.export_seed(cursor.sample, exported));
    const std::uint64_t pre_snapshot_cursor = cursor.sample;
    feed(baseline, cursor, quiet_energies(), 8U); // the first post-thaw record
    REQUIRE(baseline.export_seed(cursor.sample, exported));
    CHECK(exported.observed_end_sample > pre_snapshot_cursor); // genuinely post-thaw quiet
}

TEST_CASE("an arrival burst before any learned quiet measures against the seed")
{
    Ale2GToneSnrBaseline baseline{};
    Cursor cursor{};
    REQUIRE(baseline.import_seed(trusted_seed()));
    const std::uint64_t burst_start = cursor.sample;
    feed(baseline, cursor, dominated_energies(), 8U); // signal already on the channel
    REQUIRE(baseline.frozen());

    Ale2GToneSnr out{};
    REQUIRE(baseline.measure(80.0, ale_symbols_per_word, burst_start, out));
    CHECK(out.baseline_external);
    CHECK(out.baseline_end_sample == 0U);
}

TEST_CASE("this visit's own baseline outranks the seed and shared checks bind both")
{
    Ale2GToneSnrBaseline baseline{};
    Cursor cursor{};
    REQUIRE(baseline.import_seed(trusted_seed(4.0)));
    feed(baseline, cursor, quiet_energies(), 72U); // the visit learns its own quiet
    const std::uint64_t burst_start = cursor.sample;
    feed(baseline, cursor, dominated_energies(), 8U);

    Ale2GToneSnr out{};
    REQUIRE(baseline.measure(80.0, ale_symbols_per_word, burst_start, out));
    CHECK_FALSE(out.baseline_external); // the current snapshot won
    CHECK(out.noise_power == 8.0);
    CHECK(out.baseline_end_sample != 0U);

    // Shared guards: the freeze lifetime caps a seed-served burst exactly
    // as a snapshot-served one, and the credibility check refuses a signal
    // at or below the seed's own level.
    baseline.invalidate();
    Cursor fresh{};
    REQUIRE(baseline.import_seed(trusted_seed()));
    const std::uint64_t arrival = fresh.sample;
    feed(baseline, fresh, dominated_energies(), 8U);
    CHECK_FALSE(baseline.measure(4.0, ale_symbols_per_word, arrival, out)); // below the seed baseline
    const std::uint64_t beyond = fresh.sample + ale_snr_freeze_lifetime_samples + ale_snr_block_samples;
    CHECK_FALSE(baseline.measure(80.0, ale_symbols_per_word, beyond, out));
}

TEST_CASE("the fence forgets the seed with everything else")
{
    Ale2GToneSnrBaseline baseline{};
    Cursor cursor{};
    REQUIRE(baseline.import_seed(trusted_seed()));
    baseline.invalidate();
    baseline.note_word(cursor.sample);
    Ale2GToneSnr out{};
    CHECK_FALSE(baseline.measure(80.0, ale_symbols_per_word, cursor.sample, out));
}

// ---- the stream integration ------------------------------------------------

TEST_CASE("a word in known noise carries the estimate and chunking cannot change it")
{
    // Tone-band SNR target: (signal - noise) / noise = 12 A^2 / sigma^2 = 10
    // (+10 dB). Uniform noise amplitude a gives sigma^2 = a^2 / 3.
    const float amplitude = ale_default_amplitude;
    const double target_db = 10.0;
    const float sigma = amplitude * std::sqrt(12.0F / 10.0F);
    const float noise_amplitude = sigma * std::sqrt(3.0F);
    // Two seconds of noise-only lead (250 symbols), then the sounding in the
    // same noise.
    std::vector<float> audio = render_sounding(250U, 60U);
    REQUIRE_FALSE(audio.empty());
    add_noise(std::span<float>{audio.data(), audio.size()}, noise_amplitude, 20261125U);

    const std::vector<Ale2GReceivedWord> reference = stream_words(audio, 4096U);
    REQUIRE_FALSE(reference.empty());
    std::size_t measured = 0U;
    std::uint64_t earliest_word = 0U;
    std::uint64_t earliest_baseline = 0U;

    for (const Ale2GReceivedWord& word : reference)
    {
        if (!word.tone_snr.has_value())
        {
            continue;
        }

        const Ale2GToneSnr& value = *word.tone_snr;

        if ((measured == 0U) || (value.first_signal_sample < earliest_word))
        {
            earliest_word = value.first_signal_sample;
            earliest_baseline = value.baseline_end_sample;
        }

        ++measured;
        CHECK(value.signal_symbols == ale_symbols_per_word);
        CHECK(value.baseline_symbols >= 32U);
        CHECK(value.baseline_end_sample <= value.first_signal_sample);
        // The word starts inside the rendered burst, never in the lead.
        CHECK(value.first_signal_sample >= ((250U * ale_samples_per_symbol) - ale_samples_per_symbol));
        const double estimate = snr_db(value);
        CHECK(estimate > (target_db - 1.5));
        CHECK(estimate < (target_db + 1.5));
    }

    REQUIRE(measured > 0U);
    // The 2 s admission bound belongs to the burst's FIRST word; later words
    // of the sounding ride the same frozen baseline under the 120 s cap.
    CHECK((earliest_word - earliest_baseline) <= ale_snr_baseline_maximum_age_samples);

    // Chunking must change neither the words nor one bit of the measurement.
    for (const std::size_t chunk : {std::size_t{1U}, std::size_t{383U}, std::size_t{4096U}, audio.size()})
    {
        const std::vector<Ale2GReceivedWord> words = stream_words(audio, chunk);
        REQUIRE(words.size() == reference.size());

        for (std::size_t index = 0U; index < words.size(); ++index)
        {
            CHECK(words[index].word == reference[index].word);
            REQUIRE(words[index].tone_snr.has_value() == reference[index].tone_snr.has_value());

            if (words[index].tone_snr.has_value())
            {
                CHECK(words[index].tone_snr->signal_plus_noise_power == reference[index].tone_snr->signal_plus_noise_power);
                CHECK(words[index].tone_snr->noise_power == reference[index].tone_snr->noise_power);
                CHECK(words[index].tone_snr->baseline_end_sample == reference[index].tone_snr->baseline_end_sample);
                CHECK(words[index].tone_snr->first_signal_sample == reference[index].tone_snr->first_signal_sample);
            }
        }
    }

    // The batch receiver never sets the field - absent by construction. (It
    // may recover a different word COUNT on a noisy vector, a pre-existing
    // stream-vs-batch acquisition difference the existing stream suite pins
    // on the clean vector; decode non-regression here is the chunk-invariance
    // block above.)
    std::vector<Ale2GReceivedWord> received(512U);
    const Result<Ale2GReceiveReport> report = ale_receive(std::span<const float>{audio.data(), audio.size()}, received);
    REQUIRE(report.has_value());
    REQUIRE(report.value().words_written > 0U);

    for (std::size_t index = 0U; index < report.value().words_written; ++index)
    {
        CHECK_FALSE(received[index].tone_snr.has_value());
    }
}

TEST_CASE("a digital-silence lead yields the words but no figure")
{
    const std::vector<float> audio = render_sounding(125U, 30U); // clean, zero lead noise
    REQUIRE_FALSE(audio.empty());
    const std::vector<Ale2GReceivedWord> words = stream_words(audio, 2048U);
    REQUIRE_FALSE(words.empty());

    for (const Ale2GReceivedWord& word : words)
    {
        CHECK_FALSE(word.tone_snr.has_value());
    }
}

TEST_CASE("the fence withholds the figure without touching the decode")
{
    const float amplitude = ale_default_amplitude;
    const float noise_amplitude = amplitude * std::sqrt(12.0F / 10.0F) * std::sqrt(3.0F);
    std::vector<float> audio = render_sounding(250U, 60U);
    REQUIRE_FALSE(audio.empty());
    add_noise(std::span<float>{audio.data(), audio.size()}, noise_amplitude, 20261125U);
    const std::vector<Ale2GReceivedWord> open_words = stream_words(audio, 2048U);
    REQUIRE_FALSE(open_words.empty());
    // Fence exactly at the end of the lead: the learned baseline is forgotten
    // and the burst that follows reports nothing - but decodes identically.
    const std::vector<Ale2GReceivedWord> fenced = stream_words(audio, 2048U, 250U * ale_samples_per_symbol);
    REQUIRE(fenced.size() == open_words.size());

    for (std::size_t index = 0U; index < fenced.size(); ++index)
    {
        CHECK(fenced[index].word == open_words[index].word);
        CHECK_FALSE(fenced[index].tone_snr.has_value());
    }
}

TEST_CASE("a weak burst reads negative or stays honestly absent")
{
    // Tone-band ratio 0.5 (-3 dB). Mean block dominance sits under the gate
    // (~0.42), but its tail can still trip the 4-of-8 trigger - and when it
    // does, the chosen baseline is the CLEAN pre-burst noise, so the figure
    // is a genuine NEGATIVE SNR, not a poisoned one. Both outcomes are
    // policy-correct: a measured word must read about -3 dB, and a burst
    // whose gate never trips stays absent (the weak-burst latch; proven
    // deterministically at block level above).
    const float amplitude = ale_default_amplitude;
    const float sigma = amplitude * std::sqrt(12.0F / 0.5F);
    const float noise_amplitude = sigma * std::sqrt(3.0F);
    std::vector<float> audio = render_sounding(250U, 60U);
    REQUIRE_FALSE(audio.empty());
    add_noise(std::span<float>{audio.data(), audio.size()}, noise_amplitude, 20261125U);
    const std::vector<Ale2GReceivedWord> words = stream_words(audio, 2048U);

    for (const Ale2GReceivedWord& word : words)
    {
        if (word.tone_snr.has_value())
        {
            // A single 49-symbol estimate at -3 dB nominal spreads a few dB;
            // what this pins is the SIGN and the sanity, not calibration.
            const double estimate = snr_db(*word.tone_snr);
            CHECK(estimate > -6.5);
            CHECK(estimate < -0.5);
        }
    }
}

} // namespace modem_test
