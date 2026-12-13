// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// cw_tone_canceller_tests - the tracking CW canceller against its prototype, and the design's cases
// =============================================================================
// Two kinds of test: prototype reference vectors and generated interference cases.
//
// The reference vectors (tests/data/cw, made by make_reference.py from the phase 0 prototype
// cw_fixed_lag.py, sha256 in manifest.json): the C++ canceller is fed each vector in the
// front end's blocks and flushed, and must report the prototype's events (the same births,
// refusals and deaths at the same analyses, within 0.006 Hz, the same share to a tenth of a
// dB) and the prototype's cleaned audio within 1e-6 of the input's RMS, with the residual per
// symbol within 1e-6 of its largest value. A vector where nothing is born must come out
// untouched, sample for sample. The measured agreement is printed for the PR body.
//
// The design's cases on synthetic audio: no interferer leaves the input exactly and no line
// is confirmed; a steady tone is cancelled 20 dB deep; keyed CW 10 dB deep with the key
// state right 95% of the time; two lines 50 Hz apart are both confirmed and cancelled 10 dB
// deep together; a line that starts mid-stream is confirmed within the analysis bound.
// =============================================================================

#include "modem/m110a/cw_tone_canceller.hpp"

#include "tests/m110_import/support/manifest_json.hpp"
#include "tests/m110_import/support/wav_file.hpp"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <numbers>
#include <string>
#include <vector>

using ::modem::m110a::CwToneCanceller;
using ::modem::m110a::CwTrackEvent;

namespace
{

constexpr double sample_rate = 48000.0;
constexpr std::size_t front_end_block = 480U; // the front end's largest block: the canceller is fed as the stream would
constexpr std::size_t symbol_samples = 20U;   // 2400 Bd at 48 kHz
constexpr double audio_tolerance_of_rms = 1.0e-6;
constexpr double residual_tolerance_of_peak = 1.0e-6;
constexpr double frequency_tolerance_hz = 0.006; // the prototype reports hz to a hundredth
constexpr double tenth_tolerance = 0.051;        // and its votes to a tenth
constexpr double exact_tenth = 1.0e-9;           // both sides round to a tenth: equal

const std::string data_root = MODEM_CW_REFERENCE_DATA;

// The vector in the canceller's units: the 16-bit WAV's integer values.
std::vector<double> load_units(const std::string& path)
{
    const auto audio = modem_test::read_wav(path);
    REQUIRE(audio.has_value());
    std::vector<double> units(audio.value().samples.size());
    for (std::size_t i = 0U; i < units.size(); ++i)
    {
        units[i] = static_cast<double>(audio.value().samples[i]) * CwToneCanceller::sample_unit;
    }
    return units;
}

// A little-endian float32 file as doubles.
std::vector<double> load_f32(const std::string& path)
{
    std::ifstream in(path, std::ios::binary);
    REQUIRE(in.good());
    std::vector<char> bytes((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    REQUIRE(bytes.size() % sizeof(float) == 0U);
    std::vector<double> values(bytes.size() / sizeof(float));
    const std::span<const char> raw{bytes};
    for (std::size_t i = 0U; i < values.size(); ++i)
    {
        float value{};
        std::memcpy(&value, raw.subspan(i * sizeof(float), sizeof(float)).data(), sizeof(float));
        values[i] = static_cast<double>(value);
    }
    return values;
}

modem_test::manifest::Value load_json(const std::string& path)
{
    std::string diagnostic;
    const auto text = modem_test::manifest::read_file(path, diagnostic);
    REQUIRE(text.has_value());
    auto parsed = modem_test::manifest::parse(text.value(), diagnostic);
    INFO(diagnostic);
    REQUIRE(parsed.has_value());
    return parsed.value();
}

struct Run
{
    std::vector<double> output;
    std::vector<double> residual;
};

// The vector through the canceller in front-end blocks, then flushed: as many output samples as input.
Run run_canceller(CwToneCanceller& canceller, const std::vector<double>& input)
{
    Run run;
    run.output.resize(input.size());
    run.residual.resize(input.size());
    for (std::size_t first = 0U; first < input.size(); first += front_end_block)
    {
        const std::size_t count = std::min(front_end_block, input.size() - first);
        canceller.process(std::span<const double>{input}.subspan(first, count), std::span<double>{run.output}.subspan(first, count), std::span<double>{run.residual}.subspan(first, count));
    }
    std::vector<double> tail(CwToneCanceller::delay_samples);
    std::vector<double> tail_residual(CwToneCanceller::delay_samples);
    const std::size_t flushed = canceller.flush(tail, tail_residual);
    // The output so far is the input delayed by delay_samples; the flush completes it.
    const std::size_t delayed = input.size() > CwToneCanceller::delay_samples ? input.size() - CwToneCanceller::delay_samples : 0U;
    REQUIRE(canceller.output_samples() == input.size());
    REQUIRE(flushed == input.size() - delayed);
    std::vector<double> aligned(input.size());
    std::vector<double> aligned_residual(input.size());
    for (std::size_t m = 0U; m < delayed; ++m)
    {
        aligned[m] = run.output[m + CwToneCanceller::delay_samples];
        aligned_residual[m] = run.residual[m + CwToneCanceller::delay_samples];
    }
    for (std::size_t m = 0U; m < flushed; ++m)
    {
        aligned[delayed + m] = tail[m];
        aligned_residual[delayed + m] = tail_residual[m];
    }
    run.output = std::move(aligned);
    run.residual = std::move(aligned_residual);
    return run;
}

double rms(const std::vector<double>& values)
{
    double sum = 0.0;
    for (const double value : values)
    {
        sum += value * value;
    }
    return std::sqrt(sum / static_cast<double>(values.size()));
}

const char* kind_name(CwTrackEvent::Kind kind)
{
    switch (kind)
    {
    case CwTrackEvent::Kind::birth:
        return "birth";
    case CwTrackEvent::Kind::refused:
        return "refused";
    case CwTrackEvent::Kind::death:
        return "death";
    }
    return "?";
}

double number_of(const modem_test::manifest::Value& object, const char* key)
{
    const auto* member = object.find(key);
    REQUIRE(member != nullptr);
    REQUIRE(member->kind == modem_test::manifest::Kind::number);
    return member->number;
}

// The prototype's events against the canceller's.
void check_events(const modem_test::manifest::Value& report, const CwToneCanceller& canceller)
{
    const auto* events = report.find("events");
    REQUIRE(events != nullptr);
    REQUIRE(events->items.size() == canceller.events().size());
    for (std::size_t i = 0U; i < events->items.size(); ++i)
    {
        const auto& want = events->items[i];
        const auto& got = canceller.events()[i];
        INFO("event " << i << ": " << kind_name(got.kind) << " at " << got.t_s << " s, " << got.hz << " Hz");
        const auto* kind = want.find("event");
        REQUIRE(kind != nullptr);
        CHECK(kind->text == kind_name(got.kind));
        CHECK(std::llround(number_of(want, "t_s") * sample_rate) == static_cast<long long>(got.edge_sample));
        CHECK(std::fabs(number_of(want, "hz") - got.hz) <= frequency_tolerance_hz);
        if (got.kind != CwTrackEvent::Kind::death)
        {
            CHECK(std::fabs(number_of(want, "excess_db") - got.excess_db) < exact_tenth);
            CHECK(std::fabs(number_of(want, "share_db") - got.share_db) < exact_tenth);
            CHECK(std::fabs(number_of(want, "comb_db") - got.comb_db) <= tenth_tolerance);
            CHECK(std::fabs(number_of(want, "comb_apart_hz") - got.comb_apart_hz) <= frequency_tolerance_hz);
            CHECK(std::fabs(number_of(want, "comb_offset_hz") - got.comb_offset_hz) <= frequency_tolerance_hz);
            const auto* on_comb = want.find("on_comb");
            REQUIRE(on_comb != nullptr);
            CHECK(on_comb->boolean == got.on_comb);
        }
    }
}

// The residual per 2400 Bd symbol from the capture's first sample, as the prototype's per_symbol.
std::vector<double> per_symbol(const std::vector<double>& residual)
{
    std::vector<double> symbols(residual.size() / symbol_samples);
    for (std::size_t s = 0U; s < symbols.size(); ++s)
    {
        double sum = 0.0;
        for (std::size_t i = 0U; i < symbol_samples; ++i)
        {
            sum += residual[s * symbol_samples + i];
        }
        symbols[s] = sum / static_cast<double>(symbol_samples);
    }
    return symbols;
}

void check_vector(const std::string& name, bool cleaned_stored)
{
    const auto input = load_units(data_root + "/" + name + ".wav");
    const auto report = load_json(data_root + "/" + name + ".report.json");
    CwToneCanceller canceller;
    canceller.configure(true);
    const Run run = run_canceller(canceller, input);

    check_events(report, canceller);

    const auto want_residual = load_f32(data_root + "/" + name + ".residual.f32");
    const auto got_residual = per_symbol(run.residual);
    REQUIRE(got_residual.size() == want_residual.size());
    double residual_peak = 0.0;
    for (const double value : want_residual)
    {
        residual_peak = std::max(residual_peak, std::fabs(value));
    }
    double residual_error = 0.0;
    for (std::size_t s = 0U; s < got_residual.size(); ++s)
    {
        residual_error = std::max(residual_error, std::fabs(got_residual[s] - want_residual[s]));
    }
    if (residual_peak > 0.0)
    {
        CHECK(residual_error <= residual_tolerance_of_peak * residual_peak);
    }
    else
    {
        CHECK(residual_error == 0.0);
    }

    if (cleaned_stored)
    {
        const auto want = load_f32(data_root + "/" + name + ".cleaned.f32");
        REQUIRE(want.size() == run.output.size());
        double worst = 0.0;
        for (std::size_t m = 0U; m < want.size(); ++m)
        {
            worst = std::max(worst, std::fabs(run.output[m] - want[m]));
        }
        const double input_rms = rms(input);
        std::printf("  cw reference %s: %zu samples, %zu events, cleaned audio within %.3e of the input RMS (%.1f units), residual within %.3e of its peak\n", name.c_str(), input.size(),
                    canceller.events().size(), worst / input_rms, input_rms, residual_peak > 0.0 ? residual_error / residual_peak : 0.0);
        CHECK(worst <= audio_tolerance_of_rms * input_rms);
    }
    else
    {
        // Nothing born: the output is the input itself, sample for sample, and no sample was cancelled.
        CHECK(canceller.births() == 0U);
        CHECK(canceller.cancelled_samples() == 0U);
        CHECK(run.output == input);
        std::printf("  cw reference %s: %zu samples, %zu events, nothing born, output identical to the input\n", name.c_str(), input.size(), canceller.events().size());
    }
}

// ---- synthetic audio for the design's cases ----

class Lcg
{
public:
    explicit Lcg(std::uint32_t seed) : mState{seed} {}

    double uniform() noexcept
    {
        mState = mState * 1664525U + 1013904223U;
        return (static_cast<double>(mState) + 0.5) / 4294967296.0;
    }

    double gaussian() noexcept
    {
        const double u1 = uniform();
        const double u2 = uniform();
        return std::sqrt(-2.0 * std::log(u1)) * std::cos(2.0 * std::numbers::pi * u2);
    }

private:
    std::uint32_t mState;
};

constexpr double noise_rms = 300.0;       // a quiet line, in the canceller's units
constexpr double tone_amplitude = 3000.0; // a tone 20 dB over that noise's level

std::vector<double> noise(std::size_t count, std::uint32_t seed)
{
    Lcg lcg{seed};
    std::vector<double> values(count);
    for (auto& value : values)
    {
        value = noise_rms * lcg.gaussian();
    }
    return values;
}

std::vector<double> steady_tone(std::size_t count, double hz, double amplitude, std::size_t from = 0U)
{
    std::vector<double> values(count, 0.0);
    for (std::size_t n = from; n < count; ++n)
    {
        values[n] = amplitude * std::cos(2.0 * std::numbers::pi * hz * static_cast<double>(n) / sample_rate);
    }
    return values;
}

// A Markov key: exponential dwells, 60 ms down and 100 ms up on average, 5 ms raised-cosine edges.
std::vector<double> markov_key(std::size_t count, std::uint32_t seed)
{
    Lcg lcg{seed};
    std::vector<double> key(count, 0.0);
    bool down = false;
    std::size_t n = 0U;
    while (n < count)
    {
        const double mean_ms = down ? 60.0 : 100.0;
        const auto dwell = static_cast<std::size_t>(-std::log(lcg.uniform()) * mean_ms * sample_rate / 1000.0) + 1U;
        for (std::size_t i = n; i < std::min(count, n + dwell); ++i)
        {
            key[i] = down ? 1.0 : 0.0;
        }
        n += dwell;
        down = !down;
    }
    const std::size_t edge = 240U; // 5 ms
    std::vector<double> smooth(count);
    double sum = 0.0;
    for (std::size_t i = 0U; i < count; ++i)
    {
        sum += key[i];
        if (i >= edge)
        {
            sum -= key[i - edge];
        }
        smooth[i] = sum / static_cast<double>(edge);
    }
    return smooth;
}

std::vector<double> sum_of(const std::vector<double>& a, const std::vector<double>& b)
{
    std::vector<double> out(a.size());
    for (std::size_t i = 0U; i < a.size(); ++i)
    {
        out[i] = a[i] + b[i];
    }
    return out;
}

// The depth of cancellation over [from, to): the interferer's energy over what the output leaves of it.
double depth_db(const std::vector<double>& interferer, const std::vector<double>& clean, const std::vector<double>& output, std::size_t from, std::size_t to)
{
    double energy = 0.0;
    double left = 0.0;
    for (std::size_t i = from; i < to; ++i)
    {
        energy += interferer[i] * interferer[i];
        const double remaining = output[i] - clean[i];
        left += remaining * remaining;
    }
    return 10.0 * std::log10(energy / std::max(left, 1.0e-12));
}

std::size_t first_birth_output(const CwToneCanceller& canceller)
{
    // The block decided at the birth's edge ends lag_samples before it; its first sample is
    // where the cleaned audio starts.
    const std::uint64_t edge = canceller.first_birth_sample();
    return static_cast<std::size_t>(edge - CwToneCanceller::lag_samples - CwToneCanceller::block_samples);
}

} // namespace

TEST_CASE("cw canceller: the reference vectors follow the prototype", "[cw][reference]")
{
    const auto manifest = load_json(data_root + "/manifest.json");
    const auto* vectors = manifest.find("vectors");
    REQUIRE(vectors != nullptr);
    REQUIRE(!vectors->members.empty());
    for (const auto& vector : vectors->members)
    {
        SECTION(vector.key)
        {
            const auto* stored = vector.value.find("cleaned_stored");
            REQUIRE(stored != nullptr);
            check_vector(vector.key, stored->boolean);
        }
    }
}

TEST_CASE("cw canceller: no interferer leaves the input exactly, and no line is confirmed", "[cw]")
{
    const std::size_t count = static_cast<std::size_t>(3.0 * sample_rate);
    const auto input = noise(count, 101U);
    CwToneCanceller canceller;
    canceller.configure(true);
    const Run run = run_canceller(canceller, input);
    CHECK(canceller.events().empty());
    CHECK(canceller.tracks().empty());
    CHECK(canceller.cancelled_samples() == 0U);
    CHECK(run.output == input);
    for (const double value : run.residual)
    {
        REQUIRE(value == 0.0);
    }
}

TEST_CASE("cw canceller: a steady tone is cancelled at least 20 dB deep", "[cw]")
{
    const std::size_t count = static_cast<std::size_t>(3.0 * sample_rate);
    const auto clean = noise(count, 202U);
    const auto tone = steady_tone(count, 2000.0, tone_amplitude);
    const auto input = sum_of(clean, tone);
    CwToneCanceller canceller;
    canceller.configure(true);
    const Run run = run_canceller(canceller, input);
    REQUIRE(canceller.births() == 1U);
    REQUIRE(canceller.tracks().size() == 1U);
    CHECK(std::fabs(canceller.tracks()[0].hz - 2000.0) < 1.0);
    const std::size_t from = first_birth_output(canceller) + CwToneCanceller::block_samples; // one block to settle
    const double depth = depth_db(tone, clean, run.output, from, count);
    std::printf("  cw steady tone: born at %.2f s, depth %.1f dB from %.2f s\n", static_cast<double>(canceller.first_birth_sample()) / sample_rate, depth, static_cast<double>(from) / sample_rate);
    CHECK(depth >= 20.0);
}

TEST_CASE("cw canceller: keyed CW is cancelled 10 dB deep with the key state right 95% of the time", "[cw]")
{
    const std::size_t count = static_cast<std::size_t>(4.0 * sample_rate);
    const auto clean = noise(count, 303U);
    const auto key = markov_key(count, 404U);
    auto tone = steady_tone(count, 1500.0, tone_amplitude);
    for (std::size_t i = 0U; i < count; ++i)
    {
        tone[i] *= key[i];
    }
    const auto input = sum_of(clean, tone);
    CwToneCanceller canceller;
    canceller.configure(true);
    const Run run = run_canceller(canceller, input);
    REQUIRE(canceller.births() == 1U);
    const std::size_t from = first_birth_output(canceller) + CwToneCanceller::block_samples;
    const double depth = depth_db(tone, clean, run.output, from, count);
    // The key state the canceller acted on: the reconstruction's envelope over 1 ms against half
    // the tone's amplitude, compared with the truth where the key is firmly down or up.
    std::size_t judged = 0U;
    std::size_t right = 0U;
    const std::size_t window = 48U;
    for (std::size_t i = from; i + window <= count; i += window)
    {
        double energy = 0.0;
        double truth = 0.0;
        for (std::size_t j = i; j < i + window; ++j)
        {
            const double reconstruction = input[j] - run.output[j];
            energy += reconstruction * reconstruction;
            truth += key[j];
        }
        truth /= static_cast<double>(window);
        if (truth > 0.1 && truth < 0.9)
        {
            continue; // an edge: no verdict
        }
        const bool said_down = std::sqrt(energy / static_cast<double>(window)) > 0.5 * tone_amplitude / std::sqrt(2.0);
        ++judged;
        if (said_down == (truth >= 0.9))
        {
            ++right;
        }
    }
    const double agreement = static_cast<double>(right) / static_cast<double>(judged);
    std::printf("  cw keyed: born at %.2f s, depth %.1f dB, key state right %.1f%% of %zu ms\n", static_cast<double>(canceller.first_birth_sample()) / sample_rate, depth, 100.0 * agreement, judged);
    CHECK(depth >= 10.0);
    CHECK(agreement >= 0.95);
}

TEST_CASE("cw canceller: two lines 50 Hz apart are both confirmed and cancelled 10 dB deep", "[cw]")
{
    const std::size_t count = static_cast<std::size_t>(3.0 * sample_rate);
    const auto clean = noise(count, 505U);
    const auto first = steady_tone(count, 2000.0, tone_amplitude);
    const auto second = steady_tone(count, 2050.0, tone_amplitude);
    const auto interferer = sum_of(first, second);
    const auto input = sum_of(clean, interferer);
    CwToneCanceller canceller;
    canceller.configure(true);
    const Run run = run_canceller(canceller, input);
    REQUIRE(canceller.births() == 2U);
    REQUIRE(canceller.tracks().size() == 2U);
    std::vector<double> frequencies{canceller.tracks()[0].hz, canceller.tracks()[1].hz};
    std::sort(frequencies.begin(), frequencies.end());
    CHECK(std::fabs(frequencies[0] - 2000.0) < 1.0);
    CHECK(std::fabs(frequencies[1] - 2050.0) < 1.0);
    const std::size_t from = first_birth_output(canceller) + CwToneCanceller::block_samples;
    const double depth = depth_db(interferer, clean, run.output, from, count);
    std::printf("  cw two lines: born at %.2f s, depth %.1f dB together\n", static_cast<double>(canceller.first_birth_sample()) / sample_rate, depth);
    CHECK(depth >= 10.0);
}

TEST_CASE("cw canceller: a line that starts mid-stream is confirmed within the analysis bound", "[cw]")
{
    const std::size_t count = static_cast<std::size_t>(4.0 * sample_rate);
    const std::size_t onset = static_cast<std::size_t>(1.5 * sample_rate);
    const auto clean = noise(count, 606U);
    const auto tone = steady_tone(count, 2500.0, tone_amplitude, onset);
    const auto input = sum_of(clean, tone);
    CwToneCanceller canceller;
    canceller.configure(true);
    const Run run = run_canceller(canceller, input);
    REQUIRE(canceller.births() == 1U);
    // The bound: the line must be seen in two consecutive analyses (two blocks) after the onset
    // reaches an analysis edge, and the edge runs lag_samples ahead of the block it decides.
    const std::size_t bound = onset + CwToneCanceller::birth_analyses * CwToneCanceller::block_samples + CwToneCanceller::lag_samples + CwToneCanceller::block_samples;
    std::printf("  cw mid-stream: onset %.2f s, born at the %.2f s edge (bound %.2f s)\n", static_cast<double>(onset) / sample_rate, static_cast<double>(canceller.first_birth_sample()) / sample_rate,
                static_cast<double>(bound) / sample_rate);
    CHECK(canceller.first_birth_sample() <= bound);
    // Before the block decided at the birth's edge (the look-ahead reaches back lag plus a block
    // from the edge, so cleaning starts before the onset itself) nothing was altered.
    const std::size_t first_cleaned = first_birth_output(canceller);
    CHECK(first_cleaned < onset);
    for (std::size_t i = 0U; i < first_cleaned; ++i)
    {
        REQUIRE(run.output[i] == input[i]);
    }
}

TEST_CASE("cw canceller: a tone that ends into digital silence leaves every output finite", "[cw]")
{
    // A live host feeds zeros once its file is over. With a track alive on the tone, the
    // tracker's windows fill with exact zeros: no quantity it divides by may reach zero, and
    // nothing non-finite may leave the canceller, whatever the host's block size.
    const std::size_t tone_count = static_cast<std::size_t>(2.8 * sample_rate);
    const std::size_t count = static_cast<std::size_t>(12.0 * sample_rate);
    std::vector<double> input = steady_tone(tone_count, 2000.0, tone_amplitude);
    input.resize(count, 0.0);
    for (const std::size_t block : {240U, 480U})
    {
        CwToneCanceller canceller;
        canceller.configure(true);
        std::vector<double> out(block);
        std::vector<double> residual(block);
        std::size_t bad = 0U;
        for (std::size_t first = 0U; first < count; first += block)
        {
            canceller.process(std::span<const double>{input}.subspan(first, block), out, residual);
            for (std::size_t i = 0U; i < block; ++i)
            {
                if (!std::isfinite(out[i]) || !std::isfinite(residual[i]))
                {
                    ++bad;
                }
            }
        }
        std::printf("  cw into silence: block %zu, births %u, non-finite outputs %zu\n", block, canceller.births(), bad);
        CHECK(canceller.births() == 1U);
        CHECK(bad == 0U);
    }
}

TEST_CASE("cw canceller: digital silence after a burst births nothing", "[cw][reference]")
{
    // A muted or idle input, a source switch, or the file mock after its file: exact zeros. A
    // window that holds the burst's end and then zeros has no background to speak of, so the
    // burst's own comb lines stand over it and the band's power is small enough for them to
    // pass the share test ( gate saw 2504.6, 2443.8 and 2624.9 Hz born that way). Such a
    // window makes no births: the reference vectors (a burst with a keyed tone, born; a burst
    // with a tone on the comb, refused) followed by ten seconds of zeros end with the events
    // they have on their own, and nothing born once the zeros begin.
    struct Case
    {
        const char* name;
        std::uint32_t births;
    };
    for (const Case& c : {Case{"keyed", 1U}, Case{"comb", 0U}})
    {
        auto input = load_units(data_root + "/" + c.name + ".wav");
        const std::size_t signal_end = input.size();
        input.resize(signal_end + static_cast<std::size_t>(10.0 * sample_rate), 0.0);
        CwToneCanceller canceller;
        canceller.configure(true);
        static_cast<void>(run_canceller(canceller, input));
        std::size_t born_in_silence = 0U;
        for (const auto& event : canceller.events())
        {
            if (event.kind == CwTrackEvent::Kind::birth && event.edge_sample > signal_end)
            {
                ++born_in_silence;
                std::printf("  cw silence after %s: born %.1f Hz at %.2f s (the signal ends at %.2f s)\n", c.name, event.hz, event.t_s, static_cast<double>(signal_end) / sample_rate);
            }
        }
        std::printf("  cw silence after %s: births %u (expected %u), born in the silence %zu\n", c.name, canceller.births(), c.births, born_in_silence);
        CHECK(canceller.births() == c.births);
        CHECK(born_in_silence == 0U);
    }
}
