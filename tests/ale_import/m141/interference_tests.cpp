// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// Interference tests: per-tone background estimation, and the end-to-end CW survival
// it exists to deliver.
//
// These lock in a property and a capability that were both MEASURED, and that a future
// change could silently take away:
//
//   - the estimator is a NO-OP without an interferer. That is what lets excision be on
//     by default. The first version of it subtracted each bin's median outright, which
//     also removed the common noise floor and cost about a decibel on plain AWGN; the
//     `ale_background_excess_ratio` guard exists to prevent exactly that, so a test
//     asserts the zero estimate rather than trusting the guard to stay correct.
//
//   - a carrier sitting on one of the eight ALE tones is survivable. Before excision a
//     carrier at C/I 0 dB took word recovery from 1.000 to 0.000 - it captured the
//     symbol-timing search as well as the symbol decisions. The end-to-end case below
//     reproduces that scenario and requires a full, clean decode.

#include "modem/common/convert.hpp"
#include "modem/m141/modulation/tone_synth.hpp"
#include "modem/m141/profiles/ale_2g_profile.hpp"
#include "modem/m141/rx/receiver.hpp"
#include "modem/m141/rx/tone_background.hpp"
#include "modem/m141/rx/tone_detector.hpp"
#include "modem/m141/words/ale_frame.hpp"
#include "modem/m141/words/ale_word.hpp"
#include "tests/ale_import/m141/ale_2g_test_support.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <span>
#include <tuple>
#include <vector>

namespace modem_test
{

using ::modem::common::Result;
using ::modem::m141::Ale2GEngine;
using ::modem::m141::Ale2GFrame;
using ::modem::m141::Ale2GReceivedWord;
using ::modem::m141::Ale2GReceiveReport;
using ::modem::m141::Ale2GToneBackground;
using ::modem::m141::Ale2GToneEnergies;
using ::modem::m141::Ale2GWordType;
using ::modem::m141::ale_audio_sample_rate_hz;
using ::modem::m141::ale_background_minimum_symbols;
using ::modem::m141::ale_build_sounding;
using ::modem::m141::ale_default_amplitude;
using ::modem::m141::ale_encode_frame;
using ::modem::m141::ale_estimate_tone_background;
using ::modem::m141::ale_receive;
using ::modem::m141::ale_render_symbol;
using ::modem::m141::ale_render_symbols;
using ::modem::m141::ale_samples_per_symbol;
using ::modem::m141::ale_symbols_per_word;
using ::modem::m141::ale_tone_count;

namespace
{

using namespace modem::m141;

// A deterministic uniform generator. The suite must not depend on the host's random
// library for reproducibility across compilers and platforms.
class Lcg
{
public:
    explicit constexpr Lcg(std::uint32_t seed) noexcept : mState{seed} {}

    // Uniform in [-1, 1).
    [[nodiscard]] float next() noexcept
    {
        mState = (mState * 1664525U) + 1013904223U;
        return (::modem::common::as_real((mState >> 8U) & 0xFFFFU) / 32768.0F) - 1.0F;
    }

private:
    std::uint32_t mState;
};

// A history of `count` symbols whose tribits cycle through all eight tones, which is
// the occupancy the estimator is designed around: each tone busy about 1 symbol in 8.
[[nodiscard]] std::vector<Ale2GToneEnergies> rotating_history(std::size_t count, float noise_floor) noexcept
{
    std::vector<Ale2GToneEnergies> history(count);

    for (std::size_t index = 0U; index < count; ++index)
    {
        for (std::size_t tone = 0U; tone < ale_tone_count; ++tone)
        {
            history[index].energy[tone] = noise_floor;
        }

        history[index].energy[index % ale_tone_count] += 1.0F;
    }

    return history;
}

// Render a frame to 48 kHz audio with a leading silence, then add a continuous carrier
// at `frequency_hz` whose power is `ci_db` below the signal's.
[[nodiscard]] std::vector<float> render_with_carrier(const Ale2GFrame& frame, double frequency_hz, double ci_db) noexcept
{
    std::vector<std::uint8_t> symbols(frame.symbol_count(), 0U);

    if (!ale_encode_frame(frame, symbols).has_value())
    {
        return {};
    }

    constexpr std::size_t lead = 4U * ale_samples_per_symbol;
    std::vector<float> audio(lead + (symbols.size() * ale_samples_per_symbol) + lead, 0.0F);
    const std::span<float> body{audio.data() + lead, symbols.size() * ale_samples_per_symbol};

    if (!ale_render_symbols(symbols, ale_default_amplitude, body).has_value())
    {
        return {};
    }

    // Signal power is measured on the rendered body, not assumed from the amplitude
    // constant, so C/I means the same thing here as it does in the bench.
    double sum = 0.0;

    for (const float sample : body)
    {
        sum += ::modem::common::widen<double>(sample) * ::modem::common::widen<double>(sample);
    }

    const double signal_power = sum / static_cast<double>(body.size());
    const double carrier_amplitude = std::sqrt(2.0 * signal_power * std::pow(10.0, -ci_db / 10.0));
    const double step = 2.0 * std::numbers::pi * frequency_hz / static_cast<double>(ale_audio_sample_rate_hz.hertz());

    for (std::size_t index = 0U; index < audio.size(); ++index)
    {
        audio[index] += static_cast<float>(carrier_amplitude * std::sin(step * static_cast<double>(index)));
    }

    return audio;
}

} // namespace

void run_ale_2g_interference_tests() noexcept
{
    // --- No interferer: the estimate must be exactly zero -------------------------
    // The property the default depends on. Eight equal noise floors give eight equal
    // per-tone medians, none of which clears the excess ratio over their own median.
    {
        const std::vector<Ale2GToneEnergies> history = rotating_history(ale_symbols_per_word, 0.01F);
        const Ale2GToneBackground background = ale_estimate_tone_background(history);

        for (const float level : background.level)
        {
            CHECK(level == 0.0F);
        }

        // ... and therefore removal changes nothing at all.
        Ale2GToneEnergies before = history[3];
        Ale2GToneEnergies after = before;
        background.remove(after);

        for (std::size_t tone = 0U; tone < ale_tone_count; ++tone)
        {
            CHECK(after.energy[tone] == before.energy[tone]);
        }
    }
    // --- Noise alone, unequal by chance: still no excision -------------------------
    // Medians estimated from 49 samples scatter; the guard must absorb that scatter
    // rather than treating an unlucky bin as a carrier.
    {
        Lcg generator{12345U};
        std::vector<Ale2GToneEnergies> history(ale_symbols_per_word);

        for (std::size_t index = 0U; index < history.size(); ++index)
        {
            for (std::size_t tone = 0U; tone < ale_tone_count; ++tone)
            {
                const float sample = generator.next();
                history[index].energy[tone] = 0.02F * (1.0F + sample) * (1.0F + sample);
            }

            history[index].energy[index % ale_tone_count] += 1.0F;
        }

        const Ale2GToneBackground background = ale_estimate_tone_background(history);

        for (const float level : background.level)
        {
            CHECK(level == 0.0F);
        }
    }
    // --- One occupied bin: found, sized, and isolated ------------------------------
    {
        constexpr float carrier = 5.0F;
        std::vector<Ale2GToneEnergies> history = rotating_history(ale_symbols_per_word, 0.01F);

        for (Ale2GToneEnergies& energies : history)
        {
            energies.energy[6] += carrier; // tribit 6 is 1750 Hz
        }

        const Ale2GToneBackground background = ale_estimate_tone_background(history);
        CHECK(nearly_equal(background.level[6], carrier, 0.05F));

        for (std::size_t tone = 0U; tone < ale_tone_count; ++tone)
        {
            if (tone != 6U)
            {
                CHECK(background.level[tone] == 0.0F);
            }
        }
    }
    // --- Three occupied bins: the median-of-eight claim, at its stated limit -------
    // The common floor is the median of the eight per-tone floors, so it stays correct
    // while at most three tones are occupied. This is that boundary, asserted.
    {
        constexpr float carrier = 5.0F;
        std::vector<Ale2GToneEnergies> history = rotating_history(ale_symbols_per_word, 0.01F);

        for (Ale2GToneEnergies& energies : history)
        {
            energies.energy[0] += carrier;
            energies.energy[6] += carrier;
            energies.energy[4] += carrier;
        }

        const Ale2GToneBackground background = ale_estimate_tone_background(history);
        CHECK(nearly_equal(background.level[0], carrier, 0.05F));
        CHECK(nearly_equal(background.level[4], carrier, 0.05F));
        CHECK(nearly_equal(background.level[6], carrier, 0.05F));
        CHECK(background.level[1] == 0.0F);
        CHECK(background.level[7] == 0.0F);
    }
    // --- Too little history: declined, not guessed --------------------------------
    {
        const std::vector<Ale2GToneEnergies> history = rotating_history(ale_background_minimum_symbols - 1U, 0.01F);
        const Ale2GToneBackground background = ale_estimate_tone_background(history);

        for (const float level : background.level)
        {
            CHECK(level == 0.0F);
        }
    }
    // --- Removal clamps at zero rather than going negative ------------------------
    // Energies are powers; every consumer downstream (dominance, argmax, the
    // square-law LLR metric) would misbehave on a negative one.
    {
        Ale2GToneBackground background{};
        background.level.fill(10.0F);
        Ale2GToneEnergies energies{};
        energies.energy.fill(1.0F);
        energies.energy[2] = 25.0F;
        background.remove(energies);
        CHECK(nearly_equal(energies.energy[2], 15.0F, 1.0e-4F));

        for (std::size_t tone = 0U; tone < ale_tone_count; ++tone)
        {
            CHECK(energies.energy[tone] >= 0.0F);

            if (tone != 2U)
            {
                CHECK(energies.energy[tone] == 0.0F);
            }
        }
    }
    // --- End to end: a carrier on an ALE tone, at equal power ---------------------
    // The regression this whole component exists for. Without excision this case
    // decodes nothing and the timing search does not even find the right alignment;
    // with it, every word comes back clean.
    {
        Ale2GFrame frame{};
        CHECK(ale_build_sounding(frame, Ale2GWordType::twas, "KG7", 8U).is_ok());
        const std::uint32_t expected = frame.words()[0];
        const std::vector<float> audio = render_with_carrier(frame, 1750.0, 0.0);
        CHECK(!audio.empty());
        std::array<Ale2GReceivedWord, 32U> received{};
        const Result<Ale2GReceiveReport> report = ale_receive(audio, received, {.engine = Ale2GEngine::soft, .remove_tone_background = true});
        CHECK(report.has_value());
        CHECK(report.value().words_detected == frame.word_count());

        for (std::size_t index = 0U; index < report.value().words_written; ++index)
        {
            CHECK(received[index].word == expected);
        }

        // The carrier is named in the report: one bin far above the other seven is a
        // diagnosis an operator can act on, not just an internal number.
        const std::array<float, ale_tone_count>& level = report.value().tone_background;
        CHECK(level[6] > 0.0F);

        for (std::size_t tone = 0U; tone < ale_tone_count; ++tone)
        {
            if (tone != 6U)
            {
                CHECK(level[tone] < level[6]);
            }
        }

        // And the same audio without excision is the failure being prevented, so the
        // test would still mean something if the estimator quietly became a no-op.
        std::array<Ale2GReceivedWord, 32U> unprotected{};
        const Result<Ale2GReceiveReport> without = ale_receive(audio, unprotected, {.engine = Ale2GEngine::soft, .remove_tone_background = false});
        CHECK(without.has_value());
        CHECK(without.value().words_detected < report.value().words_detected);
    }
    // --- The VOX keying tone must cost nothing, and that is not free --------------
    // A station keyed by VOX rather than by a PTT line opens each transmission with a
    // short steady tone so the radio keys before the waveform starts (see
    // tools/ale/ale_2g_station.cpp). That tone is exactly the thing the per-tone
    // background estimator exists to remove, so the two have to be checked together:
    // the estimate is a median over 49 symbols, which a couple of symbols cannot move,
    // but a tone lasting a large fraction of a word IS read as interference and
    // subtracted from the very bin the data also uses.
    {
        Ale2GFrame frame{};
        CHECK(ale_build_sounding(frame, Ale2GWordType::twas, "KG7HF", 8U).is_ok());
        // "KG7HF" is an A.5.2.3.2 chain, so the sounding alternates TWAS[KG7] and
        // DATA[HF@] - a recovered word must be one of the two, not one particular one.
        const auto was_sent = [&frame](std::uint32_t value) noexcept
        {
            for (const std::uint32_t sent : frame.words())
            {
                if (sent == value)
                {
                    return true;
                }
            }

            return false;
        };
        std::vector<std::uint8_t> symbols(frame.symbol_count(), 0U);
        CHECK(ale_encode_frame(frame, symbols).has_value());
        constexpr std::uint8_t keying_tribit = 6U; // 1750 Hz, what the station uses
        const auto recover = [&](std::size_t keying_symbols) noexcept
        {
            const std::size_t keying = keying_symbols * ale_samples_per_symbol;
            std::vector<float> audio(keying + (symbols.size() * ale_samples_per_symbol) + (4U * ale_samples_per_symbol), 0.0F);

            for (std::size_t symbol = 0U; symbol < keying_symbols; ++symbol)
            {
                const std::span<float> slice{audio.data() + (symbol * ale_samples_per_symbol), ale_samples_per_symbol};
                std::ignore = ale_render_symbol(keying_tribit, ale_default_amplitude, slice);
            }

            const std::span<float> body{audio.data() + keying, symbols.size() * ale_samples_per_symbol};
            std::ignore = ale_render_symbols(symbols, ale_default_amplitude, body);
            std::array<Ale2GReceivedWord, 32U> received{};
            const Result<Ale2GReceiveReport> report = ale_receive(audio, received);

            if (!report.has_value())
            {
                return std::size_t{0U};
            }

            // Every word recovered must be the one that was sent - a keying tone must
            // never manufacture a word, whatever it does to sensitivity.
            for (std::size_t index = 0U; index < report.value().words_written; ++index)
            {
                CHECK(was_sent(received[index].word));
            }

            return report.value().words_detected;
        };
        // The station's default is two symbols (16 ms). Nothing may be lost.
        CHECK(recover(0U) == frame.word_count());
        CHECK(recover(1U) == frame.word_count());
        CHECK(recover(2U) == frame.word_count());
        CHECK(recover(4U) == frame.word_count());
        // And a tone long enough to look like a carrier still must not produce wrong
        // words - the assertion inside `recover` is the one that matters here. This
        // documents the cost rather than forbidding it: a station whose VOX needs a
        // long tone trades sensitivity at the head of the transmission for keying.
        const std::size_t with_long_keying = recover(48U);
        CHECK(with_long_keying > 0U);
    }
    // --- A carrier BETWEEN tones is not an interferer -----------------------------
    // It falls on no Goertzel bin, so it should neither be excised nor do harm. This
    // guards against an estimator that starts inventing interference.
    {
        Ale2GFrame frame{};
        CHECK(ale_build_sounding(frame, Ale2GWordType::twas, "KG7", 6U).is_ok());
        const std::uint32_t expected = frame.words()[0];
        const std::vector<float> audio = render_with_carrier(frame, 1875.0, 0.0);
        CHECK(!audio.empty());
        std::array<Ale2GReceivedWord, 32U> received{};
        const Result<Ale2GReceiveReport> report = ale_receive(audio, received);
        CHECK(report.has_value());
        CHECK(report.value().words_detected == frame.word_count());

        for (std::size_t index = 0U; index < report.value().words_written; ++index)
        {
            CHECK(received[index].word == expected);
        }
    }
}

} // namespace modem_test
