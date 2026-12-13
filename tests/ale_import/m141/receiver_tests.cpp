// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// Receiver tests: clear-channel checks. Our own transmitter renders real
// 48 kHz audio; the receiver must recover every word from it with zero corrections,
// at an arbitrary sample alignment, and starting mid-transmission (2G ALE has no sync
// word - A.5.2.5 - so acquisition at any word phase is a requirement, not a bonus).

#include "modem/common/convert.hpp"
#include "modem/m141/fec/word_coding.hpp"
#include "modem/m141/modulation/tone_synth.hpp"
#include "modem/m141/profiles/ale_2g_profile.hpp"
#include "modem/m141/rx/receiver.hpp"
#include "modem/m141/rx/tone_detector.hpp"
#include "modem/m141/words/ale_frame.hpp"
#include "modem/m141/words/ale_word.hpp"
#include "tests/ale_import/m141/ale_2g_test_support.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace modem_test
{

using ::modem::common::Result;
using ::modem::common::StatusCode;
using ::modem::m141::Ale2GFrame;
using ::modem::m141::Ale2GReceivedWord;
using ::modem::m141::Ale2GReceiveReport;
using ::modem::m141::Ale2GToneEnergies;
using ::modem::m141::Ale2GWordType;
using ::modem::m141::ale_build_individual_call;
using ::modem::m141::ale_build_sounding;
using ::modem::m141::ale_default_amplitude;
using ::modem::m141::ale_detect_tones;
using ::modem::m141::ale_encode_frame;
using ::modem::m141::ale_receive;
using ::modem::m141::ale_render_symbol;
using ::modem::m141::ale_render_symbols;
using ::modem::m141::ale_samples_per_symbol;
using ::modem::m141::ale_tone_count;
using ::modem::m141::ale_word_character;
using ::modem::m141::ale_word_type;

namespace
{

using namespace modem::m141;

// Render a frame to 48 kHz audio, optionally preceded by `lead_samples` of silence
// so the receiver has to find a non-zero symbol alignment.
[[nodiscard]] std::vector<float> render_frame(const Ale2GFrame& frame, std::size_t lead_samples) noexcept
{
    std::vector<std::uint8_t> symbols(frame.symbol_count(), 0U);
    const Result<std::size_t> encoded = ale_encode_frame(frame, symbols);

    if (!encoded.has_value())
    {
        return {};
    }

    std::vector<float> audio(lead_samples + (symbols.size() * ale_samples_per_symbol), 0.0F);
    const std::span<float> body{audio.data() + lead_samples, symbols.size() * ale_samples_per_symbol};

    if (!ale_render_symbols(symbols, ale_default_amplitude, body).has_value())
    {
        return {};
    }

    return audio;
}

// White Gaussian noise added to `audio` at `snr_db` (signal over noise in a 3 kHz band,
// against the RMS of the samples from `signal_start` on). Box-Muller over a fixed LCG,
// so the noise is the same on every compiler and library.
void add_noise(std::vector<float>& audio, std::size_t signal_start, float snr_db, std::uint32_t seed) noexcept
{
    double power = 0.0;

    for (std::size_t index = signal_start; index < audio.size(); ++index)
    {
        power += static_cast<double>(audio[index]) * static_cast<double>(audio[index]);
    }

    power /= static_cast<double>(audio.size() - signal_start);
    constexpr double band_ratio = 24000.0 / 3000.0; // full band over the 3 kHz the SNR is set in
    const double sigma = std::sqrt((power / std::pow(10.0, static_cast<double>(snr_db) / 10.0)) * band_ratio);
    std::uint32_t state = seed;
    const auto uniform = [&state]() noexcept
    {
        state = (state * 1664525U) + 1013904223U;
        return (static_cast<double>(state >> 8U) + 1.0) / 16777217.0; // (0, 1)
    };
    constexpr double two_pi = 6.283185307179586;

    for (float& sample : audio)
    {
        const double radius = std::sqrt(-2.0 * std::log(uniform()));
        sample += static_cast<float>(sigma * radius * std::cos(two_pi * uniform()));
    }
}

} // namespace

void run_ale_2g_receiver_tests() noexcept
{
    // --- Tone detector: every tribit is recovered from its own rendered symbol ----
    {
        std::array<float, ale_samples_per_symbol> symbol_audio{};

        for (std::uint8_t symbol = 0U; symbol < ale_tone_count; ++symbol)
        {
            CHECK(ale_render_symbol(symbol, ale_default_amplitude, symbol_audio).is_ok());
            Ale2GToneEnergies energies{};
            CHECK(ale_detect_tones(symbol_audio, energies).is_ok());
            CHECK(energies.hard_symbol() == symbol);
            // The tones are orthogonal over a symbol, so a clean tone is essentially
            // all of the energy - dominance ~1.0 and a huge margin over the runner-up.
            CHECK(energies.dominance() > 0.999F);
            CHECK(energies.margin() > 1000.0F);
        }

        // A wrong-sized window is rejected rather than silently misread.
        std::array<float, ale_samples_per_symbol - 1U> short_window{};
        Ale2GToneEnergies ignored{};
        CHECK(ale_detect_tones(short_window, ignored).code == StatusCode::buffer_too_small);
    }
    // --- Loopback: a repeated sounding word, aligned at sample 0 -------------------
    {
        Ale2GFrame frame{};
        CHECK(ale_build_sounding(frame, Ale2GWordType::twas, "KG7", 4U).is_ok());
        const std::uint32_t expected = frame.words()[0];
        const std::vector<float> audio = render_frame(frame, 0U);
        CHECK(!audio.empty());
        std::array<Ale2GReceivedWord, 16U> received{};
        const Result<Ale2GReceiveReport> report = ale_receive(audio, received, {.maximum_errors = 0U}); // demand perfection
        CHECK(report.has_value());
        CHECK(report.value().timing_offset == 0U);
        CHECK(report.value().timing_dominance > 0.999F);
        CHECK(report.value().words_detected == 4U);

        for (std::size_t index = 0U; index < report.value().words_written; ++index)
        {
            CHECK(received[index].word == expected);
            CHECK(received[index].errors_a == 0U);
            CHECK(received[index].errors_b == 0U);
            CHECK(received[index].vote_disagreements == 0U); // clean channel: unanimous votes
        }
    }
    // --- Loopback: a real call frame, every distinct word recovered in order -------
    {
        Ale2GFrame frame{};
        CHECK(ale_build_individual_call(frame, "ABC", "XYZ", 3U, Ale2GWordType::tis).is_ok());
        CHECK(frame.word_count() == 6U); // 3 scanning TO + 2 leading TO (Tlc = 2 Tc) + 1 TIS
        const std::vector<float> audio = render_frame(frame, 0U);
        CHECK(!audio.empty());
        std::array<Ale2GReceivedWord, 16U> received{};
        const Result<Ale2GReceiveReport> report = ale_receive(audio, received, {.maximum_errors = 0U});
        CHECK(report.has_value());
        CHECK(report.value().words_detected == frame.word_count());

        for (std::size_t index = 0U; (index < report.value().words_written) && (index < frame.word_count()); ++index)
        {
            CHECK(received[index].word == frame.words()[index]);
            CHECK(received[index].errors_a == 0U);
            CHECK(received[index].errors_b == 0U);
        }

        // The conclusion really is a TIS carrying the origin address.
        if (report.value().words_written == 5U)
        {
            CHECK(ale_word_type(received[4].word) == Ale2GWordType::tis);
            CHECK(ale_word_character(received[4].word, 0U) == 'X');
            CHECK(ale_word_character(received[4].word, 2U) == 'Z');
        }
    }
    // --- Arbitrary sample alignment: the timing search must find it ---------------
    {
        Ale2GFrame frame{};
        CHECK(ale_build_sounding(frame, Ale2GWordType::twas, "KG7", 4U).is_ok());
        const std::uint32_t expected = frame.words()[0];
        // 137 is deliberately not a multiple of the coarse search step.
        constexpr std::size_t lead_samples = 137U;
        const std::vector<float> audio = render_frame(frame, lead_samples);
        CHECK(!audio.empty());
        std::array<Ale2GReceivedWord, 16U> received{};
        const Result<Ale2GReceiveReport> report = ale_receive(audio, received, {.maximum_errors = 0U});
        CHECK(report.has_value());
        CHECK(report.value().timing_offset == lead_samples);
        CHECK(report.value().words_detected >= 3U); // the lead silence costs at most one word
        CHECK(report.value().words_written > 0U);
        CHECK(received[0].word == expected);
        CHECK(received[0].errors_a == 0U);
    }
    // --- False alarm: noise must not manufacture words ---------------------------
    // Golay corrections alone are not a sufficient acceptance test - noise can land
    // inside a correction sphere. The vote-disagreement discriminator is what rejects
    // it (uncorrelated copies disagree on ~3/4 of bits). Deterministic LCG so this is
    // reproducible.
    {
        std::vector<float> noise(ale_samples_per_symbol * 400U, 0.0F);
        std::uint32_t state = 0x13579BDFU;

        for (float& sample : noise)
        {
            state = (state * 1664525U) + 1013904223U;
            sample = (::modem::common::as_real((state >> 8U) & 0xFFFFU) / 32768.0F) - 1.0F;
        }

        std::array<Ale2GReceivedWord, 64U> received{};
        const Result<Ale2GReceiveReport> report = ale_receive(noise, received);
        CHECK(report.has_value());
        CHECK(report.value().words_detected == 0U);
    }
    // --- Mid-transmission acquisition: no sync word, so any start must work --------
    {
        Ale2GFrame frame{};
        CHECK(ale_build_sounding(frame, Ale2GWordType::twas, "KG7", 8U).is_ok());
        const std::uint32_t expected = frame.words()[0];
        const std::vector<float> audio = render_frame(frame, 0U);
        CHECK(!audio.empty());
        // Start 70 symbols in - part way through the second redundant word, so the
        // receiver never sees the beginning of a word.
        const std::size_t skip = 70U * ale_samples_per_symbol;
        CHECK(audio.size() > skip);
        const std::span<const float> tail{audio.data() + skip, audio.size() - skip};
        std::array<Ale2GReceivedWord, 16U> received{};
        const Result<Ale2GReceiveReport> report = ale_receive(tail, received, {.maximum_errors = 0U});
        CHECK(report.has_value());
        CHECK(report.value().words_detected > 0U);
        CHECK(received[0].word == expected);
        CHECK(received[0].errors_a == 0U);
        CHECK(received[0].errors_b == 0U);
    }
    // --- A weak call after channel noise: timing comes from the whole recording -------
    // Ahead of a weak signal an energy gate lands in the noise, and
    // the anchored 16-symbol search then timed on noise alone and decoded the whole
    // recording at a random alignment. The recording search sums every window, so the
    // signal's alignment wins wherever it starts. 2 s of noise, then a call at 0 dB in
    // 3 kHz (Table A-II's Gaussian 95 % point), at an alignment that is not zero.
    {
        Ale2GFrame frame{};
        CHECK(ale_build_individual_call(frame, "ABC", "XYZ", 3U, Ale2GWordType::tis).is_ok());
        constexpr std::size_t lead = (2U * 48000U) + 137U;
        constexpr std::size_t expected_offset = lead % ale_samples_per_symbol;
        std::size_t timed = 0U;
        std::size_t decoded = 0U;
        constexpr std::uint32_t seeds = 8U;

        for (std::uint32_t seed = 1U; seed <= seeds; ++seed)
        {
            std::vector<float> audio = render_frame(frame, lead);
            CHECK(!audio.empty());
            add_noise(audio, lead, 0.0F, seed);
            std::array<Ale2GReceivedWord, 16U> received{};
            const Result<Ale2GReceiveReport> report = ale_receive(audio, received);
            CHECK(report.has_value());
            const std::size_t offset = report.value().timing_offset;
            const std::size_t distance = (offset > expected_offset) ? (offset - expected_offset) : (expected_offset - offset);
            timed += (std::min(distance, ale_samples_per_symbol - distance) <= 8U) ? 1U : 0U;
            decoded += (report.value().words_detected >= 3U) ? 1U : 0U;
        }

        CHECK(timed == seeds);
        CHECK(decoded == seeds);
    }
}

} // namespace modem_test
