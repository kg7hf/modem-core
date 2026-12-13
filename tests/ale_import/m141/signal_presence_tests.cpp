// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// Signal-presence tests: the Tds detect stage (A.4.2, table A-XV).
//
// The rule is two terms - dominance rejects noise, transition rate rejects a carrier -
// and these cases are where the thresholds came from. Each still PRINTS its statistics,
// so a later change that narrows the separation shows up in the test output instead of
// silently moving the operating point.
//
// NOT COVERED HERE, and it matters: SSB voice, keyed CW, and two carriers at once. Keyed
// CW is the one to worry about - key-down is dominant and the gaps may let the winning
// bin wander, which is dominance and transitions together. It needs real off-air
// material, which this suite does not have.
#include "modem/common/convert.hpp"
#include "modem/m141/modulation/tone_synth.hpp"
#include "modem/m141/profiles/ale_2g_profile.hpp"
#include "modem/m141/rx/signal_presence.hpp"
#include "modem/m141/words/ale_frame.hpp"
#include "tests/ale_import/m141/ale_2g_test_support.hpp"
#include "tests/ale_import/support/test_channel.hpp"

#include <cstdio>
#include <vector>

namespace modem_test
{
namespace
{

using namespace modem::m141;

// Deterministic uniform noise, the same generator the receive-stream tests use.
void fill_noise(std::span<float> audio, std::uint32_t seed, float level) noexcept
{
    std::uint32_t state = seed;

    for (float& sample : audio)
    {
        state = (state * 1664525U) + 1013904223U;
        sample = ((::modem::common::as_real((state >> 8U) & 0xFFFFU) / 32768.0F) - 1.0F) * level;
    }
}

// Real ALE: our own transmitter renders a real frame to 48 kHz audio.
[[nodiscard]] std::vector<float> render_ale() noexcept
{
    Ale2GFrame frame{};

    if (!ale_build_sounding(frame, Ale2GWordType::twas, "KG7HF", 6U).is_ok())
    {
        return {};
    }

    std::vector<std::uint8_t> symbols(frame.symbol_count(), 0U);

    if (!ale_encode_frame(frame, symbols).has_value())
    {
        return {};
    }

    std::vector<float> audio(symbols.size() * ale_samples_per_symbol, 0.0F);

    if (!ale_render_symbols(symbols, ale_default_amplitude, std::span<float>{audio}).has_value())
    {
        return {};
    }

    return audio;
}

// A carrier parked on one tone. Every ALE tone has a WHOLE number of cycles per symbol
// (A.5.1.2), so repeating one symbol is phase-continuous - a real CW carrier, not an
// artifact with a phase step every 384 samples.
[[nodiscard]] std::vector<float> render_parked_carrier(std::uint8_t tone, std::size_t symbol_count) noexcept
{
    const std::vector<std::uint8_t> symbols(symbol_count, tone);
    std::vector<float> audio(symbol_count * ale_samples_per_symbol, 0.0F);

    if (!ale_render_symbols(symbols, ale_default_amplitude, std::span<float>{audio}).has_value())
    {
        return {};
    }

    return audio;
}

// KEYED CW: a tone switched on and off at about 20 wpm, with band noise underneath. The
// adversary that defeats dominance AND transitions together - measured on a real CW
// signal: dominance to 0.582 where ALE at a tenth amplitude reads 0.583, and
// the windows straddling a keying edge read transition rates of 0.53 to 0.80 because the
// winning bin changes between the tone and whatever noise wins in the gap.
[[nodiscard]] std::vector<float> render_keyed_cw(std::uint8_t tone, std::size_t symbol_count, std::uint32_t seed) noexcept
{
    std::vector<float> audio = render_parked_carrier(tone, symbol_count);

    if (audio.empty())
    {
        return audio;
    }

    std::vector<float> noise(audio.size(), 0.0F);
    fill_noise(std::span<float>{noise}, seed, 0.1F);
    // Roughly 60 ms on, 60 ms off: a dot at about 20 words per minute.
    const std::size_t half_cycle = (ale_samples_per_symbol * 15U) / 2U;

    for (std::size_t index = 0U; index < audio.size(); ++index)
    {
        const bool key_down = ((index / half_cycle) % 2U) == 0U;
        audio[index] = (key_down ? audio[index] : 0.0F) + noise[index];
    }

    return audio;
}

void report(const char* label, const Ale2GPresenceResult& result) noexcept
{
    std::printf("  presence %-26s peak %6.4f  trans %5.3f  cv %5.3f  p/m %5.3f  off %3zu\n", label, static_cast<double>(result.peak), static_cast<double>(result.transition_rate),
                static_cast<double>(result.envelope_cv), static_cast<double>(result.peak_to_mean), result.best_offset);
}

} // namespace

void run_ale_2g_signal_presence_tests() noexcept
{
    // --- A window too short is NO DECISION, not a vacant channel ------------------
    {
        std::vector<float> audio(ale_presence_samples_for(ale_timing_search_symbols) - 1U, 0.0F);
        fill_noise(std::span<float>{audio}, 13579U, 0.2F);
        const Ale2GPresenceResult result = ale_detect_signal_presence(audio);
        CHECK(!result.present);
        CHECK(!result.decided);
        CHECK(result.offsets == 0U);
    }
    // --- Early rejection: noise is decided absent after 136 ms --
    // Dominance comes from the alignment search's 16 symbols, so noise below the floor at
    // 136 ms is below it on the full window: the same verdict, 128 ms sooner.
    {
        std::vector<float> full(ale_presence_samples_for(Ale2GPresenceConfig{}.measure_symbols), 0.0F);
        fill_noise(std::span<float>{full}, 24680U, 0.2F);
        const std::span<const float> early{full.data(), ale_presence_samples_for(ale_timing_search_symbols)};
        const Ale2GPresenceResult quick = ale_detect_signal_presence(early);
        const Ale2GPresenceResult whole = ale_detect_signal_presence(full);
        CHECK(quick.decided);
        CHECK(!quick.present);
        CHECK(whole.decided);
        CHECK(!whole.present);
        CHECK(quick.peak == whole.peak);
    }
    // --- ...but ALE is not decided early: the other two terms need the full window ---
    {
        const std::vector<float> rendered = render_ale();
        CHECK(rendered.size() >= ale_presence_samples_for(ale_timing_search_symbols));
        const std::span<const float> audio{rendered.data(), ale_presence_samples_for(ale_timing_search_symbols)};
        const Ale2GPresenceResult result = ale_detect_signal_presence(audio);
        CHECK(!result.decided);
        CHECK(!result.present);
        CHECK(result.peak >= Ale2GPresenceConfig{}.min_dominance);
    }

    {
        const std::vector<float> audio(ale_presence_window_samples, 0.0F);
        const Ale2GPresenceResult result = ale_detect_signal_presence(audio);
        report("silence", result);
        CHECK(!result.present);
    }

    {
        const std::vector<float> audio = render_ale();
        CHECK(audio.size() >= ale_presence_samples_for(Ale2GPresenceConfig{}.measure_symbols));
        const Ale2GPresenceResult result = ale_detect_signal_presence(audio);
        report("rendered ALE", result);
        CHECK(result.present);
    }

    for (const float level : {0.2F, 0.9F})
    {
        std::vector<float> audio(ale_presence_window_samples, 0.0F);
        fill_noise(std::span<float>{audio}, 987654321U, level);
        std::printf("  (noise %.2f)", static_cast<double>(level));
        const Ale2GPresenceResult result = ale_detect_signal_presence(audio);
        report("AWGN", result);
        // Rejected on DOMINANCE. Noise transitions more than data does, so the other term
        // is no help here - which is why there are two.
        CHECK(!result.present);
        CHECK(result.transition_rate > 0.5F);
    }

    for (std::uint8_t tone = 0U; tone < ale_tone_count; ++tone)
    {
        const std::vector<float> audio = render_parked_carrier(tone, ale_presence_measure_symbols_max + 2U);
        CHECK(audio.size() >= ale_presence_samples_for(Ale2GPresenceConfig{}.measure_symbols));
        std::printf("  (tone %u)", static_cast<unsigned>(tone));
        const Ale2GPresenceResult result = ale_detect_signal_presence(audio);
        report("parked carrier", result);
        // Rejected on TRANSITIONS, and note it would pass a dominance-only test on most
        // tones - this is the case an occupancy detector cannot see.
        CHECK(!result.present);
        CHECK(result.transition_rate == 0.0F);
    }

    // --- KEYED CW is not present, which needs the THIRD term -----------------------
    // Dominance and transitions are both satisfied by a window that straddles a keying
    // edge. What rejects it is that CW is on/off keyed and 8-FSK is constant envelope.
    for (std::uint8_t tone = 0U; tone < ale_tone_count; ++tone)
    {
        const std::vector<float> audio = render_keyed_cw(tone, ale_presence_measure_symbols_max + 2U, 5150U + tone);
        CHECK(audio.size() >= ale_presence_samples_for(Ale2GPresenceConfig{}.measure_symbols));
        const Ale2GPresenceResult result = ale_detect_signal_presence(audio);

        if (tone == 0U)
        {
            report("keyed CW", result);
        }

        CHECK(!result.present);
    }

    // WEAK ALE UNDER NOISE: the case symbol_timing.hpp's 6 dB warning is about. The
    // signal is attenuated to a tenth and noise is added on top.
    for (const float noise_level : {0.02F, 0.05F, 0.15F, 0.3F})
    {
        std::vector<float> audio = render_ale();
        std::vector<float> noise(audio.size(), 0.0F);
        fill_noise(std::span<float>{noise}, 24680U, noise_level);

        for (std::size_t index = 0U; index < audio.size(); ++index)
        {
            audio[index] = (audio[index] * 0.1F) + noise[index];
        }

        std::printf("  (ALE x0.1 + noise %.2f)", static_cast<double>(noise_level));
        const Ale2GPresenceResult result = ale_detect_signal_presence(audio);
        report("weak ALE", result);
        // A tenth of the amplitude with noise on top is still present, which is the
        // sensitivity the dominance floor was placed to keep.
        CHECK(result.present);
    }

    // --- ALE THROUGH A FADING CHANNEL is present ---------------
    // Over two paths each tone arrives at its own gain, so the PLAIN envelope CV read faded
    // ALE as keyed and the detector passed 15-18 % of landings at CCIR Good and Poor. The
    // per-tone envelope passes most of them. A scanner landing at 120 points through one
    // sounding at CCIR Good's delay and 6 dB, six channel seeds. Measured 99 % in the probe
    // that found it; the floor leaves room for the model, not for the bug.
    {
        const std::vector<float> clean = render_ale();
        const std::size_t need = ale_presence_samples_for(Ale2GPresenceConfig{}.measure_symbols);
        CHECK(clean.size() > need);
        std::size_t landings = 0U;
        std::size_t detected = 0U;

        for (std::uint64_t seed = 1U; seed <= 6U; ++seed)
        {
            std::vector<float> audio = clean;
            ChannelSpec channel{};
            channel.snr_db = 6.0F;
            channel.fading = FadingSpec{0.5F, 0.1F};
            channel.seed = seed;
            CHECK(apply_channel(audio, channel).is_ok());

            for (std::size_t landing = 0U; landing < 20U; ++landing)
            {
                const std::size_t start = (landing * (audio.size() - need)) / 20U;
                const Ale2GPresenceResult result = ale_detect_signal_presence(std::span<const float>{audio.data() + start, need});
                detected += result.present ? 1U : 0U;
                ++landings;
            }
        }

        std::printf("  presence through CCIR Good fading at 6 dB: %zu of %zu landings\n", detected, landings);
        CHECK((detected * 10U) >= (landings * 8U));
    }
}

} // namespace modem_test
