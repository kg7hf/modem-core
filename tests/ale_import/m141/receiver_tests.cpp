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
#include "modem/m141/rx/word_tracker.hpp"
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

// Three TOs followed by a different word. Wrong tones confined to the first
// copy leave the majority intact. Damage the first TO to expose a cleaner-looking
// rotation, or the final TIS to test a change after strong repeated words.
void check_repeated_call(Ale2GEngine engine, std::size_t damaged_slot, std::size_t damaged_tones = 10U) noexcept
{
    constexpr auto destination = ale_pack_word(Ale2GWordType::to, 'A', 'B', 'C');
    constexpr auto origin = ale_pack_word(Ale2GWordType::tis, 'K', 'G', '7');
    constexpr std::array sent{destination, destination, destination, origin};
    Ale2GWordTracker tracker{};
    tracker.configure({.engine = engine, .remove_tone_background = false});
    std::size_t received = 0U;

    for (std::size_t slot = 0U; slot < sent.size(); ++slot)
    {
        const auto encoded = ale_encode_word(sent[slot]);
        for (std::size_t index = 0U; index < ale_symbols_per_word; ++index)
        {
            const bool damaged = (slot == damaged_slot) && (index < damaged_tones);
            const auto tone = encoded.symbols[index] ^ (damaged ? 1U : 0U);
            Ale2GToneEnergies energies{};
            energies.energy.fill(1.0F);
            energies.energy[tone] = 8.0F;
            Ale2GReceivedWord word{};

            if (tracker.push(energies, word))
            {
                CHECK((received < sent.size()) && (word.word == sent[received]));
                CHECK(word.symbol_index == ((received + 1U) * ale_symbols_per_word) - 1U);
                ++received;
            }
        }
    }

    CHECK(received == sent.size());
}

// A real DATA word can lose a comparison by one tone. Here a left rotation
// by 32 symbols decodes to 0x0A8026 with three mismatches, versus four for
// the original. With silence following, there is no other real word to lock on.
void check_close_rotation(Ale2GEngine engine, float rotated_bin, bool expected) noexcept
{
    constexpr auto data = ale_pack_word(Ale2GWordType::data, 'T', ' ', 'M');
    auto tones = ale_encode_word(data).symbols;
    tones[7] = 2U;
    tones[15] = 4U;
    tones[24] = 1U;
    tones[32] = 1U;
    Ale2GWordTracker tracker{};
    tracker.configure({.engine = engine, .remove_tone_background = false});
    Ale2GReceivedWord word{};
    constexpr auto deadline = (2U * ale_symbols_per_word) - 2U;
    for (std::size_t index = 0U; index <= deadline; ++index)
    {
        Ale2GToneEnergies energies{};
        if (index < tones.size())
        {
            energies.energy.fill(1.0F);
            energies.energy[tones[index]] = 8.0F;
            // In the original time order the rival predicts tone 4 at
            // index 40. Levels 1, 2 and 3 give gains 7, 8 and 9 with a
            // mean peak of 8. The hard decisions stay exactly the same.
            if (index == 40U)
            {
                energies.energy[4U] = rotated_bin;
            }
        }
        CHECK(tracker.push(energies, word) == (expected && index == deadline));
        if (index + 1U == tones.size())
        {
            CHECK(tracker.acquiring() == expected);
        }
    }
    if (!expected)
    {
        CHECK(!tracker.locked());
        return;
    }
    CHECK(word.word == data);
    CHECK(word.symbol_index == ale_symbols_per_word - 1U);
    CHECK(word.symbol_mismatches == 4U);
}

// One weak decision per affected bit. The other two copies still have the
// transmitted sign. Stop at the first window so no later phase can hide a miss.
using ToneWindow = std::array<Ale2GToneEnergies, ale_symbols_per_word>;
constexpr auto weak_address = ale_pack_word(Ale2GWordType::to, 'A', 'B', 'C');

[[nodiscard]] ToneWindow weak_tones(std::size_t errors) noexcept
{
    const auto encoded = ale_encode_word(weak_address);
    ToneWindow window{};
    for (std::size_t i = 0U; i < window.size(); ++i)
    {
        auto& energy = window[i].energy;
        energy.fill(1.0F);
        const auto tone = encoded.symbols[i];
        energy[tone] = 8.0F;
        if (i < errors)
        {
            energy[tone ^ 1U] = 9.0F;
        }
    }
    return window;
}

[[nodiscard]] bool starts_acquisition(const ToneWindow& window, Ale2GReceiveOptions options) noexcept
{
    Ale2GWordTracker tracker{};
    options.remove_tone_background = false;
    tracker.configure(options);
    Ale2GReceivedWord word{};
    for (const auto& energies : window)
    {
        CHECK(!tracker.push(energies, word));
    }
    return tracker.acquiring();
}

// Overrule or erase a single bit in all three copies. A1 and S49 are
// both zero in this word. The positions shift within their tribits.
[[nodiscard]] ToneWindow contradict_bit(std::size_t bit, float level) noexcept
{
    // Replacing the first tribit can remove one mismatch. Keep at least
    // eleven so even a tie still exercises the soft-only rule.
    auto window = weak_tones(12U);
    const auto encoded = ale_encode_word(weak_address);
    CHECK(encoded.frame[bit] == 0U);
    for (std::size_t copy = 0U; copy < ale_redundancy; ++copy)
    {
        const auto offset = bit + copy * ale_frame_bit_count;
        const auto index = offset / ale_bits_per_symbol;
        const auto mask = 4U >> (offset % ale_bits_per_symbol);
        auto& energy = window[index].energy;
        energy.fill(1.0F);
        energy[encoded.symbols[index]] = 8.0F;
        energy[encoded.symbols[index] ^ mask] = level;
    }
    return window;
}

// A clean pair establishes phase. With 21 mismatches, predicted energy is
// 49*9 and the peaks sum to 28*9 + 21*16. That is exactly 75% support.
// Increasing the wrong peaks by one leaves the combined bit signs intact.
void check_return_from_fade(Ale2GEngine engine, bool gap, float wrong_peak, bool expected) noexcept
{
    Ale2GWordTracker tracker{};
    tracker.configure({.engine = engine, .remove_tone_background = false});
    Ale2GReceivedWord word{};
    const auto clean = weak_tones(0U);
    for (std::size_t i = 0U; i < 2U * ale_symbols_per_word; ++i)
    {
        const bool delivered = tracker.push(clean[i % ale_symbols_per_word], word);
        CHECK(delivered == ((i + 1U) % ale_symbols_per_word == 0U));
    }
    if (gap)
    {
        for (std::size_t i = 0U; i < ale_symbols_per_word; ++i)
        {
            CHECK(!tracker.push({}, word));
        }
    }

    const auto tones = ale_encode_word(weak_address).symbols;
    for (std::size_t i = 0U; i < tones.size(); ++i)
    {
        auto energies = clean[i];
        energies.energy[tones[i]] = 9.0F;
        if (i < 21U)
        {
            energies.energy[tones[i] ^ 1U] = wrong_peak;
        }
        CHECK(tracker.push(energies, word) == (expected && (i + 1U == tones.size())));
    }
    CHECK(tracker.locked());
    if (expected)
    {
        CHECK(word.word == weak_address);
        CHECK(word.symbol_mismatches == 21U);
    }
}

// Two codewords differ in just one data bit, hence in eight bits of one
// Golay half. Distracting peaks in the first two copies favor the original
// bit decisions. A complete alternative can still have more total energy.
void check_competing_word(Ale2GEngine engine, std::uint32_t change, float other_level, bool expected, bool tied = false) noexcept
{
    const auto original = ale_encode_word(weak_address).symbols;
    const auto other = ale_encode_word(weak_address ^ change).symbols;
    const auto clean = weak_tones(0U);
    Ale2GWordTracker tracker{};
    tracker.configure({.engine = engine, .remove_tone_background = false});
    Ale2GReceivedWord word{};
    for (std::size_t i = 0U; i < 2U * ale_symbols_per_word; ++i)
    {
        (void)tracker.push(clean[i % ale_symbols_per_word], word);
    }
    CHECK(tracker.locked());

    for (std::size_t i = 0U; i < original.size(); ++i)
    {
        auto energies = clean[i];
        if (original[i] != other[i])
        {
            // A fade over symbols 8 through 11 leaves four conflicting bits
            // in the conditional vote. The stronger word is the fifth of
            // the six nearest neighbors in lowest-bit-first order.
            energies.energy[other[i]] = (tied && i >= 8U && i < 12U) ? 2.0F : other_level;
            if (i * ale_bits_per_symbol < 2U * ale_frame_bit_count)
            {
                const auto mask = (original[i] ^ other[i]) == 2U ? 4U : 2U;
                energies.energy[original[i] ^ mask] = 14.0F;
            }
        }
        CHECK(tracker.push(energies, word) == (expected && i + 1U == original.size()));
    }
    if (expected)
    {
        CHECK(word.word == weak_address);
        CHECK(word.symbol_mismatches == 20U);
    }

    // A veto is one miss. Never substitute the challenger or lose the next repeat.
    for (std::size_t i = 0U; i < clean.size(); ++i)
    {
        CHECK(tracker.push(clean[i], word) == (i + 1U == clean.size()));
    }
    CHECK(word.word == weak_address);
}

// The two words differ by eight bits in one half. The original wins
// each differing tone by a small amount. Put the distractors only in
// positions where both words predict the same tone, so the two scores
// stay close even as the mismatch count crosses each boundary.
void check_uncertain_slot(Ale2GEngine engine, std::uint32_t change, bool gap, std::size_t errors, float rival, bool expected) noexcept
{
    Ale2GWordTracker tracker{};
    tracker.configure({.engine = engine, .remove_tone_background = false});
    Ale2GReceivedWord word{};
    const auto clean = weak_tones(0U);
    for (std::size_t copy = 0U; copy < 2U; ++copy)
    {
        for (const auto& tone : clean)
        {
            (void)tracker.push(tone, word);
        }
    }
    CHECK(tracker.locked());
    if (gap)
    {
        for (std::size_t i = 0U; i < ale_symbols_per_word; ++i)
        {
            CHECK(!tracker.push({}, word));
        }
    }

    const auto original = ale_encode_word(weak_address).symbols;
    const auto other = ale_encode_word(weak_address ^ change).symbols;
    std::size_t damaged = 0U;
    for (std::size_t i = 0U; i < original.size(); ++i)
    {
        auto tones = clean[i];
        if (original[i] != other[i])
        {
            tones.energy[other[i]] = rival;
        }
        else if (damaged < errors)
        {
            tones.energy[original[i] ^ 1U] = 9.0F;
            ++damaged;
        }
        CHECK(tracker.push(tones, word) == (expected && i + 1U == original.size()));
    }
    CHECK(damaged == errors);
    if (expected)
    {
        CHECK(word.word == weak_address);
        CHECK(word.symbol_mismatches == errors);
    }
    // A close rival is never delivered. One veto following a gap still
    // leaves the third slot available for a clean word at the same phase.
    CHECK(tracker.locked());
    for (std::size_t i = 0U; i < clean.size(); ++i)
    {
        CHECK(tracker.push(clean[i], word) == (i + 1U == clean.size()));
    }
    CHECK(word.word == weak_address);
}

// Delivery may move forward. The word ordinal and the end of the
// original ranking period must stay put, with no duplicate at the end.
void check_first_word_deadline(Ale2GEngine engine, const ToneWindow& tones, std::size_t errors, bool early, std::size_t lead = 0U) noexcept
{
    Ale2GWordTracker tracker{};
    tracker.configure({.engine = engine, .remove_tone_background = false});
    Ale2GReceivedWord word{};
    for (std::size_t i = 0U; i < lead; ++i)
    {
        CHECK(!tracker.push({}, word));
    }
    constexpr auto last = ale_symbols_per_word - 1U;
    const auto due = early ? last : 2U * last;
    for (std::size_t i = 0U; i <= 2U * last; ++i)
    {
        const auto energy = i <= last ? tones[i] : Ale2GToneEnergies{};
        CHECK(tracker.push(energy, word) == (i == due));
        CHECK(tracker.locked() == (i >= due));
        CHECK(tracker.acquiring() == (i >= last && i < due));
        CHECK(tracker.in_ranking_period() == (i >= last && i < 2U * last));
    }
    CHECK(word.word == weak_address);
    CHECK(word.symbol_index == lead + last);
    CHECK(word.symbol_mismatches == errors);
}

// The same six wrong hard decisions qualify only in a fade. Slot 17
// carries copies of bits 2, 3 and 4. Its middle bit is still clear in
// the first six slots. Its high bit repeats the low bit of slot zero.
void check_faded_votes(Ale2GEngine engine) noexcept
{
    auto faded = weak_tones(6U);
    for (std::size_t i = 0U; i < 6U; ++i)
    {
        for (auto& energy : faded[i].energy)
        {
            energy *= 0.25F;
        }
    }
    check_first_word_deadline(engine, faded, 6U, true);

    const auto tone = ale_encode_word(weak_address).symbols[17];
    faded[17].energy[tone ^ 2U] = 6.0F;
    check_first_word_deadline(engine, faded, 6U, true);
    faded[17].energy[tone ^ 4U] = 6.0F;
    check_first_word_deadline(engine, faded, 6U, false);
}

// Bit 2 falls in the low, high and middle positions of symbols 0,
// 17 and 33. Only the first hard decision is wrong for this bit.
void check_faded_copies(Ale2GEngine engine) noexcept
{
    const auto tones = ale_encode_word(weak_address).symbols;
    auto window = weak_tones(6U);
    window[17].energy[tones[17] ^ 4U] = 6.0F;
    for (const auto i : {0U, 1U, 2U, 3U, 4U, 5U, 17U})
    {
        for (auto& energy : window[i].energy)
        {
            energy *= 0.25F;
        }
    }

    // The two disputed peaks cost 2.25 + 2. A lead of 4.5 is enough.
    // Equality and a third disputed copy both wait for ranking.
    auto& opposite = window[33].energy[tones[33] ^ 2U];
    opposite = 3.5F;
    check_first_word_deadline(engine, window, 6U, true);
    opposite = 3.75F;
    check_first_word_deadline(engine, window, 6U, false);
    opposite = 6.0F;
    check_first_word_deadline(engine, window, 6U, false);

    // Bit 2 recovers. A second overlap on bit 47 still has to pass,
    // including when both close seconds leave the hard tones intact.
    opposite = 1.0F;
    window[15].energy[tones[15] ^ 1U] = 6.0F;
    check_first_word_deadline(engine, window, 6U, true);
    window[32].energy[tones[32] ^ 4U] = 6.0F;
    check_first_word_deadline(engine, window, 6U, false);
}

void check_early_lock(Ale2GEngine engine) noexcept
{
    check_first_word_deadline(engine, weak_tones(0U), 0U, true);
    check_first_word_deadline(engine, weak_tones(1U), 1U, true);
    check_first_word_deadline(engine, weak_tones(5U), 5U, true);
    check_first_word_deadline(engine, weak_tones(6U), 6U, false);

    // Same hard tones. An overwhelming contradiction costs more than
    // one mean peak. A sixth close bin counts even when it comes second.
    const auto symbols = ale_encode_word(weak_address).symbols;
    auto strong = weak_tones(1U);
    strong[0].energy[symbols[0] ^ 1U] = 17.0F;
    check_first_word_deadline(engine, strong, 1U, false);
    auto close = weak_tones(5U);
    close[5].energy[symbols[5] ^ 1U] = 6.0F;
    check_first_word_deadline(engine, close, 5U, false);

    // Stop one symbol either side of the stream's alignment timeout.
    constexpr auto lead = ale_stream_acquire_symbols - (2U * ale_symbols_per_word - 1U);
    check_first_word_deadline(engine, weak_tones(1U), 1U, true, lead);
    check_first_word_deadline(engine, weak_tones(1U), 1U, false, lead + 1U);
    check_first_word_deadline(engine, weak_tones(0U), 0U, true, lead + 1U);
}

// Join a repeated TO 15 symbols late. Give the partial word to the
// wrong cut. The real contiguous word ends at index 82 and wins if
// the tracker waits for it.
void check_rotated_leader(Ale2GEngine engine, std::uint32_t sent, std::uint32_t other, bool fade) noexcept
{
    const auto tones = ale_encode_word(sent).symbols;
    const auto alias = ale_encode_word(other).symbols;
    constexpr auto shift = 15U;
    constexpr auto prefix = ale_symbols_per_word - shift;
    Ale2GWordTracker tracker{};
    tracker.configure({.engine = engine, .remove_tone_background = false});
    Ale2GReceivedWord word{};
    for (std::size_t i = 0U; i < prefix + ale_symbols_per_word; ++i)
    {
        Ale2GToneEnergies e{};
        e.energy.fill(1.0F);
        const auto tone = tones[(i + shift) % ale_symbols_per_word];
        if (i < ale_symbols_per_word)
        {
            e.energy[alias[i]] = 7.9F;
        }
        e.energy[i < prefix ? alias[i] : tone] = 8.0F;
        if (fade && i < ale_symbols_per_word && alias[i] != tone)
        {
            for (auto& energy : e.energy)
            {
                energy *= 0.2F;
            }
        }
        CHECK(tracker.push(e, word) == (i + 1U == prefix + ale_symbols_per_word));
        if (i + 1U == ale_symbols_per_word)
        {
            CHECK(tracker.acquiring());
        }
    }
    CHECK(word.word == sent);
    CHECK(word.symbol_index == prefix + ale_symbols_per_word - 1U);
}

void check_soft_acquisition() noexcept
{
    CHECK(starts_acquisition(weak_tones(10U), {.engine = Ale2GEngine::hard}));
    CHECK(!starts_acquisition(weak_tones(11U), {.engine = Ale2GEngine::hard}));
    for (const auto engine : {Ale2GEngine::soft, Ale2GEngine::soft_cross_word})
    {
        check_repeated_call(engine, 0U, 16U);
        check_return_from_fade(engine, false, 17.0F, true);
        check_return_from_fade(engine, true, 16.0F, true);
        check_return_from_fade(engine, true, 17.0F, false);
        CHECK(starts_acquisition(weak_tones(11U), {.engine = engine}));
        CHECK(starts_acquisition(weak_tones(16U), {.engine = engine}));
        CHECK(!starts_acquisition(weak_tones(17U), {.engine = engine}));
        CHECK(!starts_acquisition(weak_tones(11U), {.maximum_symbol_mismatches = 10U, .engine = engine}));
        CHECK(!starts_acquisition(weak_tones(11U), {.maximum_vote_disagreements = 10U, .engine = engine}));
        CHECK(!starts_acquisition(contradict_bit(0U, 9.0F), {.engine = engine}));
        CHECK(!starts_acquisition(contradict_bit(0U, 8.0F), {.engine = engine}));
        CHECK(!starts_acquisition(contradict_bit(ale_coded_bit_count, 9.0F), {.engine = engine}));
    }
}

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
    check_soft_acquisition();
    for (const auto engine : {Ale2GEngine::hard, Ale2GEngine::soft, Ale2GEngine::soft_cross_word})
    {
        check_repeated_call(engine, 0U);
        check_repeated_call(engine, 3U);
        check_early_lock(engine);
        check_faded_votes(engine);
        check_faded_copies(engine);
        // A0F has a one-error alias only four tones from the true cut.
        check_rotated_leader(engine, ale_pack_word(Ale2GWordType::to, 'A', '0', 'F'), 0x941A11U, false);
        // AA3 has nine differences, all in the fade. The two-error
        // alias passes the count check but lacks the energy lead.
        check_rotated_leader(engine, ale_pack_word(Ale2GWordType::to, 'A', 'A', '3'), 0xD4182CU, true);
        check_close_rotation(engine, 1.0F, true);
        check_close_rotation(engine, 2.0F, true);
        check_close_rotation(engine, 3.0F, false);
        for (const auto change : {1U, 1U << 12U})
        {
            check_competing_word(engine, change, 8.25F, true);
            check_competing_word(engine, change, 9.0F, false);
            check_competing_word(engine, change, 10.0F, false, true);
            const bool hard = engine == Ale2GEngine::hard;
            check_uncertain_slot(engine, change, true, 16U, 7.75F, true);
            check_uncertain_slot(engine, change, true, 17U, 7.75F, hard);
            check_uncertain_slot(engine, change, false, 23U, 7.75F, true);
            check_uncertain_slot(engine, change, false, 24U, 7.75F, hard);
            check_uncertain_slot(engine, change, true, 24U, 7.0F, true);
        }
    }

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
