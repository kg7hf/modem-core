// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#include "modem/m141/rx/symbol_timing.hpp"

#include "modem/common/convert.hpp"
#include "modem/m141/rx/tone_background.hpp"
#include "modem/m141/rx/tone_detector.hpp"

#include <array>
#include <cmath>
#include <cstdint>
#include <numbers>

namespace modem::m141
{
namespace
{

// First sample of the first symbol-sized block that actually carries signal.
//
// A real capture begins with silence or noise before the transmission starts (the
// reference off-air recording has ~0.69 s of it). Scoring symbol alignment on that
// dead air picks an essentially random offset, so the timing search must be anchored
// to where the energy is. Two passes, no storage: find the loudest block, then the
// first block within `activity_fraction` of it.
[[nodiscard]] std::size_t find_signal_start(std::span<const float> audio) noexcept
{
    constexpr float activity_fraction = 0.25F;
    const std::size_t blocks = audio.size() / ale_samples_per_symbol;

    if (blocks <= 1U)
    {
        return 0U;
    }

    const auto block_energy = [audio](std::size_t block) noexcept
    {
        float sum = 0.0F;
        const std::size_t base = block * ale_samples_per_symbol;

        for (std::size_t index = 0U; index < ale_samples_per_symbol; ++index)
        {
            const float sample = audio[base + index];
            sum += sample * sample;
        }

        return sum;
    };
    float peak = 0.0F;

    for (std::size_t block = 0U; block < blocks; ++block)
    {
        const float energy = block_energy(block);

        if (energy > peak)
        {
            peak = energy;
        }
    }

    if (peak <= 0.0F)
    {
        return 0U;
    }

    const float threshold = peak * activity_fraction;

    for (std::size_t block = 0U; block < blocks; ++block)
    {
        if (block_energy(block) >= threshold)
        {
            // Back off one block so a partially-filled first block cannot hide the
            // true symbol boundary from the search window.
            return (block == 0U) ? 0U : ((block - 1U) * ale_samples_per_symbol);
        }
    }

    return 0U;
}

// Mean tone dominance over up to `symbol_budget` symbols starting at `offset`.
// Higher is better aligned; 0 when the audio cannot supply a single symbol.
//
// With `remove_background`, the scored energies are whitened first. This matters more
// to the timing search than to any other consumer: dominance is peak/total, so a
// carrier parked on one tone reports a confidently-dominant bin at EVERY candidate
// offset and flattens the peak used for timing. The median background estimate
// reduces persistent bin occupancy before candidate alignments are compared.
// It depends on the history containing enough symbols without data on that bin.
[[nodiscard]] float score_alignment(std::span<const float> audio, std::size_t offset, std::size_t symbol_budget, bool remove_background) noexcept
{
    if (offset >= audio.size())
    {
        return 0.0F;
    }

    const std::size_t available = (audio.size() - offset) / ale_samples_per_symbol;
    std::size_t symbols = (available < symbol_budget) ? available : symbol_budget;
    symbols = (symbols < ale_timing_search_symbols) ? symbols : ale_timing_search_symbols;

    if (symbols == 0U)
    {
        return 0.0F;
    }

    std::array<Ale2GToneEnergies, ale_timing_search_symbols> scored{};
    std::size_t measured = 0U;

    for (std::size_t symbol = 0U; symbol < symbols; ++symbol)
    {
        const std::span<const float> window = audio.subspan(offset + (symbol * ale_samples_per_symbol), ale_samples_per_symbol);

        if (ale_detect_tones(window, scored[measured]).is_ok())
        {
            ++measured;
        }
    }

    if (measured == 0U)
    {
        return 0.0F;
    }

    const std::span<Ale2GToneEnergies> present{scored.data(), measured};

    if (remove_background)
    {
        const Ale2GToneBackground background = ale_estimate_tone_background(std::span<const Ale2GToneEnergies>{present});

        for (Ale2GToneEnergies& energies : present)
        {
            background.remove(energies);
        }
    }

    float total = 0.0F;

    for (const Ale2GToneEnergies& energies : present)
    {
        total += energies.dominance();
    }

    return ::modem::common::mean(total, measured); // measured > 0 (checked above)
}

// The tone bank's eight DFT bins over a 384-sample window, slid one sample at a time.
//
// Each tone sits on an exact DFT bin of the window (an integer number of cycles,
// tone_detector.hpp), so the bins of the window starting one sample later follow from
// the current ones by one rotation per tone:
//
//   X_k(n + 1) = e^{+j 2 pi c_k / 384} * (X_k(n) - x[n] + x[n + 384])
//
// and |X_k(n)|^2 is exactly the Goertzel power ale_detect_tones() returns for that
// window. Double precision keeps the rotation's rounding negligible over a search.
class SlidingToneBank
{
public:
    // The bins of the window starting at `first`, by direct summation.
    SlidingToneBank(std::span<const float> audio, std::size_t first) noexcept
    {
        for (std::size_t tone = 0U; tone < ale_tone_count; ++tone)
        {
            const double cycles = static_cast<double>(ale_cycles_per_symbol(ale_tone_for_symbol(static_cast<std::uint8_t>(tone))));
            const double step = (2.0 * std::numbers::pi * cycles) / static_cast<double>(ale_samples_per_symbol);
            mRotateReal[tone] = std::cos(step);
            mRotateImaginary[tone] = std::sin(step);

            for (std::size_t index = 0U; index < ale_samples_per_symbol; ++index)
            {
                const double angle = step * static_cast<double>(index);
                const double sample = static_cast<double>(audio[first + index]);
                mReal[tone] += sample * std::cos(angle);
                mImaginary[tone] -= sample * std::sin(angle);
            }
        }
    }

    void energies(Ale2GToneEnergies& out) const noexcept
    {
        for (std::size_t tone = 0U; tone < ale_tone_count; ++tone)
        {
            out.energy[tone] = static_cast<float>((mReal[tone] * mReal[tone]) + (mImaginary[tone] * mImaginary[tone]));
        }
    }

    // Move the window on by one sample: `leaving` drops out of its start, `entering`
    // joins at its end.
    void slide(float leaving, float entering) noexcept
    {
        const double change = static_cast<double>(entering) - static_cast<double>(leaving);

        for (std::size_t tone = 0U; tone < ale_tone_count; ++tone)
        {
            const double shifted = mReal[tone] + change;
            const double next_real = (shifted * mRotateReal[tone]) - (mImaginary[tone] * mRotateImaginary[tone]);
            mImaginary[tone] = (shifted * mRotateImaginary[tone]) + (mImaginary[tone] * mRotateReal[tone]);
            mReal[tone] = next_real;
        }
    }

private:
    std::array<double, ale_tone_count> mReal{};
    std::array<double, ale_tone_count> mImaginary{};
    std::array<double, ale_tone_count> mRotateReal{};
    std::array<double, ale_tone_count> mRotateImaginary{};
};

// The search's tone background: estimated once, from the first candidate's symbols.
[[nodiscard]] Ale2GToneBackground search_background(std::span<const float> audio, std::size_t first, std::size_t symbols) noexcept
{
    std::array<Ale2GToneEnergies, ale_timing_search_symbols> history{};
    std::size_t measured = 0U;

    for (std::size_t index = 0U; index < symbols; ++index)
    {
        if (ale_detect_tones(audio.subspan(first + (index * ale_samples_per_symbol), ale_samples_per_symbol), history[measured]).is_ok())
        {
            ++measured;
        }
    }

    return ale_estimate_tone_background(std::span<const Ale2GToneEnergies>{history.data(), measured});
}

// Up to `ale_timing_search_symbols` symbols spread evenly over the whole of `audio`,
// for the recording search's background: a carrier parked on a tone shows wherever it
// is sampled, and spreading the samples keeps a silent or noise-only lead-in from being
// all the estimator sees.
[[nodiscard]] Ale2GToneBackground recording_background(std::span<const float> audio) noexcept
{
    std::array<Ale2GToneEnergies, ale_timing_search_symbols> history{};
    const std::size_t symbols = audio.size() / ale_samples_per_symbol;
    const std::size_t picked = (symbols < ale_timing_search_symbols) ? symbols : ale_timing_search_symbols;
    std::size_t measured = 0U;

    for (std::size_t index = 0U; index < picked; ++index)
    {
        const std::size_t symbol = (index * symbols) / picked;

        if (ale_detect_tones(audio.subspan(symbol * ale_samples_per_symbol, ale_samples_per_symbol), history[measured]).is_ok())
        {
            ++measured;
        }
    }

    return ale_estimate_tone_background(std::span<const Ale2GToneEnergies>{history.data(), measured});
}

// Per offset within a symbol: the summed dominance of its scored symbols.
// The live search scores 16 symbols; a recording needs double totals so a long
// noise lead-in does not hide the small per-offset differences of a weak signal.
// Every consecutive window is scored once. Its count per phase therefore follows
// from the sweep length: whole symbol periods plus one for each remaining offset.
// Deriving that count keeps a second 384-element array off the stack.
template <typename Total> struct OffsetScores
{
    std::array<Total, ale_samples_per_symbol> totals{};

    // The offset with the best mean dominance (the first such), and that mean.
    [[nodiscard]] Ale2GTimingEstimate best(std::size_t window_count) const noexcept
    {
        Ale2GTimingEstimate best{0U, -1.0F};
        const std::size_t whole_periods = window_count / ale_samples_per_symbol;
        const std::size_t remaining_offsets = window_count % ale_samples_per_symbol;

        for (std::size_t offset = 0U; offset < ale_samples_per_symbol; ++offset)
        {
            const std::size_t count = whole_periods + ((offset < remaining_offsets) ? 1U : 0U);
            const float score = (count != 0U) ? static_cast<float>(totals[offset] / static_cast<Total>(count)) : -1.0F;

            if (score > best.dominance)
            {
                best = Ale2GTimingEstimate{offset, score};
            }
        }

        return best;
    }
};

// Add the dominance of every window starting in [first, last_start] to the total of its
// offset from `first`, after removing `background` (an all-zero one removes nothing).
template <typename Total> void accumulate_offsets(std::span<const float> audio, std::size_t first, std::size_t last_start, const Ale2GToneBackground& background, OffsetScores<Total>& scores) noexcept
{
    constexpr std::size_t symbol = ale_samples_per_symbol;
    SlidingToneBank bank{audio, first};

    for (std::size_t start = first; start <= last_start; ++start)
    {
        Ale2GToneEnergies energies{};
        bank.energies(energies);
        background.remove(energies);
        const std::size_t offset = (start - first) % symbol;
        scores.totals[offset] += static_cast<Total>(energies.dominance());

        if (start < last_start)
        {
            bank.slide(audio[start], audio[start + symbol]);
        }
    }
}

} // namespace

float ale_score_alignment(std::span<const float> audio, std::size_t offset, bool remove_background) noexcept
{
    return score_alignment(audio, offset, ale_timing_search_symbols, remove_background);
}

Ale2GTimingEstimate ale_search_symbol_timing(std::span<const float> audio, bool remove_background) noexcept
{
    // EVERY candidate alignment, from one sliding DFT (SlidingToneBank above). Sliding
    // once across the window gives all 8 energies at every sample offset and every
    // scored symbol: about 1 M operations, where scoring 105 candidates (every 4th offset
    // and a fine sweep) by Goertzel took about 15 M. The receive stream runs this search
    // roughly 400 times a minute while it is unlocked, and it was 80 % of the stream's
    // cost in noise.
    //
    // THE BACKGROUND IS ESTIMATED ONCE, not per candidate. What it removes - a carrier or
    // other interferer parked on a tone - belongs to the channel, not to the alignment
    // being tried: a steady tone shows at every offset alike. So it is estimated from the
    // first candidate's symbols, by the same estimator, and removed from every candidate.
    // That also keeps the search's memory to a score per offset (no per-candidate history),
    // which matters inside the receive stream's fixed budget.
    const std::size_t base = find_signal_start(audio);
    constexpr std::size_t symbol = ale_samples_per_symbol;

    if (audio.size() < (base + symbol))
    {
        return Ale2GTimingEstimate{base % symbol, 0.0F};
    }

    const std::size_t available_symbols = (audio.size() - base) / symbol;
    const std::size_t scored_symbols = (available_symbols < ale_timing_search_symbols) ? available_symbols : ale_timing_search_symbols;
    const Ale2GToneBackground background = remove_background ? search_background(audio, base, scored_symbols) : Ale2GToneBackground{};

    // Window starts from `base` up to the last one that both fits and belongs to the
    // scored symbols; each adds its symbol's dominance to its offset's total. (An
    // all-zero background removes nothing, so it is applied either way.)
    const std::size_t last_fitting = audio.size() - symbol;
    const std::size_t last_scored = base + (scored_symbols * symbol) - 1U;
    const std::size_t last_start = (last_fitting < last_scored) ? last_fitting : last_scored;
    OffsetScores<float> scores{};
    accumulate_offsets(audio, base, last_start, background, scores);

    // The search is ANCHORED where the energy is, but only its PHASE is meaningful:
    // symbol alignment repeats every 384 samples. Starting demodulation at the anchor
    // itself throws away everything before it - which is the leading word or two of the
    // transmission, because the energy gate lands inside the signal rather than at its
    // first sample. Rewind to the earliest sample carrying the same phase.
    //
    // Discarding those earlier samples would create a fixed leading-word loss,
    // independent of the quality of the remaining transmission.
    const Ale2GTimingEstimate best = scores.best(last_start - base + 1U);
    return Ale2GTimingEstimate{(base + best.offset) % symbol, best.dominance};
}

Ale2GTimingEstimate ale_search_recording_timing(std::span<const float> audio, bool remove_background) noexcept
{
    // Every window of the recording, scored by its offset within a symbol and summed
    // Noise adds about the same dominance at every offset; the
    // signal adds it only at its own, so the sum finds a signal far too weak for an
    // energy gate to locate. No anchor, so a lead-in of channel noise costs nothing.
    constexpr std::size_t symbol = ale_samples_per_symbol;

    if (audio.size() < symbol)
    {
        return Ale2GTimingEstimate{0U, 0.0F};
    }

    const Ale2GToneBackground background = remove_background ? recording_background(audio) : Ale2GToneBackground{};
    OffsetScores<double> scores{};
    accumulate_offsets(audio, 0U, audio.size() - symbol, background, scores);
    return scores.best(audio.size() - symbol + 1U);
}

} // namespace modem::m141
