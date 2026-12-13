// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#include "modem/m141/rx/receiver.hpp"

#include "modem/m141/rx/symbol_timing.hpp"
#include "modem/m141/rx/tone_detector.hpp"
#include "modem/m141/rx/word_tracker.hpp"

// =============================================================================
// receiver.cpp - the whole-transmission (batch) receiver
// =============================================================================
// Thin by design. Both halves of the work are shared with the live stream:
// symbol timing in rx/symbol_timing.hpp, and everything after it in
// rx/word_tracker.hpp. What is left here is the batch-only part - slicing a whole
// span of audio into symbols at the acquired alignment, and filling a report.
// =============================================================================

namespace modem::m141
{

::modem::common::Result<Ale2GReceiveReport> ale_receive(std::span<const float> audio, std::span<Ale2GReceivedWord> words, const Ale2GReceiveOptions& options) noexcept
{
    if (audio.size() < ale_samples_per_symbol)
    {
        return ::modem::common::Status{::modem::common::StatusCode::buffer_too_small, "ale_receive: need at least one symbol of audio"};
    }

    Ale2GReceiveReport report{};
    // ---- 1. symbol timing ------------------------------------------------------
    // Over the whole recording (rx/symbol_timing.hpp): the same metric the live stream
    // scores, but summed over every symbol rather than 16 from an energy anchor, which
    // lands in the noise ahead of a weak signal. Excision is passed
    // through because the timing metric is scored on whitened energies - a carrier on one
    // tone otherwise reports a confident alignment at every offset.
    const Ale2GTimingEstimate timing = ale_search_recording_timing(audio, options.remove_tone_background);
    const std::size_t best_offset = timing.offset;
    report.timing_offset = timing.offset;
    report.timing_dominance = timing.dominance;
    // ---- 2. demodulate ----------------------------------------------------------
    // Everything past this point - the ring, the background estimate, word-phase
    // acquisition and tracking, and the three acceptance discriminators - lives in
    // Ale2GWordTracker, which the streaming receiver owns too. Batch and streaming
    // therefore share the decoder by CONSTRUCTION rather than by promise: this loop
    // differs from the live one only in how symbols are sliced out of the audio.
    Ale2GWordTracker tracker{};
    tracker.configure(options);
    const std::size_t total_symbols = (audio.size() - best_offset) / ale_samples_per_symbol;
    Ale2GToneEnergies energies{};
    Ale2GReceivedWord decoded{};

    for (std::size_t symbol = 0U; symbol < total_symbols; ++symbol)
    {
        const std::span<const float> slice = audio.subspan(best_offset + (symbol * ale_samples_per_symbol), ale_samples_per_symbol);

        if (!ale_detect_tones(slice, energies).is_ok())
        {
            continue;
        }

        if (tracker.push(energies, decoded))
        {
            if (report.words_written < words.size())
            {
                words[report.words_written] = decoded;
                ++report.words_written;
            }

            ++report.words_detected;
        }
    }

    report.symbols_demodulated = tracker.symbols_seen();
    report.tone_background = tracker.tone_background();
    return report;
}

} // namespace modem::m141
