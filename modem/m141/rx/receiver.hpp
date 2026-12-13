// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once
#include "modem/common/status.hpp"
#include "modem/common/types.hpp"

#include "modem/m141/profiles/ale_2g_profile.hpp"
#include "modem/m141/rx/receive_types.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

// =============================================================================
// receiver.hpp - the 2G ALE receiver (MIL-STD-188-141D Appendix A)
// =============================================================================
// 48 kHz float audio in, decoded 24-bit ALE words out.
//
//   audio -> symbol timing search -> Goertzel tone bank -> tribits
//         -> 49-symbol sliding window -> 2/3 majority vote -> de-interleave
//         -> Golay decode both halves -> word + LQA
//
// WORD SYNCHRONIZATION. There is no unique sync word in 2G ALE (A.5.2.5): a receiver
// self-synchronizes on valid word phase and may begin reading anywhere after the
// start of a transmission. So this receiver simply tries EVERY phase - at each new
// symbol it re-decodes the trailing 49 symbols - and evaluates the decoded candidates. A window at
// the wrong phase is a cyclic shift of the frame and essentially never passes Golay on
// both halves, so an accepted decode IS the word sync. That is also why the acceptance
// threshold matters: it is the discriminator the standard leaves adjustable
// (`linking-handshake`: "uncorrectable-word thresholds ... adjustable discriminators").
//
// The window is a 49-entry ring, so the receiver is bounded and allocation-free no
// matter how long the audio is - it never needs the whole transmission in memory.
//
// This is the HARD-DECISION baseline: the tone bank's winner per symbol, a hard 2/3
// vote, and bounded-distance Golay. It is the conformance path and the reference that
// the soft-decision work (soft redundancy combining, soft-decision Golay) must be
// measured against rather than assumed to beat.
// =============================================================================

namespace modem::m141
{

struct Ale2GReceiveReport
{
    std::size_t timing_offset{}; // chosen sample alignment within a symbol, 0..383
    float timing_dominance{};    // mean peak/total tone energy at that alignment (1.0 = perfect)
    std::size_t symbols_demodulated{};
    std::size_t words_written{};  // entries filled in the caller's span
    std::size_t words_detected{}; // accepted words, including any beyond the span

    // Last per-tone background the receiver estimated, in tribit order, and zero when
    // excision was disabled or never had enough history. Reported because it names the
    // interference: one bin far above the other seven IS a carrier sitting on that
    // tone, which is an operator-visible diagnosis rather than an internal detail.
    std::array<float, ale_tone_count> tone_background{};
};

// Decode a block of 48 kHz float audio. Accepted words are written to `words` in the
// order they complete; decoding continues past the end of the span so the report's
// `words_detected` is a true count. Returns an error only for unusable input.
[[nodiscard]] ::modem::common::Result<Ale2GReceiveReport> ale_receive(std::span<const float> audio, std::span<Ale2GReceivedWord> words, const Ale2GReceiveOptions& options = {}) noexcept;

} // namespace modem::m141
