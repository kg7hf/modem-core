// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once
#include "modem/common/status.hpp"

#include "modem/m141/profiles/ale_2g_profile.hpp"
#include "modem/m141/words/ale_frame.hpp"

#include <cstddef>
#include <cstdint>
#include <span>

// =============================================================================
// ale_tx_render.hpp - one 2G ALE transmission, frame to audio, in caller storage
// =============================================================================
// What a station transmits: a frame encoded to tribit symbols (ale_encode_frame)
// and rendered to 48 kHz audio (ale_render_symbols), either as a playback of the
// frame repeated (a sounding, a response) or as a scanning call whose repeated TO
// prefix is extended to the call-scan time.
//
// Every function sizes the work first and checks it against the storage the
// caller hands in: a transmission that does not fit is refused before anything is
// written, so a station never keys for audio it cannot produce. A count and a
// render use the same sizing, so they cannot disagree. No allocation and no state:
// callers can provide explicitly budgeted persistent storage
// (ale_tx_render_host.hpp has the allocating conveniences for host programs).
//
// Shared rendering keeps hosted and embedded stations on the same waveform
// path. Device playback and transmit permission belong to the application.
// =============================================================================

namespace modem::m141
{

// Operator-requested sounding duration. A sounding repeats the whole address chain,
// rounded up to whole repetitions (ale_sounding_repetitions). These values neither
// start a transmission nor grant permission to make one.
inline constexpr std::uint32_t ale_min_sounding_duration_s = 5U;
inline constexpr std::uint32_t ale_max_sounding_duration_s = 60U;
inline constexpr std::uint32_t ale_default_sounding_duration_s = 30U;

// Target duration of an initial call's repeated destination (TO) prefix.
inline constexpr std::uint32_t ale_min_call_scan_duration_s = 5U;
inline constexpr std::uint32_t ale_max_call_scan_duration_s = 60U;
inline constexpr std::uint32_t ale_default_call_scan_duration_s = 30U;

[[nodiscard]] constexpr bool valid_ale_sounding_duration_s(std::uint32_t seconds) noexcept
{
    return seconds >= ale_min_sounding_duration_s && seconds <= ale_max_sounding_duration_s;
}

[[nodiscard]] constexpr bool valid_ale_call_scan_duration_s(std::uint32_t seconds) noexcept
{
    return seconds >= ale_min_call_scan_duration_s && seconds <= ale_max_call_scan_duration_s;
}

// The largest transmission either render can be asked for. A sounding is at most
// ale_max_sounding_duration_s long, rounded up by one address chain. A scanning call
// is its repeated prefix, at most 154 words for the longest call-scan time, plus the
// rest of one frame. These figures only size storage: both renders check the real
// need against the storage they are given.
inline constexpr std::size_t ale_tx_max_scanning_prefix_words = 154U;
inline constexpr std::size_t ale_tx_max_sounding_words = ale_max_sounding_duration_s * 1000U / ale_redundant_word_ms + ale_max_address_words;
inline constexpr std::size_t ale_tx_max_scanning_words = ale_tx_max_scanning_prefix_words + ale_max_frame_words;
inline constexpr std::size_t ale_tx_max_words = ale_tx_max_sounding_words > ale_tx_max_scanning_words ? ale_tx_max_sounding_words : ale_tx_max_scanning_words;
inline constexpr std::size_t ale_tx_max_symbols = ale_tx_max_words * ale_symbols_per_word;
inline constexpr std::size_t ale_tx_max_samples = ale_tx_max_symbols * ale_samples_per_symbol;

// The memory one transmission is rendered in: the audio, and the encoded frame's
// symbols between coding and modulation. Both are the caller's and are never
// resized here.
struct AleTxStorage
{
    std::span<float> samples{};
    std::span<std::uint8_t> symbols{};
};

// How many repetitions of `frame` (a sounding's address chain) fill duration_s,
// rounded up to whole repetitions.
[[nodiscard]] ::modem::common::Result<std::size_t> ale_sounding_repetitions(const Ale2GFrame& frame, std::uint32_t duration_s) noexcept;

// How many samples a render will produce, or why it will not. These apply the same
// limits as the renders and touch no storage.
[[nodiscard]] ::modem::common::Result<std::size_t> ale_playback_sample_count(const Ale2GFrame& frame, std::size_t repetitions = 1U) noexcept;
[[nodiscard]] ::modem::common::Result<std::size_t> ale_scanning_call_sample_count(const Ale2GFrame& frame, std::size_t scanning_words, std::uint32_t duration_s) noexcept;

// The frame repeated `repetitions` times (a manual sounding repeats one complete
// address). On success the result is the number of samples written to the front of
// storage.samples. A length the storage cannot hold is refused with buffer_too_small
// and nothing is written.
[[nodiscard]] ::modem::common::Result<std::size_t> render_ale_playback_into(const Ale2GFrame& frame, std::size_t repetitions, AleTxStorage storage) noexcept;
// A scanning call: the frame's first `scanning_words` words are its repeated TO
// prefix, extended to fill duration_s; the rest of the frame follows unchanged.
[[nodiscard]] ::modem::common::Result<std::size_t> render_ale_scanning_call_into(const Ale2GFrame& frame, std::size_t scanning_words, std::uint32_t duration_s, AleTxStorage storage) noexcept;

} // namespace modem::m141
