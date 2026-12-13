// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// message_end - where a decoded burst's message ends, read from its own bits.
// =============================================================================
// The transmitter closes a message with the 32-bit EOM word, then flush bits set
// to zero: 144 for the coder and as many more as complete the interleaver block
// holding the last coder flush bit (MIL-STD-188-110B 5.3.2.3.2; the core frames
// it in append_body_eom_and_flush). The turbo worker stops a burst's payload at
// the exact EOM word followed by that flush. A decode
// whose EOM word itself took bit errors kept its final block whole, delivering
// the EOM, the flush and the fill as payload. This
// unit (moved into the core by) reads both from the decoded bits, free of the worker's threads and
// buffers so the tests can pin it.
// =============================================================================
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace modem::m110a
{

// The share of ones a span of decoded flush bits may hold and still read as the
// transmitter's zeros: room for the decode's own errors.
inline constexpr std::size_t flush_ones_per_hundred_allowed = 20U;

// Whether the decoded bits from first on read as the transmitter's coder flush:
// the 144 zeros after the EOM word, judged over what the bits hold of them (at
// least a quarter).
[[nodiscard]] bool flush_follows(std::span<const std::uint8_t> bits, std::size_t first) noexcept;

// How many of the EOM word's 32 bits may be wrong where a message end is first
// found. A decode's zeros differ from the word in 16 bits (half of it is ones),
// so a long zero fill read with a few percent of errors stays clear of it.
inline constexpr std::size_t tolerant_eom_maximum_errors = 8U;
// How many may be wrong at a start near one found: the true word, damaged
// further than the first start found beside it.
inline constexpr std::size_t neighbour_eom_maximum_errors = 12U;

// An EOM word accepted with bit errors, and the evidence for it.
struct TolerantMessageEnd
{
    std::size_t eom_bit{};    // the word's first bit: the message ends here
    std::size_t eom_errors{}; // the word's Hamming distance from body_eom_word
    std::size_t flush_bits{}; // the bits read as flush, from the word's end to the block end
    std::size_t flush_ones{};
};

// The end of the message in decoded bits whose first bit starts an interleaver
// block of block_bits information bits, for a burst that ended without an exact
// EOM. A start qualifies when the word there is within
// tolerant_eom_maximum_errors of the EOM and the flush after it reads as zeros,
// over the coder's 144 bits and on to the end of the block holding the last of
// them, inside bits; coin-flip bits pass that about once in 10^13 starts. The
// latest qualifying start bounds the search, so a look-alike earlier in the
// payload never takes the end. Around it, within two words' length, the end is
// the start closest to what the transmitter sends there (the EOM word and the
// 144 coder flush zeros), the word within neighbour_eom_maximum_errors, the
// earlier on a tie: the latest may be the word shifted against the bits around
// it (three bits on, against the zeros after it, it differs in only seven bits)
// or a start just before a damaged word. A word damaged in more than about six
// bits can match a shift of itself as well as its own position, so the end may
// land a few bits off (pinned within a word's length); past
// tolerant_eom_maximum_errors it is mostly not found. nullopt when no start
// qualifies.
[[nodiscard]] std::optional<TolerantMessageEnd> find_tolerant_message_end(std::span<const std::uint8_t> bits, std::size_t block_bits) noexcept;

} // namespace modem::m110a
