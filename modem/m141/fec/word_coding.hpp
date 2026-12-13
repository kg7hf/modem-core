// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

/*
================================================================================
Waveform Mage / MIL-STD-188-141D 2G ALE Coding Teaching Notes
File: word_coding.hpp
================================================================================

50,000 foot view
----------------
Everything between a 24-bit ALE word and the 49 tribit symbols actually sent,
and the exact inverse. This implements MIL-STD-188-141D A.5.2.2.3-.4
(printed pp.62-65).

Transmit:

    24-bit word
      -> split  A = word >> 12 (W1..W12),  B = word & 0xFFF (W13..W24)
      -> Golay  wordA = golay(A);  wordB = golay(B) with its 12 CHECK BITS
                INVERTED
      -> interleave  A1 B1 A2 B2 ... A24 B24                      (48 bits)
      -> stuff  append S49 = 0                                    (49 bits)
      -> redundancy  send the 49-bit frame THREE times            (147 bits)

MSB (A1) first throughout; symbol i is frame-stream bits 3i, 3i+1 and 3i+2, MSB
first.  Receive runs the chain backwards: a bit-by-bit 2/3 MAJORITY VOTE across
the three copies, de-interleave (even bits rebuild A, odd bits rebuild B),
re-invert B's check bits, then Golay-decode both halves.  Two diagnostics come
back for the LQA layer - the per-half corrected error counts, and the number of
non-unanimous votes, which is the coarse BER estimate A.5.2.2.4 calls for.

The arithmetic here is not incidental; it shapes the file.  A 49-bit frame is
16-1/3 tribits - deliberately NOT a whole number - so that three copies are 147
bits, which IS a whole 49 tribits, landing exactly on Trw = 392 ms.  The
standard buys itself an integral word duration and pays for it in one place: 49
is not a multiple of 3, so a COPY BOUNDARY FALLS INSIDE A SYMBOL.  Symbols 16
and 32 each straddle the join between two copies.  That is why combining the
copies has to happen on the flattened bit stream and never symbol-wise - a
receiver that votes symbol against symbol is wrong in the same two places in
every word.

5th-grade version
-----------------
You have to shout a short code across a windy field.  The wind swallows whole
runs of sound, so shouting it once is hopeless.

Two habits save you.  First, you add spare letters to the code, chosen so that
if a few letters arrive wrong the listener can work out what they must have
been; the spares do the repairing, not you.  Second, you alternate the letters
of the code's two halves - first-half letter, second-half letter, first-half
letter - so a gust that eats a run of sound takes a little from each half
rather than destroying one of them outright.  Then you shout the whole thing
over again, a few times.

The listener lines the copies up and, letter by letter, keeps whatever most of
the copies said.  Then the spare letters clean up whatever is left.  Neither
habit alone is enough: gusts land in different places in different copies, which
is what lining them up fixes, and scattered single mistakes survive the lining
up, which is what the spares fix.

The awkward part is that the shouting does not divide evenly into breaths.  You
take a breath every so many letters, and the place where one copy ends and the
next begins falls in the MIDDLE of a breath rather than between two of them.  So
the listener has to line the copies up by letter and not by breath.  A listener
who matches breath against breath gets it wrong in the same two places, every
single time.

Why this file exists
--------------------
This is the only part of 2G ALE that is pure arithmetic on a 24-bit integer - no
audio, no timing, no state, nothing to acquire.  The transmitter and the
receiver both need it and must agree bit for bit, so it belongs to neither of
them.

It is a file of its own rather than a pair of helpers inside the modulator
because the intermediate stages are wanted BY NAME.  The soft decoder works on
the flattened bit stream, the interop tests compare against a codeword, and
several of the mined standards facts are asserted against the 49-bit frame
rather than against the symbols.  Exposing every stage as a field of one struct
lets all of those check a stage at a time instead of re-deriving the chain, and
leaves exactly one implementation of it to keep correct.

Important design choices
------------------------
1. Every transmit stage is exposed, not just the result.
   Ale2GEncodedWord keeps the two Golay codewords, the 49-bit frame (index 0 =
   first on air = A1) and the 49 tribit symbols (index 0 = first on air).  A
   failure can then be localised to a stage rather than to "the encoder".

2. Copies are combined on the FLATTENED bit stream.
   This is forced by the 16-1/3 arithmetic above, not chosen for convenience.
   The receive path expands the 49 tribits back into a 147-bit stream and votes
   bit index against bit index, because a copy boundary lands mid-symbol at
   symbols 16 and 32 and a symbol-wise vote would mix two copies' bits in
   exactly those positions.

3. Defence in depth: vote first, then Golay.
   The majority vote fixes burst hits, which land in different places in
   different copies.  The Golay corrects up to 3 residual errors per half-word,
   which is what scattered single errors surviving the vote look like.  Both are
   applied, and neither substitutes for the other.

4. Two diagnostics come back for the LQA layer.
   The per-half corrected error counts, and the number of non-unanimous votes
   over the 48 coded bits - the coarse BER estimate the standard asks for in
   A.5.2.2.4.  Both are free by-products of decoding, and are lost forever if
   they are not captured here.

5. Fixed-extent spans, and no geometry re-derived locally.
   ale_decode_word takes a span of exactly ale_symbols_per_word, so a
   wrong-sized buffer is a compile error rather than a run-time check.  The
   frame geometry itself belongs to profiles/ale_2g_profile.hpp, which also
   carries the compile-time invariants relating its constants.

6. Bounded and allocation-free.
   Fixed-extent std::span and std::array only, no heap and no statics - safe on
   the embedded targets, and re-entrant.
================================================================================
*/

#include "modem/m141/profiles/ale_2g_profile.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace modem::m141
{

// The frame geometry this file works in - ale_coded_bit_count, ale_frame_bit_count,
// ale_stuff_bit_value, ale_redundancy, ale_bits_per_symbol and ale_symbols_per_word -
// belongs to the facts authority, profiles/ale_2g_profile.hpp (included above), which
// also carries the compile-time invariants relating them. Nothing is re-derived here.

// Every transmit stage, kept visible: the two Golay codewords, the 49-bit frame
// (index 0 = first on air = A1), and the 49 tribit symbols (index 0 = first on air).
struct Ale2GEncodedWord
{
    std::uint32_t word_a{};                                   // Golay codeword of the high half, as transmitted
    std::uint32_t word_b{};                                   // Golay codeword of the low half, CHECK BITS INVERTED, as transmitted
    std::array<std::uint8_t, ale_frame_bit_count> frame{};    // one bit (0/1) per entry
    std::array<std::uint8_t, ale_symbols_per_word> symbols{}; // tribit values 0..7
};

// 24-bit basic word -> the redundant on-air symbol sequence, with every stage exposed.
[[nodiscard]] Ale2GEncodedWord ale_encode_word(std::uint32_t word24) noexcept;

struct Ale2GDecodedWord
{
    std::uint32_t word{};              // the recovered 24-bit basic word
    std::uint8_t errors_a{};           // Golay-corrected errors in half A (0..3; 4 = uncorrectable)
    std::uint8_t errors_b{};           // same for half B
    std::uint8_t vote_disagreements{}; // non-unanimous 2/3 votes over the 48 coded bits - coarse BER for LQA
    bool valid{};                      // both halves were correctable
};

// The inverse of ale_encode_word: 49 received tribit symbols -> the basic word.
// A fixed-extent span so a wrong-sized buffer is a compile error, not a run-time check.
[[nodiscard]] Ale2GDecodedWord ale_decode_word(std::span<const std::uint8_t, ale_symbols_per_word> symbols) noexcept;

} // namespace modem::m141
