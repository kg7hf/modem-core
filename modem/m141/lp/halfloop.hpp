// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

// =============================================================================
// halfloop.hpp - HALFLOOP-24 linking-protection cipher (MIL-STD-188-141D Appendix H/G)
// =============================================================================
// Linking protection (LP) authenticates ALE link-setup transmissions by ENCRYPTING each
// word before transmission - authentication, not confidentiality (G.8.1). A receiver that
// decrypts with the wrong key gets an unintelligible word and ignores it. For 2G ALE the
// cipher is HALFLOOP-24 (G.9.2.3): it encrypts the 24-bit ALE word in place.
//
// HALFLOOP is derived from AES (FIPS 197) and specified in the standard's Appendix H:
//   - 128-bit key (Nk=4), 64-bit seed (Ns=2), ten rounds (Nr=10).
//   - The AES S-box (Table G-XIX) and its inverse (Table G-XX).
//   - Key schedule = the AES-128 expansion, but with the 64-bit seed XORed into the first
//     two key words before expansion (G.10.1.2); the 4-byte words are then repacked as a
//     byte stream into 3-byte round keys for the -24 variant.
//   - HALFLOOP-24 (G.10.4): a 1-column, 3-row state (the 3 bytes of the ALE word, MSB
//     first). RotateRows rotates row 1 left 6 bits and row 2 left 12 (== 4) bits;
//     MixColumns multiplies the 3-byte column by c(x)=x^2+2x+9 over GF(2^8) - the circulant
//     [[9,1,2],[2,9,1],[1,2,9]]. Encryption differs from AES only in these bit-level row
//     rotations and the 3-byte column.
//
// This is checked against the standard's own worked example (G.10.5.3): key 2b7e1516..., seed
// 543bd880 00017550, plaintext 01 02 03 -> ciphertext f2 8c 1e, with the intermediate
// states checked step by step. The LP framing (seed derivation from time-of-day and word
// number, the AL application levels, which words are protected) is Appendix B and lives
// separately; this header is the cipher only.
// =============================================================================

namespace modem::m141
{

// A HALFLOOP key is 128 bits (G.9.1.1) and a seed is 64 bits (G.9.1.2), most-significant
// byte first.
inline constexpr std::size_t ale_halfloop_key_bytes = 16U;
inline constexpr std::size_t ale_halfloop_seed_bytes = 8U;

using Ale2GHalfloopKey = std::array<std::uint8_t, ale_halfloop_key_bytes>;
using Ale2GHalfloopSeed = std::array<std::uint8_t, ale_halfloop_seed_bytes>;

// Encrypt / decrypt one 24-bit block (the low 24 bits of `block`; higher bits ignored) with
// HALFLOOP-24. Decrypt inverts encrypt for the same key and seed. Pure and allocation-free.
[[nodiscard]] std::uint32_t ale_halfloop24_encrypt(std::uint32_t block, const Ale2GHalfloopKey& key, const Ale2GHalfloopSeed& seed) noexcept;
[[nodiscard]] std::uint32_t ale_halfloop24_decrypt(std::uint32_t block, const Ale2GHalfloopKey& key, const Ale2GHalfloopSeed& seed) noexcept;

} // namespace modem::m141
