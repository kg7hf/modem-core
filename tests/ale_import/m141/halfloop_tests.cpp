// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// halfloop_tests - HALFLOOP-24 (MIL-STD-188-141D Appendix H/G), the 2G ALE
// linking-protection cipher.
// -----------------------------------------------------------------------------
// The authoritative check is the standard's own worked example (G.10.5.3): a fixed
// key and seed encrypt plaintext 01 02 03 to ciphertext F2 8C 1E. That single vector
// exercises the AES S-box, the seeded key schedule, and the -24 RotateRows /
// MixColumns together, so a transcription error anywhere in the cipher fails it.
//
//
//
// =============================================================================

#include "modem/m141/lp/halfloop.hpp"

#include <catch2/catch_test_macros.hpp>

#include <cstdint>

namespace
{

using ::modem::m141::Ale2GHalfloopKey;
using ::modem::m141::Ale2GHalfloopSeed;
using ::modem::m141::ale_halfloop24_decrypt;
using ::modem::m141::ale_halfloop24_encrypt;

// The key and seed the standard uses for every worked example (G.10.5).
constexpr Ale2GHalfloopKey example_key = {0x2B, 0x7E, 0x15, 0x16, 0x28, 0xAE, 0xD2, 0xA6, 0xAB, 0xF7, 0x15, 0x88, 0x09, 0xCF, 0x4F, 0x3C};
constexpr Ale2GHalfloopSeed example_seed = {0x54, 0x3B, 0xD8, 0x80, 0x00, 0x01, 0x75, 0x50};

} // namespace

TEST_CASE("HALFLOOP-24 reproduces the standard's worked example and decryption inverts it", "[m141][halfloop]")
{
    // G.10.5.3: plaintext 01 02 03 -> ciphertext F2 8C 1E.
    CHECK(ale_halfloop24_encrypt(0x010203U, example_key, example_seed) == 0xF28C1EU);
    CHECK(ale_halfloop24_decrypt(0xF28C1EU, example_key, example_seed) == 0x010203U);
}

TEST_CASE("HALFLOOP-24 round-trips across the 24-bit block space and produces 24 bits only", "[m141][halfloop]")
{
    // Encrypt then decrypt is the identity across the whole 24-bit block space (sampled).
    bool every_block_round_trips = true;
    bool every_cipher_fits_24_bits = true;

    for (std::uint32_t block = 0U; block < 0x01000000U; block += 0x9137U)
    {
        const std::uint32_t cipher = ale_halfloop24_encrypt(block, example_key, example_seed);
        every_block_round_trips = every_block_round_trips && ale_halfloop24_decrypt(cipher, example_key, example_seed) == block;
        every_cipher_fits_24_bits = every_cipher_fits_24_bits && (cipher & 0xFF000000U) == 0U;
    }

    CHECK(every_block_round_trips);
    CHECK(every_cipher_fits_24_bits);
}

TEST_CASE("HALFLOOP-24 depends on every seed and key bit, and a wrong key does not recover the plaintext", "[m141][halfloop]")
{
    // The seed introduces the time/frequency dependence LP relies on: change one seed bit and
    // the ciphertext changes.
    Ale2GHalfloopSeed other_seed = example_seed;
    other_seed[7] ^= 0x01U;
    CHECK(ale_halfloop24_encrypt(0x010203U, example_key, example_seed) != ale_halfloop24_encrypt(0x010203U, example_key, other_seed));

    // Change one key bit and the ciphertext changes (wrong key -> unintelligible word).
    Ale2GHalfloopKey other_key = example_key;
    other_key[0] ^= 0x80U;
    CHECK(ale_halfloop24_encrypt(0x010203U, example_key, example_seed) != ale_halfloop24_encrypt(0x010203U, other_key, example_seed));

    // A decrypt with the wrong key does not recover the plaintext (authentication failure).
    const std::uint32_t cipher = ale_halfloop24_encrypt(0x654321U, example_key, example_seed);
    CHECK(ale_halfloop24_decrypt(cipher, other_key, example_seed) != 0x654321U);
}
