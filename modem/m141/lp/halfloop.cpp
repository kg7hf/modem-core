// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#include "modem/m141/lp/halfloop.hpp"

#include <bit>
#include <cstddef>
#include <span>

// =============================================================================
// halfloop.cpp - HALFLOOP-24 (MIL-STD-188-141D Appendix H/G)
// =============================================================================
// AES with three differences (G.10): the seed is folded into the key schedule (G.10.1.2),
// RotateRows rotates by BITS not bytes (G.10.4.2), and the state is one 3-byte column
// (G.10.4.1) mixed by c(x)=x^2+2x+9 (G.10.4.4). Verified against the standard's worked
// example (G.10.5.3) in the tests.
// =============================================================================

namespace modem::m141
{
namespace
{

// Table G-XIX, HALFLOOP encryption substitution - the AES S-box (FIPS 197). Anchor: the
// standard's own note says byte 0x12 substitutes to 0xC9.
constexpr std::array<std::uint8_t, 256U> s_box = {
    0x63, 0x7C, 0x77, 0x7B, 0xF2, 0x6B, 0x6F, 0xC5, 0x30, 0x01, 0x67, 0x2B, 0xFE, 0xD7, 0xAB, 0x76, 0xCA, 0x82, 0xC9, 0x7D, 0xFA, 0x59, 0x47, 0xF0, 0xAD, 0xD4, 0xA2, 0xAF, 0x9C, 0xA4, 0x72, 0xC0,
    0xB7, 0xFD, 0x93, 0x26, 0x36, 0x3F, 0xF7, 0xCC, 0x34, 0xA5, 0xE5, 0xF1, 0x71, 0xD8, 0x31, 0x15, 0x04, 0xC7, 0x23, 0xC3, 0x18, 0x96, 0x05, 0x9A, 0x07, 0x12, 0x80, 0xE2, 0xEB, 0x27, 0xB2, 0x75,
    0x09, 0x83, 0x2C, 0x1A, 0x1B, 0x6E, 0x5A, 0xA0, 0x52, 0x3B, 0xD6, 0xB3, 0x29, 0xE3, 0x2F, 0x84, 0x53, 0xD1, 0x00, 0xED, 0x20, 0xFC, 0xB1, 0x5B, 0x6A, 0xCB, 0xBE, 0x39, 0x4A, 0x4C, 0x58, 0xCF,
    0xD0, 0xEF, 0xAA, 0xFB, 0x43, 0x4D, 0x33, 0x85, 0x45, 0xF9, 0x02, 0x7F, 0x50, 0x3C, 0x9F, 0xA8, 0x51, 0xA3, 0x40, 0x8F, 0x92, 0x9D, 0x38, 0xF5, 0xBC, 0xB6, 0xDA, 0x21, 0x10, 0xFF, 0xF3, 0xD2,
    0xCD, 0x0C, 0x13, 0xEC, 0x5F, 0x97, 0x44, 0x17, 0xC4, 0xA7, 0x7E, 0x3D, 0x64, 0x5D, 0x19, 0x73, 0x60, 0x81, 0x4F, 0xDC, 0x22, 0x2A, 0x90, 0x88, 0x46, 0xEE, 0xB8, 0x14, 0xDE, 0x5E, 0x0B, 0xDB,
    0xE0, 0x32, 0x3A, 0x0A, 0x49, 0x06, 0x24, 0x5C, 0xC2, 0xD3, 0xAC, 0x62, 0x91, 0x95, 0xE4, 0x79, 0xE7, 0xC8, 0x37, 0x6D, 0x8D, 0xD5, 0x4E, 0xA9, 0x6C, 0x56, 0xF4, 0xEA, 0x65, 0x7A, 0xAE, 0x08,
    0xBA, 0x78, 0x25, 0x2E, 0x1C, 0xA6, 0xB4, 0xC6, 0xE8, 0xDD, 0x74, 0x1F, 0x4B, 0xBD, 0x8B, 0x8A, 0x70, 0x3E, 0xB5, 0x66, 0x48, 0x03, 0xF6, 0x0E, 0x61, 0x35, 0x57, 0xB9, 0x86, 0xC1, 0x1D, 0x9E,
    0xE1, 0xF8, 0x98, 0x11, 0x69, 0xD9, 0x8E, 0x94, 0x9B, 0x1E, 0x87, 0xE9, 0xCE, 0x55, 0x28, 0xDF, 0x8C, 0xA1, 0x89, 0x0D, 0xBF, 0xE6, 0x42, 0x68, 0x41, 0x99, 0x2D, 0x0F, 0xB0, 0x54, 0xBB, 0x16};

// Table G-XX, HALFLOOP decryption substitution - the AES inverse S-box. Anchor: byte 0x12
// substitutes to 0x39.
constexpr std::array<std::uint8_t, 256U> inv_s_box = {
    0x52, 0x09, 0x6A, 0xD5, 0x30, 0x36, 0xA5, 0x38, 0xBF, 0x40, 0xA3, 0x9E, 0x81, 0xF3, 0xD7, 0xFB, 0x7C, 0xE3, 0x39, 0x82, 0x9B, 0x2F, 0xFF, 0x87, 0x34, 0x8E, 0x43, 0x44, 0xC4, 0xDE, 0xE9, 0xCB,
    0x54, 0x7B, 0x94, 0x32, 0xA6, 0xC2, 0x23, 0x3D, 0xEE, 0x4C, 0x95, 0x0B, 0x42, 0xFA, 0xC3, 0x4E, 0x08, 0x2E, 0xA1, 0x66, 0x28, 0xD9, 0x24, 0xB2, 0x76, 0x5B, 0xA2, 0x49, 0x6D, 0x8B, 0xD1, 0x25,
    0x72, 0xF8, 0xF6, 0x64, 0x86, 0x68, 0x98, 0x16, 0xD4, 0xA4, 0x5C, 0xCC, 0x5D, 0x65, 0xB6, 0x92, 0x6C, 0x70, 0x48, 0x50, 0xFD, 0xED, 0xB9, 0xDA, 0x5E, 0x15, 0x46, 0x57, 0xA7, 0x8D, 0x9D, 0x84,
    0x90, 0xD8, 0xAB, 0x00, 0x8C, 0xBC, 0xD3, 0x0A, 0xF7, 0xE4, 0x58, 0x05, 0xB8, 0xB3, 0x45, 0x06, 0xD0, 0x2C, 0x1E, 0x8F, 0xCA, 0x3F, 0x0F, 0x02, 0xC1, 0xAF, 0xBD, 0x03, 0x01, 0x13, 0x8A, 0x6B,
    0x3A, 0x91, 0x11, 0x41, 0x4F, 0x67, 0xDC, 0xEA, 0x97, 0xF2, 0xCF, 0xCE, 0xF0, 0xB4, 0xE6, 0x73, 0x96, 0xAC, 0x74, 0x22, 0xE7, 0xAD, 0x35, 0x85, 0xE2, 0xF9, 0x37, 0xE8, 0x1C, 0x75, 0xDF, 0x6E,
    0x47, 0xF1, 0x1A, 0x71, 0x1D, 0x29, 0xC5, 0x89, 0x6F, 0xB7, 0x62, 0x0E, 0xAA, 0x18, 0xBE, 0x1B, 0xFC, 0x56, 0x3E, 0x4B, 0xC6, 0xD2, 0x79, 0x20, 0x9A, 0xDB, 0xC0, 0xFE, 0x78, 0xCD, 0x5A, 0xF4,
    0x1F, 0xDD, 0xA8, 0x33, 0x88, 0x07, 0xC7, 0x31, 0xB1, 0x12, 0x10, 0x59, 0x27, 0x80, 0xEC, 0x5F, 0x60, 0x51, 0x7F, 0xA9, 0x19, 0xB5, 0x4A, 0x0D, 0x2D, 0xE5, 0x7A, 0x9F, 0x93, 0xC9, 0x9C, 0xEF,
    0xA0, 0xE0, 0x3B, 0x4D, 0xAE, 0x2A, 0xF5, 0xB0, 0xC8, 0xEB, 0xBB, 0x3C, 0x83, 0x53, 0x99, 0x61, 0x17, 0x2B, 0x04, 0x7E, 0xBA, 0x77, 0xD6, 0x26, 0xE1, 0x69, 0x14, 0x63, 0x55, 0x21, 0x0C, 0x7D};

// AES round constants (G.10.1.2). Index 0 is unused (expansion starts at word Nk=4).
constexpr std::array<std::uint8_t, 11U> rcon = {0x8D, 0x01, 0x02, 0x04, 0x08, 0x10, 0x20, 0x40, 0x80, 0x1B, 0x36};

// GF(2^8) multiply in the AES field (x^8 + x^4 + x^3 + x + 1 = 0x11B).
[[nodiscard]] constexpr std::uint8_t gf_mul(std::uint8_t a, std::uint8_t b) noexcept
{
    std::uint8_t product = 0U;

    for (std::uint32_t bit = 0U; bit < 8U; ++bit)
    {
        if ((b & 0x01U) != 0U)
        {
            product = product ^ a;
        }

        const bool high = (a & 0x80U) != 0U;
        a = (a & 0x7FU) * 2U; // x * a: the top bit leaves the byte, and `high` reduces it below

        if (high)
        {
            a = a ^ 0x1BU;
        }

        b = b >> 1U;
    }

    return product;
}

// Rotate an 8-bit value left by `count` bit positions (count taken modulo 8).
[[nodiscard]] constexpr std::uint8_t rotl8(std::uint8_t value, int count) noexcept
{
    return std::rotl(value, count);
}

// The eleven 3-byte round keys for HALFLOOP-24: the AES-128 key schedule with the seed folded
// into the first two words (G.10.1.2), the 4-byte word stream repacked into 3-byte round keys.
struct RoundKeys
{
    std::array<std::uint8_t, 33U> byte{}; // 11 round keys x 3 bytes (Nb=1, Nr+1=11)
};

[[nodiscard]] RoundKeys expand(const Ale2GHalfloopKey& key, const Ale2GHalfloopSeed& seed) noexcept
{
    // The AES-128 expanded key as a byte stream. 44 four-byte words (176 bytes) is the full AES
    // schedule and more than the 33 bytes the -24 round keys need.
    std::array<std::uint8_t, 176U> words{};

    // w[0..3]: the key, with the 64-bit seed XORed into the first two words (G.10.1.2).
    for (std::size_t index = 0U; index < ale_halfloop_key_bytes; ++index)
    {
        const std::uint8_t seed_byte = (index < ale_halfloop_seed_bytes) ? seed[index] : 0U;
        words[index] = key[index] ^ seed_byte;
    }

    for (std::size_t index = ale_halfloop_key_bytes; index < words.size(); index += 4U)
    {
        std::array<std::uint8_t, 4U> temp = {words[index - 4U], words[index - 3U], words[index - 2U], words[index - 1U]};
        const std::size_t word_index = index / 4U;

        if ((word_index % 4U) == 0U)
        {
            // RotWord then SubWord then XOR the round constant into the first byte.
            const std::uint8_t first = temp[0];
            temp[0] = s_box[temp[1]] ^ rcon[word_index / 4U];
            temp[1] = s_box[temp[2]];
            temp[2] = s_box[temp[3]];
            temp[3] = s_box[first];
        }

        // w[i] = w[i - Nk] XOR temp, and Nk = 4 WORDS = 16 bytes back (temp already holds w[i-1]).
        for (std::size_t offset = 0U; offset < 4U; ++offset)
        {
            words[index + offset] = words[index - 16U + offset] ^ temp[offset];
        }
    }

    // Repack the byte stream into 3-byte round keys (G.10.1.2, "repacked into 3-byte words").
    RoundKeys keys{};

    for (std::size_t index = 0U; index < keys.byte.size(); ++index)
    {
        keys.byte[index] = words[index];
    }

    return keys;
}

// Round key r of the schedule: bytes 3r, 3r+1 and 3r+2.
constexpr std::span<const std::uint8_t, 3U> round_key(const RoundKeys& keys, std::size_t round) noexcept
{
    return std::span<const std::uint8_t>{keys.byte}.subspan(3U * round).first<3U>();
}

constexpr void add_round_key(std::array<std::uint8_t, 3U>& state, std::span<const std::uint8_t, 3U> round_key) noexcept
{
    state[0] = state[0] ^ round_key[0];
    state[1] = state[1] ^ round_key[1];
    state[2] = state[2] ^ round_key[2];
}

// MixColumns-24 (G.10.4.4): the 3-byte column times c(x)=x^2+2x+9 over GF(2^8) - the
// circulant [[9,1,2],[2,9,1],[1,2,9]].
constexpr void mix_columns(std::array<std::uint8_t, 3U>& state) noexcept
{
    const std::uint8_t a0 = state[0];
    const std::uint8_t a1 = state[1];
    const std::uint8_t a2 = state[2];
    state[0] = gf_mul(9U, a0) ^ gf_mul(1U, a1) ^ gf_mul(2U, a2);
    state[1] = gf_mul(2U, a0) ^ gf_mul(9U, a1) ^ gf_mul(1U, a2);
    state[2] = gf_mul(1U, a0) ^ gf_mul(2U, a1) ^ gf_mul(9U, a2);
}

// InvMixColumns-24 (G.10.4.5): the inverse, c^-1(x)=8x^2+39x+6 - circulant [[6,8,39],[39,6,8],[8,39,6]].
constexpr void inv_mix_columns(std::array<std::uint8_t, 3U>& state) noexcept
{
    const std::uint8_t a0 = state[0];
    const std::uint8_t a1 = state[1];
    const std::uint8_t a2 = state[2];
    state[0] = gf_mul(6U, a0) ^ gf_mul(8U, a1) ^ gf_mul(39U, a2);
    state[1] = gf_mul(39U, a0) ^ gf_mul(6U, a1) ^ gf_mul(8U, a2);
    state[2] = gf_mul(8U, a0) ^ gf_mul(39U, a1) ^ gf_mul(6U, a2);
}

[[nodiscard]] constexpr std::array<std::uint8_t, 3U> to_state(std::uint32_t block) noexcept
{
    std::array<std::uint8_t, 3U> state{};
    state[0] = (block >> 16U) & 0xFFU;
    state[1] = (block >> 8U) & 0xFFU;
    state[2] = block & 0xFFU;
    return state;
}

[[nodiscard]] constexpr std::uint32_t from_state(const std::array<std::uint8_t, 3U>& state) noexcept
{
    std::uint32_t block = state[0];
    block = (block << 8U) | state[1];
    block = (block << 8U) | state[2];
    return block;
}

constexpr std::uint32_t halfloop_rounds = 10U; // Nr (G.9.3)

} // namespace

std::uint32_t ale_halfloop24_encrypt(std::uint32_t block, const Ale2GHalfloopKey& key, const Ale2GHalfloopSeed& seed) noexcept
{
    const RoundKeys keys = expand(key, seed);
    std::array<std::uint8_t, 3U> state = to_state(block);

    add_round_key(state, round_key(keys, 0U));

    for (std::uint32_t round = 1U; round < halfloop_rounds; ++round)
    {
        for (std::uint8_t& byte : state)
        {
            byte = s_box[byte];
        }

        state[1] = rotl8(state[1], 6); // RotateRows-24 (G.10.4.2)
        state[2] = rotl8(state[2], 12);

        mix_columns(state);
        add_round_key(state, round_key(keys, round));
    }

    for (std::uint8_t& byte : state)
    {
        byte = s_box[byte];
    }

    state[1] = rotl8(state[1], 6);
    state[2] = rotl8(state[2], 12);
    add_round_key(state, round_key(keys, halfloop_rounds));

    return from_state(state);
}

std::uint32_t ale_halfloop24_decrypt(std::uint32_t block, const Ale2GHalfloopKey& key, const Ale2GHalfloopSeed& seed) noexcept
{
    const RoundKeys keys = expand(key, seed);
    std::array<std::uint8_t, 3U> state = to_state(block);

    add_round_key(state, round_key(keys, halfloop_rounds));

    for (std::uint32_t round = halfloop_rounds - 1U; round > 0U; --round)
    {
        state[1] = rotl8(state[1], 2); // InvRotateRows-24: rotate right 6/12 == left 2/4
        state[2] = rotl8(state[2], 4);

        for (std::uint8_t& byte : state)
        {
            byte = inv_s_box[byte];
        }

        add_round_key(state, round_key(keys, round));
        inv_mix_columns(state);
    }

    state[1] = rotl8(state[1], 2);
    state[2] = rotl8(state[2], 4);

    for (std::uint8_t& byte : state)
    {
        byte = inv_s_box[byte];
    }

    add_round_key(state, round_key(keys, 0U));

    return from_state(state);
}

} // namespace modem::m141
