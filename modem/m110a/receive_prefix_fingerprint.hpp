// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// receive_prefix_fingerprint - the fingerprint of the octets a 75 bps burst's
// adaptive stream delivered before a capture gap.
// =============================================================================
// A host may replay a damaged 75 bps burst from its capture after some octets were
// already forwarded to the DTE. The replay is accepted only when its first octets
// fingerprint to that immutable prefix. The receiver wrapper extends the fingerprint
// as it forwards, the capture routes compute it over a replay: one definition, here,
// unguarded because the wrapper is compiled without the engine. FNV-1a, 64 bits.
// =============================================================================
#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

namespace modem::m110a
{

inline constexpr std::uint64_t fnv1a_offset_basis = 14695981039346656037ULL;
inline constexpr std::uint64_t fnv1a_prime = 1099511628211ULL;

inline constexpr std::uint64_t receive_prefix_fingerprint_seed = fnv1a_offset_basis;

[[nodiscard]] constexpr std::uint64_t extend_receive_prefix_fingerprint(std::uint64_t current, std::uint8_t octet) noexcept
{
    return (current ^ octet) * fnv1a_prime;
}

// The fingerprint of a whole prefix, from the seed.
[[nodiscard]] constexpr std::uint64_t receive_prefix_fingerprint(std::span<const std::uint8_t> prefix) noexcept
{
    auto fingerprint = receive_prefix_fingerprint_seed;
    for (const auto octet : prefix)
    {
        fingerprint = extend_receive_prefix_fingerprint(fingerprint, octet);
    }
    return fingerprint;
}

} // namespace modem::m110a
