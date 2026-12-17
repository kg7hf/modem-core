// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#include "modem/m110a/message_end.hpp"

#include "modem/m110a/body_waveform.hpp"

#include <algorithm>
#include <bit>

namespace modem::m110a
{
namespace
{

using modem::m110a::body_eom_bits;
using modem::m110a::body_eom_word;
using modem::m110a::body_flush_bits;

constexpr std::size_t framing_bits = body_eom_bits + body_flush_bits;
// How far around the latest qualifying start the closest match is sought.
constexpr std::size_t neighbourhood_bits = 2U * body_eom_bits;
// flush_ones_per_hundred_allowed counts per this many bits.
constexpr std::size_t bits_per_hundred = 100U;

std::size_t ones_in(std::span<const std::uint8_t> bits) noexcept
{
    return static_cast<std::size_t>(std::ranges::count_if(bits, [](std::uint8_t bit) { return (bit & 1U) != 0U; }));
}

bool reads_as_zeros(std::size_t ones, std::size_t count) noexcept
{
    return ones * bits_per_hundred <= count * flush_ones_per_hundred_allowed;
}

// The word's distance from the EOM, the 32 bits from first taken most
// significant first, as the transmitter frames it.
std::size_t eom_errors_at(std::span<const std::uint8_t> bits, std::size_t first) noexcept
{
    std::uint32_t word{};
    for (const auto bit : bits.subspan(first, body_eom_bits))
    {
        word = (word << 1U) | (bit & 1U);
    }
    return static_cast<std::size_t>(std::popcount(word ^ body_eom_word));
}

// The start's evidence when it qualifies: the word within maximum_errors, and the
// flush after it reading as zeros over the coder's 144 bits and on to the block
// end. The coder's span keeps a start from borrowing the true word and the zero
// fill after it as its flush: a start more than a word's length early holds the
// whole word (16 ones) in those 144 bits, and by about 56 bits early, with the
// payload bits between, too many to pass. The caller keeps first + framing_bits
// within bits.
std::optional<TolerantMessageEnd> qualify(std::span<const std::uint8_t> bits, std::size_t block_bits, std::size_t first, std::size_t maximum_errors) noexcept
{
    const auto errors = eom_errors_at(bits, first);
    const auto flush_first = first + body_eom_bits;
    const auto flush_end = (first + framing_bits + block_bits - 1U) / block_bits * block_bits;
    if (errors > maximum_errors || flush_end > bits.size() || !flush_follows(bits, flush_first))
    {
        return std::nullopt;
    }
    const auto flush = bits.subspan(flush_first, flush_end - flush_first);
    const auto ones = ones_in(flush);
    if (!reads_as_zeros(ones, flush.size()))
    {
        return std::nullopt;
    }
    return TolerantMessageEnd{first, errors, flush.size(), ones};
}

// The start's distance from what the transmitter sends there: the word's errors
// and the ones in the coder flush right after it, a fixed span so starts compare
// fairly.
std::size_t template_errors(std::span<const std::uint8_t> bits, const TolerantMessageEnd& end) noexcept
{
    return end.eom_errors + ones_in(bits.subspan(end.eom_bit + body_eom_bits, body_flush_bits));
}

} // namespace

bool flush_follows(std::span<const std::uint8_t> bits, std::size_t first) noexcept
{
    constexpr std::size_t minimum_bits = body_flush_bits / 4U;
    if (first >= bits.size() || bits.size() - first < minimum_bits)
    {
        return false;
    }
    const auto flush = bits.subspan(first, std::min(body_flush_bits, bits.size() - first));
    return reads_as_zeros(ones_in(flush), flush.size());
}

std::optional<TolerantMessageEnd> find_tolerant_message_end(std::span<const std::uint8_t> bits, std::size_t block_bits) noexcept
{
    if (block_bits == 0U || bits.size() < framing_bits)
    {
        return std::nullopt;
    }
    // The latest qualifying start: a look-alike earlier in the payload never takes
    // the end.
    const auto final_start = bits.size() - framing_bits;
    std::optional<TolerantMessageEnd> latest;
    for (auto start = final_start + 1U; start-- > 0U && !latest;)
    {
        latest = qualify(bits, block_bits, start, tolerant_eom_maximum_errors);
    }
    if (!latest)
    {
        return std::nullopt;
    }

    // The closest match around it: the latest may be the word shifted against the
    // bits around it, or a start early by up to about 56 bits before a damaged word.
    const auto lowest = latest->eom_bit >= neighbourhood_bits ? latest->eom_bit - neighbourhood_bits : 0U;
    const auto highest = std::min(latest->eom_bit + neighbourhood_bits, final_start);
    std::optional<TolerantMessageEnd> best; // the earlier on a tie
    std::size_t best_errors{};
    for (auto start = lowest; start <= highest; ++start)
    {
        const auto candidate = qualify(bits, block_bits, start, neighbour_eom_maximum_errors);
        if (candidate && (!best || template_errors(bits, *candidate) < best_errors))
        {
            best = candidate;
            best_errors = template_errors(bits, *best);
        }
    }
    return best;
}

} // namespace modem::m110a
