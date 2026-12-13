// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#include "modem/m110a/coded_mismatch.hpp"

#include "modem/common/fec/convolutional_k7.hpp"

#include <algorithm>

namespace modem::m110a
{

float WindowQuality::fraction() const noexcept
{
    return compared == 0U ? 0.0F : static_cast<float>(mismatches) / static_cast<float>(compared);
}

WindowQuality coded_mismatch(std::span<const std::uint8_t> decoded_bits, std::span<const float> rate_half_soft, std::size_t first_bit, std::size_t last_bit) noexcept
{
    WindowQuality quality{};
    const auto end = std::min({last_bit, decoded_bits.size(), rate_half_soft.size() / 2U});
    ::modem::common::ConvolutionalEncoderK7 encoder{};

    for (std::size_t bit = 0U; bit < end; ++bit)
    {
        const auto pair = encoder.push(static_cast<std::uint8_t>(decoded_bits[bit] & 1U));

        if (bit < first_bit)
        {
            continue;
        }

        quality.add(pair.t1, rate_half_soft[2U * bit]);
        quality.add(pair.t2, rate_half_soft[(2U * bit) + 1U]);
    }

    return quality;
}

} // namespace modem::m110a
