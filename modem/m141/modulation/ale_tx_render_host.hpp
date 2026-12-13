// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once
#include "modem/common/status.hpp"

#include "modem/m141/modulation/ale_tx_render.hpp"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <vector>

// =============================================================================
// ale_tx_render_host.hpp - host-only conveniences over ale_tx_render.hpp
// =============================================================================
// HOST ONLY: everything here allocates, bounded by ale_tx_max_samples, and an
// embedded image never includes it (it hands the renders a static block).
//
//   AleHostTxStorage      one heap block, taken once, large enough for the longest
//                         transmission the renders accept; never resized
//   render_ale_playback,  each sizes a vector from the counting function, then calls
//   render_ale_scanning_call   the span render, so the samples are those a station
//                         transmits
//
// Hosted callers use these allocating wrappers; embedded integrations can
// supply their own bounded spans to the shared renderer.
// =============================================================================

namespace modem::m141
{

class AleHostTxStorage final
{
public:
    // The samples are left uninitialized on purpose: a render writes every sample it
    // later reads.
    AleHostTxStorage() : mSamples{std::make_unique_for_overwrite<float[]>(ale_tx_max_samples)}, mSymbols{std::make_unique_for_overwrite<std::uint8_t[]>(ale_tx_max_symbols)} {}

    AleHostTxStorage(const AleHostTxStorage&) = delete;
    AleHostTxStorage& operator=(const AleHostTxStorage&) = delete;

    // Valid while this object lives.
    [[nodiscard]] AleTxStorage view() noexcept { return {std::span<float>{mSamples.get(), ale_tx_max_samples}, std::span<std::uint8_t>{mSymbols.get(), ale_tx_max_symbols}}; }

private:
    std::unique_ptr<float[]> mSamples;
    std::unique_ptr<std::uint8_t[]> mSymbols;
};

namespace detail
{

template <typename Render> [[nodiscard]] ::modem::common::Result<std::vector<float>> render_to_vector(::modem::common::Result<std::size_t> count, Render&& render)
{
    if (!count)
    {
        return count.error();
    }
    std::vector<float> samples(count.value());
    // The symbol scratch the render needs, sized from the sample count.
    std::vector<std::uint8_t> symbols(count.value() / ale_samples_per_symbol);
    const auto rendered = render(AleTxStorage{samples, symbols});
    if (!rendered)
    {
        return rendered.error();
    }
    return samples;
}

} // namespace detail

[[nodiscard]] inline ::modem::common::Result<std::vector<float>> render_ale_playback(const Ale2GFrame& frame, std::size_t repetitions = 1U)
{
    return detail::render_to_vector(ale_playback_sample_count(frame, repetitions), [&](AleTxStorage storage) { return render_ale_playback_into(frame, repetitions, storage); });
}

[[nodiscard]] inline ::modem::common::Result<std::vector<float>> render_ale_scanning_call(const Ale2GFrame& frame, std::size_t scanning_words, std::uint32_t duration_s)
{
    return detail::render_to_vector(ale_scanning_call_sample_count(frame, scanning_words, duration_s),
                                    [&](AleTxStorage storage) { return render_ale_scanning_call_into(frame, scanning_words, duration_s, storage); });
}

} // namespace modem::m141
