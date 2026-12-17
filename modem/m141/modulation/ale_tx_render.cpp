// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#include "modem/m141/modulation/ale_tx_render.hpp"

#include "modem/common/convert.hpp"
#include "modem/m141/modulation/tone_synth.hpp"

#include <algorithm>
#include <cstdint>

namespace modem::m141
{
namespace
{

using ::modem::common::Result;
using ::modem::common::Status;
using ::modem::common::StatusCode;

// The symbols that go before the encoded frame in a scanning call, and the total.
// Both renders and both counters use these, so a count and a render can never
// disagree.
struct ScanningPlan
{
    std::size_t added_symbols{};
    std::size_t total_symbols{};
};

[[nodiscard]] Result<std::size_t> playback_symbols(const Ale2GFrame& frame, std::size_t repetitions) noexcept
{
    if (frame.symbol_count() == 0U)
    {
        return Status{StatusCode::invalid_argument, "Cannot render an empty ALE frame"};
    }

    // Allow the maximum target plus one complete address for rounding up.
    const auto symbols_per_address = frame.symbol_count();
    if (repetitions == 0U || repetitions > ale_tx_max_sounding_words * ale_symbols_per_word / symbols_per_address)
    {
        return Status{StatusCode::invalid_argument, "ALE playback exceeds the sounding duration limit"};
    }
    return symbols_per_address * repetitions;
}

[[nodiscard]] bool has_scanning_prefix(const Ale2GFrame& frame, std::size_t scanning_words) noexcept
{
    const auto words = frame.words();
    return scanning_words != 0U && scanning_words < words.size() && ale_word_type(words.front()) == Ale2GWordType::to &&
           std::ranges::all_of(words.first(scanning_words), [lead = words.front()](auto word) { return word == lead; });
}

[[nodiscard]] Result<ScanningPlan> scanning_plan(const Ale2GFrame& frame, std::size_t scanning_words, std::uint32_t duration_s) noexcept
{
    if (!valid_ale_call_scan_duration_s(duration_s))
    {
        return Status{StatusCode::invalid_argument, "ALE call scan time must be from 5 to 60 seconds"};
    }
    if (!has_scanning_prefix(frame, scanning_words))
    {
        return Status{StatusCode::invalid_argument, "ALE initial call does not have a repeated TO scanning prefix"};
    }

    // Only extend the existing prefix. The validated target has at most 154 words,
    // and the untouched suffix remains bounded by Ale2GFrame.
    const auto target = ale_scanning_call_words(::modem::common::widen<std::size_t>(duration_s) * 1000U);
    const auto added_symbols = (std::max(target, scanning_words) - scanning_words) * ale_symbols_per_word;
    return ScanningPlan{added_symbols, added_symbols + frame.symbol_count()};
}

[[nodiscard]] Status fits(AleTxStorage storage, std::size_t symbols) noexcept
{
    if (symbols > storage.symbols.size() || symbols * ale_samples_per_symbol > storage.samples.size())
    {
        return {StatusCode::buffer_too_small, "ALE transmit waveform is longer than the transmit storage"};
    }
    return Status::success();
}

[[nodiscard]] Result<std::size_t> render_audio(std::span<const std::uint8_t> symbols, std::span<float> samples) noexcept
{
    const auto count = symbols.size() * ale_samples_per_symbol;
    const auto rendered = ale_render_symbols(symbols, ale_default_amplitude, samples.first(count));
    if (!rendered)
    {
        return rendered.error();
    }
    return count;
}

} // namespace

Result<std::size_t> ale_sounding_repetitions(const Ale2GFrame& frame, std::uint32_t duration_s) noexcept
{
    if (!valid_ale_sounding_duration_s(duration_s))
    {
        return Status{StatusCode::invalid_argument, "ALE sounding duration must be from 5 to 60 seconds"};
    }
    const std::size_t address_ms = frame.duration_ms();
    if (address_ms == 0U)
    {
        return Status{StatusCode::invalid_argument, "Cannot render an empty ALE frame"};
    }
    const std::size_t target_ms = ::modem::common::widen<std::size_t>(duration_s) * 1000U;
    return (target_ms + address_ms - 1U) / address_ms;
}

Result<std::size_t> ale_playback_sample_count(const Ale2GFrame& frame, std::size_t repetitions) noexcept
{
    const auto symbols = playback_symbols(frame, repetitions);
    if (!symbols)
    {
        return symbols.error();
    }
    return symbols.value() * ale_samples_per_symbol;
}

Result<std::size_t> ale_scanning_call_sample_count(const Ale2GFrame& frame, std::size_t scanning_words, std::uint32_t duration_s) noexcept
{
    const auto plan = scanning_plan(frame, scanning_words, duration_s);
    if (!plan)
    {
        return plan.error();
    }
    return plan.value().total_symbols * ale_samples_per_symbol;
}

Result<std::size_t> render_ale_playback_into(const Ale2GFrame& frame, std::size_t repetitions, AleTxStorage storage) noexcept
{
    const auto total = playback_symbols(frame, repetitions);
    if (!total)
    {
        return total.error();
    }
    if (const auto room = fits(storage, total.value()); !room.is_ok())
    {
        return room;
    }

    const auto symbols = storage.symbols.first(total.value());
    const auto symbols_per_address = frame.symbol_count();
    const auto address = symbols.first(symbols_per_address);
    const auto encoded = ale_encode_frame(frame, address);
    if (!encoded)
    {
        return encoded.error();
    }

    for (std::size_t repetition = 1U; repetition < repetitions; ++repetition)
    {
        std::ranges::copy(address, symbols.subspan(repetition * symbols_per_address).begin());
    }
    return render_audio(symbols, storage.samples);
}

Result<std::size_t> render_ale_scanning_call_into(const Ale2GFrame& frame, std::size_t scanning_words, std::uint32_t duration_s, AleTxStorage storage) noexcept
{
    const auto plan = scanning_plan(frame, scanning_words, duration_s);
    if (!plan)
    {
        return plan.error();
    }
    if (const auto room = fits(storage, plan.value().total_symbols); !room.is_ok())
    {
        return room;
    }

    const auto symbols = storage.symbols.first(plan.value().total_symbols);
    const auto core_symbols = symbols.subspan(plan.value().added_symbols);
    const auto encoded = ale_encode_frame(frame, core_symbols);
    if (!encoded)
    {
        return encoded.error();
    }
    const auto first_word = core_symbols.first(ale_symbols_per_word);
    for (std::size_t offset = 0U; offset < plan.value().added_symbols; offset += ale_symbols_per_word)
    {
        std::ranges::copy(first_word, symbols.subspan(offset).begin());
    }
    return render_audio(symbols, storage.samples);
}

} // namespace modem::m141
