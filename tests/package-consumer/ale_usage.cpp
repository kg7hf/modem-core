// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#include "modem/m141/modulation/ale_tx_render.hpp"
#include "modem/m141/rx/receive_stream.hpp"
#include "modem/m141/words/ale_frame.hpp"
#include "modem/m141/words/ale_word.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <span>

namespace
{
// These buffers have static storage so the example does not consume a task stack.
// One three-character TWAS word is repeated eight times to allow acquisition.
constexpr std::size_t repetitions = 8U;
constexpr std::size_t sample_capacity = repetitions * modem::m141::ale_symbols_per_word * modem::m141::ale_samples_per_symbol;
std::array<float, sample_capacity> samples{};
std::array<std::uint8_t, repetitions * modem::m141::ale_symbols_per_word> symbols{};
modem::m141::Ale2GReceiveStream receiver;

class WordSink final : public modem::m141::Ale2GWordSink
{
public:
    void on_word(const modem::m141::Ale2GReceivedWord& word) noexcept override
    {
        ++accepted;
        if (word.word == modem::m141::ale_pack_word(modem::m141::Ale2GWordType::twas, 'A', 'B', 'C'))
        {
            ++matched;
        }
    }

    std::size_t accepted{};
    std::size_t matched{};
};
} // namespace

int main()
{
    using namespace modem::m141;
    Ale2GFrame frame;
    const auto built = ale_build_sounding(frame, Ale2GWordType::twas, "ABC", 1U);
    if (!built.is_ok())
    {
        return 1;
    }

    const auto required = ale_playback_sample_count(frame, repetitions);
    if (!required.has_value() || required.value() > samples.size())
    {
        return 2;
    }

    const auto rendered = render_ale_playback_into(frame, repetitions, {samples, symbols});
    if (!rendered.has_value() || rendered.value() != required.value())
    {
        return 3;
    }

    WordSink sink;
    const auto opened = receiver.open({}, &sink);
    if (!opened.is_ok())
    {
        return 4;
    }

    // A chunk deliberately different from 384 samples exercises stream buffering.
    const std::span<const float> waveform{samples.data(), rendered.value()};
    constexpr std::size_t chunk_samples = 257U;
    for (std::size_t offset = 0U; offset < waveform.size();)
    {
        const auto count = std::min(chunk_samples, waveform.size() - offset);
        receiver.process_audio(waveform.subspan(offset, count));
        offset += count;
    }

    // Acquisition may consume the first words; this is not a word-count benchmark.
    if (sink.matched == 0U || sink.accepted != sink.matched || receiver.statistics().samples_consumed != rendered.value())
    {
        return 5;
    }

    std::printf("ALE loopback: %zu samples, %zu matching accepted words\n", rendered.value(), sink.matched);
    return 0;
}
