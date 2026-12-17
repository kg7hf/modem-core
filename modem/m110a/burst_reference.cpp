// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// burst_reference - see burst_reference.hpp.
#include "modem/m110a/burst_reference.hpp"

#include "modem/common/bits.hpp"
#include "modem/m110a/transmitter.hpp"

#include <algorithm>

namespace modem::m110a
{

using ::modem::common::BitSpan;
using ::modem::common::IQSample;
using ::modem::common::MutableBitSpan;
using ::modem::common::Result;
using ::modem::common::Status;
using ::modem::common::StatusCode;

namespace
{

constexpr std::size_t bits_per_octet = 8U;

// The octets enter least-significant bit first, as the DTE delivers them, then the EOM
// and the flush are appended and the last block padded (the transmitter's framing).
[[nodiscard]] Status frame_octets(std::span<const std::uint8_t> octets, const BodyTransmissionPlan& plan, std::vector<std::uint8_t>& framed) noexcept
{
    framed.assign(plan.framed_bits, 0U);
    std::size_t bit_index = 0U;

    for (const auto octet : octets)
    {
        for (unsigned bit = 0U; bit < bits_per_octet; ++bit)
        {
            framed[bit_index++] = ::modem::common::bit_at(octet, bit);
        }
    }

    const auto framed_result = append_body_eom_and_flush(BitSpan{framed}.first(plan.payload_bits), plan.block.information_bits, MutableBitSpan{framed});

    if (!framed_result)
    {
        return framed_result.error();
    }

    if (framed_result.value() != plan.framed_bits)
    {
        return Status{StatusCode::internal_error, "burst reference framing count mismatch"};
    }

    return Status::success();
}

// The framed bits encoded block by block through one continuous encoder state.
[[nodiscard]] Status encode_blocks(const BodyTransmissionPlan& plan, BurstReferenceScratch& scratch) noexcept
{
    scratch.coded.assign(plan.block.coded_bits, 0U);
    scratch.interleaver_matrix.assign(plan.block.coded_bits, 0U);
    scratch.interleaved.assign(plan.block.coded_bits, 0U);
    scratch.tribits.assign(plan.body_blocks * plan.block.transmitted_symbols, 0U);
    BodyEncodeState encode_state{};

    for (std::size_t block = 0U; block < plan.body_blocks; ++block)
    {
        const auto information = BitSpan{scratch.framed}.subspan(block * plan.block.information_bits, plan.block.information_bits);
        const auto output = MutableBitSpan{scratch.tribits}.subspan(block * plan.block.transmitted_symbols, plan.block.transmitted_symbols);
        const auto status = encode_body_block(information, plan.block, {scratch.coded, scratch.interleaver_matrix, scratch.interleaved}, output, encode_state);

        if (!status.is_ok())
        {
            return status;
        }
    }

    return Status::success();
}

// The probe mask: every frame is the unknown data symbols and then the known probe
// (body_waveform.cpp's frame layout). A mode without probes leaves the mask clear.
void mark_probes(const BodyTransmissionPlan& plan, BurstReference& reference) noexcept
{
    reference.known.assign(reference.symbols.size(), 0U);
    reference.known_symbols = 0U;

    if (plan.block.known_symbols_per_probe == 0U || plan.block.unknown_symbols_per_probe == 0U)
    {
        return;
    }

    const auto frames = plan.block.data_channel_symbols / plan.block.unknown_symbols_per_probe;

    for (std::size_t block = 0U; block < plan.body_blocks; ++block)
    {
        for (std::size_t frame = 0U; frame < frames; ++frame)
        {
            const auto probe_start = block * plan.block.transmitted_symbols + frame * plan.block.frame_symbols() + plan.block.unknown_symbols_per_probe;

            for (std::size_t symbol = 0U; symbol < plan.block.known_symbols_per_probe; ++symbol)
            {
                reference.known[probe_start + symbol] = 1U;
                ++reference.known_symbols;
            }
        }
    }
}

} // namespace

Status make_burst_reference(BodyMode mode, std::span<const std::uint8_t> octets, BurstReference& reference, BurstReferenceScratch& scratch) noexcept
{
    const auto plan_result = body_transmission_plan(mode, octets.size());

    if (!plan_result)
    {
        return plan_result.error();
    }

    const auto& plan = plan_result.value();
    reference.plan = plan.block;
    reference.blocks = plan.body_blocks;

    if (const auto framed = frame_octets(octets, plan, scratch.framed); !framed.is_ok())
    {
        return framed;
    }

    if (const auto encoded = encode_blocks(plan, scratch); !encoded.is_ok())
    {
        return encoded;
    }

    reference.symbols.assign(scratch.tribits.size(), IQSample{});
    const auto mapped = body_tribits_to_iq(scratch.tribits, reference.symbols);

    if (!mapped.is_ok())
    {
        return mapped;
    }

    mark_probes(plan, reference);
    return Status::success();
}

Result<BurstReference> make_burst_reference(BodyMode mode, std::span<const std::uint8_t> octets) noexcept
{
    BurstReference reference;
    BurstReferenceScratch scratch;
    const auto status = make_burst_reference(mode, octets, reference, scratch);

    if (!status.is_ok())
    {
        return status;
    }

    return reference;
}

Result<BurstReference> make_probe_reference(BodyMode mode, std::size_t blocks) noexcept
{
    const auto plan = body_block_plan(mode);

    if (!plan)
    {
        return plan.error();
    }

    // A payload that fills `blocks` blocks: the information bits of that many blocks less
    // the EOM and flush the framing adds; the plan rounds the framed bits up to whole blocks.
    const auto information_bits = plan.value().information_bits * std::max<std::size_t>(blocks, 1U);
    constexpr std::size_t framing_bits = 32U + 144U; // the EOM and the K=7 flush, the most the framing can add
    const auto payload_bits = information_bits > framing_bits ? information_bits - framing_bits : bits_per_octet;
    std::vector<std::uint8_t> octets(std::max<std::size_t>(payload_bits / bits_per_octet, 1U));
    auto reference = make_burst_reference(mode, octets);

    while (reference && reference.value().blocks < blocks)
    {
        octets.resize(octets.size() + plan.value().information_bits / bits_per_octet + 1U);
        reference = make_burst_reference(mode, octets);
    }

    return reference;
}

Result<std::vector<IQSample>> make_preamble_symbols(BodyMode mode, std::size_t segments) noexcept
{
    const auto standard = body_preamble_segments(mode.interleave);
    const auto count = segments == 0U ? standard : segments;

    if (count > standard)
    {
        return Status{StatusCode::invalid_argument, "a preamble has at most the mode's segment count"};
    }

    std::vector<std::uint8_t> tribits(count * preamble_segment_symbols);
    // The transmitter's tail generator: the last `count` segments of the standard preamble,
    // their countdown from count - 1 to 0, the scrambler segment-aligned.
    const auto generated = generate_body_preamble_tail(mode, count, MutableBitSpan{tribits});

    if (!generated.is_ok())
    {
        return generated;
    }

    std::vector<IQSample> symbols(tribits.size());
    const auto mapped = body_tribits_to_iq(tribits, symbols);

    if (!mapped.is_ok())
    {
        return mapped;
    }

    return symbols;
}

} // namespace modem::m110a
