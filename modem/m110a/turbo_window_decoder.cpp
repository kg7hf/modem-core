// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#include "modem/m110a/turbo_window_decoder.hpp"

#include "modem/m110a/body_waveform.hpp"

#include <algorithm>

namespace modem::m110a
{

EmitRange window_emit_range(std::span<const std::uint8_t> bits, std::size_t information_bits, const WindowSpan& window, std::size_t eom_bit, bool exact_eom_flush, bool trim_at_eom,
                            std::uint64_t receiver_message_bits, bool finalizing) noexcept
{
    EmitRange range{(window.emit_start - window.first) * information_bits, (window.emit_end - window.first) * information_bits};
    const auto window_first_bit = static_cast<std::uint64_t>(window.first) * information_bits;

    if ((trim_at_eom || exact_eom_flush) && eom_bit < range.last_bit)
    {
        range.last_bit = eom_bit < range.first_bit ? range.first_bit : eom_bit;
        range.message_ended = true;
    }
    else if (receiver_message_bits != 0U && receiver_message_bits < window_first_bit + range.last_bit)
    {
        range.last_bit = std::max(range.first_bit, static_cast<std::size_t>(receiver_message_bits - std::min(receiver_message_bits, window_first_bit)));
        range.message_ended = true;
    }
    else if (finalizing)
    {
        const auto end = find_tolerant_message_end(bits, information_bits);
        if (end && end->eom_bit < range.last_bit)
        {
            range.last_bit = std::max(range.first_bit, end->eom_bit);
            range.message_ended = true;
            range.tolerant = end;
        }
    }

    return range;
}

void LsbOctetPacker::pack(std::span<const std::uint8_t> bits, std::size_t first, std::size_t last, std::vector<std::uint8_t>& octets)
{
    constexpr unsigned bits_per_octet = 8U;
    constexpr unsigned octet_mask = 0xFFU;
    for (auto bit = first; bit < last && bit < bits.size(); ++bit)
    {
        mAccumulator |= static_cast<unsigned>(bits[bit] & 1U) << mCount;
        if (++mCount == bits_per_octet)
        {
            octets.push_back(static_cast<std::uint8_t>(mAccumulator & octet_mask));
            mAccumulator = 0U;
            mCount = 0U;
        }
    }
}

#if M110_BODY_RECEIVER_CIR_ENGINE

void set_product_engine_options(TurboEqualizerOptions& engine) noexcept
{
    constexpr float smoothing = 0.5F;
    constexpr float smoothing_adaptive = 8.0F;
    engine.cir_smoothing = smoothing;
    engine.cir_smoothing_adaptive = smoothing_adaptive;
    engine.cir_smoothing_noise_aware = true;
}

bool TurboWindowDecoder::size(const BodyBlockPlan& plan, std::size_t block_capacity) noexcept
{
    const auto layout_result = turbo_burst_layout(plan, block_capacity);
    if (!layout_result)
    {
        return false;
    }

    mPlan = plan;
    mBlockCapacity = block_capacity;
    const auto& layout = layout_result.value();
    mAprioriBits.assign(layout.apriori_bits, 0.0F);
    mDemapperExtrinsic.assign(layout.demapper_extrinsic, 0.0F);
    mCodedExtrinsic.assign(layout.coded_extrinsic, 0.0F);
    mCodedApriori.assign(layout.coded_apriori, 0.0F);
    mInterleaverScratch.assign(layout.interleaver_scratch, 0.0F);
    mDecoderChannel.assign(layout.decoder_channel, 0.0F);
    mDecoderExtrinsic.assign(layout.decoder_extrinsic, 0.0F);
    mAlphaScratch.assign(layout.alpha_scratch, 0.0F);
    mPreviousDecoded.assign(layout.previous_decoded, 0U);
    mScramble.assign(layout.scramble, 0U);
    mSymbolMean.assign(layout.symbol_mean, IQSample{});
    mSymbolVariance.assign(layout.symbol_variance, 0.0F);
    mAnchorChannel.assign(layout.anchor_channel, IQSample{});
    mAnchors.assign(layout.anchors, TurboAnchor{});
    mDecoded.assign(layout.decoded, 0U);
    mEqualized.assign(layout.equalized, IQSample{});
    return true;
}

// Configures the decoder for one window. finish() is one-shot, so every window
// reconfigures: this is its reset. EOM search is exact with no bounded rerun: a
// continuous EOM-less stream (the conformance BER stream) must never end a window.
bool TurboWindowDecoder::configure(const BodyAdaptiveReceiver::CirChannelSeed& seed, std::size_t feedforward_taps, std::size_t cursor, BitSpan tail) noexcept
{
    const TurboEqualizerWorkspace workspace{mAprioriBits,  mDemapperExtrinsic, mCodedExtrinsic, mCodedApriori, mInterleaverScratch, mDecoderChannel, mDecoderExtrinsic,
                                            mAlphaScratch, mPreviousDecoded,   mScramble,       mSymbolMean,   mSymbolVariance,     mAnchorChannel,  mAnchors};

    TurboBurstOptions options{};
    options.eom_bounded_rerun = false;
    options.eom_maximum_bit_errors = 0U;
    set_product_engine_options(options.engine);
    const TurboBurstInputs inputs{seed, feedforward_taps, cursor, mPlan, mBlockCapacity, tail};
    const TurboBurstStorage storage{workspace, mDecoded, mEqualized, &mEngine.front()};

    return mDecoder.configure(inputs, storage, options).is_ok();
}

// The next window's channel seed from this window's converged anchor at window-local
// block `local_block`, frame 0. A window-end TurboAnchor holds every CirChannelSeed
// field, so this is a near-direct copy.
void TurboWindowDecoder::build_carry(std::size_t local_block, const BodyAdaptiveReceiver::CirChannelSeed& base, BodyAdaptiveReceiver::CirChannelSeed& carry) const noexcept
{
    const auto frames_per_block = static_cast<std::size_t>(mDecoder.layout().engine.frames_per_block);
    const auto anchor_index = 1U + local_block * frames_per_block;
    if (frames_per_block == 0U || anchor_index >= mAnchors.size())
    {
        return;
    }

    const auto& anchor = mAnchors[anchor_index];
    std::copy_n(mAnchorChannel.begin() + static_cast<std::ptrdiff_t>(anchor_index * cir_maximum_taps), cir_maximum_taps, carry.channel.begin());
    carry.precursor = base.precursor;
    carry.noise_variance = anchor.noise_variance;
    carry.anchor_symbol = 0.0F;
    carry.carrier_phase = anchor.theta_start;
    carry.carrier_frequency = anchor.next_frequency;
    carry.acquisition_frequency = base.acquisition_frequency;
    carry.seeded = true;
}

bool TurboWindowDecoder::decode(const TurboWindowRequest& request, BodyAdaptiveReceiver::CirChannelSeed& carry, TurboWindowDecode& out) noexcept
{
    out.ok = false;
    const auto& window = request.window;
    const auto& seed = window.emit_start == 0U ? request.base : carry;
    const auto tail = window.emit_start == 0U ? request.preamble_tail : BitSpan{};
    if (!configure(seed, request.feedforward_taps, request.cursor, tail))
    {
        return false;
    }

    const auto tx = mPlan.transmitted_symbols;
    const auto outcome = mDecoder.finish(request.stream, request.first_body_symbol + window.first * tx, window.last - window.first, /*eom_found=*/false);
    if (!outcome)
    {
        return false;
    }

    const auto bits = mDecoder.decoded_bits();
    out.bits.assign(bits.begin(), bits.end());
    const auto info = mPlan.information_bits;
    const auto first_bit = (window.emit_start - window.first) * info;
    const auto last_bit = (window.emit_end - window.first) * info;
    // payload_bits is the EOM-bounded payload length from window.first, in decoded bits
    // (find_body_eom in finish()); a window without an EOM reports its full length. Bits,
    // not payload_octets() * 8: a window starts on an octet boundary only when the rate's
    // block holds whole octets (300S holds 180 bits, 150S 90). The exact EOM word and its
    // flush zeros mark the end of the message; the flush keeps
    // a continuous EOM-less stream safe (an exact 32-bit match in random data is one
    // window in 10^5; one followed by 144 flush zeros is never seen).
    out.eom_bit = outcome.value().payload_bits;
    out.exact_eom_flush = outcome.value().eom_bit_errors == 0U && out.eom_bit < last_bit && flush_follows(bits, out.eom_bit + body_eom_bits);
    // The decoder's channel input (the final iteration's repetition-combined demapper
    // extrinsic, rate-1/2 encoder order) against the re-encoded decisions.
    const auto soft = std::span<const float>{mDecoderChannel}.first(std::min(mDecoderChannel.size(), 2U * bits.size()));
    out.quality = coded_mismatch(bits, soft, first_bit, last_bit);
    out.agreement = count_decoder_agreement(mDecoderChannel, mDecoderExtrinsic, first_bit, std::min(last_bit, bits.size()));
    out.eom_bit_errors = outcome.value().eom_bit_errors;
    out.iterations = static_cast<unsigned>(outcome.value().engine.iterations_run);
    out.changed_bits = static_cast<unsigned>(outcome.value().engine.changed_bits);

    build_carry(next_window_first(window) - window.first, request.base, carry);
    out.ok = true;
    return true;
}

#endif // M110_BODY_RECEIVER_CIR_ENGINE

} // namespace modem::m110a
