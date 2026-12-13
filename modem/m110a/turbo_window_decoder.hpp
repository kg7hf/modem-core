// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// turbo_window_decoder - interior-block streaming of the turbo decoder: one
// window of a burst at a time, and what of each window is payload.
// =============================================================================
// Moved from the terminal's streaming worker into the core (
// A streaming host decodes a burst a window at a time as its blocks arrive:
// each window decodes window_front_guard run-in blocks, window_emit_blocks emitted
// blocks and window_back_guard free-end blocks, seeded from the previous window's
// converged channel anchor, and emits only the middle blocks (the guards absorb the
// SISO trellis and channel re-sync at a mid-stream start; validated offline, a
// self-seeded chain reproduces the whole-burst decode bit for bit). Memory stays
// bounded by one window whatever the transmission's length.
//
// This unit holds no threads and no rings: a host runs a TurboWindowDecoder per
// receive lane, on whatever thread it likes, and packs what window_emit_range()
// says is payload with an LsbOctetPacker.
// =============================================================================
#pragma once

#include "modem/m110a/coded_mismatch.hpp"
#include "modem/m110a/message_end.hpp"
#include "modem/m110a/turbo_burst_decoder.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace modem::m110a
{

// The window geometry: emitted blocks per window and the guard blocks either side.
inline constexpr std::size_t window_emit_blocks = 8U;
inline constexpr std::size_t window_front_guard = 1U;
inline constexpr std::size_t window_back_guard = 1U;
inline constexpr std::size_t window_total_blocks = window_front_guard + window_emit_blocks + window_back_guard;

// One window: the decoder runs blocks [first, last) and blocks [emit_start, emit_end)
// are emitted.
struct WindowSpan
{
    std::size_t first{};
    std::size_t emit_start{};
    std::size_t emit_end{};
    std::size_t last{};
};

// The window that emits from next_emit_block: no run-in for window 0, which starts at
// the real preamble.
[[nodiscard]] constexpr WindowSpan next_window(std::size_t next_emit_block) noexcept
{
    const auto emit_end = next_emit_block + window_emit_blocks;
    return {next_emit_block == 0U ? 0U : next_emit_block - window_front_guard, next_emit_block, emit_end, emit_end + window_back_guard};
}

// The block the window after `window` starts its decode at: where its carry anchor is taken.
[[nodiscard]] constexpr std::size_t next_window_first(const WindowSpan& window) noexcept
{
    return window.emit_end >= window_front_guard ? window.emit_end - window_front_guard : 0U;
}

// Which information bits of a window's decode are payload, in window-local bits.
struct EmitRange
{
    std::size_t first_bit{};
    std::size_t last_bit{};
    // The message ends inside this window: nothing after it is payload.
    bool message_ended{};
    // Set when the end was an EOM word read with bit errors (the burst's end only).
    std::optional<TolerantMessageEnd> tolerant{};
};

// The emitted blocks' bits, cut at the end of the message, in order of precedence:
// - the decode's own EOM: on an EOM-terminated finalize (trim_at_eom), or where the
//   decode read the exact EOM word and its flush (exact_eom_flush), at eom_bit;
// - the receiver's message end: receiver_message_bits payload bits from the
//   burst's first body bit, when the receiver found an EOM this decode did not read
//   (0 when it found none);
// - at the burst's end only (finalizing), an EOM word read with bit errors whose flush
//   reads as zeros to its block end (find_tolerant_message_end). A message whose
//   exact EOM is still to come is never cut at a look-alike.
[[nodiscard]] EmitRange window_emit_range(std::span<const std::uint8_t> bits, std::size_t information_bits, const WindowSpan& window, std::size_t eom_bit, bool exact_eom_flush, bool trim_at_eom,
                                          std::uint64_t receiver_message_bits, bool finalizing) noexcept;

// Packs bits LSB-first into octets, carrying a partial octet across calls: block
// boundaries that are not octet-aligned (short-interleave low-rate modes,
// information_bits % 8 != 0) still give a continuous octet stream.
class LsbOctetPacker
{
public:
    // Appends the octets completed by bits [first, last) of `bits` (bit 0 of each value).
    void pack(std::span<const std::uint8_t> bits, std::size_t first, std::size_t last, std::vector<std::uint8_t>& octets);
    void reset() noexcept
    {
        mAccumulator = 0U;
        mCount = 0U;
    }

private:
    unsigned mAccumulator{};
    unsigned mCount{};
};

#if M110_BODY_RECEIVER_CIR_ENGINE

// The turbo engine settings of the product's decode: noise-aware adaptive forward /
// backward CIR smoothing (the production default; owner-approved). Shared
// by the streaming windows and the capture-gap repair.
void set_product_engine_options(TurboEqualizerOptions& engine) noexcept;

// One window's inputs: the lane's T/2 burst buffer (cursor sample of body symbol k at
// 2 * (first_body_symbol + k) + 1), its preamble seed and tail (window 0 only) and its
// equalizer geometry.
struct TurboWindowRequest
{
    IQSampleSpan stream{};
    std::size_t first_body_symbol{};
    WindowSpan window{};
    BodyAdaptiveReceiver::CirChannelSeed base{};
    BitSpan preamble_tail{};
    std::size_t feedforward_taps{};
    std::size_t cursor{};
};

// One lane's decode of a window: its decoded bits from window.first, where its
// EOM-bounded payload ends (window-local bit), whether the exact EOM and its flush lie
// in the emitted span, its quality figure over the emitted blocks, and the decoder's
// figures for a host's log.
struct TurboWindowDecode
{
    bool ok{};
    std::vector<std::uint8_t> bits;
    std::size_t eom_bit{};
    bool exact_eom_flush{};
    WindowQuality quality{};
    std::size_t eom_bit_errors{};
    unsigned iterations{};
    unsigned changed_bits{};
    // The decoder's agreement over the emitted blocks only, not the guards
    //.
    AgreementCount agreement{};
};

// One receive lane's turbo decoder and its workspace. size() once per burst plan;
// decode() per window.
class TurboWindowDecoder
{
public:
    // Sizes the workspace for a burst's plan and its windows (turbo_burst_layout).
    [[nodiscard]] bool size(const BodyBlockPlan& plan, std::size_t block_capacity) noexcept;

    // Decodes request.window, seeded from request.base for window 0 and from `carry`
    // after it, and replaces `carry` with this window's anchor at the next window's
    // first block. False (out.ok false) on a decoder error.
    [[nodiscard]] bool decode(const TurboWindowRequest& request, BodyAdaptiveReceiver::CirChannelSeed& carry, TurboWindowDecode& out) noexcept;

private:
    [[nodiscard]] bool configure(const BodyAdaptiveReceiver::CirChannelSeed& seed, std::size_t feedforward_taps, std::size_t cursor, BitSpan tail) noexcept;
    void build_carry(std::size_t local_block, const BodyAdaptiveReceiver::CirChannelSeed& base, BodyAdaptiveReceiver::CirChannelSeed& carry) const noexcept;

    BodyBlockPlan mPlan{};
    std::size_t mBlockCapacity{};
    std::vector<float> mAprioriBits;
    std::vector<float> mDemapperExtrinsic;
    std::vector<float> mCodedExtrinsic;
    std::vector<float> mCodedApriori;
    std::vector<float> mInterleaverScratch;
    std::vector<float> mDecoderChannel;
    std::vector<float> mDecoderExtrinsic;
    std::vector<float> mAlphaScratch;
    std::vector<std::uint8_t> mPreviousDecoded;
    std::vector<std::uint8_t> mScramble;
    std::vector<IQSample> mSymbolMean;
    std::vector<float> mSymbolVariance;
    std::vector<IQSample> mAnchorChannel;
    std::vector<TurboAnchor> mAnchors;
    std::vector<std::uint8_t> mDecoded;
    std::vector<IQSample> mEqualized;
    std::vector<TurboEqualizer> mEngine = std::vector<TurboEqualizer>(1U);
    TurboBurstDecoder mDecoder;
};

#endif // M110_BODY_RECEIVER_CIR_ENGINE

} // namespace modem::m110a
