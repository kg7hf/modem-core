// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// lane_stream_pass - the offline path inside the class: a held stream feeding one turbo window
// =============================================================================
// Pass 2 for a lane's candidate decodes the clock-corrected capture the way the offline
// tool does, with a held BodyReceiveStream (the lane's own configuration: the type-1
// timing loop, its own payload decode, so its EOM bounds the burst) feeding one turbo
// window over every block its tap delivered, instead of the batch decoder's own
// acquisition and timing (decode_serial_burst). On re-cut recordings of live bursts (two
// sets, 24 and 5) the offline held whole-burst decode recovered 20 bursts the batch pass
// did not reach (one gave 1601 octets with the EOM against a 1620-octet product that ran
// past it). Neither path wins every burst (on one 1200S test burst the stream pass read the
// exact copy where the batch passes carried 11 bit errors, on a 600S one the other way
// round), so the completion keeps both: BurstCompletion::run_stream_pass runs this pass,
// first among the lanes' passes, when the host gives
// StreamingBurstDecoderOptions::pass_stream. The pass also hands out the stream's on-time
// body symbols, the screen's third stream, and reads its retained pairs on the burst's
// acquisition half (align_retained_body_stream).
// =============================================================================
#pragma once

#if M110_BODY_RECEIVER_CIR_ENGINE

#include "modem/common/status.hpp"
#include "modem/common/types.hpp"
#include "modem/m110a/body_receive_stream.hpp"
#include "modem/m110a/burst_events.hpp"
#include "modem/m110a/streaming_burst_decoder.hpp"
#include "modem/m110a/turbo_window_decoder.hpp"

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace modem::m110a
{

// What one pass hands back to the completion (BurstCompletion::run_stream_pass).
struct LaneStreamPassResult
{
    bool decoded{};      // the stream acquired a burst and the turbo decoded it
    bool stream_ended{}; // the stream ended the burst itself (its EOM or a release)
    bool stream_eom{};   // ... with its own EOM
    BodyReceiveFault stream_end{BodyReceiveFault::none};
    std::size_t blocks{}; // the blocks the turbo window spanned
    std::vector<std::uint8_t> octets;
    bool exact_eom{};
    AgreementCount agreement{};
    // The stream's on-time body symbols over the blocks it spanned (the clock-corrected
    // stream: the one that does not walk), with its acquisition's carrier and delay spread,
    // for the screen's third stream (lane_selection.hpp LaneSymbols).
    std::vector<::modem::common::IQSample> on_time_body;
    float training_frequency_hz{};
    std::size_t delay_spread_symbols{};
};

// Aligns a held stream's retained tap pairs (symbol first_symbol's pair first) to the
// burst's acquisition half, in place, and returns the view from start_symbol; empty when
// start_symbol, or the half sample before it that an early-half burst needs, was not
// retained. It rewrites history, so it runs once per history.
[[nodiscard]] ::modem::common::IQSampleSpan align_retained_body_stream(::modem::common::MutableIQSampleSpan history, std::uint64_t first_symbol, std::uint64_t start_symbol,
                                                                       BodyReceiveTimingAlignment alignment) noexcept;

// The held stream's pass: its own BodyReceiveStream and workspace, the stream's burst tap and
// event sink, the tapped T/2 symbols and one burst's snapshot, and the turbo window decoder.
class LaneStreamPass final : private BodyReceiveBurstTap, private BodyReceiveEventSink
{
public:
    LaneStreamPass();
    // Public, so virtual: the tap's own destructor is protected and not virtual, and the
    // completion's workspace owns this through its own type.
    virtual ~LaneStreamPass() = default;
    LaneStreamPass(const LaneStreamPass&) = delete;
    LaneStreamPass& operator=(const LaneStreamPass&) = delete;
    LaneStreamPass(LaneStreamPass&&) = delete;
    LaneStreamPass& operator=(LaneStreamPass&&) = delete;

    // The stream's configuration (a lane's: held timing, no release on a new preamble, its
    // own payload decode) and the most blocks one burst may span.
    void configure(const BodyReceiveStreamConfig& config, std::size_t block_capacity) noexcept;
    [[nodiscard]] bool configured() const noexcept { return mConfigured; }

    // The whole audio through a fresh stream in the host's blocks, then silence until the
    // burst ends (or the stream is aborted), then one turbo window over every block.
    [[nodiscard]] LaneStreamPassResult decode(std::span<const float> audio);

private:
    // The stream's tap and sink: every T/2 pair, the burst's begin, its blocks and its end.
    void on_symbol(std::uint64_t symbol_index, ::modem::common::IQSample early, ::modem::common::IQSample on_time) noexcept override;
    void on_burst_begin(const BodyReceiveBurstContext& burst) noexcept override;
    void on_block_complete(std::size_t block_index) noexcept override;
    void on_burst_end(BodyReceiveFault reason, bool eom_found, std::size_t blocks_completed) noexcept override;
    [[nodiscard]] ::modem::common::Status on_event(const BodyReceiveEvent& event) noexcept override;

    // The stream's workspace: views of the buffers below.
    [[nodiscard]] BodyReceiveWorkspace workspace() noexcept;
    // Clears one pass's state; the configuration and the workspace stay.
    void reset() noexcept;
    // One turbo window over every block the burst completed, into result.
    void turbo(LaneStreamPassResult& result);

    // The host's block size (240 samples, 5 ms at 48 kHz): the stream runs in the blocks a
    // live host feeds it.
    static constexpr std::size_t block_samples = 240U;
    static constexpr std::size_t silence_blocks_limit = 2000U; // ten seconds for an open burst to end

    BodyReceiveStreamConfig mConfig{};
    bool mConfigured{};
    std::size_t mBlockCapacity{};
    BodyReceiveStream mStream{};
    TurboWindowDecoder mDecoder{};
    // The stream's workspace (the live tool's sizes: the whole long-interleave preamble).
    std::vector<::modem::common::IQSample> mHalfSymbolRing;
    std::vector<::modem::common::IQSample> mTrainingHalfSymbols;
    std::vector<::modem::common::IQSample> mSymbolScratch;
    std::vector<std::uint8_t> mExpectedTribits;
    std::vector<::modem::common::IQSample> mFrameWindow;
    std::vector<::modem::common::IQSample> mEqualizedScratch;
    std::vector<std::int8_t> mMetricBank;
    std::vector<std::uint64_t> mViterbiWindow;
    // The tap's symbols (T/2, early then on-time), from the first the stream delivered.
    std::vector<::modem::common::IQSample> mSymbols;
    std::uint64_t mFirstSymbol{};
    bool mFirstSymbolSet{};
    std::uint64_t mSamplesFed{};
    bool mActive{};
    bool mEnded{};
    BurstSnapshot mSnapshot{};
    std::size_t mBlocks{};
    LaneStreamPassResult mResult{};
};

} // namespace modem::m110a

#endif // M110_BODY_RECEIVER_CIR_ENGINE
