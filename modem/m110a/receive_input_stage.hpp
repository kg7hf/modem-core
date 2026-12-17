// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

// =============================================================================
// receive_input_stage.hpp - the audio conditioning every receiver path shares
// =============================================================================
// One stage per audio source, run by the host once per captured block, ahead of the capture
// ring and of every receiver (the primary and the second BodyReceiveStream, and through the
// ring the capture routes and the second pass). Its members run in a fixed order:
//   1. the band-limiting pre-filter (ReceiveBandLimit): 230 to 3370 Hz, always on where
//      it is compiled, a group delay of 1000 samples;
//   2. the tracking CW canceller (CwToneCanceller), when enabled: a delay of 36,000
//      samples.
// Then the receivers' own 1800 Hz mix. The conditioned stream is the input, filtered and
// cleaned, arriving delay_samples() later: the stage holds the first delay_samples() of a run
// back and then hands out one sample per sample in, so conditioned sample n IS raw sample n,
// conditioned. Every ring position, request window and host stamp therefore counts the same
// samples as the raw capture; the one offset left is against the device's clock,
// delay_samples() later, which a host that stamps raw audio against the clock (the capture
// monitor's clips) subtracts. Nothing stands in for the samples held back: no zeros reach the
// receivers, so the line's statistics (the end watch's line window, the input gain) see the
// line itself. With no member compiled in, process() returns the host's own span and the
// receive chain is byte for byte what it was.
//
// The host's block grid is kept. A host feeds blocks of one size, which it passes to
// configure(), and stamps what its receivers detect at block boundaries (a burst's begin, its
// DCD), so those boundaries must fall where the raw capture's did. The members' delay is
// therefore padded up to a whole number of blocks: the stage hands out nothing until a whole
// block past the members' delay is ready, then one block per block, and delay_samples() is
// that padded figure (1,200 for the filter alone at 240, 37,200 with the canceller; 36,000
// alone was 150 blocks, which is why records kept the grid and first ones moved
// 200 samples). The cost is at most one block of latency. flush() hands out the rest.
//
// Capture gaps and discontinuities the device reports arrive in the raw stream's time. The
// host announces them here instead of to its receivers, and the stage hands each back as
// due in the block whose conditioned output reaches that raw position (delay_samples()
// later in time), with the offset inside that block before which the receivers are to be
// told. With nothing enabled an event is due in the next block at offset 0: the order the
// hosts had.
//
// Position in the code: the stage is host-owned, and each host wires it, until
// consolidates the capture ring and the receiver lanes into a core owner; then the stage
// moves inside that owner and the hosts stop wiring it.
//
// Host-only members, under M110_RECEIVE_BAND_LIMIT and M110_CW_TONE_CANCELLER
// (modem/CMakeLists.txt); the class itself is compiled into modem_m110a unconditionally and,
// without them, is the pass-through, so a host builds either way. Module explainer:
// modem/m110a/cw-canceller-and-input-stage-explainer.md.
// =============================================================================

#include "modem/common/status.hpp"
#include "modem/common/types.hpp"
#if M110_RECEIVE_BAND_LIMIT
#include "modem/m110a/receive_band_limit.hpp"
#endif
#if M110_CW_TONE_CANCELLER
#include "modem/m110a/cw_tone_canceller.hpp"
#endif

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace modem::m110a
{

struct ReceiveInputSettings
{
    // The tracking CW canceller (CwToneCanceller). Off, the stage leaves the lines alone. The
    // band-limiting pre-filter has no setting: it runs wherever it is compiled.
    bool cw_cancel{false};
};

// A device event the host announced, come due in the conditioned stream.
struct ReceiveInputEvent
{
    enum class Kind : std::uint8_t
    {
        capture_gap,
        discontinuity
    };

    Kind kind{};
    // Where in the last process() output (or flush()) it falls: the receivers are told before
    // the samples from this offset on. An offset equal to the block's size means after it.
    std::size_t offset{};
    std::uint32_t report_frames{}; // notify_capture_gap's arguments, carried as announced
    std::uint32_t lower_bound_frames{};
};

class ReceiveInputStage
{
public:
    static constexpr std::uint32_t sample_rate_hz = 48000U;
    // The largest block a host feeds in one call (the front end's bound, as today's hosts do).
    static constexpr std::size_t maximum_block_samples = 480U;

    // Apply the settings for a host that feeds blocks of block_samples (1 to
    // maximum_block_samples), and clear the stream state. Allocates the stage's buffers once for
    // the members present (the canceller allocates inside as it runs).
    void configure(const ReceiveInputSettings& settings, std::size_t block_samples);
    [[nodiscard]] std::size_t block_samples() const noexcept { return mBlockSamples; }
    [[nodiscard]] const ReceiveInputSettings& settings() const noexcept { return mSettings; }

    // Clear the stream state (delay lines, histories, tracks, pending events); the settings persist.
    void reset() noexcept;

    // Whether any member runs: when not, process() is the identity and delay_samples() is 0.
    [[nodiscard]] bool conditioning() const noexcept;

    // How many samples the conditioned stream runs behind the device: the members' delay padded
    // up to whole blocks, the single number every sample-index report against raw audio
    // corrects by.
    [[nodiscard]] std::size_t delay_samples() const noexcept;
    // The members' own delay (the filter's group delay, plus the canceller's when it is on).
    [[nodiscard]] std::size_t member_delay_samples() const noexcept;

    // The block through the members (at most maximum_block_samples). With nothing running the
    // returned span IS `raw`; otherwise a view of the stage's buffer, valid until the next
    // call: empty while the first delay_samples() of a run are held back, then whole blocks
    // (block_samples()) as they are ready, each sample the raw sample of the same position,
    // conditioned.
    [[nodiscard]] std::span<const float> process(std::span<const float> raw);

    // The canceller's residual power per sample of the last block, in full-scale units squared
    // (empty when the canceller is off): for the decoder's per-symbol weighting later.
    [[nodiscard]] std::span<const float> residual() const noexcept;

    // The device reported a capture gap, or a discontinuity, at this point of the raw stream
    // (between blocks). It comes back from due_events() once the conditioned stream reaches it.
    void announce_capture_gap(std::uint32_t report_frames, std::uint32_t lower_bound_frames);
    void announce_discontinuity();

    // The events the last process() (or flush()) output reached, in order, with their offsets.
    [[nodiscard]] std::span<const ReceiveInputEvent> due_events() const noexcept { return mDue; }

    // End of input: the samples still held in the stage (at most delay_samples()), and every
    // pending event due in them. A live host never ends; offline tools may call it.
    [[nodiscard]] std::span<const float> flush();

#if M110_RECEIVE_BAND_LIMIT
    [[nodiscard]] const ReceiveBandLimit& band_limit() const noexcept { return mBandLimit; }
#endif
#if M110_CW_TONE_CANCELLER
    [[nodiscard]] const CwToneCanceller& canceller() const noexcept { return mCanceller; }
#endif

private:
    struct Pending
    {
        ReceiveInputEvent event;
        std::uint64_t raw_position{}; // the raw count the event fell at
    };

    // The pending events whose raw positions [output_first, output_last) reached (all of them
    // when at_end) into mDue, with their offsets.
    void collect_due(std::uint64_t output_first, std::uint64_t output_last, bool at_end);
    // The filtered block through the canceller when it is enabled (its zeros for the samples it
    // holds back left out), or as it is otherwise, into mOutput from out_offset on; the count placed.
    [[nodiscard]] std::size_t condition(std::span<const float> stream, std::size_t out_offset);
    // The canceller's output for one block, less the zeros it hands out for the samples it
    // holds back (the first delay_samples inputs of a run; input_before is this block's first
    // input index), into mOutput and mResidual from out_offset on; the count kept.
    [[nodiscard]] std::size_t take_conditioned(std::uint64_t input_before, std::size_t count, std::size_t out_offset);
    // The pre-filter's group delay: the first group_delay_samples conditioned samples of a run
    // are dropped from the front of mOutput (and mResidual), so that what is left starts at
    // raw position 0; the count left.
    [[nodiscard]] std::size_t hold_back(std::size_t count);
    // The `count` conditioned samples at the front of mOutput (and mResidual) join the ready
    // queue, and whole blocks (or, with whole_blocks false, everything) come back to the front
    // of mOutput; the count handed out.
    [[nodiscard]] std::size_t hand_out(std::size_t count, bool whole_blocks);

    ReceiveInputSettings mSettings{};
    std::size_t mBlockSamples{maximum_block_samples};
    std::uint64_t mRawCount{};
    std::uint64_t mOutputCount{}; // conditioned samples handed out: the raw position reached
    std::uint64_t mRealCount{};   // samples out of the members so far, the pre-filter's start-up included
    std::size_t mLastCount{};     // the last process() or flush() output's length
    std::vector<Pending> mPending;
    std::vector<ReceiveInputEvent> mDue;
    std::vector<float> mOutput;
    std::vector<float> mResidual;
    std::vector<float> mReady; // conditioned samples waiting for a whole block, in order
    std::vector<float> mReadyResidual;
#if M110_RECEIVE_BAND_LIMIT
    ReceiveBandLimit mBandLimit;
    std::vector<float> mFiltered;
#endif
#if M110_CW_TONE_CANCELLER
    CwToneCanceller mCanceller;
    std::vector<double> mUnitsIn;
    std::vector<double> mUnitsOut;
    std::vector<double> mUnitsResidual;
#endif
};

} // namespace modem::m110a
