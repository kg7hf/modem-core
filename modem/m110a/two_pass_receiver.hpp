// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// two_pass_receiver - pass 2 of the two-pass receiver: the decoded data becomes the
// reference.
// =============================================================================
// Pass 1 is today's receiver. Its decoded bytes, right or wrong, go back through the
// 110A transmitter at the burst's mode: every symbol of the burst is then a known
// reference, not only the preamble and the probes. The transmit clock is measured
// against that reference over the whole burst (transmit_clock.hpp), the capture is
// re-sampled onto it (clock_resampler.hpp), and the host decodes the re-sampled capture
// once more with its type-1 receiver, the steadiest through fading. Rule C
// (two_pass_selection.hpp) then keeps the product's decode or pass 2's.
//
// The reference is pass 1's payload as decoded when pass 1 read the message's end (the
// EOM gives the receiver the length, as the harness that proved the design took it from
// the true payload), else that payload zero-padded to the octets the burst's completed
// blocks carry, or as decoded when it is longer (an empty or short decode is rebuilt from
// zero data; the preamble and the probes are still exact): what a receiver has. When
// pass 1 completed no block, the length comes from the audio's duration: the burst's when
// the host bounds it, else the capture's. Pass 2 needs pass 1 to have acquired the burst:
// with no mode there is nothing to rebuild, and with no first preamble sample the clock's
// alignment has no anchor, so pass 2 does not run. Host-only, whole-burst; the
// workspace is sized once per burst. The unit compiles to nothing unless
// M110_BODY_RECEIVER_CIR_ENGINE is set, and the embedded build leaves it off.
// Explainer: modem/m110a/two-pass-receiver-explainer.md.
// =============================================================================
#pragma once

#include "modem/common/status.hpp"
#include "modem/m110a/body_waveform.hpp"
#include "modem/m110a/transmit_clock.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace modem::m110a
{

#if M110_BODY_RECEIVER_CIR_ENGINE

struct SecondPassOptions
{
    ClockSearchOptions clock{};
    // A test seam: the measured clock plus this many ppm before the capture is re-sampled,
    // so a sweep can measure what clock error pass 2 tolerates. Zero in the product.
    double clock_offset_ppm{};
};

// What pass 1 hands over for the burst: its mode, its payload bytes as decoded (possibly
// empty), whether it read the message's end (the EOM, exact or within the decoder's
// tolerance), and the interleaver blocks the receiver completed before it ended the burst.
struct FirstPassDecode
{
    BodyMode mode{};
    std::span<const std::uint8_t> payload{};
    bool message_complete{};
    std::size_t completed_blocks{};
    // Where the burst lies in the capture, as capture indices: its first preamble sample and
    // its end. The first anchors the clock's alignment, which is searched within half a
    // segment of it; without it pass 2 does not run. With both, a decode with no
    // completed block takes its length from the burst instead of the capture
    //.
    std::optional<std::size_t> first_preamble_sample{};
    std::optional<std::size_t> end_sample{};
};

struct SecondPassReport
{
    ClockEstimate clock{};
    std::size_t reference_octets{};  // the payload the burst was rebuilt from: pass 1's, or zero-padded
    std::size_t reference_samples{}; // the rebuilt audio's length
    bool length_from_capture{};      // pass 1 completed no block: the length came from the audio's duration (the burst's when bounded, else the capture's)
};

// Every buffer pass 2 needs: the rebuilt payload and audio, the transmitter's scratch and
// the clock measurement's workspace, sized once per burst by prepare_second_pass.
class TwoPassWorkspace
{
public:
    [[nodiscard]] std::span<const float> reference_audio() const noexcept { return mReferenceAudio; }
    // The clock the last prepare_second_pass measured, converged or not, so a host can record a
    // reading that did not converge. Empty when that call failed before the measurement.
    [[nodiscard]] const std::optional<ClockEstimate>& clock_reading() const noexcept { return mClockReading; }

private:
    friend ::modem::common::Result<SecondPassReport> prepare_second_pass(std::span<const float> capture, const FirstPassDecode& first_pass, const SecondPassOptions& options,
                                                                         TwoPassWorkspace& workspace, std::span<float> resampled) noexcept;

    std::vector<std::uint8_t> mPayload;
    std::vector<std::uint8_t> mFramedBits;
    std::vector<std::uint8_t> mTransmittedTribits;
    std::vector<std::uint8_t> mCodedBits;
    std::vector<std::uint8_t> mInterleaverMatrix;
    std::vector<std::uint8_t> mInterleavedBits;
    std::vector<float> mReferenceAudio;
    TransmitClockWorkspace mClock;
    std::optional<ClockEstimate> mClockReading;
};

// Rebuilds the burst from pass 1's decode, measures the transmit clock of `capture` against
// it and writes the capture re-sampled onto that clock into `resampled` (the capture's
// length). The host decodes `resampled` with its type-1 receiver. invalid_argument when
// the output's length is not the capture's or there is nothing to rebuild; unavailable,
// and the host keeps pass 1, when no preamble anchors the alignment or the clock did not
// converge (the reading is the workspace's clock_reading()); the clock measurement's own
// errors pass through.
[[nodiscard]] ::modem::common::Result<SecondPassReport> prepare_second_pass(std::span<const float> capture, const FirstPassDecode& first_pass, const SecondPassOptions& options,
                                                                            TwoPassWorkspace& workspace, std::span<float> resampled) noexcept;

#endif // M110_BODY_RECEIVER_CIR_ENGINE

} // namespace modem::m110a
