// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#include "modem/m110a/two_pass_receiver.hpp"

#if M110_BODY_RECEIVER_CIR_ENGINE

#include "modem/m110a/clock_resampler.hpp"
#include "modem/m110a/transmitter.hpp"

#include <algorithm>

namespace modem::m110a
{

using ::modem::common::Result;
using ::modem::common::Status;
using ::modem::common::StatusCode;

namespace
{

constexpr std::size_t bits_per_octet = 8U;

// How far either side of the burst's first preamble sample the coarse alignment looks:
// under half a preamble segment (0.2 s, 9600 samples). A short-interleave preamble
// repeats its sync pattern each segment, so a wider window holds a segment-shifted peak
// that the alignment can lock onto (through a fading channel, 2400S bursts locked one
// segment late with a quarter-second window). The receiver places the preamble to a few
// hundred samples, so the true peak stays well inside.
constexpr std::size_t bounded_coarse_half_samples = 4000U;
static_assert(2U * bounded_coarse_half_samples <= maximum_coarse_span_samples);

// The octets to rebuild, and whether their count came from the audio's duration.
struct ReferenceLength
{
    std::size_t octets{};
    bool from_capture{};
};

// -----------------------------------------------------------------------------
// reference_length  (how many octets pass 2 rebuilds)
// -----------------------------------------------------------------------------
// 50K view: The octets to rebuild: pass 1's payload when it read the message's end; else
//   that payload or the octets its completed blocks carry, whichever is longer; with no
//   block completed, the blocks the audio's duration holds past the preamble: the burst's,
//   from its first preamble sample to its end, when both are known, else the capture's.
// Detailed view: A complete message with a payload takes the payload's length: padding
//   ran the rebuilt burst past the real one into the line after it, and the profile
//   windows there blunted the fit (on one of the harness's pathsim renders, 0.68 ppm from
//   the harness's reading). Otherwise the count is max(payload, blocks x information_bits
//   / 8). With no block completed, blocks = (audio_samples - preamble samples) / block
//   samples (zero when the audio is no longer than the preamble) and from_capture is set;
//   the caller passes the burst's span as audio_samples when it has both bounds. The
//   transmitter adds the EOM and the flush (176 bits) to what it is given, so a reference
//   sized from blocks plans at least one block more than those blocks. Zero octets means
//   there is nothing to rebuild.
// 5th-grade view: Decide how long a copy of the letter to write: exactly as long as the
//   letter when its last line was read, otherwise as many pages as arrived.
// -----------------------------------------------------------------------------
[[nodiscard]] ReferenceLength reference_length(const FirstPassDecode& first_pass, const BodyBlockPlan& plan, std::size_t capture_samples) noexcept
{
    ReferenceLength length{};
    if (first_pass.message_complete && !first_pass.payload.empty())
    {
        length.octets = first_pass.payload.size();
        return length;
    }
    auto blocks = first_pass.completed_blocks;
    if (blocks == 0U)
    {
        const auto preamble_samples = body_preamble_symbols(first_pass.mode.interleave) * body_audio_samples_per_symbol;
        const auto block_samples = plan.transmitted_symbols * body_audio_samples_per_symbol;
        blocks = capture_samples > preamble_samples && block_samples != 0U ? (capture_samples - preamble_samples) / block_samples : 0U;
        length.from_capture = true;
    }
    length.octets = std::max(first_pass.payload.size(), blocks * plan.information_bits / bits_per_octet);
    return length;
}

// -----------------------------------------------------------------------------
// measure_anchored  (the clock, its alignment anchored on the burst's preamble)
// -----------------------------------------------------------------------------
// 50K view: The clock of `capture` against the rebuilt reference, its coarse alignment
//   searched within half a segment either side of the burst's first preamble sample.
//   The workspace is prepared for the window's span when it is not already.
// Detailed view: The window starts 4000 samples before the preamble (at sample 0 for a
//   preamble nearer the capture's start than that) and spans 8000, so two peaks a segment
//   (9600 samples) apart cannot both lie in it. prepare() runs only when the workspace was
//   not prepared for these lengths, this span and these options, so bursts of one size
//   allocate once. A function of its own so prepare_second_pass stays inside the lizard
//   complexity limit.
// 5th-grade view: Look for the start of the copy only close to where the first listen
//   heard the message begin.
// -----------------------------------------------------------------------------
Result<ClockEstimate> measure_anchored(std::span<const float> reference, std::span<const float> capture, std::size_t preamble, const ClockSearchOptions& options,
                                       TransmitClockWorkspace& clock) noexcept
{
    const CoarseWindow window{preamble > bounded_coarse_half_samples ? preamble - bounded_coarse_half_samples : 0U, 2U * bounded_coarse_half_samples};
    if (!clock.prepared_for(reference.size(), capture.size(), window, options))
    {
        clock.prepare(reference.size(), capture.size(), window, options);
    }
    return measure_transmit_clock(reference, capture, window, options, clock);
}

} // namespace

// -----------------------------------------------------------------------------
// prepare_second_pass  (pass 2 up to the decode: rebuild, measure, re-sample)
// -----------------------------------------------------------------------------
// 50K view: Turns pass 1's decode into a known reference for the whole burst, measures the
//   transmit clock against it and re-samples the capture onto that clock, ready for the
//   host's type-1 decode.
// Detailed view: In order: the last clock reading is cleared; an output that is not the
//   capture's length, or an empty capture, is invalid_argument; the mode's block plan (an
//   unsupported mode's error passes through); the audio's duration for a no-block length
//   is the burst's span when both bounds are given and the end is past the preamble, else
//   the capture's; reference_length's zero is invalid_argument; no first preamble sample is
//   unavailable (one alignment rule, anchored on the preamble). The rebuild copies
//   pass 1's bytes into a zeroed payload of that length and renders it with the 110A
//   transmitter into the workspace's buffers. measure_anchored's errors pass through; its
//   reading is kept for clock_reading(), and one that did not converge is unavailable with
//   nothing re-sampled. The ratio, moved by clock_offset_ppm when the test seam sets
//   it, drives resample_on_clock over the whole capture.
// 5th-grade view: Write out the letter you think you received, hold it against the
//   recording to learn how fast the sender's machine ran, then replay the recording at the
//   right speed for a second, careful read.
// -----------------------------------------------------------------------------
Result<SecondPassReport> prepare_second_pass(std::span<const float> capture, const FirstPassDecode& first_pass, const SecondPassOptions& options, TwoPassWorkspace& workspace,
                                             std::span<float> resampled) noexcept
{
    workspace.mClockReading.reset();
    if (resampled.size() != capture.size() || capture.empty())
    {
        return Status{StatusCode::invalid_argument, "second pass: the re-sampled output must be the capture's length"};
    }
    const auto block_plan = body_block_plan(first_pass.mode);
    if (!block_plan)
    {
        return block_plan.error();
    }
    // A no-block length from the burst's own span when the host bounds it, else from the capture.
    const auto bounded = first_pass.first_preamble_sample && first_pass.end_sample && *first_pass.end_sample > *first_pass.first_preamble_sample;
    const auto audio_samples = bounded ? *first_pass.end_sample - *first_pass.first_preamble_sample : capture.size();
    const auto length = reference_length(first_pass, block_plan.value(), audio_samples);
    if (length.octets == 0U)
    {
        return Status{StatusCode::invalid_argument, "second pass: nothing to rebuild (no payload and no block)"};
    }
    if (!first_pass.first_preamble_sample)
    {
        return Status{StatusCode::unavailable, "second pass: no preamble anchors the clock's alignment (#92)"};
    }

    // The rebuild: pass 1's bytes, zero-padded, through the transmitter.
    const auto plan = body_transmission_plan(first_pass.mode, length.octets);
    if (!plan)
    {
        return plan.error();
    }
    workspace.mPayload.assign(length.octets, 0U);
    std::ranges::copy(first_pass.payload, workspace.mPayload.begin());
    workspace.mFramedBits.resize(plan.value().framed_bits);
    workspace.mTransmittedTribits.resize(plan.value().transmitted_symbols);
    workspace.mCodedBits.resize(plan.value().block.coded_bits);
    workspace.mInterleaverMatrix.resize(plan.value().block.coded_bits);
    workspace.mInterleavedBits.resize(plan.value().block.coded_bits);
    workspace.mReferenceAudio.resize(plan.value().audio_samples);
    const BodyTransmissionScratch scratch{
        .framed_bits = workspace.mFramedBits,
        .transmitted_tribits = workspace.mTransmittedTribits,
        .coded_bits = workspace.mCodedBits,
        .interleaver_matrix = workspace.mInterleaverMatrix,
        .interleaved_bits = workspace.mInterleavedBits,
    };
    const auto generated = generate_body_transmission_audio(plan.value(), workspace.mPayload, scratch, workspace.mReferenceAudio);
    if (!generated.is_ok())
    {
        return generated;
    }

    // The clock against the reference, anchored on the preamble, then the capture onto the clock.
    const auto clock = measure_anchored(workspace.mReferenceAudio, capture, *first_pass.first_preamble_sample, options.clock, workspace.mClock);
    if (!clock)
    {
        return clock.error();
    }
    workspace.mClockReading = clock.value();
    if (!clock.value().converged)
    {
        // The reading is not trusted (too few windows, or the search stopped at its range's
        // edge): no re-sample on it. The host keeps pass 1's decode.
        return Status{StatusCode::unavailable, "second pass: the transmit clock did not converge"};
    }
    auto ratio = clock.value().ratio;
    if (options.clock_offset_ppm != 0.0)
    {
        ratio = ClockRatio{1.0 / (1.0 + (ratio.error_ppm() + options.clock_offset_ppm) / parts_per_million)};
    }
    resample_on_clock(capture, ratio, resampled);

    SecondPassReport report{};
    report.clock = clock.value();
    report.reference_octets = length.octets;
    report.reference_samples = workspace.mReferenceAudio.size();
    report.length_from_capture = length.from_capture;
    return report;
}

} // namespace modem::m110a

#endif // M110_BODY_RECEIVER_CIR_ENGINE
