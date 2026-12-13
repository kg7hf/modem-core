// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

// =============================================================================
// serial_burst_capture.hpp - bounded 48 kHz audio ring for whole-block decoding
// =============================================================================
// A host that runs the streaming receiver (BodyReceiveStream) for DCD/EOM/status
// can hand ONE COMPLETE BURST - preamble plus body, as the raw 48 kHz mono audio
// the receiver was fed - to decode_serial_burst at burst end. That is the
// product's 4800 bps "deep decoding" route (Whole-burst/03/05): the whole-block
// entry re-acquires the burst from the audio with its own batch front end, so
// the result is exactly the measured reference decode, independent of the
// streaming front end's state.
//
// This class is the audio-side bookkeeping only: a bounded ring the audio
// thread pushes every captured block into, a window [first, last) the host
// derives from the receiver's burst begin/end instants (lead_samples() before
// begin covers the preamble plus the training latency; tail_samples() after
// end covers the front-end group delay), and a consumer-side copy that returns
// only samples it can prove intact. Single producer (the audio thread's push) /
// single consumer (the decode thread's copy); begin/end bookkeeping
// (hold/release) runs on the producer thread. hold() makes the ring
// HEAD-preserving for the burst: once the burst has filled the ring, further
// samples are dropped rather than overwriting the preamble, so an over-long
// burst decodes truncated instead of not at all. Allocation happens in
// configure() (host side), never in push().
//
// Neither thread ever waits for the other. The producer announces the end of
// the block it is about to write (reserved) BEFORE it touches the ring, and
// publishes its stored end after. Every index below reserved - capacity is being
// or has been overwritten, so copy() treats it as gone: it clamps the window
// start to that floor before copying, and re-reads the floor afterwards to drop
// (and report as truncated) any prefix the producer reserved over while the
// copy ran. The ring slots are relaxed atomics, so that last case - the
// producer lapping into the window during a long copy - is a detected, defined
// event rather than a data race. The memory-order argument is in
// serial_burst_capture.cpp. After held loss, the next write starts a new contiguous
// range at the absolute input position. The floor also excludes everything before
// that range; dropped samples are never squeezed out of the audio timeline.
// =============================================================================

#include "modem/common/status.hpp"
#include "modem/common/types.hpp"
#include "modem/m110a/body_waveform.hpp"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace modem::m110a
{

using ::modem::common::BodyInterleave;
using ::modem::common::SampleSpan;
using ::modem::common::Status;

struct SerialBurstCaptureWindow
{
    std::uint64_t first_sample{}; // absolute sample index of out[0]
    std::uint64_t last_sample{};  // exclusive
    bool truncated{};             // first_sample is later than requested: the prefix is no longer retained
    bool dropped{};               // latest held loss; see copy() for the observed-input boundary; older lost ranges are truncated
};

class SerialBurstAudioCapture
{
public:
    // Ring capacity in samples; 0 disables the capture (push/copy become no-ops).
    // This capacity is the ONLY limit on whole-block burst length: decode_serial_burst
    // accepts any length (see "BURST LENGTH" in serial_burst_decode.cpp). Size it for
    // the longest burst the host must decode plus lead_samples() + tail_samples(); the
    // product host uses whole_block_capture_seconds (default 240 s). A longer burst
    // comes back as a truncated or dropped SerialBurstCaptureWindow, which the host must
    // report, not ignore.
    [[nodiscard]] Status configure(std::size_t capacity_samples);

    [[nodiscard]] bool enabled() const noexcept { return !mRing.empty(); }
    [[nodiscard]] std::size_t capacity() const noexcept { return mRing.size(); }

    // Producer (audio thread): append one captured block. Samples arriving after
    // a held burst has filled the ring are dropped (counted), not written.
    void push(SampleSpan block) noexcept;

    // Producer-thread burst bookkeeping: hold() at the receiver's burst begin
    // (first_sample = the window start, i.e. begin - lead) freezes the ring's
    // head for that burst; release() at burst end (after the consumer has been
    // told the window) lets the ring roll again.
    void hold(std::uint64_t first_sample) noexcept;
    void release() noexcept;

    // Absolute input position, including dropped samples, so later bursts keep
    // the audio clock. dropped() is the cumulative count since configure().
    [[nodiscard]] std::uint64_t written() const noexcept { return mWritten.load(std::memory_order_acquire); }
    [[nodiscard]] std::uint64_t dropped() const noexcept { return mDropped.load(std::memory_order_acquire); }

    // Consumer (decode thread): copy [first_sample, last_sample) into out,
    // clamped to one contiguous range that was published and stayed intact for the
    // whole copy; reports truncation. Every returned sample is the one pushed at
    // its index, whatever the producer does meanwhile.
    // For loss diagnostics through last_sample, first observe written() on this
    // consumer and ensure last_sample <= that observed position. Requests beyond
    // it remain legal, but dropped=false cannot certify the unobserved suffix.
    // Use the returned bounds: an unavailable suffix can shorten the result
    // without setting truncated, which describes removal of a prefix.
    [[nodiscard]] SerialBurstCaptureWindow copy(std::uint64_t first_sample, std::uint64_t last_sample, std::vector<float>& out) const noexcept;

    // Window geometry shared by every host so they decode the same audio:
    // lead = the whole preamble plus a training-latency margin before the
    // receiver's burst-begin instant (the batch acquisition then finds the
    // preamble start inside acquisition_scan_symbols()); tail = the front-end
    // group delay plus one block after the burst-end instant.
    [[nodiscard]] static std::uint64_t lead_samples(BodyInterleave interleave) noexcept;
    [[nodiscard]] static constexpr std::uint64_t tail_samples() noexcept { return 4800U; }
    [[nodiscard]] static constexpr std::size_t acquisition_scan_symbols() noexcept { return 2400U; }

private:
    // Atomic slots: the producer may overwrite a slot while copy() reads it (the
    // copy then discards it), and only an atomic makes that overlap defined. As a
    // type rather than a convention, no plain access can slip in.
    std::vector<std::atomic<float>> mRing;
    std::atomic<std::uint64_t> mReserved{0};       // end of the samples push() is writing
    std::atomic<std::uint64_t> mStored{0};         // end of the samples actually stored
    std::atomic<std::uint64_t> mWritten{0};        // input position, including held loss
    std::atomic<std::uint64_t> mContinuousFrom{0}; // samples before the latest resumed run are no longer copied
    std::atomic<std::uint64_t> mGapFirst{UINT64_MAX};
    std::atomic<std::uint64_t> mGapLast{0};
    std::atomic<std::uint64_t> mDropped{0};
    bool mHeld{};
    std::uint64_t mHeldFirst{};
};

} // namespace modem::m110a
