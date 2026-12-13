// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

/*
================================================================================
serial_burst_capture.cpp - bounded 48 kHz audio ring for whole-block decoding
================================================================================
See serial_burst_capture.hpp. Producer: push()/hold()/release() on the audio
thread. Consumer: copy() on the decode thread.

THE PROTOCOL. Sample index i lives in slot i % capacity, so writing index j
destroys index j - capacity. push() keeps two absolute counters that only ever
grow: mReserved, the end of the block it is ABOUT to write, stored before the
first slot store; and mStored, the end of what it HAS written, stored after
the last one. Between pushes they are equal. At any instant, then, every index
below mReserved - capacity (the floor) is overwritten or mid-overwrite, and
every index in [floor, mStored) holds its own sample. copy():

  1. loads mStored (the window ends there at the latest), then mReserved, and
     clamps the window start to the floor. No slot of a block whose
     reservation this load sees is ever read - in particular the block in
     flight when the copy starts: mStored does not count it yet, so a clamp
     to mStored - capacity alone would read its slots while they hold a mix
     of two laps, and report the window as clean.
  2. copies the window, oldest sample first.
  3. re-loads mReserved and drops the prefix below the new floor: whatever the
     producer began writing while the copy ran.

A block reserved during step 2 can still overlap the copy, when the window
starts within that block's reach of the floor. Preventing it would mean
stalling the audio thread, so it is made harmless instead: the slots are
atomics, so the overlap is not a data race and a load returns the old or the
new sample, never a mix; and step 3 is guaranteed to see the block, so the
overlapped samples are discarded, never returned.

MEMORY ORDERS.
  mStored   release store after the slot stores / acquire load in step 1.
             Every slot store below mStored happens-before the copy, so a
             slot in [floor, written) yields that index's sample, never an
             older lap's.
  mReserved  push(): relaxed store, THEN a release fence, THEN the slot
             stores. copy() step 3: the slot loads, THEN an acquire fence,
             THEN a relaxed load. If a step-2 load read a sample from a block
             reserved after step 1, the producer's fence synchronizes with the
             consumer's ([atomics.fences]), so step 3 sees that reservation or
             a later one and the slot's index falls below the new floor. A
             release STORE of mReserved would not do: it orders what precedes
             it, and the slot stores follow it.
             Step 1 loads mReserved with acquire, after the acquire load of
             mStored: it sees at least the reservation of every block mStored
             covers (so the floor is never below mStored - capacity), and no
             slot load of step 2 can be performed ahead of it.
  slots      relaxed: all ordering comes from the counters and fences above.
  mDropped   a statistic; relaxed increment, acquire load.

HELD LOSS. mWritten advances over every pushed sample, including held loss.
mStored still ends at the last stored sample. Before storing after a gap,
mContinuousFrom moves to the new run's start, before the reservation's release
fence. The first floor check excludes the old contiguous range. The later
mContinuousFrom load conservatively revalidates that floor; the reservation
and slot fences above remain the overwrite check during a copy. copy() returns
one contiguous range, never samples joined across a hole. Older unavailable
ranges are reported by the retained floor as truncated.

GAP DIAGNOSTICS. push() publishes mWritten with release after its gap metadata.
A consumer that first observes written() with acquire and then copies an end
at or below that position has the gap metadata published through that end.
Copying beyond the observed position is allowed and still returns only intact
samples, but dropped=false cannot certify an unobserved suffix: a producer in
flight need not have published its complete gap pair yet. The returned range
remains authoritative; a missing suffix need not set the prefix-truncation flag.

Without held loss, whenever push() does not run during a copy, the two
counters are equal and steps 1 and 3 reduce to the mStored - capacity clamp:
same samples, same flags.
================================================================================
*/

#include "modem/m110a/serial_burst_capture.hpp"

#include "modem/common/convert.hpp"

#include <algorithm>
#include <atomic>

#include "modem/common/status.hpp"
namespace modem::m110a
{

using ::modem::common::advance_by;
using ::modem::common::BodyInterleave;
using ::modem::common::clamp_to_size;
using ::modem::common::narrow;
using ::modem::common::ring_slot;
using ::modem::common::SampleSpan;
using ::modem::common::Status;

// push() runs in the audio callback, where an atomic that takes a lock is a
// priority inversion. 32-bit slots are lock-free on every target this compiles
// for. The 64-bit counters are lock-free on the hosts this class runs on
// (x86-64, AArch64), but not on a 32-bit MCU without 64-bit exclusives such as
// the Cortex-M33, where they become libatomic calls a bare-metal toolchain does
// not supply. The ring is host-side, yet embedded builds (M110_EMBEDDED) still
// compile this TU with the rest of the library, so the counter check is scoped
// to host builds; an embedded image that actually uses the class fails to link.
static_assert(std::atomic<float>::is_always_lock_free, "ring slots must be lock-free: push() runs in the audio callback");
#if !defined(M110_EMBEDDED)
static_assert(std::atomic<std::uint64_t>::is_always_lock_free, "the ring counters must be lock-free: push() runs in the audio callback");
#endif

Status SerialBurstAudioCapture::configure(std::size_t capacity_samples)
{
    // std::atomic is neither copyable nor movable, so the ring is rebuilt, not
    // assign()ed; value-initialized slots hold 0.0F.
    mRing = std::vector<std::atomic<float>>(capacity_samples);
    mReserved.store(0U, std::memory_order_release);
    mStored.store(0U, std::memory_order_release);
    mWritten.store(0U, std::memory_order_release);
    mContinuousFrom.store(0U, std::memory_order_release);
    mGapFirst.store(UINT64_MAX, std::memory_order_release);
    mGapLast.store(0U, std::memory_order_release);
    mDropped.store(0U, std::memory_order_release);
    mHeld = false;
    mHeldFirst = 0U;
    return Status::success();
}

void SerialBurstAudioCapture::push(SampleSpan block) noexcept
{
    if (mRing.empty() || block.empty())
    {
        return;
    }

    const std::uint64_t capacity = mRing.size();
    const auto written = mWritten.load(std::memory_order_relaxed); // this thread is its only writer
    std::size_t accepted = block.size();

    if (mHeld)
    {
        // Head-preserving: never let the burst's own samples overwrite its start.
        const auto room = written >= mHeldFirst && written - mHeldFirst < capacity ? capacity - (written - mHeldFirst) : 0U;
        accepted = clamp_to_size(room, block.size());
    }

    if (accepted != 0U)
    {
        if (written != mStored.load(std::memory_order_relaxed))
        {
            // A held overflow left a hole in the audio timeline. Retire the old
            // contiguous range before reusing any slot, under the same fence as
            // the overwrite reservation. Copies never join samples across it.
            mContinuousFrom.store(written, std::memory_order_relaxed);
        }
        // Announce the overwrite before making it; the fence keeps this store
        // ahead of every slot store below (see MEMORY ORDERS).
        mReserved.store(written + accepted, std::memory_order_relaxed);
        std::atomic_thread_fence(std::memory_order_release);

        auto slot = ring_slot(written, mRing.size());

        for (const float sample : block.first(accepted))
        {
            mRing[slot].store(sample, std::memory_order_relaxed);
            slot = slot + 1U == mRing.size() ? 0U : slot + 1U;
        }

        mStored.store(written + accepted, std::memory_order_release);
    }

    if (accepted < block.size())
    {
        if (accepted != 0U || mGapLast.load(std::memory_order_relaxed) != written || mGapFirst.load(std::memory_order_relaxed) == UINT64_MAX)
        {
            mGapFirst.store(written + accepted, std::memory_order_relaxed);
        }
        mGapLast.store(written + block.size(), std::memory_order_release);
        mDropped.fetch_add(block.size() - accepted, std::memory_order_relaxed);
    }
    mWritten.store(written + block.size(), std::memory_order_release);
}

void SerialBurstAudioCapture::hold(std::uint64_t first_sample) noexcept
{
    mHeld = true;
    mHeldFirst = first_sample;
}

void SerialBurstAudioCapture::release() noexcept
{
    mHeld = false;
}

SerialBurstCaptureWindow SerialBurstAudioCapture::copy(std::uint64_t first_sample, std::uint64_t last_sample, std::vector<float>& out) const noexcept
{
    SerialBurstCaptureWindow window{};
    window.first_sample = first_sample;
    window.last_sample = first_sample;
    const auto gap_first_before = mGapFirst.load(std::memory_order_acquire);
    const auto finish = [&]() noexcept
    {
        const auto gap_first = std::min(gap_first_before, mGapFirst.load(std::memory_order_acquire));
        window.dropped = gap_first < last_sample && first_sample < mGapLast.load(std::memory_order_acquire);
        return window;
    };
    out.clear();

    if (mRing.empty())
    {
        return finish();
    }

    const std::uint64_t capacity = mRing.size();
    const auto floor_of = [capacity](std::uint64_t reserved) noexcept { return reserved > capacity ? reserved - capacity : 0U; };

    // Step 1 (see the top of this file): nothing the producer has announced is read.
    const auto written = mStored.load(std::memory_order_acquire);
    const auto floor_before = std::max(floor_of(mReserved.load(std::memory_order_acquire)), mContinuousFrom.load(std::memory_order_acquire));
    auto first = first_sample;
    const auto last = std::min(last_sample, written);

    if (first < floor_before)
    {
        first = floor_before;
        window.truncated = true;
    }

    if (last <= first)
    {
        window.first_sample = first;
        window.last_sample = first;
        return finish();
    }

    // Step 2: oldest first. The samples nearest the floor are the ones the
    // producer's next block overwrites, so reading them first shrinks any
    // overlap step 3 has to drop.
    out.resize(narrow<std::size_t>(last - first)); // at most one ring's worth
    auto slot = ring_slot(first, mRing.size());

    for (float& sample : out)
    {
        sample = mRing[slot].load(std::memory_order_relaxed);
        slot = slot + 1U == mRing.size() ? 0U : slot + 1U;
    }

    // Step 3: drop what the producer reserved over during the copy. The fence
    // pairs with push()'s release fence, so this load cannot miss a block
    // whose samples the loop above saw.
    std::atomic_thread_fence(std::memory_order_acquire);
    const auto floor_after = std::max(floor_of(mReserved.load(std::memory_order_relaxed)), mContinuousFrom.load(std::memory_order_relaxed));

    if (first < floor_after)
    {
        const auto overwritten = clamp_to_size(floor_after - first, out.size());
        out.erase(out.begin(), advance_by(out.begin(), overwritten));
        first += overwritten;
        window.truncated = true;
    }

    window.first_sample = first;
    window.last_sample = first + out.size();
    return finish();
}

std::uint64_t SerialBurstAudioCapture::lead_samples(BodyInterleave interleave) noexcept
{
    constexpr std::uint64_t samples_per_symbol = body_audio_sample_rate_hz / body_symbol_rate_baud;
    // Whole preamble + 0.35 s: the receiver's burst-begin fires after its
    // (sliced, resumable) preamble training completes, up to a few hundred ms
    // after the last preamble symbol; the batch acquisition scans
    // acquisition_scan_symbols() (1 s) from the window start for the prefix.
    return body_preamble_symbols(interleave) * samples_per_symbol + body_audio_sample_rate_hz * 35U / 100U;
}

} // namespace modem::m110a
