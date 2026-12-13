// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#include "modem/common/convert.hpp"
#include "modem/m110a/serial_burst_capture.hpp"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <atomic>
#include <bit>
#include <cinttypes>
#include <cstdint>
#include <cstdio>
#include <thread>
#include <vector>

// =============================================================================
// serial_burst_capture_tests - the whole-block capture ring (m110a).
// =============================================================================
// A standalone executable on purpose, like modem_units_tests: it must not add
// to the portable suite's conserved check total. Two parts:
//  - the single-threaded contract: clamping to the ring, the truncated flag,
//    hold()'s head-preserving rule and the dropped count, exact sample values;
//  - a bounded two-thread run in the product's shape (audio-thread push and
//    hold/release, decode-thread copy) that fails if copy() ever returns a
//    sample other than the one pushed at its index, or misreports truncation.
//    copy() once read a block the producer was still writing and reported the
//    torn window as clean; this is the regression guard for that. The CHECK
//    count is fixed whatever the scheduling, and on the fixed ring the result
//    does not depend on it either: only how hard the race is exercised does.
// The first of the test_support suites moved to Catch2 (2026-10-12): the cases
// are the same checks in the same order, each its own CTest test.
// =============================================================================

using ::modem::common::SampleSpan;
using ::modem::m110a::SerialBurstAudioCapture;
using ::modem::m110a::SerialBurstCaptureWindow;

namespace
{

// Every sample carries its own absolute index (exact in a float below 2^24; a
// ring lap is far shorter), so a sample from the wrong lap can never pass.
float indexed_sample(std::uint64_t index) noexcept
{
    constexpr std::uint64_t exact_range = 1ULL << 24;
    return modem::common::as_real(index % exact_range);
}

bool holds_its_own_samples(const SerialBurstCaptureWindow& window, const std::vector<float>& out) noexcept
{
    if (window.last_sample - window.first_sample != out.size())
    {
        return false;
    }

    for (std::size_t offset = 0U; offset < out.size(); ++offset)
    {
        if (std::bit_cast<std::uint32_t>(out[offset]) != std::bit_cast<std::uint32_t>(indexed_sample(window.first_sample + offset)))
        {
            return false;
        }
    }

    return true;
}

void push_indexed(SerialBurstAudioCapture& capture, std::vector<float>& block, std::size_t count) noexcept
{
    block.resize(count);
    const auto written = capture.written();

    for (std::size_t offset = 0U; offset < count; ++offset)
    {
        block[offset] = indexed_sample(written + offset);
    }

    capture.push(SampleSpan{block});
}

struct ConcurrentTally
{
    std::uint64_t windows{};
    std::uint64_t torn{};       // a returned sample is not the one pushed at its index
    std::uint64_t misflagged{}; // truncated disagrees with first_sample > requested, or data past the requested end
    std::uint64_t truncated{};
    std::uint64_t samples{}; // returned, and so verified
};

// The audio thread pushes index-carrying blocks as fast as it can and toggles a
// hold now and then (the product's pattern: hold at written - lead); this
// thread copies windows at, just above and just below the ring's floor, where
// a producer that is mid-block overwrites what is being read.
ConcurrentTally run_concurrent(std::size_t capacity, std::size_t block_size, std::uint64_t windows) noexcept
{
    SerialBurstAudioCapture capture;
    ConcurrentTally tally{};

    if (!capture.configure(capacity).is_ok())
    {
        return tally;
    }

    std::atomic<bool> stop{false};
    std::thread audio(
        [&capture, &stop, capacity, block_size]
        {
            std::vector<float> block;
            std::uint64_t pushes = 0U;
            bool held = false;

            while (!stop.load(std::memory_order_relaxed))
            {
                if (pushes % 11U == 5U)
                {
                    if (held)
                    {
                        capture.release();
                    }
                    else
                    {
                        const auto written = capture.written();
                        capture.hold(written >= capacity / 2U ? written - capacity / 2U : 0U);
                    }

                    held = !held;
                }

                push_indexed(capture, block, block_size);
                ++pushes;
            }
        });

    const std::uint64_t reach = 2U * block_size;
    std::vector<float> out;
    std::uint64_t attempt = 0U;

    while (tally.windows < windows)
    {
        const auto written = capture.written();

        if (written < capacity)
        {
            continue;
        }

        const auto floor = written - capacity;
        std::uint64_t first = floor;
        std::uint64_t last = written;

        switch (attempt++ % 3U)
        {
        case 1U:
            first = floor + attempt % (reach + 1U);
            last = first + 1U + attempt % (2U * reach);
            break;
        case 2U:
            first = floor - std::min<std::uint64_t>(floor, attempt % (block_size + 1U));
            break;
        default:
            break;
        }

        const auto window = capture.copy(first, last, out);
        ++tally.windows;
        tally.truncated += window.truncated ? 1U : 0U;
        tally.samples += out.size();
        tally.torn += holds_its_own_samples(window, out) ? 0U : 1U;
        // An empty window may sit past `last` (its whole range was already gone);
        // a non-empty one never may.
        const bool misflagged = window.truncated != (window.first_sample > first) || (!out.empty() && window.last_sample > last);
        tally.misflagged += misflagged ? 1U : 0U;
    }

    stop.store(true, std::memory_order_relaxed);
    audio.join();
    return tally;
}

} // namespace

TEST_CASE("A disabled ring is a no-op", "[capture]")
{
    SerialBurstAudioCapture capture;
    std::vector<float> block;
    std::vector<float> out(3U, 1.0F);
    CHECK(capture.configure(0U).is_ok());
    CHECK(!capture.enabled());
    push_indexed(capture, block, 16U);
    CHECK(capture.written() == 0U);
    const auto window = capture.copy(0U, 10U, out);
    CHECK(out.empty());
    CHECK(!window.truncated);
    CHECK((window.first_sample == 0U && window.last_sample == 0U));
}

TEST_CASE("A rolling ring clamps the window to what it holds and flags what rolled away", "[capture]")
{
    SerialBurstAudioCapture capture;
    std::vector<float> block;
    std::vector<float> out;
    CHECK(capture.configure(64U).is_ok());
    CHECK(capture.capacity() == 64U);

    push_indexed(capture, block, 40U);
    auto window = capture.copy(0U, 40U, out);
    CHECK((!window.truncated && window.first_sample == 0U && window.last_sample == 40U));
    CHECK(holds_its_own_samples(window, out));

    // The end clamps to written(); that is not truncation.
    window = capture.copy(10U, 100U, out);
    CHECK((!window.truncated && window.first_sample == 10U && window.last_sample == 40U));
    CHECK(holds_its_own_samples(window, out));

    // Rolled past the start: clamped to written - capacity and flagged.
    push_indexed(capture, block, 40U);
    window = capture.copy(0U, 80U, out);
    CHECK((window.truncated && window.first_sample == 16U && window.last_sample == 80U));
    CHECK(holds_its_own_samples(window, out));
    window = capture.copy(16U, 80U, out);
    CHECK((!window.truncated && out.size() == 64U));

    // Nothing to return: a future window and an inverted one.
    window = capture.copy(80U, 90U, out);
    CHECK((!window.truncated && out.empty() && window.first_sample == 80U));
    window = capture.copy(50U, 40U, out);
    CHECK((!window.truncated && out.empty()));

    // One block longer than the ring keeps only its last capacity samples.
    push_indexed(capture, block, 200U);
    window = capture.copy(0U, 280U, out);
    CHECK((window.truncated && window.first_sample == 216U && window.last_sample == 280U));
    CHECK(holds_its_own_samples(window, out));
}

TEST_CASE("A hold preserves the head and drops what would overwrite it", "[capture]")
{
    SerialBurstAudioCapture capture;
    std::vector<float> block;
    std::vector<float> out;
    CHECK(capture.configure(64U).is_ok());
    push_indexed(capture, block, 100U);

    // Held at 90: room for 64 - (100 - 90) = 54 more samples, the rest dropped.
    capture.hold(90U);
    push_indexed(capture, block, 100U);
    CHECK(capture.written() == 200U);
    CHECK(capture.dropped() == 46U);
    auto window = capture.copy(90U, 154U, out);
    CHECK((!window.truncated && !window.dropped && window.first_sample == 90U && window.last_sample == 154U));
    CHECK(holds_its_own_samples(window, out));
    CHECK(capture.copy(90U, 200U, out).dropped);

    push_indexed(capture, block, 10U);
    CHECK(capture.written() == 210U);
    CHECK(capture.dropped() == 56U);

    // Released: the ring rolls over the head again.
    capture.release();
    push_indexed(capture, block, 10U);
    window = capture.copy(90U, 220U, out);
    CHECK((window.truncated && window.dropped && window.first_sample == 210U && window.last_sample == 220U));
    CHECK(holds_its_own_samples(window, out));
}

TEST_CASE("A later capture recovers after held overflow without shifting the audio clock", "[capture][overflow]")
{
    SerialBurstAudioCapture capture;
    std::vector<float> block;
    std::vector<float> out;
    REQUIRE(capture.configure(64U).is_ok());
    push_indexed(capture, block, 16U);
    capture.hold(0U);
    push_indexed(capture, block, 80U);
    CHECK(capture.written() == 96U);
    CHECK(capture.dropped() == 32U);
    CHECK(capture.copy(0U, 96U, out).dropped);
    capture.release();
    push_indexed(capture, block, 16U);
    const auto window = capture.copy(96U, 112U, out);
    CHECK_FALSE(window.dropped);
    CHECK_FALSE(window.truncated);
    CHECK(out.size() == 16U);
    CHECK(holds_its_own_samples(window, out));
    CHECK(capture.dropped() == 32U);
}

TEST_CASE("Copy never returns a torn sample while the audio thread pushes", "[capture]")
{
    // The product's shape (480-sample audio blocks), and a block longer than
    // the ring, where every push overwrites the whole window.
    const auto product = run_concurrent(4096U, 480U, 20000U);
    CHECK(product.windows == 20000U);
    CHECK(product.torn == 0U);
    CHECK(product.misflagged == 0U);

    const auto lapping = run_concurrent(256U, 480U, 20000U);
    CHECK(lapping.windows == 20000U);
    CHECK(lapping.torn == 0U);
    CHECK(lapping.misflagged == 0U);

    std::printf("  concurrent copy: %" PRIu64 " + %" PRIu64 " windows, %" PRIu64 " + %" PRIu64 " truncated, %" PRIu64 " + %" PRIu64 " samples checked, %" PRIu64 " + %" PRIu64 " torn\n",
                product.windows, lapping.windows, product.truncated, lapping.truncated, product.samples, lapping.samples, product.torn, lapping.torn);
}
