// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

// =============================================================================
// completion_deadline.hpp - the backstop on any receive job that waits for a whole burst
// =============================================================================
// A job that holds a burst's output until its best copy is ready (110A's completion pass;
// the family arbiter's hold) is a safety backstop, not a latency target. Run the best
// decoder first: the job should finish and deliver its best copy first on any
// burst, so the backstop is the burst's last end plus the bound or this many times the burst's
// length on the air, whichever is longer. A long burst's job costs more (19 s of processor for
// a 15-block 300L burst; a 9.2 s 9600 bps Appendix C burst decodes in about 27 s). Both numbers
// are to be tightened when the decoders are optimized.
// =============================================================================

#include <cstdint>

namespace modem::common
{

inline constexpr std::uint64_t completion_deadline_bound_seconds = 120U;
inline constexpr std::uint64_t completion_deadline_length_factor = 2U;

// -----------------------------------------------------------------------------
// completion_deadline_sample  (one burst's backstop, in capture samples)
// -----------------------------------------------------------------------------
// 50K view: The capture sample by which a burst's first delivery goes out whether or not its
//   waiting job has made its own (the job's later copies are alternates). 110A's seed_request
//   sets it on the completion job at the hand-off, and the decoder's tick enforces it; the
//   family arbiter's hold uses the same rule. 0 with no bound: no deadline (the tests' inline host).
// Detailed view: The burst's last end plus the longer of bound_samples and
//   completion_deadline_length_factor times the burst's length on the air (its last end less
//   its begin; 0 when the end is not past the begin). With a fixed bound alone, then 30 s, the
//   long loss-of-lock 300L bursts met it while three capture monitors shared the processor
//   (measured on recorded live bursts): the mixed copy went out first and the verified copy
//   only as an alternate, which the DTE never gets.
// 5th-grade view: The first copy must go out by the end of the message plus the set wait, or
//   plus twice the message's length if that is longer.
// -----------------------------------------------------------------------------
[[nodiscard]] constexpr std::uint64_t completion_deadline_sample(std::uint64_t begin_sample, std::uint64_t end_last_sample, std::uint64_t bound_samples) noexcept
{
    if (bound_samples == 0U)
    {
        return 0U;
    }
    const auto on_air = end_last_sample > begin_sample ? end_last_sample - begin_sample : 0U;
    const auto scaled = completion_deadline_length_factor * on_air;
    return end_last_sample + (scaled > bound_samples ? scaled : bound_samples);
}

} // namespace modem::common
