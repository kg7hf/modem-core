// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#include "modem/m110a/clock_resampler.hpp"

#if M110_BODY_RECEIVER_CIR_ENGINE

#include "modem/common/convert.hpp"

#include <array>
#include <cmath>
#include <numbers>

namespace modem::m110a
{

using ::modem::common::at;
using ::modem::common::floor_to;
using ::modem::common::to_offset;
using ::modem::common::widen;

namespace
{

constexpr std::size_t taps = 2U * clock_resampler_half_taps; // 64: offsets -31 .. +32 from the floor of the position
constexpr std::ptrdiff_t first_tap_offset = 1 - to_offset(clock_resampler_half_taps);
// The Blackman window over the taps' span: a0 + a1 cos(pi d / half) + a2 cos(2 pi d / half).
constexpr double blackman_a0 = 0.42;
constexpr double blackman_a1 = 0.5;
constexpr double blackman_a2 = 0.08;

// One tap of the window table: cos and sin of the window's two angular steps at the tap's
// integer offset, once, so the window at a fractional distance comes from the
// angle-difference identities, two multiplications a tap instead of two cosines.
struct Tap
{
    std::ptrdiff_t offset{}; // -31 .. +32 from the floor of the position
    double cos1{};
    double sin1{};
    double cos2{};
    double sin2{};
    double sign{}; // (-1)^offset: sin(pi (f - i)) = (-1)^i sin(pi f)
};

constexpr double second_harmonic = 2.0; // the window's second cosine runs at twice the first's angle

struct WindowTable
{
    std::array<Tap, taps> tap{};

    // -------------------------------------------------------------------------
    // WindowTable::WindowTable  (each tap's cosines, sines and sign, computed once)
    // -------------------------------------------------------------------------
    // 50K view: Precomputes the part of every tap that does not depend on the output's
    //   fractional position, so resample_on_clock evaluates no cosine per tap.
    // Detailed view: With step = pi / 32, the tap at offset i (-31 .. +32 from the floor of
    //   the position) stores cos(step i), sin(step i), cos(2 step i), sin(2 step i) and
    //   (-1)^i. At a fraction f the window's arguments are step (f - i) and 2 step (f - i),
    //   and cos(a - b) = cos a cos b + sin a sin b makes each of them two products with
    //   this table; the sign gives sin(pi (f - i)) = (-1)^i sin(pi f). The parity comes
    //   from the integer offset, not from a floating-point remainder.
    // 5th-grade view: Work out each tap's fixed numbers once and write them on a card, so
    //   the busy loop only has to read them.
    // -------------------------------------------------------------------------
    WindowTable() noexcept
    {
        const double step = std::numbers::pi / static_cast<double>(clock_resampler_half_taps);
        std::ptrdiff_t offset = first_tap_offset;
        for (Tap& entry : tap)
        {
            const auto distance = static_cast<double>(offset);
            entry.offset = offset;
            entry.cos1 = std::cos(step * distance);
            entry.sin1 = std::sin(step * distance);
            entry.cos2 = std::cos(second_harmonic * step * distance);
            entry.sin2 = std::sin(second_harmonic * step * distance);
            entry.sign = offset % 2 == 0 ? 1.0 : -1.0;
            ++offset;
        }
    }
};

// The table, built once, on first use.
const WindowTable& window_table() noexcept
{
    static const WindowTable table{};
    return table;
}

} // namespace

// -----------------------------------------------------------------------------
// resample_on_clock  (the capture read onto the measured transmit clock)
// -----------------------------------------------------------------------------
// 50K view: Writes the capture as a receiver whose sample clock matched the transmitter's
//   would have recorded it, so the burst arrives at the nominal 20 samples per symbol and
//   a receiver that follows no drift reads it as clock-free.
// Detailed view: Output sample m reads the input at p = ratio * m in double; the capture's
//   first sample is the pivot, so input sample L lands at output L / ratio. With
//   w = floor(p) and f = p - w in [0, 1), output[m] is the sum over the 64 taps
//   i = -31 .. +32 of input[w + i] sinc(f - i) window(f - i), with
//   window(d) = 0.42 + 0.5 cos(pi d / 32) + 0.08 cos(2 pi d / 32), a Blackman window over
//   the 64-sample span that is zero at d = +-32. Per output sample it evaluates sin(pi f)
//   and the four cosines and sines of f once; per tap the sinc is
//   (-1)^i sin(pi f) / (pi (f - i)) (1 where f - i is 0) and the window two products with
//   the table. A tap before the input's first sample or past its last adds nothing, so an
//   output sample whose taps all lie past the input's end is zero. Accumulates in double,
//   stores float; output.size() samples whatever the input's length.
// 5th-grade view: The recording ran a little too fast or too slow; this plays it back at
//   the right speed by working out, for every new sample, the value between the old ones
//   from its 64 neighbours.
// -----------------------------------------------------------------------------
void resample_on_clock(std::span<const float> input, ClockRatio ratio, std::span<float> output) noexcept
{
    const auto& table = window_table();
    const double step = std::numbers::pi / static_cast<double>(clock_resampler_half_taps);
    const auto input_count = to_offset(input.size());
    for (std::size_t m = 0U; m < output.size(); ++m)
    {
        const double position = ratio.value * static_cast<double>(m);
        const double whole = std::floor(position);
        const double fraction = position - whole; // in [0, 1)
        const auto whole_index = floor_to<std::ptrdiff_t>(whole);
        // sinc(f - i) = sin(pi (f - i)) / (pi (f - i)) with sin(pi (f - i)) = (-1)^i sin(pi f);
        // the window at f - i from cos(a - b) and the table above.
        const double sin_pi_f = std::sin(std::numbers::pi * fraction);
        const double cos_f1 = std::cos(step * fraction);
        const double sin_f1 = std::sin(step * fraction);
        const double cos_f2 = std::cos(second_harmonic * step * fraction);
        const double sin_f2 = std::sin(second_harmonic * step * fraction);
        double acc = 0.0;
        for (const Tap& tap : table.tap)
        {
            const auto index = whole_index + tap.offset;
            if (index < 0 || index >= input_count)
            {
                continue;
            }
            const double distance = fraction - static_cast<double>(tap.offset);
            const double sinc = distance == 0.0 ? 1.0 : tap.sign * sin_pi_f / (std::numbers::pi * distance);
            const double window = blackman_a0 + blackman_a1 * (cos_f1 * tap.cos1 + sin_f1 * tap.sin1) + blackman_a2 * (cos_f2 * tap.cos2 + sin_f2 * tap.sin2);
            acc += widen<double>(at(input, index)) * sinc * window;
        }
        output[m] = static_cast<float>(acc);
    }
}

} // namespace modem::m110a

#endif // M110_BODY_RECEIVER_CIR_ENGINE
