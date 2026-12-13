// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#include "modem/common/dsp/fft.hpp"

#include "modem/common/constants.hpp"
#include "modem/common/convert.hpp"
#include "modem/common/status.hpp"

#include <cmath>
#include <concepts>
#include <numbers>
#include <utility>

namespace modem::common
{

namespace
{

// critical_error unless n is an fft size: a power of two, at least two.
void check_fft_size(std::size_t n) noexcept
{
    if (!is_fft_size(n))
    {
        critical_error(Status{StatusCode::invalid_argument, "fft: the size is not a power of two"});
    }
}

// -----------------------------------------------------------------------------
// bit_reverse  (the input permutation every radix-2 transform here starts with)
// -----------------------------------------------------------------------------
// 50K view: The bit-reversal permutation every radix-2 transform here starts with, so the
//   in-place butterflies that follow produce the output in natural order.
// Detailed view: i counts from 1 while j holds the bit reversal of i over log2(n) bits,
//   advanced by a reversed increment: from the top bit (n >> 1) down, the set bits of j
//   are cleared until the first clear one, which is set. A pair is swapped once, when
//   i < j; an index equal to its own reversal stays. A template, so fft_in_place and both
//   plan precisions share it.
// 5th-grade view: Shuffle the cards by reading each card's position number backwards in
//   binary, so the later steps can combine neighbours.
// -----------------------------------------------------------------------------
template <class Value> void bit_reverse(std::span<Value> a) noexcept
{
    const auto n = a.size();
    for (std::size_t i = 1U, j = 0U; i < n; ++i)
    {
        std::size_t bit = n >> 1U;
        for (; (j & bit) != 0U; bit >>= 1U)
        {
            j ^= bit;
        }
        j ^= bit;
        if (i < j)
        {
            std::swap(a[i], a[j]);
        }
    }
}

} // namespace

// -----------------------------------------------------------------------------
// fft_in_place  (the detection-grade forward transform)
// -----------------------------------------------------------------------------
// 50K view: The CW tone canceller's transform, verbatim: the bit-reversal permutation,
//   then each stage's butterflies with the twiddle advanced by one multiplication per
//   butterfly.
// Detailed view: For each stage len = 2, 4, ..., n the step wlen = exp(-2 pi i / len) is
//   formed once in float; within each group of len values w starts at 1, and every
//   butterfly (u + v w, u - v w) is followed by w *= wlen. That recurrence is the
//   canceller's original arithmetic, kept bit for bit, and the reason its error grows
//   with the stage: about 6e-4 of the magnitudes at 32768 points (fft_tests), where the
//   plan reads each twiddle from a table. No unit of the library calls it since the
//   canceller's port.
// 5th-grade view: Combine pairs, then pairs of pairs, and so on, turning a dial by the same
//   small step each time; the dial's little slips add up on the biggest rounds.
// -----------------------------------------------------------------------------
void fft_in_place(std::span<std::complex<float>> a) noexcept
{
    const auto n = a.size();
    check_fft_size(n);
    bit_reverse(a);
    for (std::size_t len = 2U; len <= n; len <<= 1U)
    {
        const float ang = -two_pi / as_real(len);
        const std::complex<float> wlen{std::cos(ang), std::sin(ang)};
        for (std::size_t i = 0U; i < n; i += len)
        {
            std::complex<float> w{1.0F, 0.0F};
            for (std::size_t k = 0U; k < (len >> 1U); ++k)
            {
                const std::complex<float> u = a[i + k];
                const std::complex<float> v = a[i + k + (len >> 1U)] * w;
                a[i + k] = u + v;
                a[i + k + (len >> 1U)] = u - v;
                w *= wlen;
            }
        }
    }
}

// -----------------------------------------------------------------------------
// BasicFftPlan::prepare  (the twiddle table for one size)
// -----------------------------------------------------------------------------
// 50K view: Builds, once, the table every transform up to `size` reads its twiddles from;
//   the plan's one allocation.
// Detailed view: critical_error unless `size` is an fft size. The table holds size / 2
//   entries exp(-2 pi i k / size): each angle is step * k in double, step = -2 pi / size,
//   and its cosine and sine are rounded once to Real. No recurrence, so the last entry is
//   as accurate as the first. A transform of len points reads every (size / len)-th entry
//   (transform), so one table serves every size up to its own.
// 5th-grade view: Write down every setting of the dial ahead of time, each one measured
//   fresh, instead of turning the dial step by step.
// -----------------------------------------------------------------------------
template <std::floating_point Real> void BasicFftPlan<Real>::prepare(std::size_t size)
{
    check_fft_size(size);
    mSize = size;
    mTwiddles.resize(size / 2U);
    // Each angle reduced exactly in double before the one rounding to Real: no recurrence.
    const double step = -2.0 * std::numbers::pi / static_cast<double>(size);
    for (std::size_t k = 0U; k < mTwiddles.size(); ++k)
    {
        const double angle = step * static_cast<double>(k);
        mTwiddles[k] = {static_cast<Real>(std::cos(angle)), static_cast<Real>(std::sin(angle))};
    }
}

// -----------------------------------------------------------------------------
// BasicFftPlan::transform  (the forward butterflies, twiddles from the table)
// -----------------------------------------------------------------------------
// 50K view: The forward DFT in place for any fft size up to the prepared one. Stage `len`
//   uses every (prepared / len)-th twiddle of the table: exp(-2 pi i k / len).
// Detailed view: critical_error unless the span is an fft size no larger than the prepared
//   one and the table holds prepared / 2 entries (a plan never prepared has size 0). Then
//   bit_reverse and, for each stage len = 2, 4, ..., n, the butterflies u + v w and
//   u - v w with w = table[k * (prepared / len)]: fft_in_place's butterflies with a stride
//   into one table in place of the recurrence.
// 5th-grade view: The same pairing game as the quick version, but every dial setting is
//   read off the printed card instead of turned by hand.
// -----------------------------------------------------------------------------
template <std::floating_point Real> void BasicFftPlan<Real>::transform(std::span<Value> a) const noexcept
{
    const auto n = a.size();
    if (!is_fft_size(n) || n > mSize || mTwiddles.size() != mSize / 2U)
    {
        critical_error(Status{StatusCode::invalid_argument, "FftPlan: the span is not an fft size the plan serves"});
    }
    bit_reverse(a);
    for (std::size_t len = 2U; len <= n; len <<= 1U)
    {
        const std::size_t half = len >> 1U;
        const std::size_t stride = mSize / len;
        for (std::size_t i = 0U; i < n; i += len)
        {
            for (std::size_t k = 0U; k < half; ++k)
            {
                const Value u = a[i + k];
                const Value v = a[i + k + half] * mTwiddles[k * stride];
                a[i + k] = u + v;
                a[i + k + half] = u - v;
            }
        }
    }
}

// The forward transform: transform() as it is.
template <std::floating_point Real> void BasicFftPlan<Real>::forward(std::span<Value> values) const noexcept
{
    transform(values);
}

// -----------------------------------------------------------------------------
// BasicFftPlan::inverse  (the inverse DFT through the forward butterflies)
// -----------------------------------------------------------------------------
// 50K view: The inverse through the forward transform: conjugate in, conjugate out, 1 / N,
//   so inverse(forward(x)) is x to rounding.
// Detailed view: idft(X) = conj(dft(conj(X))) / N: every value is conjugated, the forward
//   transform runs (with its size checks), and every value is conjugated again and scaled
//   by 1 / N in Real. One table serves both directions.
// 5th-grade view: Flip every number in a mirror, run the same machine forwards, flip back
//   and share out evenly: you end where you started.
// -----------------------------------------------------------------------------
template <std::floating_point Real> void BasicFftPlan<Real>::inverse(std::span<Value> values) const noexcept
{
    for (auto& value : values)
    {
        value = std::conj(value);
    }
    transform(values);
    const Real scale = Real{1} / static_cast<Real>(values.size());
    for (auto& value : values)
    {
        value = std::conj(value) * scale;
    }
}

template class BasicFftPlan<float>;
template class BasicFftPlan<double>;

} // namespace modem::common
