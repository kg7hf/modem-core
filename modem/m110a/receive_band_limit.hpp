// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

// =============================================================================
// receive_band_limit.hpp - the band-limiting pre-filter of the receive input stage
// =============================================================================
// Why. An interferer outside the 110A band reached the decoder. P32 set i put an RTTY pair at
// 3415 and 3585 Hz, 10 dB above a 1200S signal on the moderate channel (1 ms, 0.5 Hz). The
// receive matched filter (RRC, rolloff 0.35, 161 taps) passes 3415 Hz at -24 dB, so the lower
// tone arrived 14 dB under the signal; the noise estimate stopped falling at 0.04 and the
// 1200S knee moved from 11.25 to 22.8 dB SNR. 600L, with a 5.1 dB knee, had the margin and
// lost nothing. A narrower matched filter (rolloff 0.25) removed the effect but moved the
// in-band tuning (heldout1 588 to 581 exact, one 75L burst with bit errors), so it was
// rejected. A steep linear-phase bandpass ahead of everything leaves the matched filter and
// the timing filter alone: paired on the same renders it took the 1200S knee back to 11.25 dB
// and matched the shipped receiver on Table 10.1 1200S at 50 seeds, heldout1, 75L and the +-75 Hz
// carrier-offset edge (the oracle on).
//
// The filter. 2001 taps, 230 to 3370 Hz at 48 kHz: a Kaiser-windowed sinc with beta 8, scaled
// to unit gain at the band's centre (1800 Hz). Its response is flat within 0.001 dB over 350
// to 3250 Hz, -1.7 dB at 3350 Hz, -38 dB at 3415 Hz, -90 dB at 3500 Hz and -46 dB at 180 Hz.
// The group delay is 1000 samples (20.8 ms); the stage holds that many back, so the filtered
// sample at position n is raw sample n's (receive_input_stage.hpp).
//
// How it runs. Overlap-save by transform (FftPlan, 4096 points): for each block of at most
// maximum_block_samples the last tap_count - 1 inputs and the block are transformed,
// multiplied by the taps' spectrum and inverted, and the block's part of the result is the
// causal output y[n] = sum over k of h[k] x[n - k], one per sample in, in float. That is two
// 4096-point transforms per block, about 20 M floating-point operations a second at the
// terminal's 240-sample block; the direct form would be 96 M multiply-adds a second.
//
// Host-only, under M110_RECEIVE_BAND_LIMIT. The M33 build keeps its chain until the filter
// is sized for it.
// =============================================================================

#include "modem/common/dsp/fft.hpp"

#include <complex>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace modem::m110a
{

class ReceiveBandLimit
{
public:
    static constexpr std::uint32_t sample_rate_hz = 48000U;
    static constexpr std::size_t tap_count = 2001U;
    static constexpr std::size_t group_delay_samples = (tap_count - 1U) / 2U; // 1000: the taps' centre
    static constexpr double low_edge_hz = 230.0;
    static constexpr double high_edge_hz = 3370.0;
    static constexpr double kaiser_beta = 8.0;
    // The largest block process() takes in one call (the stage's bound).
    static constexpr std::size_t maximum_block_samples = 480U;
    // Holds the history (tap_count - 1) and a block: the one transform size.
    static constexpr std::size_t fft_size = 4096U;
    static_assert(::modem::common::is_fft_size(fft_size));
    static_assert(fft_size >= tap_count - 1U + maximum_block_samples);

    // Computes the taps and their spectrum and clears the history: the one allocation.
    void prepare();

    [[nodiscard]] bool prepared() const noexcept { return !mTaps.empty(); }

    // Clears the history, so the next block starts a run; the taps stay.
    void reset() noexcept;

    // The taps h[0 .. tap_count), symmetric about group_delay_samples.
    [[nodiscard]] std::span<const float> taps() const noexcept { return mTaps; }

    // The block through the filter: out[i] is the causal output for in[i], group_delay_samples
    // behind the zero-phase one. out.size() == in.size() <= maximum_block_samples, after
    // prepare() (a precondition trap otherwise).
    void process(std::span<const float> in, std::span<float> out) noexcept;

private:
    std::vector<float> mTaps;
    std::vector<std::complex<float>> mTapSpectrum; // the taps' fft_size-point transform
    std::vector<float> mHistory;                   // the last tap_count - 1 inputs
    std::vector<std::complex<float>> mWork;
    ::modem::common::FftPlan mPlan;
};

} // namespace modem::m110a
