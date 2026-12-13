// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

#include "modem/common/status.hpp"
#include "modem/common/types.hpp"
#include "modem/m110a/body_waveform.hpp"

#include <array>
#include <cstddef>
#include <span>

// =============================================================================
// synchronization.hpp - acquisition and delay-spread estimation
// =============================================================================
// This header declares the receiver's FRONT DOOR: the primitives that locate a
// MIL-STD-188-110B body burst in symbol-rate complex baseband and hand the rest
// of the receiver a locked reference (BodyAcquisition). The demodulation loops
// (root-raised-cosine matched filter, early-late symbol timing, and the
// decision-directed CarrierTracker PLL) are in modem/common/dsp/timing_recovery.hpp.
//
// Read this header as two groups:
//   1. Acquisition: BodyAcquisitionConfig / BodyAcquisition (+ diagnostics) and
//      acquire_body_preamble(), with the candidate-evaluation primitives a
//      streaming receiver can call one rolling position at a time
//      (make_body_prefix_reference, estimate_body_prefix_frequency_radians,
//      body_prefix_correlation, characterize_body_candidate,
//      body_candidate_is_valid), and the streaming scan's retry of an invalid
//      designator read at the prefix peak (refine_body_designator over a
//      BodyCandidateHalfWindow).
//   2. Delay-spread: estimate_body_preamble_delay_spread() + its profile, used
//      to pick the equalizer geometry before training.
//
// The full teaching walkthrough - pipeline diagram, worked example with toy
// numbers, equations, fading-failure modes, and debugging signals - is in
//   modem/m110a/synchronization-and-acquisition-explainer.md
// Implementation and governed-evidence rationale are in synchronization.cpp.
// =============================================================================

namespace modem::m110a
{

using ::modem::common::IQSampleSpan;
using ::modem::common::MutableIQSampleSpan;
using ::modem::common::Result;
using ::modem::common::Status;

struct BodyAcquisitionConfig
{
    float symbol_rate_hz{2400.0F};
    float minimum_correlation{0.75F};
    float maximum_frequency_offset_hz{120.0F};
    std::size_t maximum_start_symbol{};
    // Earliest-path anchoring, the default (`false` restores the acquisition
    // from before it exactly). On a multipath channel every
    // propagation path produces its own consensus group, offset by the path
    // delay and all describing the same transmission; the earlier rule kept
    // the group with the most supporting segments (then correlation), which
    // on two equal-power paths is the ECHO in roughly a third of realizations
    // (measured: 34 % at 300L, 32 % at 150L, 36 % at 75L on the corrected
    // channel, carrying two thirds of the 300L error mass and all of the
    // 150L/75L error mass). The direct path then sits at a negative lag that
    // neither the delay-spread estimator (lags 0..15) nor the equalizer's
    // precursor span can reach, and the countdown decoded on that anchor can
    // be off by a segment or two. With this flag the winner is re-anchored to
    // the EARLIEST path of the same transmission (consensus group, then a
    // multi-segment negative-lag prefix search), the designators and
    // countdown are re-decoded on it, and the body boundary is the majority
    // over every preamble segment. Measured: 300L 4.36e-2 -> 4.30e-3 on the
    // tuning block, held-out block 3.84e-2 -> 4.03e-3; with the absolute
    // collapse trigger 1.22e-5.
    bool anchor_earliest_path{true};
    std::size_t anchor_maximum_path_delay_symbols{15U};
    // Re-anchor only when the earlier path lies BEYOND the short geometry's
    // precursor reach (24 T/2 taps, cursor 12 = 6 symbols). Inside that reach
    // the shipped receiver already equalizes a precursor path (600L/1200L/2400L
    // at 2 ms = 5 symbols: zero errors on hundreds of "ds=0" trials), and
    // moving the anchor there only re-rolls a marginal DFE (measured: 2400L
    // 10 -> 77 errors over 200 seeds when re-anchoring at 5 symbols). The
    // 5 ms rows sit at 12 symbols, far beyond the reach.
    std::size_t anchor_minimum_path_delay_symbols{7U};
};

// What the earliest-path anchor step measured and chose, kept
// on the acquisition for the host's diagnostics: the precursor search's
// earliest significant lag and its power fraction of lag 0, the segments it
// accumulated, and how the re-characterization walk fared (segments tried
// and the count rejected by each test) - so a burst that keeps a later-path
// anchor can be traced to the test that kept it.
struct BodyAnchorDiagnostics
{
    // Sidelobe-corrected precursor power at lags 0..15 as a fraction of lag 0.
    std::array<float, 16U> precursor_powers{};
    // Qualifying peaks (earliest first) and the earliest one.
    std::size_t precursor_candidates{};
    std::size_t precursor_lag{};
    float precursor_fraction{};
    std::size_t precursor_segments{};
    std::size_t walk_segments{};
    std::size_t walk_rejected_frequency{};
    std::size_t walk_rejected_correlation{};
    std::size_t walk_rejected_invalid{};
    std::size_t walk_rejected_mode{};
    std::size_t reanchored_lag{};
    bool reanchored{};
};

struct BodyAcquisition
{
    std::size_t first_preamble_symbol{};
    std::size_t detected_segment_symbol{};
    std::size_t first_body_symbol{};
    std::uint8_t preamble_countdown{};
    bool preamble_start_in_buffer{};
    float symbol_rate_hz{body_symbol_rate.per_second_real()};
    float frequency_offset_hz{};
    float carrier_phase_radians{};
    float normalized_correlation{};
    BodyModeRecognition recognition{};
    BodyAnchorDiagnostics anchor{};
};

[[nodiscard]] Result<BodyAcquisition> acquire_body_preamble(IQSampleSpan symbol_rate_input, const BodyAcquisitionConfig& config) noexcept;

// Candidate-evaluation primitives of acquire_body_preamble, exposed so a
// streaming receiver can evaluate one rolling candidate position per step
// instead of re-scanning a whole window every codec block. All operate on
// symbol-rate complex baseband and share the batch scanner's conventions.
//
// The 288-chip sync-scrambled acquisition-prefix reference, written into
// exactly body_preamble_acquisition_prefix_symbols symbols. Constant per
// build - compute once into persistent storage.
void make_body_prefix_reference(std::span<::modem::common::IQSample, body_preamble_acquisition_prefix_symbols> reference) noexcept;
// Differential carrier estimate over the prefix at `start`, radians/symbol.
[[nodiscard]] float estimate_body_prefix_frequency_radians(IQSampleSpan input, std::size_t start, IQSampleSpan reference) noexcept;
// Normalized noncoherent prefix correlation in [0, 1]; carrier_phase_radians
// receives the coherent phase estimate at `start`.
[[nodiscard]] float body_prefix_correlation(IQSampleSpan input, std::size_t start, IQSampleSpan reference, float frequency_radians, float& carrier_phase_radians) noexcept;
// Decodes D1/D2/countdown at the seeded candidate (first_preamble_symbol,
// frequency_offset_hz, carrier_phase_radians, normalized_correlation filled
// in) and resolves mode recognition and the body boundary. The candidate
// start must have at least one whole 480-symbol segment of input ahead.
[[nodiscard]] BodyAcquisition characterize_body_candidate(IQSampleSpan input, BodyAcquisition candidate, const BodyAcquisitionConfig& config) noexcept;
// True when the characterized candidate names a supported mode with an
// internally consistent countdown.
[[nodiscard]] bool body_candidate_is_valid(const BodyAcquisition& candidate) noexcept;
// A bounded view of raw T/2 ring samples. All indices are absolute, and
// retained_first_half also excludes samples from before a frontend reset.
struct BodyCandidateHalfWindow
{
    // The whole T/2 ring (slot = half index % ring.size()).
    IQSampleSpan ring;
    // The candidate's first prefix sample, on the T/2 half it was detected on.
    std::uint64_t first_half{};
    // The oldest half index still readable: the ring's retention and the
    // front end's last reset, whichever is later.
    std::uint64_t retained_first_half{};
    // One past the newest half index written.
    std::uint64_t written_half{};

    // Offset in 48 kHz samples, restricted to [-10, 9]. Returns false before
    // reading when the requested interpolation touches unavailable history.
    [[nodiscard]] bool interpolate(::modem::common::MutableIQSampleSpan output, int offset) const noexcept;
};

// Invalid-only recognition fallback. Scratch holds at least 480 + 15
// symbols (the segment and decode_channel_symbol's echo lookahead). The prefix
// correlation, not the decoded designator, selects one of twenty sample offsets.
// Returned carrier, correlation and coarse sampling grid remain unchanged.
[[nodiscard]] BodyAcquisition refine_body_designator(const BodyCandidateHalfWindow& window, BodyAcquisition coarse, const BodyAcquisitionConfig& config, IQSampleSpan reference,
                                                     ::modem::common::MutableIQSampleSpan scratch) noexcept;

// The prefix reference's own structural power at negative lags 0..maximum_lag
// (at most 15): the reference shifted into the previous segment's known tail,
// scored as a path is (the noncoherent sum of its nine 32-chip block
// correlations; lag 0 is the main path's own power). A measured precursor
// profile subtracts (sidelobe[lag] / sidelobe[0]) x power[0] so the main
// path's sidelobes are not read as an earlier path.
[[nodiscard]] std::array<float, 16U> body_precursor_sidelobe_powers(IQSampleSpan reference, std::size_t maximum_lag) noexcept;
// The same structural power out to lag 31 (the previous segment's whole
// closing channel symbol is known). A path d symbols LATER than the anchor
// puts its own sidelobes into a precursor profile at lag + d: on a 5 ms row
// (d = 12) the one at 23 reads as an earlier path eleven symbols ahead, where
// nothing was sent. A profile that has measured the later path
// subtracts (far[lag + d] / far[0]) x its power as well.
inline constexpr std::size_t body_precursor_far_sidelobe_lags = 32U;
[[nodiscard]] std::array<float, body_precursor_far_sidelobe_lags> body_precursor_far_sidelobe_powers(IQSampleSpan reference) noexcept;

// Estimates the channel delay spread in whole symbols at the acquired
// segment: the known acquisition prefix is correlated at symbol lags
// 0..maximum_delay_symbols, each lag scored as the noncoherent sum of its
// nine 32-chip block correlations so a fading path still registers, and the
// largest lag whose power reaches the significance fraction of the strongest
// path is returned (0 for a single-path channel). Streaming owners use this
// to select the equalizer geometry before training.
// Optional diagnostic view of the estimator's decision inputs:
// the sidelobe-corrected noncoherent lag-power profile it thresholded, the
// strongest lag power, and how many preamble segments were accumulated. Pure
// copies of the estimator's own intermediates - requesting it never changes
// the returned delay spread.
struct BodyDelaySpreadProfile
{
    std::array<float, 16U> lag_powers{};
    float strongest_power{};
    std::size_t segments{};
};

[[nodiscard]] Result<std::size_t> estimate_body_preamble_delay_spread(IQSampleSpan symbol_rate_input, const BodyAcquisition& acquisition, std::size_t maximum_delay_symbols = 15U,
                                                                      BodyDelaySpreadProfile* profile = nullptr) noexcept;

} // namespace modem::m110a
