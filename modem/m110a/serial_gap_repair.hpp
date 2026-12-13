// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

#include "modem/m110a/body_receive_stream.hpp"
#include "modem/m110a/serial_burst_decode.hpp"

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace modem::m110a
{

#if M110_BODY_RECEIVER_CIR_ENGINE

// Host-side final-message recovery after the front end has located a capture
// cut. Candidate lengths come from device/QPC accounting and probe phase
// search. This runs on a decode worker, never the audio callback. The result
// distinguishes a resolved frame phase from payload integrity: 110A provides
// no payload checksum, so a separate application check is needed for that.
// decode is the hypothesis that outranks the others (an exact EOM first, then the
// lower mean probe residual); the runner_up_* fields describe the best decode of a
// genuinely different payload (more than a byte in eight, or eight bytes, apart in
// edits, insertions and deletions allowed; runner_up_probe_error +inf when there is
// none);
// phase_resolved says the
// best reached an exact EOM and no such competitor stands against it (a competitor
// with an EOM error is separated by the exact EOM; one with an exact EOM, a fill the
// decoder re-locked from or an alias a whole interleaver block off, by the FEC's
// re-encode mismatch or the probe residual over the blocks after the cut, or by the
// residual over the burst). No figure is judged against an absolute level: the
// residual follows the channel, and a repair that decodes exactly on a 7 dB fade
// carries 0.35-0.55.
struct SerialGapRepairResult
{
    SerialBurstDecodeResult decode{};
    std::size_t inserted_samples{};
    float runner_up_probe_error{};
    std::size_t runner_up_eom_bit_errors{};
    std::size_t runner_up_payload_octets{};
    std::size_t runner_up_inserted_samples{};
    bool phase_resolved{};
    bool candidate_decoded{};
};

struct SerialGapCandidateSet
{
    std::size_t cut_sample_offset{};
    std::span<const std::size_t> fill_samples{};
};

// A bounded search for the size of one capture gap around the host's estimates
//. The whole-burst decoder accepts a fill within about a
// hundred samples of the true loss (measured through pathsim: 600S -10/+100 samples,
// 600L -300/+100), while the host's estimates (device accounting, probe phase) can
// be off by much more and disagree with each other, so decoding the estimates alone
// misses recoverable bursts. The search decodes a coarse grid of coarse_step_samples
// over +-half_width_samples around every seed, then a fine grid of fine_step_samples
// over +-coarse_step_samples around the best coarse hypothesis, and keeps the
// hypothesis that outranks the others among those that decode to an EOM (an exact EOM
// first, then the lower mean probe residual). Hypotheses whose decodes agree on the
// payload are one outcome: the runner-up, and with it phase_resolved, is judged
// against the best hypothesis with a genuinely different payload (see
// SerialGapRepairResult), since neighbouring fills of the same alignment do not
// compete. The cost
// is at most maximum_hypotheses whole-burst decodes on a decode worker, never the
// audio callback.
struct SerialGapSearchOptions
{
    std::size_t half_width_samples{600U};
    std::size_t coarse_step_samples{200U};
    std::size_t fine_step_samples{50U};
    std::size_t maximum_hypotheses{64U};
};

struct SerialMultiGapRepairResult
{
    SerialBurstDecodeResult decode{};
    std::vector<std::size_t> inserted_samples;
    std::vector<std::size_t> runner_up_inserted_samples;
    float runner_up_probe_error{};
    std::size_t runner_up_eom_bit_errors{};
    std::size_t runner_up_payload_octets{};
    bool phase_resolved{};
};

// Replays the captured PCM through a fresh erasure-aware streaming receiver
// with one chosen missing-frame hypothesis. In particular, this preserves the
// 75-bps Walsh/FEC behavior that the whole-burst probe scorer does not decode
// equivalently after a filled cut. Intended for a bounded host decode worker.
struct SerialGapStreamReplayResult
{
    std::vector<std::uint8_t> payload;
    BodyReceiveCounters counters{};
    BodyMode mode{};
    bool eom_found{};
};

struct SerialCaptureGapFill
{
    std::size_t cut_sample_offset{};
    std::uint32_t missing_frames{};
};

struct SerialMultiGapStreamRepairResult
{
    SerialGapStreamReplayResult replay{};
    std::vector<std::size_t> inserted_samples;
    std::size_t eom_hypotheses{};
    bool phase_resolved{};
};

[[nodiscard]] Result<SerialGapStreamReplayResult> replay_serial_capture_gaps(SampleSpan captured, std::span<const SerialCaptureGapFill> gaps, std::size_t maximum_payload_octets = 4096U);

[[nodiscard]] Result<SerialGapStreamReplayResult> replay_serial_capture_gap(SampleSpan captured, std::size_t cut_sample_offset, std::uint32_t missing_frames,
                                                                            std::size_t maximum_payload_octets = 4096U);

[[nodiscard]] Result<SerialGapRepairResult> decode_serial_burst_gap_candidates(SampleSpan captured, std::size_t cut_sample_offset, std::span<const std::size_t> candidate_fill_samples,
                                                                               const SerialBurstDecodeOptions& options = {});

// Whether two decodes of one burst disagree on the payload beyond what its fills can
// change (the same bytes with residual errors, or a few bytes inserted or dropped by a
// fill the decoder healed, are one outcome; a garbage span is not): the competitor test
// of the repair judgement, public for the bench.
[[nodiscard]] bool gap_payloads_disagree(std::span<const std::uint8_t> first, std::span<const std::uint8_t> second);

// The search described at SerialGapSearchOptions: seed_fill_samples are the host's
// estimates (at most 8, each at most one second), the result is as for
// decode_serial_burst_gap_candidates with inserted_samples the chosen fill.
[[nodiscard]] Result<SerialGapRepairResult> decode_serial_burst_gap_search(SampleSpan captured, std::size_t cut_sample_offset, std::span<const std::size_t> seed_fill_samples,
                                                                           const SerialBurstDecodeOptions& options = {}, const SerialGapSearchOptions& search = {});

// Scores a bounded Cartesian product of candidate fills at distinct capture
// cuts. Markers are offsets in the raw captured PCM, in increasing order.
// The host supplies a small candidate set per cut so work stays off the audio
// callback and below the hypothesis bound.
[[nodiscard]] Result<SerialMultiGapRepairResult> decode_serial_burst_gap_candidate_sets(SampleSpan captured, std::span<const SerialGapCandidateSet> gaps, const SerialBurstDecodeOptions& options = {});

// On a clean coded burst, scan every timing combination with the plain CIR
// receiver, then confirm the leading timing hypotheses with the full policy.
// Ambiguous, noisy, or conflicting results use the exhaustive full search.
[[nodiscard]] Result<SerialMultiGapRepairResult> decode_serial_burst_gap_candidate_sets_staged(SampleSpan captured, std::span<const SerialGapCandidateSet> gaps,
                                                                                               const SerialBurstDecodeOptions& options = {});

// Try bounded combinations through the erasure-aware streaming receiver. This
// is useful for 75 bps, whose whole-burst probe scorer may not reach EOM after
// multiple cuts. Only a unique relocked EOM hypothesis resolves the timing.
[[nodiscard]] Result<SerialMultiGapStreamRepairResult> replay_serial_capture_gap_candidate_sets(SampleSpan captured, std::span<const SerialGapCandidateSet> gaps,
                                                                                                std::size_t maximum_payload_octets = 4096U);

#endif

} // namespace modem::m110a
