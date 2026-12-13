// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

/*
================================================================================
synchronization.cpp - body preamble acquisition and delay-spread estimation
================================================================================

WHAT THIS FILE IS
-----------------
The front door of the MIL-STD-188-110B serial-tone body receiver. Before any
payload bit can be decoded, this file answers, from complex baseband samples
alone: is a burst present, where does it start, what is its carrier
frequency/phase, what mode/rate is it, and where does the data body begin. It
also measures the channel delay spread (so the caller can pick the equalizer
geometry). The demodulation loops (matched filter, symbol timing, carrier PLL)
are in modem/common/dsp/timing_recovery.

  INPUT  : complex baseband at the SYMBOL RATE (one complex value per
           2400-baud symbol).
  OUTPUT : a BodyAcquisition (start, frequency, phase, mode, first_body_symbol,
           anchor diagnostics); a delay-spread symbol count.
  DEPENDS: body_waveform.hpp (preamble structure, body_channel_symbol_tribit,
           designator/countdown decode), scrambler.hpp (SyncRandomizer),
           demapper.hpp (psk8_symbol).
  NOT here: no payload decode. This produces the locked reference the equalizer,
           demapper, and FEC decoder are built on top of.

50,000-FOOT VIEW
----------------
The transmitter always begins with a known preamble made of repeating 480-symbol
segments. The first 288 chips of each segment are a fixed acquisition prefix.
This file correlates the incoming samples against that known prefix to find the
burst, estimates the carrier offset differentially, decodes the D1/D2 mode
designators and the C1/C2/C3 countdown, and back-computes where the body starts.
On multipath it re-anchors to the earliest (direct) path so later paths become
usable postcursor energy, and it majority-votes the mode/boundary across every
segment so one low-SNR mis-decode cannot mis-frame training.

5th-GRADE VERSION
-----------------
A friend always sings the same jingle before a secret message. Listen for the
jingle; when you hear it clearly you learn it is starting, how high their voice
is (carrier frequency), which code they are using (mode), and a countdown to the
real words. Also decide whether you are hearing the true voice or a wall-echo,
and measure how echoey the room is so you bring the right-sized cleanup tool.

WORKED EXAMPLE / DEEP DIVE
--------------------------
The full step-by-step "long division" walkthrough - with toy numbers, equations,
fading-failure modes, and debugging signals - lives in the standalone explainer:
    modem/m110a/synchronization-and-acquisition-explainer.md

HIGH-LEVEL PASS THROUGH THIS FILE
---------------------------------
 1. make_body_prefix_reference()             build the known 288-chip template.
 2. estimate_body_prefix_frequency_radians() differential carrier estimate.
 3. body_prefix_correlation()                segmented NONCOHERENT match score.
 4. decode_channel_symbol()                  8-code + echo-combining symbol decode.
 5. characterize_body_candidate()            D1/D2 + countdown -> body boundary.
 6. refine_body_designator()                 (streaming scan only) an invalid read
                                             retried once at the prefix's best
                                             sampling phase.
 7. acquire_body_preamble()                  scan -> consensus -> earliest-path
                                             re-anchor -> vote -> precursor walk
                                             -> vote, one named function a step.
 8. estimate_body_preamble_delay_spread()    whole-symbol multipath spread.

Governed-evidence note: the long comments on acquire_body_preamble()'s step
functions cite measured before/after BER for specific seeds. They are the "why" behind
every non-obvious choice; do not simplify them away without re-running the cited
campaigns.
================================================================================
*/

#include "modem/m110a/synchronization.hpp"

#include "modem/common/constants.hpp"
#include "modem/common/convert.hpp"
#include "modem/m110a/demapper.hpp"
#include "modem/m110a/scrambler.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>

#include "modem/common/status.hpp"
namespace modem::m110a
{

using ::modem::common::as_real;
using ::modem::common::IQSample;
using ::modem::common::IQSampleSpan;
using ::modem::common::low_bits;
using ::modem::common::MutableIQSampleSpan;
using ::modem::common::pi;
using ::modem::common::Result;
using ::modem::common::rmath;
using ::modem::common::Status;
using ::modem::common::StatusCode;
using ::modem::common::two_pi;

constexpr std::array<std::uint8_t, 9> acquisition_prefix{0U, 1U, 3U, 0U, 1U, 3U, 1U, 2U, 0U};
constexpr std::size_t prefix_symbols = body_preamble_acquisition_prefix_symbols;
constexpr std::size_t first_segment_symbols = body_preamble_segment_symbols;
// Every preamble channel symbol is one of eight orthogonal 32-chip codes.
constexpr std::size_t channel_symbol_chips = 32U;
constexpr std::uint8_t channel_symbol_codes = 8U;
constexpr std::size_t prefix_blocks = prefix_symbols / channel_symbol_chips;
// Where the designators and the countdown sit among a segment's channel symbols.
constexpr std::size_t d1_position = 9U;
constexpr std::size_t d2_position = 10U;
constexpr std::size_t c1_position = 11U;
constexpr std::size_t c2_position = 12U;
constexpr std::size_t c3_position = 13U;

static float wrap_phase(float phase) noexcept
{
    while (phase > pi)
    {
        phase -= two_pi;
    }

    while (phase < -pi)
    {
        phase += two_pi;
    }

    return phase;
}

// -----------------------------------------------------------------------------
// make_body_prefix_reference
// -----------------------------------------------------------------------------
// 50K view: Build the known 288-chip acquisition-prefix template that every
//   correlation in this file compares against. Constant for a given build.
// Detailed view: Walk the 9 prefix channel symbols {0,1,3,0,1,3,1,2,0}; spread
//   each over 32 chips (body_channel_symbol_tribit), add the running
//   SyncRandomizer tribit (the sync scramble), reduce mod 8, and map to an 8-PSK
//   point (psk8_symbol). Result: 288 complex reference symbols.
// 5th-grade view: Write down the exact jingle on paper so you can compare what
//   you hear against it.
// -----------------------------------------------------------------------------
void make_body_prefix_reference(std::span<IQSample, prefix_symbols> reference) noexcept
{
    SyncRandomizer randomizer;
    std::size_t index{};

    for (const auto channel_symbol : acquisition_prefix)
    {
        for (std::size_t spread = 0U; spread < channel_symbol_chips; ++spread)
        {
            const auto tribit = tribit_add(body_channel_symbol_tribit(channel_symbol, spread), randomizer.next_tribit());
            reference[index++] = psk8_symbol(tribit);
        }
    }
}

// The reference never changes, so the scanners build it once, on first use, into
// static storage (as psk8_symbol does its table): it costs no stack, and no time
// after the first call.
static const std::array<IQSample, prefix_symbols>& prefix_reference() noexcept
{
    static const auto reference = []() noexcept
    {
        std::array<IQSample, prefix_symbols> table{};
        make_body_prefix_reference(table);
        return table;
    }();
    return reference;
}

// -----------------------------------------------------------------------------
// estimate_body_prefix_frequency_radians
// -----------------------------------------------------------------------------
// 50K view: Estimate the carrier frequency error over the prefix, in radians per
//   symbol, at a candidate start.
// Detailed view: Differential (Kay-style) estimator. Multiply each received
//   sample by the conjugate of the previous one AND strip the known reference
//   modulation: r[k]*conj(r[k-1])*conj(c[k])*c[k-1]. When the received signal is
//   the reference times a carrier e^{j*omega*k}, the known parts cancel to a
//   positive magnitude and the sum's angle is ~= omega. arg(sum) returns omega.
// 5th-grade view: Figure out how much the pitch drifted by comparing each note
//   to the one before it.
// -----------------------------------------------------------------------------
float estimate_body_prefix_frequency_radians(IQSampleSpan input, std::size_t start, IQSampleSpan reference) noexcept
{
    IQSample differential{};

    for (std::size_t index = 1U; index < reference.size(); ++index)
    {
        differential += input[start + index] * std::conj(input[start + index - 1U]) * std::conj(reference[index]) * reference[index - 1U];
    }

    return std::arg(differential);
}

// -----------------------------------------------------------------------------
// body_prefix_correlation
// -----------------------------------------------------------------------------
// 50K view: Return a normalized [0,1] "is the prefix here?" score and, as a side
//   effect, the coherent carrier phase for equalizer seeding.
// Detailed view: Segmented NONCOHERENT correlation - correlate each 32-chip
//   block coherently (derotated by the frequency estimate) and sum the block
//   MAGNITUDES. On a static channel this equals a full coherent correlation;
//   under fast fading the coherent sum self-cancels but the per-block magnitudes
//   survive (the measured 5 Hz graceful-degradation behavior). See the inline
//   note below for the fading rationale.
// 5th-grade view: Instead of matching the whole jingle at once (which a wavering
//   signal ruins), match it in nine short pieces and add up how good each was.
// -----------------------------------------------------------------------------
float body_prefix_correlation(IQSampleSpan input, std::size_t start, IQSampleSpan reference, float frequency_radians, float& phase) noexcept
{
    // Segmented noncoherent prefix correlation: each 32-chip sub-block is
    // correlated coherently and the block magnitudes are summed. On a static
    // channel the block phases align, so the metric equals the full coherent
    // correlation; under fast fading (a 5 Hz spread decorrelates the channel
    // well inside the 120 ms prefix) the coherent sum self-cancels while the
    // per-block gains survive, which is exactly the measured 5 Hz
    // acquisition loss. The reported carrier phase remains the coherent
    // estimate for equalizer seeding.
    IQSample coherent{};
    IQSample block_correlation{};
    float noncoherent{};
    float input_energy{};

    for (std::size_t index = 0U; index < reference.size(); ++index)
    {
        const auto rotation = std::polar(1.0F, frequency_radians * as_real(index));
        const auto product = input[start + index] * std::conj(reference[index] * rotation);
        coherent += product;
        block_correlation += product;
        input_energy += std::norm(input[start + index]);

        if ((index + 1U) % channel_symbol_chips == 0U)
        {
            noncoherent += std::abs(block_correlation);
            block_correlation = IQSample{};
        }
    }

    noncoherent += std::abs(block_correlation);
    phase = std::arg(coherent);
    constexpr float energy_floor = 1.0e-12F;
    return noncoherent / rmath::sqrt(std::max(input_energy * as_real(reference.size()), energy_floor));
}

// -----------------------------------------------------------------------------
// decode_channel_symbol
// -----------------------------------------------------------------------------
// 50K view: Decode one preamble channel symbol (a D1/D2 designator or a C1/C2/C3
//   countdown digit) by asking which of the 8 orthogonal spreading codes matches.
// Detailed view: For each candidate 0..7 rebuild the expected 32-chip spread
//   (code + sync scramble + within-block frequency ramp) and correlate. The 8
//   codes are orthogonal, so max-magnitude correlation is the ML decision under
//   an unknown constant phase. NONCOHERENT echo combining scores each candidate
//   as |Lag0|^2 + max_{3<=lag<=15}|Lag|^2 (direct + best echo) so a long-delay
//   two-path channel with a faded direct path can still read the symbol.
// 5th-grade view: Hold up all 8 possible letters, see which the sound matches
//   best, and if the direct sound is weak let the wall-echo vote too.
// -----------------------------------------------------------------------------
static std::uint8_t decode_channel_symbol(IQSampleSpan input, std::size_t start, std::size_t channel_index, float frequency_radians) noexcept
{
    std::array<float, channel_symbol_codes> correlation_energies{};
    SyncRandomizer randomizer;
    const auto spread_offset = channel_index * channel_symbol_chips;

    for (std::size_t index = 0U; index < spread_offset; ++index)
    {
        randomizer.advance();
    }

    std::array<std::uint8_t, channel_symbol_chips> randomizer_values{};

    for (auto& value : randomizer_values)
    {
        value = randomizer.next_tribit();
    }

    // The eight 32-chip spreading sequences are mutually orthogonal, so the
    // maximum-magnitude correlation is the maximum-likelihood decision under an
    // unknown constant carrier phase. Extrapolating an absolute phase from the
    // acquisition prefix across the whole segment is not reliable over a fading
    // channel; only the residual frequency ramp within one 32-symbol block is
    // applied, which tolerates several hertz of frequency-estimate error.
    //
    // Long-delay two-path channels (a 5 ms echo is twelve symbols) put nearly
    // half the received energy in a delayed copy the lag-0 correlator treats
    // as interference, and a faded direct path then loses the countdown
    // decode entirely. Each candidate is therefore scored with noncoherent
    // direct-plus-echo combining over a small lag window, without needing the
    // (yet unknown) delay; on a clean channel the echo term adds one noise
    // sample and the orthogonal-code margin absorbs it.
    constexpr std::size_t maximum_echo_lag = 15U;

    for (std::uint8_t candidate = 0U; candidate < channel_symbol_codes; ++candidate)
    {
        std::array<IQSample, maximum_echo_lag + 1U> lag_correlations{};

        for (std::size_t spread = 0U; spread < channel_symbol_chips; ++spread)
        {
            const auto tribit = tribit_add(body_channel_symbol_tribit(candidate, spread), randomizer_values[spread]);
            const auto expected = psk8_symbol(tribit) * std::polar(1.0F, frequency_radians * as_real(spread));

            for (std::size_t lag = 0U; lag <= maximum_echo_lag; ++lag)
            {
                const auto sample_index = start + spread_offset + spread + lag;

                if (sample_index < input.size())
                {
                    lag_correlations[lag] += input[sample_index] * std::conj(expected);
                }
            }
        }

        float best_echo_energy{};

        for (std::size_t lag = 3U; lag <= maximum_echo_lag; ++lag)
        {
            best_echo_energy = std::max(best_echo_energy, std::norm(lag_correlations[lag]));
        }

        correlation_energies[candidate] = std::norm(lag_correlations[0]) + best_echo_energy;
    }

    std::uint8_t best{};

    for (std::uint8_t candidate = 1U; candidate < channel_symbol_codes; ++candidate)
    {
        if (correlation_energies[candidate] > correlation_energies[best])
        {
            best = candidate;
        }
    }

    return best;
}

// -----------------------------------------------------------------------------
// characterize_body_candidate
// -----------------------------------------------------------------------------
// 50K view: Turn a raw "there might be a prefix at start" into a fully described
//   candidate: mode, countdown, preamble start, and body boundary.
// Detailed view: Decode D1(9), D2(10), C1/C2/C3(11/12/13). Each countdown symbol
//   is sent as 4|digit, so a decoded value < 4 means "not a credible segment".
//   Pack the countdown, resolve the mode (recognize_body_designators, LONG tried
//   first), then back-extrapolate: body begins (countdown+1)*480 symbols after
//   this segment; the true preamble start is elapsed_segments*480 earlier (with
//   the carrier phase rewound to match).
// 5th-grade view: Read the dialect and the "...2 more" countdown, then do the
//   arithmetic for where the real words start and where the jingle began.
// -----------------------------------------------------------------------------
BodyAcquisition characterize_body_candidate(IQSampleSpan input, BodyAcquisition candidate, const BodyAcquisitionConfig& config) noexcept
{
    const auto frequency_radians = candidate.frequency_offset_hz * two_pi / config.symbol_rate_hz;
    const auto detected_segment = candidate.first_preamble_symbol;
    const auto d1 = decode_channel_symbol(input, detected_segment, d1_position, frequency_radians);
    const auto d2 = decode_channel_symbol(input, detected_segment, d2_position, frequency_radians);
    const auto c1 = decode_channel_symbol(input, detected_segment, c1_position, frequency_radians);
    const auto c2 = decode_channel_symbol(input, detected_segment, c2_position, frequency_radians);
    const auto c3 = decode_channel_symbol(input, detected_segment, c3_position, frequency_radians);

    // Every countdown symbol is transmitted as 4 | digit; a decoded value
    // below 4 means this position is not a credible preamble segment.
    if (c1 < 4U || c2 < 4U || c3 < 4U)
    {
        candidate.detected_segment_symbol = detected_segment;
        candidate.preamble_countdown = std::numeric_limits<std::uint8_t>::max();
        candidate.symbol_rate_hz = config.symbol_rate_hz;
        candidate.recognition = {BodyDesignatorState::invalid, {}};
        return candidate;
    }

    const auto countdown = low_bits<6>(((c1 & 3U) << 4U) | ((c2 & 3U) << 2U) | (c3 & 3U)); // three 2-bit digits
    const auto short_recognition = recognize_body_designators(d1, d2, false);
    const auto long_recognition = recognize_body_designators(d1, d2, true);
    candidate.detected_segment_symbol = detected_segment;
    candidate.preamble_countdown = countdown;
    candidate.symbol_rate_hz = config.symbol_rate_hz;

    if (long_recognition.state == BodyDesignatorState::supported)
    {
        candidate.recognition = long_recognition;
    }
    else if (short_recognition.state == BodyDesignatorState::supported)
    {
        candidate.recognition = short_recognition;
    }
    else if (long_recognition.state == BodyDesignatorState::recognized_unsupported || short_recognition.state == BodyDesignatorState::recognized_unsupported)
    {
        candidate.recognition = {BodyDesignatorState::recognized_unsupported, {}};
    }
    else
    {
        candidate.recognition = {BodyDesignatorState::invalid, {}};
    }

    if (candidate.recognition.state == BodyDesignatorState::supported)
    {
        const auto segments = body_preamble_segments(candidate.recognition.mode.interleave);

        if (countdown < segments)
        {
            const auto elapsed_segments = segments - countdown - 1U;
            const auto elapsed_symbols = elapsed_segments * first_segment_symbols;
            candidate.first_body_symbol = detected_segment + (countdown + 1U) * first_segment_symbols;

            if (candidate.first_preamble_symbol >= elapsed_symbols)
            {
                candidate.first_preamble_symbol -= elapsed_symbols;
                candidate.preamble_start_in_buffer = true;
                candidate.carrier_phase_radians = wrap_phase(candidate.carrier_phase_radians - frequency_radians * as_real(elapsed_symbols));
            }
        }
    }

    return candidate;
}

// -----------------------------------------------------------------------------
// BodyCandidateHalfWindow::interpolate  (a candidate window at a fractional sampling phase)
// -----------------------------------------------------------------------------
// 50K view: Rebuild a candidate's symbol-rate window at a sampling instant up to half a
//   symbol either side of the one the front end held, from the T/2 samples the stream
//   retains, so refine_body_designator can read the same segment at another phase. It
//   returns false, before reading anything, when the window needs a sample the ring no
//   longer holds, one from before the last front-end reset, or one not yet written.
// Detailed view: offset is in 48 kHz samples, -10 to 9. The T/2 samples are 10 samples
//   apart (20 samples per 2400-baud symbol), so the range covers one symbol period in
//   steps of T/20. Output symbol k interpolates linearly between half index lower + 2k
//   and the half sample after it, the later one weighted offset / 10. For offset >= 0,
//   lower is first_half (the candidate's own sample); for a negative offset lower is the
//   half sample before it and the weight is offset / 10 + 1, so -3 lands 3 samples early
//   and -10 is that earlier half sample itself. Indices are absolute half-symbol indices
//   and the slot is index % ring.size(). It returns false for a negative offset at half
//   index 0, for lower before retained_first_half (overwritten, or before the front-end
//   epoch), at or past written_half, or more than ring.size() behind it, and when the
//   last point's later neighbor is not yet written: that neighbor is read even at weight
//   zero, so n output points need 2n half samples from lower on.
// 5th-grade view: The recorder kept two snapshots per beat. To hear the song a little
//   earlier or later than where it was sampled, blend each pair of neighboring snapshots;
//   if a snapshot it needs was already erased, say so instead of guessing.
// -----------------------------------------------------------------------------
bool BodyCandidateHalfWindow::interpolate(MutableIQSampleSpan output, int offset) const noexcept
{
    constexpr int half_samples = 10;
    if (ring.empty() || output.empty() || offset < -half_samples || offset >= half_samples || (offset < 0 && first_half == 0U))
    {
        return false;
    }
    const auto lower = offset < 0 ? first_half - 1U : first_half;
    if (lower < retained_first_half || lower >= written_half || written_half - lower > ring.size())
    {
        return false;
    }
    // A neighbor beyond the last on-time point is needed, even for zero weight.
    if (output.size() > (written_half - lower) / 2U)
    {
        return false;
    }
    const auto fraction = as_real(offset) / as_real(half_samples) + (offset < 0 ? 1.0F : 0.0F);
    for (std::size_t index = 0U; index < output.size(); ++index)
    {
        const auto raw = lower + 2U * index;
        const auto left = ring[::modem::common::narrow<std::size_t>(raw % ring.size())];
        const auto right = ring[::modem::common::narrow<std::size_t>((raw + 1U) % ring.size())];
        output[index] = left + fraction * (right - left);
    }
    return true;
}

// -----------------------------------------------------------------------------
// refine_body_designator  (an invalid designator read retried at the prefix peak)
// -----------------------------------------------------------------------------
// 50K view: The streaming scan characterizes a candidate at whatever fractional sampling
//   phase the front end's timing loop held when the segment arrived, and at the noise floor
//   that phase can flip a countdown symbol. On an on-air burst at about -1 dB S/N the same
//   recorded segment, replayed with pre-rolls one second apart, detected at prefix
//   correlation 0.42 and 0.447 with the front end's fractional phase about 0.135 T apart;
//   the read 3 samples late of the prefix correlation peak decoded C2 as 2 and was rejected
//   as invalid, and forcing the other read's frequency did not rescue it.
//   A candidate whose prefix detected but whose characterization came back invalid gets one
//   more read here, at the phase where the prefix correlates best. Every other candidate is
//   returned unchanged, so a valid read stays bit-exact.
// Detailed view: It runs only for recognition invalid, coarse correlation at or above
//   minimum_correlation, a scratch of at least 495 symbols (a 480-symbol segment plus
//   decode_channel_symbol's 15-symbol echo lookahead) and a 288-symbol reference; anything
//   else returns coarse. For each offset -10..9 except 0 (offset 0 is the coarse read) it
//   interpolates the window (BodyCandidateHalfWindow::interpolate; an offset the retained
//   history cannot serve is skipped), re-estimates the prefix frequency there and scores
//   the prefix correlation. The offset with the highest correlation that beats the coarse
//   one inside the frequency gate is selected: the prefix chooses the offset, so the search
//   never looks for an offset whose designator happens to decode. With no such offset,
//   coarse is returned. Otherwise the window is rebuilt at that offset and characterized
//   once with the frequency and phase measured there; a read that is still not valid
//   returns coarse. A valid read keeps its recognition, countdown and body boundary and
//   takes back the coarse frequency, phase and correlation, so training still runs on the
//   coarse sampling grid and T/2 half, and the boundary stays on the integer symbol grid.
//   Measured on synthetic windows (a real prefix plus complex Gaussian noise at twice its
//   power, -3 dB, with a random designator that was not sent): about 0.4 % of the
//   qualifying windows that first read invalid become valid here; on noise alone no window
//   qualifies (tests/acquisition_tests.cpp, the fine_phase_rate case).
// 5th-grade view: If the countdown came out as nonsense although the jingle was clearly
//   there, slide a hair earlier or later to the spot where the jingle sounds clearest and
//   read the countdown once more; keep the new reading only if it makes sense.
// -----------------------------------------------------------------------------
BodyAcquisition refine_body_designator(const BodyCandidateHalfWindow& window, BodyAcquisition coarse, const BodyAcquisitionConfig& config, IQSampleSpan reference, MutableIQSampleSpan scratch) noexcept
{
    constexpr auto window_symbols = body_preamble_segment_symbols + 15U;
    if (coarse.recognition.state != BodyDesignatorState::invalid || coarse.normalized_correlation < config.minimum_correlation || scratch.size() < window_symbols ||
        reference.size() != body_preamble_acquisition_prefix_symbols)
    {
        return coarse;
    }
    scratch = scratch.first(window_symbols);
    auto best = coarse;
    int best_offset = 0;
    for (int offset = -10; offset < 10; ++offset)
    {
        if (offset == 0 || !window.interpolate(scratch, offset))
        {
            continue;
        }
        const auto frequency = estimate_body_prefix_frequency_radians(scratch, 0U, reference);
        const auto hz = frequency * config.symbol_rate_hz / two_pi;
        float phase{};
        const auto correlation = body_prefix_correlation(scratch, 0U, reference, frequency, phase);
        if (std::fabs(hz) <= config.maximum_frequency_offset_hz && correlation > best.normalized_correlation)
        {
            best.frequency_offset_hz = hz;
            best.carrier_phase_radians = phase;
            best.normalized_correlation = correlation;
            best_offset = offset;
        }
    }
    // The search left the last offset's window in the scratch: rebuild the chosen one.
    if (best_offset == 0 || !window.interpolate(scratch, best_offset))
    {
        return coarse;
    }
    best = characterize_body_candidate(scratch, best, config);
    if (!body_candidate_is_valid(best))
    {
        return coarse;
    }
    // Only the recognition/boundary transfers to the coarse-grid training path.
    best.frequency_offset_hz = coarse.frequency_offset_hz;
    best.carrier_phase_radians = coarse.carrier_phase_radians;
    best.normalized_correlation = coarse.normalized_correlation;
    return best;
}

// -----------------------------------------------------------------------------
// body_candidate_is_valid  (does a characterized candidate describe a burst?)
// -----------------------------------------------------------------------------
// 50K view: The last gate on a candidate: a supported mode, a countdown its preamble can
//   carry, and a body boundary at least one segment past the detected segment.
// Detailed view: False unless recognition is supported. The countdown must be below the
//   mode's preamble segment count (24 for long interleave, 3 otherwise), and
//   first_body_symbol must be at least detected_segment_symbol + 480.
//   characterize_body_candidate sets the boundary, (countdown + 1) * 480 symbols past the
//   segment, only for a countdown in range, so the second test also fails a candidate
//   whose boundary was never set.
// 5th-grade view: A sanity check: does the countdown fit the song, and does the message
//   start after the jingle?
// -----------------------------------------------------------------------------
bool body_candidate_is_valid(const BodyAcquisition& candidate) noexcept
{
    if (candidate.recognition.state != BodyDesignatorState::supported)
    {
        return false;
    }

    const auto segments = body_preamble_segments(candidate.recognition.mode.interleave);
    return candidate.preamble_countdown < segments && candidate.first_body_symbol >= candidate.detected_segment_symbol + first_segment_symbols;
}

// -----------------------------------------------------------------------------
// acquire_body_preamble, step by step
// -----------------------------------------------------------------------------
// The batch scanner is a short sequence of named steps; each is a function below.
//   1. scan_for_consensus        every start through three gates (carrier offset
//                                in range, prefix correlation over the floor, a
//                                valid mode and countdown), and the survivors
//                                grouped by the transmission they describe.
//   2. strongest_group           the group the most segments support.
//   3. earliest_path_group       (anchor) the same burst through an earlier path.
//   4. vote_mode_and_boundary    every segment votes on the mode and boundary.
//   5. anchor_to_precursor_path  (anchor) an earlier path the scan never saw.
//   6. vote_mode_and_boundary    again, on the new anchor's segments.
// Steps 3 to 6 run with anchor_earliest_path, the default; without it the scan
// returns the strongest group as it stands (exactly the acquisition from before
// earliest-path anchoring).
// -----------------------------------------------------------------------------

// What a group keeps of its representative, the member with the best correlation: what the
// grouping compares, and the start the scan found it at. evaluate_start() depends on nothing
// else, so representative_of() rebuilds the whole member from that start, bit for bit. A
// whole BodyAcquisition carries the anchoring's diagnostics, and 32 of them would put the
// scan's table past the stack bound.
struct CandidateRecord
{
    std::size_t start{};
    std::size_t first_body_symbol{};
    BodyModeRecognition recognition{};
    float normalized_correlation{};
};

// Candidates that describe the same transmission: the same body boundary and mode.
struct AcquisitionConsensus
{
    CandidateRecord representative{};
    std::size_t supporting_segments{};
    float correlation_sum{};
    float best_correlation{};
};

struct ConsensusScan
{
    static constexpr std::size_t capacity = 32U;
    std::array<AcquisitionConsensus, capacity> groups{};
    std::size_t count{};
};

// Both work on a whole BodyAcquisition and on a group's CandidateRecord.
template <typename First, typename Second> static bool same_mode(const First& first, const Second& second) noexcept
{
    return first.recognition.mode.data_rate == second.recognition.mode.data_rate && first.recognition.mode.interleave == second.recognition.mode.interleave;
}

template <typename First, typename Second> static bool same_transmission(const First& first, const Second& second) noexcept
{
    return first.first_body_symbol == second.first_body_symbol && same_mode(first, second);
}

// Step 1's test of one start, cheapest gate first: the carrier offset in range,
// the prefix correlation over the floor, then a valid mode and countdown.
static std::optional<BodyAcquisition> evaluate_start(IQSampleSpan input, std::size_t start, IQSampleSpan reference, const BodyAcquisitionConfig& config) noexcept
{
    const auto frequency_radians = estimate_body_prefix_frequency_radians(input, start, reference);
    const auto frequency_hz = frequency_radians * config.symbol_rate_hz / two_pi;

    if (std::fabs(frequency_hz) > config.maximum_frequency_offset_hz)
    {
        return std::nullopt;
    }

    float phase{};
    const auto correlation = body_prefix_correlation(input, start, reference, frequency_radians, phase);

    if (correlation < config.minimum_correlation)
    {
        return std::nullopt;
    }

    BodyAcquisition candidate{};
    candidate.first_preamble_symbol = start;
    candidate.frequency_offset_hz = frequency_hz;
    candidate.carrier_phase_radians = phase;
    candidate.normalized_correlation = correlation;
    candidate = characterize_body_candidate(input, candidate, config);

    if (!body_candidate_is_valid(candidate))
    {
        return std::nullopt;
    }

    return candidate;
}

// Step 1: every start through the gates. Candidates that agree on the body
// boundary and mode join one group, so each clean segment of a preamble adds a
// supporter to its transmission's group.
static ConsensusScan scan_for_consensus(IQSampleSpan input, IQSampleSpan reference, std::size_t search_starts, const BodyAcquisitionConfig& config) noexcept
{
    ConsensusScan scan{};

    for (std::size_t start = 0U; start < search_starts; ++start)
    {
        const auto candidate = evaluate_start(input, start, reference, config);

        if (!candidate)
        {
            continue;
        }

        std::size_t group_index{};

        while (group_index < scan.count && !same_transmission(scan.groups[group_index].representative, *candidate))
        {
            ++group_index;
        }

        if (group_index == scan.count)
        {
            if (scan.count == scan.groups.size())
            {
                continue;
            }

            ++scan.count;
        }

        auto& group = scan.groups[group_index];

        // The representative supplies the frequency/phase estimates the
        // equalizer trains with, and every member already back-extrapolates
        // its position to the full preamble start - so quality, not
        // earliness, must pick it. A fade-distorted early segment that
        // clears the threshold with a wrong frequency estimate otherwise
        // displaces a clean later segment and poisons the training
        // (measured: a +7.6 Hz representative lost a block a 1.0 Hz
        // same-group member decoded exactly).
        if (group.supporting_segments == 0U || candidate->normalized_correlation > group.representative.normalized_correlation)
        {
            group.representative =
                CandidateRecord{.start = start, .first_body_symbol = candidate->first_body_symbol, .recognition = candidate->recognition, .normalized_correlation = candidate->normalized_correlation};
        }

        ++group.supporting_segments;
        group.correlation_sum += candidate->normalized_correlation;
        group.best_correlation = std::max(group.best_correlation, candidate->normalized_correlation);
    }

    return scan;
}

// A group's representative, whole: evaluate_start() at the start the scan found it at.
static BodyAcquisition representative_of(IQSampleSpan input, IQSampleSpan reference, const AcquisitionConsensus& group, const BodyAcquisitionConfig& config) noexcept
{
    return evaluate_start(input, group.representative.start, reference, config).value_or(BodyAcquisition{});
}

// Step 2: the group with the most supporting segments; a tie goes to the larger
// correlation sum, then to the larger single correlation.
static std::size_t strongest_group(const ConsensusScan& scan) noexcept
{
    std::size_t best_group{};

    for (std::size_t group = 1U; group < scan.count; ++group)
    {
        const auto& candidate = scan.groups[group];
        const auto& best = scan.groups[best_group];

        if (candidate.supporting_segments > best.supporting_segments || (candidate.supporting_segments == best.supporting_segments && candidate.correlation_sum > best.correlation_sum) ||
            (candidate.supporting_segments == best.supporting_segments && candidate.correlation_sum == best.correlation_sum && candidate.best_correlation > best.best_correlation))
        {
            best_group = group;
        }
    }

    return best_group;
}

// Step 3: a second consensus group of the same mode whose body
// boundary precedes the winner's by at most one path delay is the same
// transmission seen through an earlier path (a false-position candidate
// cannot clear minimum_correlation on the 288-chip prefix, so any such
// group is a genuine path). Anchoring on the earliest keeps every other
// path as postcursor energy the feedback taps and the delay-spread
// estimator can see.
static std::size_t earliest_path_group(const ConsensusScan& scan, std::size_t chosen_group, const BodyAcquisitionConfig& config) noexcept
{
    const auto& chosen = scan.groups[chosen_group].representative;
    auto earliest_group = chosen_group;

    for (std::size_t group = 0U; group < scan.count; ++group)
    {
        const auto& candidate = scan.groups[group].representative;
        const auto& earliest = scan.groups[earliest_group].representative;

        if (same_mode(candidate, chosen) && candidate.first_body_symbol < earliest.first_body_symbol &&
            chosen.first_body_symbol - candidate.first_body_symbol <= config.anchor_maximum_path_delay_symbols &&
            chosen.first_body_symbol - candidate.first_body_symbol >= config.anchor_minimum_path_delay_symbols)
        {
            earliest_group = group;
        }
    }

    return earliest_group;
}

// -----------------------------------------------------------------------------
// vote_mode_and_boundary  (steps 4 and 6: every preamble segment votes)
// -----------------------------------------------------------------------------
// 50K view: Consensus over the whole preamble, mode AND body boundary. The mode
//   designators and the countdown come from one segment's decode at the lowest SNR the
//   standard allows; a single mis-decode (measured at 75L: a wrong mode, or a countdown
//   two segments off -> preamble training on a mis-framed reference, residual ~1.0,
//   whole payload lost) is invisible to the consensus scan, which only covers the first
//   two or three segments. Every later segment carries the same designators and a
//   consistent boundary, so all of them are decoded from the current anchor and the
//   majority rules. It runs before the precursor re-anchor (step 5), so the walk's mode
//   test uses the majority mode rather than a mis-decode, and again after it, on the new
//   anchor's segments.
// Detailed view: Each segment start from current.detected_segment_symbol, in steps of
//   480 while a whole segment of input remains, is correlated at current's frequency and
//   characterized; a segment that is not valid (past the true boundary, or faded)
//   abstains. Valid probes that describe the same transmission (body boundary and mode)
//   share a bucket of votes, which keeps its highest-correlation probe; at most eight
//   distinct boundaries are counted and a further one is dropped. The bucket with the
//   most votes wins (on a tie, the one formed first). current is returned unchanged when
//   no bucket formed, the winner has fewer than two votes, or the winner already agrees
//   with current. Otherwise the result is the majority's probe (its mode, boundary,
//   preamble start, phase and correlation) with current's frequency and anchor
//   diagnostics.
// 5th-grade view: Ask every jingle in the preamble which song is coming and when it
//   starts, and go with what most of them say, as long as at least two agree.
// -----------------------------------------------------------------------------
static BodyAcquisition vote_mode_and_boundary(IQSampleSpan input, IQSampleSpan reference, const BodyAcquisition& current, const BodyAcquisitionConfig& config) noexcept
{
    struct BoundaryVote
    {
        BodyAcquisition representative{};
        std::size_t votes{};
    };
    constexpr std::size_t boundary_capacity = 8U;
    std::array<BoundaryVote, boundary_capacity> boundaries{};
    std::size_t boundary_count = 0U;
    const auto current_frequency_radians = current.frequency_offset_hz * two_pi / config.symbol_rate_hz;

    for (std::size_t segment_start = current.detected_segment_symbol; segment_start + first_segment_symbols <= input.size(); segment_start += first_segment_symbols)
    {
        BodyAcquisition probe{};
        probe.first_preamble_symbol = segment_start;
        probe.frequency_offset_hz = current.frequency_offset_hz;
        float phase{};
        probe.normalized_correlation = body_prefix_correlation(input, segment_start, reference, current_frequency_radians, phase);
        probe.carrier_phase_radians = phase;
        probe = characterize_body_candidate(input, probe, config);

        if (!body_candidate_is_valid(probe))
        {
            continue;
        }

        std::size_t index = 0U;

        while (index < boundary_count && !same_transmission(boundaries[index].representative, probe))
        {
            ++index;
        }

        if (index == boundary_count)
        {
            if (boundary_count == boundaries.size())
            {
                continue;
            }

            boundaries[index].representative = probe;
            ++boundary_count;
        }
        else if (probe.normalized_correlation > boundaries[index].representative.normalized_correlation)
        {
            boundaries[index].representative = probe;
        }

        ++boundaries[index].votes;
    }

    std::size_t best = boundary_count;

    for (std::size_t index = 0U; index < boundary_count; ++index)
    {
        if (best == boundary_count || boundaries[index].votes > boundaries[best].votes)
        {
            best = index;
        }
    }

    if (best == boundary_count || boundaries[best].votes < 2U || same_transmission(boundaries[best].representative, current))
    {
        return current;
    }

    // The majority disagrees with the anchored winner: keep the winner's anchor
    // (its path, its frequency) but adopt the majority mode, boundary and the
    // preamble start they imply.
    auto corrected = boundaries[best].representative;
    corrected.frequency_offset_hz = current.frequency_offset_hz;
    // The anchor diagnostics describe the winner's search, not the majority's
    // probe: they survive the correction.
    corrected.anchor = current.anchor;
    return corrected;
}

// Structural sidelobes of the main path at negative lags: the prefix reference
// shifted INTO the previous segment's tail. That tail is known - every segment
// ends with channel symbol 0 (an all-zero chip pattern, i.e. the bare
// sync-randomizer tribits at phases 17..31 for the last fifteen chips, since a
// segment consumes a whole multiple of the 32-entry sync sequence) - and its
// chips coincide with the prefix's own first block at several lags, which a
// prefix-only model misses (measured: a false precursor at lag -14 on
// direct-anchored seeds). The tail is modelled exactly, so the subtraction takes
// off the sidelobe the main path casts and no other.
// Lags - 1 chips of the tail are modelled: the last fifteen for lags up to 15,
// the closing symbol's last 31 for the far table, so the near lags of
// both tables are the same numbers.
template <std::size_t Lags> static std::array<float, Lags> prefix_sidelobe_powers(IQSampleSpan reference, std::size_t maximum_lag) noexcept
{
    static_assert(Lags >= 1U && Lags - 1U <= channel_symbol_chips, "the tail is at most the closing channel symbol");
    constexpr std::size_t tail_chips = Lags - 1U;
    std::array<IQSample, tail_chips + prefix_symbols> extended_reference{};
    SyncRandomizer tail_randomizer;

    for (std::size_t skip = 0U; skip < channel_symbol_chips - tail_chips; ++skip)
    {
        tail_randomizer.advance();
    }

    for (std::size_t chip = 0U; chip < tail_chips; ++chip)
    {
        extended_reference[chip] = psk8_symbol(tribit_add(body_channel_symbol_tribit(0U, channel_symbol_chips - tail_chips + chip), tail_randomizer.next_tribit()));
    }

    for (std::size_t index = 0U; index < prefix_symbols; ++index)
    {
        extended_reference[tail_chips + index] = reference[index];
    }

    std::array<float, Lags> sidelobe_powers{};

    for (std::size_t lag = 0U; lag <= std::min(maximum_lag, tail_chips); ++lag)
    {
        for (std::size_t block = 0U; block < prefix_blocks; ++block)
        {
            IQSample correlation{};

            for (std::size_t chip = 0U; chip < channel_symbol_chips; ++chip)
            {
                const auto index = block * channel_symbol_chips + chip;
                correlation += extended_reference[tail_chips + index - lag] * std::conj(reference[index]);
            }

            sidelobe_powers[lag] += std::norm(correlation);
        }
    }

    return sidelobe_powers;
}

std::array<float, 16U> body_precursor_sidelobe_powers(IQSampleSpan reference, std::size_t maximum_lag) noexcept
{
    return prefix_sidelobe_powers<16U>(reference, maximum_lag);
}

std::array<float, body_precursor_far_sidelobe_lags> body_precursor_far_sidelobe_powers(IQSampleSpan reference) noexcept
{
    return prefix_sidelobe_powers<body_precursor_far_sidelobe_lags>(reference, body_precursor_far_sidelobe_lags - 1U);
}

struct PrecursorPeaks
{
    std::array<std::size_t, 4U> lags{};
    std::size_t count{};
};

// The significant PEAKS, earliest first (largest lag down to the minimum), not
// merely the lags above the threshold: the pulse-shaping tails put a -8 dB
// sidelobe one symbol either side of a real path, which clears the 12.5 % floor
// and, taken as "earlier", anchors one symbol off - every re-characterization
// then fails the correlation floor and the burst keeps its echo anchor
// (measured on a 600L burst: path at lag 5 with 1.7x the anchored power,
// sidelobe 0.16 at lag 6). Every qualifying peak is tried in turn, because a
// marginal spurious peak far out can clear the floor ahead of the genuine path
// (another 600L burst: lag 14 at 0.132 of the anchor with the real path at lag 5)
// and the walk is the test that tells them apart.
static PrecursorPeaks precursor_peaks(const std::array<float, 16U>& precursor_powers, std::size_t maximum_lag, std::size_t minimum_lag) noexcept
{
    constexpr float significant_path_fraction = 0.125F;
    PrecursorPeaks peaks{};

    for (auto lag = maximum_lag; lag >= minimum_lag && peaks.count < peaks.lags.size(); --lag)
    {
        const auto before = lag + 1U <= maximum_lag ? precursor_powers[lag + 1U] : 0.0F;
        const auto after = precursor_powers[lag - 1U];

        if (precursor_powers[lag] >= significant_path_fraction * precursor_powers[0] && precursor_powers[lag] > 0.0F && precursor_powers[lag] >= before && precursor_powers[lag] >= after)
        {
            peaks.lags[peaks.count++] = lag;
        }
    }

    return peaks;
}

// Re-decode the designators and countdown on the earlier path. The precursor
// path may itself be faded through the segment the consensus scan anchored on
// (that is often why it never formed a group), so walk forward one segment at a
// time and keep the first segment whose decode is valid for the same mode;
// characterize_body_candidate back-extrapolates the preamble start and the body
// boundary from that segment's countdown. The walk starts at the first segment
// the lag reaches back from: a detection on the very first segment cannot shift
// earlier, its successors can. True when the winner moved to the earlier path.
static bool walk_to_earlier_path(IQSampleSpan input, IQSampleSpan reference, std::size_t earliest_lag, std::size_t segment_limit, const BodyAcquisitionConfig& config, BodyAcquisition& winner) noexcept
{
    auto walk_start = winner.detected_segment_symbol;

    while (walk_start < earliest_lag)
    {
        walk_start += first_segment_symbols;
    }

    for (std::size_t segment_start = walk_start - earliest_lag; segment_start + first_segment_symbols <= segment_limit; segment_start += first_segment_symbols)
    {
        // Each shifted segment is evaluated exactly as the acquisition scan
        // evaluates a candidate start: its own differential frequency estimate
        // (the winner's estimate came from the other path and can be
        // fading-biased by tens of hertz, which alone drops a strong path below
        // the correlation floor), then the prefix correlation.
        const auto segment_frequency_radians = estimate_body_prefix_frequency_radians(input, segment_start, reference);
        const auto segment_frequency_hz = segment_frequency_radians * config.symbol_rate_hz / two_pi;
        ++winner.anchor.walk_segments;

        if (std::fabs(segment_frequency_hz) > config.maximum_frequency_offset_hz)
        {
            ++winner.anchor.walk_rejected_frequency;
            continue;
        }

        BodyAcquisition shifted{};
        shifted.first_preamble_symbol = segment_start;
        shifted.frequency_offset_hz = segment_frequency_hz;
        float phase{};
        shifted.normalized_correlation = body_prefix_correlation(input, segment_start, reference, segment_frequency_radians, phase);
        shifted.carrier_phase_radians = phase;

        // The designator/countdown decode combines echoes over lags 0..15, so it
        // validates any anchor up to a path delay EARLY as readily as the true
        // one; the prefix correlation at the shifted start is the discriminating
        // test (a genuine path clears the acquisition floor there, a phantom
        // does not). A faded segment simply fails it and the walk moves on.
        if (shifted.normalized_correlation < config.minimum_correlation)
        {
            ++winner.anchor.walk_rejected_correlation;
            continue;
        }

        shifted = characterize_body_candidate(input, shifted, config);

        if (!body_candidate_is_valid(shifted))
        {
            ++winner.anchor.walk_rejected_invalid;
            continue;
        }

        if (!same_mode(shifted, winner))
        {
            ++winner.anchor.walk_rejected_mode;
            continue;
        }

        const auto diagnostics = winner.anchor;
        winner = shifted;
        winner.anchor = diagnostics;
        winner.anchor.reanchored = true;
        winner.anchor.reanchored_lag = earliest_lag;
        return true;
    }

    return false;
}

// Step 5: the consensus scan only sees the first few segments, and a direct
// path faded during exactly those segments leaves no group of its own even
// though it carries half the burst energy. Search for an earlier path across
// EVERY preamble segment from the winner's detected segment to its body
// boundary: the noncoherent multi-segment prefix correlation at negative lags
// (the estimate_body_preamble_delay_spread method, mirrored to the precursor
// side), with the reference's own period-8 autocorrelation sidelobes removed. A
// significant precursor path moves the anchor to it and re-decodes the
// designators and countdown there, where the former anchor is combinable
// postcursor energy. The search and its outcome are kept in winner.anchor.
static void anchor_to_precursor_path(IQSampleSpan input, IQSampleSpan reference, const BodyAcquisitionConfig& config, BodyAcquisition& winner) noexcept
{
    const auto maximum_lag = std::min<std::size_t>(config.anchor_maximum_path_delay_symbols, 15U);
    const auto frequency_radians = winner.frequency_offset_hz * two_pi / config.symbol_rate_hz;
    std::array<IQSample, prefix_symbols> rotated_reference{};

    for (std::size_t index = 0U; index < prefix_symbols; ++index)
    {
        rotated_reference[index] = std::conj(reference[index] * std::polar(1.0F, frequency_radians * as_real(index)));
    }

    const auto sidelobe_powers = body_precursor_sidelobe_powers(reference, maximum_lag);
    std::array<float, 16U> precursor_powers{};
    const auto segment_limit = std::min(input.size(), winner.first_body_symbol);
    std::size_t segments_used = 0U;

    for (std::size_t segment_start = winner.detected_segment_symbol; segment_start + prefix_symbols <= segment_limit; segment_start += first_segment_symbols)
    {
        if (segment_start < maximum_lag)
        {
            continue;
        }

        ++segments_used;

        for (std::size_t lag = 0U; lag <= maximum_lag; ++lag)
        {
            float power = 0.0F;

            for (std::size_t block = 0U; block < prefix_blocks; ++block)
            {
                IQSample correlation{};

                for (std::size_t chip = 0U; chip < channel_symbol_chips; ++chip)
                {
                    const auto index = block * channel_symbol_chips + chip;
                    correlation += input[segment_start - lag + index] * rotated_reference[index];
                }

                power += std::norm(correlation);
            }

            precursor_powers[lag] += power;
        }
    }

    winner.anchor = BodyAnchorDiagnostics{};
    winner.anchor.precursor_segments = segments_used;

    if (segments_used == 0U)
    {
        return;
    }

    for (std::size_t lag = 1U; lag <= maximum_lag; ++lag)
    {
        precursor_powers[lag] = std::max(0.0F, precursor_powers[lag] - (sidelobe_powers[lag] / sidelobe_powers[0]) * precursor_powers[0]);
    }

    for (std::size_t lag = 0U; lag <= maximum_lag; ++lag)
    {
        winner.anchor.precursor_powers[lag] = precursor_powers[0] > 0.0F ? precursor_powers[lag] / precursor_powers[0] : 0.0F;
    }

    const auto minimum_lag = std::max<std::size_t>(3U, config.anchor_minimum_path_delay_symbols);
    const auto peaks = precursor_peaks(precursor_powers, maximum_lag, minimum_lag);
    winner.anchor.precursor_candidates = peaks.count;
    winner.anchor.precursor_lag = peaks.count != 0U ? peaks.lags[0] : 0U;
    winner.anchor.precursor_fraction = peaks.count != 0U && precursor_powers[0] > 0.0F ? precursor_powers[peaks.lags[0]] / precursor_powers[0] : 0.0F;

    for (std::size_t peak = 0U; peak < peaks.count; ++peak)
    {
        if (walk_to_earlier_path(input, reference, peaks.lags[peak], segment_limit, config, winner))
        {
            return;
        }
    }
}

// -----------------------------------------------------------------------------
// acquire_body_preamble  (the main acquisition entry point)
// -----------------------------------------------------------------------------
// 50K view: Scan every candidate start, keep the ones past the frequency and
//   correlation gates, group them by which transmission they describe (consensus
//   voting), pick the strongest group, then re-anchor to the EARLIEST path and
//   repair single-segment mis-decodes with a whole-preamble majority vote.
// Detailed view: the numbered steps above, in order.
// 5th-grade view: Listen everywhere, keep the clear catches, group the agreeing
//   ones, pick the strongest, make sure you locked the FIRST voice not an echo,
//   and let the other segments outvote a segment that misheard the countdown.
// -----------------------------------------------------------------------------
Result<BodyAcquisition> acquire_body_preamble(IQSampleSpan symbol_rate_input, const BodyAcquisitionConfig& config) noexcept
{
    if (config.symbol_rate_hz <= 0.0F || config.minimum_correlation <= 0.0F || config.minimum_correlation > 1.0F || config.maximum_frequency_offset_hz <= 0.0F ||
        symbol_rate_input.size() < first_segment_symbols)
    {
        return Status{StatusCode::invalid_argument, "invalid body acquisition request"};
    }

    const auto& reference = prefix_reference();
    const auto available_starts = symbol_rate_input.size() - first_segment_symbols + 1U;
    const auto search_starts = config.maximum_start_symbol == 0U ? available_starts : std::min(available_starts, config.maximum_start_symbol + 1U);
    const auto scan = scan_for_consensus(symbol_rate_input, reference, search_starts, config);

    if (scan.count == 0U)
    {
        return Status{StatusCode::unavailable, "body preamble countdown not acquired"};
    }

    const auto strongest = strongest_group(scan);

    if (!config.anchor_earliest_path)
    {
        return representative_of(symbol_rate_input, reference, scan.groups[strongest], config);
    }

    const auto earliest = representative_of(symbol_rate_input, reference, scan.groups[earliest_path_group(scan, strongest, config)], config);
    auto winner = vote_mode_and_boundary(symbol_rate_input, reference, earliest, config);
    anchor_to_precursor_path(symbol_rate_input, reference, config, winner);
    return vote_mode_and_boundary(symbol_rate_input, reference, winner, config);
}

// A path is significant when its noncoherent correlation power reaches this
// fraction of the strongest path (about -9 dB), well above the ~1/288
// cross-correlation floor of the prefix sequence.
static constexpr float significant_path_fraction = 0.125F;
// Lags 0-2 belong to the main path: a fractional-symbol path splits across
// adjacent lags, so an echo is only counted from lag 3 on.
static constexpr std::size_t main_path_lobe_lags = 3U;
// The lag table's length, the one BodyDelaySpreadProfile carries.
static constexpr std::size_t lag_table_size = 16U;

// Each echo casts the same period-8 sidelobes the main path does, eight and
// nine symbols behind it, and the main-path subtraction leaves them in the
// profile: a strong echo at lag 5 reads again at lag 14 at a few percent of its
// power, which a faded burst lifts over the significance fraction ( gate
// found twelve such cards). The largest-lag rule would take that sidelobe as a
// path, so they are cancelled before the scan, the strongest echo first, with
// the main path's arithmetic: every significant lag beyond the lobe gives up
// (sidelobe[d] / sidelobe[0]) x its power from the lag d symbols behind it,
// clamped at zero. The precursor profile removes a later path's sidelobes the
// same way. At most one pass per lag, no allocation.
static void cancel_echo_sidelobes(std::array<float, lag_table_size>& lag_powers, const std::array<float, lag_table_size>& sidelobe_powers, std::size_t maximum_delay_symbols,
                                  float significant_power) noexcept
{
    std::array<bool, lag_table_size> sidelobes_removed{};

    for (std::size_t pass = main_path_lobe_lags; pass <= maximum_delay_symbols; ++pass)
    {
        std::size_t echo_lag = 0U;
        float echo_power = 0.0F;

        for (std::size_t lag = main_path_lobe_lags; lag <= maximum_delay_symbols; ++lag)
        {
            if (!sidelobes_removed[lag] && lag_powers[lag] > echo_power)
            {
                echo_power = lag_powers[lag];
                echo_lag = lag;
            }
        }

        if (echo_lag == 0U || echo_power < significant_power)
        {
            return;
        }

        sidelobes_removed[echo_lag] = true;

        for (std::size_t lag = echo_lag + 1U; lag <= maximum_delay_symbols; ++lag)
        {
            lag_powers[lag] = std::max(0.0F, lag_powers[lag] - (sidelobe_powers[lag - echo_lag] / sidelobe_powers[0]) * echo_power);
        }
    }
}

// Structural sidelobes of the main path at positive lags: the prefix reference
// against its own clean continuation (the D1 block follows the prefix). Its own
// function, so the extended reference and the estimate's rotated reference never
// share a stack frame.
template <std::size_t Lags> static std::array<float, Lags> trailing_sidelobe_powers(IQSampleSpan reference, std::uint8_t d1, std::size_t maximum_lag) noexcept
{
    std::array<IQSample, prefix_symbols + Lags> extended_reference{};
    SyncRandomizer extension_randomizer;

    for (std::size_t index = 0U; index < prefix_symbols; ++index)
    {
        extended_reference[index] = reference[index];
        extension_randomizer.advance();
    }

    for (std::size_t spread = 0U; spread < Lags; ++spread)
    {
        const auto tribit = tribit_add(body_channel_symbol_tribit(d1, spread), extension_randomizer.next_tribit());
        extended_reference[prefix_symbols + spread] = psk8_symbol(tribit);
    }

    std::array<float, Lags> sidelobe_powers{};

    for (std::size_t lag = 0U; lag <= maximum_lag; ++lag)
    {
        for (std::size_t block = 0U; block < prefix_blocks; ++block)
        {
            IQSample correlation{};

            for (std::size_t chip = 0U; chip < channel_symbol_chips; ++chip)
            {
                const auto index = block * channel_symbol_chips + chip;
                correlation += extended_reference[index + lag] * std::conj(reference[index]);
            }

            sidelobe_powers[lag] += std::norm(correlation);
        }
    }

    return sidelobe_powers;
}

// -----------------------------------------------------------------------------
// estimate_body_preamble_delay_spread
// -----------------------------------------------------------------------------
// 50K view: Measure how many whole symbols of multipath spread the channel has,
//   so the caller can pick the equalizer geometry (short vs long) before training.
// Detailed view: Correlate the known prefix at symbol lags 0..15, accumulated
//   NONCOHERENTLY across every preamble segment (a path can vanish for one
//   segment under fast fading). Subtract the reference's own period-8
//   autocorrelation sidelobes, the main path's and then each echo's (they
//   otherwise masquerade as echoes 8-9 lags behind their path). Return the
//   largest lag >= 3 whose surviving power reaches 12.5% (~-9dB) of the
//   strongest path; 0 means a single clean path.
// 5th-grade view: Clap once and time the echoes to learn how boomy the room is,
//   so you bring the right-sized cleanup tool.
// -----------------------------------------------------------------------------
Result<std::size_t> estimate_body_preamble_delay_spread(IQSampleSpan symbol_rate_input, const BodyAcquisition& acquisition, std::size_t maximum_delay_symbols, BodyDelaySpreadProfile* profile) noexcept
{
    const auto segment = acquisition.detected_segment_symbol;

    if (acquisition.recognition.state != BodyDesignatorState::supported || segment + prefix_symbols + maximum_delay_symbols > symbol_rate_input.size())
    {
        return Status{StatusCode::invalid_argument, "delay-spread estimate needs the full acquisition prefix plus the delay search span"};
    }

    const auto& reference = prefix_reference();
    const auto frequency_radians = acquisition.frequency_offset_hz * two_pi / acquisition.symbol_rate_hz;
    float strongest_power = 0.0F;
    std::size_t delay_spread = 0U;
    std::array<float, 16U> lag_powers{};

    if (maximum_delay_symbols >= lag_powers.size())
    {
        return Status{StatusCode::invalid_argument, "delay-spread search span exceeds the supported lag table"};
    }

    // The prefix chip patterns repeat with period eight, so the reference has
    // deterministic autocorrelation sidelobes (notably near lags 8-9) that
    // scale with the main path and would otherwise masquerade as an echo.
    // Model the segment's clean continuation (the D1 block follows the
    // prefix) and measure the structural sidelobe profile so it can be
    // subtracted from the received lag powers.
    const auto designators = body_designators(acquisition.recognition.mode);

    if (!designators)
    {
        return designators.error();
    }

    const auto sidelobe_powers = trailing_sidelobe_powers<lag_powers.size()>(reference, designators.value().d1, maximum_delay_symbols);

    // Accumulate over every remaining preamble segment: under fast fading a
    // path can vanish for the duration of one segment, so a single-segment
    // profile under-reports the spread; the noncoherent multi-segment sum
    // recovers it.
    const auto segment_limit = std::min(symbol_rate_input.size(), acquisition.first_body_symbol);

    // The per-chip rotation std::polar(1, frequency_radians*index)
    // depends only on the symbol index, not on the lag or segment, so it is
    // identical across every (lag, segment) pass below. Precompute the conjugated,
    // derotated reference once and reuse it: this removes the ~48x recomputation of
    // std::polar (13,824 -> prefix_symbols calls) with byte-identical arithmetic
    // (rotated_reference[index] == conj(reference[index] * rotation) exactly).
    std::array<IQSample, prefix_symbols> rotated_reference{};

    for (std::size_t index = 0U; index < prefix_symbols; ++index)
    {
        rotated_reference[index] = std::conj(reference[index] * std::polar(1.0F, frequency_radians * as_real(index)));
    }

    std::size_t accumulated_segments = 0U;

    for (std::size_t segment_start = segment; segment_start + prefix_symbols + maximum_delay_symbols <= segment_limit; segment_start += first_segment_symbols)
    {
        ++accumulated_segments;

        for (std::size_t lag = 0U; lag <= maximum_delay_symbols; ++lag)
        {
            float power = 0.0F;

            for (std::size_t block = 0U; block < prefix_blocks; ++block)
            {
                IQSample correlation{};

                for (std::size_t chip = 0U; chip < channel_symbol_chips; ++chip)
                {
                    const auto index = block * channel_symbol_chips + chip;
                    correlation += symbol_rate_input[segment_start + lag + index] * rotated_reference[index];
                }

                power += std::norm(correlation);
            }

            lag_powers[lag] += power;
        }
    }

    // Remove each lag's structural-sidelobe share of the main-path power, then
    // take the largest lag outside the main-path lobe whose surviving power is
    // still significant: the equalizer window has to reach the farthest
    // significant path, not the strongest one (a strong echo at 5 symbols must
    // not hide a weaker one at 12). A fractional-symbol path splits across
    // adjacent lags, so the lobe spans lags 0-2.
    for (std::size_t lag = 1U; lag <= maximum_delay_symbols; ++lag)
    {
        lag_powers[lag] = std::max(0.0F, lag_powers[lag] - (sidelobe_powers[lag] / sidelobe_powers[0]) * lag_powers[0]);
    }

    for (std::size_t lag = 0U; lag <= maximum_delay_symbols; ++lag)
    {
        strongest_power = std::max(strongest_power, lag_powers[lag]);
    }

    const float significant_power = significant_path_fraction * strongest_power;
    cancel_echo_sidelobes(lag_powers, sidelobe_powers, maximum_delay_symbols, significant_power);

    for (std::size_t lag = maximum_delay_symbols; lag >= main_path_lobe_lags; --lag)
    {
        if (lag_powers[lag] >= significant_power)
        {
            delay_spread = lag;
            break;
        }
    }

    if (profile != nullptr)
    {
        profile->lag_powers = lag_powers;
        profile->strongest_power = strongest_power;
        profile->segments = accumulated_segments;
    }

    return delay_spread;
}

} // namespace modem::m110a
