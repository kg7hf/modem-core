// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

/*
================================================================================
serial_burst_decode.cpp - whole-block decode of one complete serial-tone burst
================================================================================
Factored from tools/modem/rx_decode.cpp (acquire_burst + decode_burst per-block
path) so the host app can decode a captured burst whole-block. This is the
per-block decode without the coded iterative / continuous-Viterbi / soft-metric
passes (those are skipped for the uncoded 4800 mode in rx_decode, so for 4800
this reproduces the reference payload). Uses only core primitives.

The whole-burst policies (Whole-burst data-aided re-anchor, Whole-burst geometry
race, and the 4800 single-path gate in front of them) mirror rx_decode's
decode_burst wrapper decision-for-decision: the same
candidate order, the same selection metric (mean per-block probe residual) and
the same strict-improvement rule, so the two stay byte-identical with the same
options on.
================================================================================
*/

#include "modem/m110a/serial_burst_decode.hpp"

#if M110_BODY_RECEIVER_CIR_ENGINE

#include "modem/common/constants.hpp"
#include "modem/common/dsp/timing_recovery.hpp"
#include "modem/common/fec/convolutional_k7.hpp"
#include "modem/m110a/body_waveform.hpp"
#include "modem/m110a/coded_mismatch.hpp"
#include "modem/m110a/input_normalization.hpp"
#include "modem/m110a/synchronization.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstddef>
#include <limits>
#include <memory>
#include <span>
#include <utility>
#include <vector>

#include "modem/common/status.hpp"
namespace modem::m110a
{

using ::modem::common::approx_real;
using ::modem::common::as_real;
using ::modem::common::BitSpan;
using ::modem::common::ConvolutionalEncoderK7;
using ::modem::common::DataRate;
using ::modem::common::IQSample;
using ::modem::common::IQSampleSpan;
using ::modem::common::make_root_raised_cosine_taps;
using ::modem::common::matched_filter_and_recover_timing;
using ::modem::common::Result;
using ::modem::common::SampleSpan;
using ::modem::common::Status;
using ::modem::common::StatusCode;
using ::modem::common::TimingRecoveryConfig;
using ::modem::common::two_pi;

namespace
{

constexpr std::size_t samples_per_symbol = body_audio_sample_rate_hz / body_symbol_rate_baud;
constexpr std::size_t timing_taps = 8U * samples_per_symbol + 1U; // = timing_filter_span_symbols(8) * sps + 1, matching rx_decode

// One symbol-spaced complex sample via least-squares fit against the 1800 Hz
// carrier over one symbol (matches rx_decode::demodulate_symbol).
IQSample demodulate_symbol(SampleSpan samples, std::size_t first_sample) noexcept
{
    float ce{}, se{}, xe{}, cc{}, sc{};

    for (std::size_t index = 0U; index < samples_per_symbol; ++index)
    {
        // Reduce the integer sample index before looking up carrier phase. An
        // absolute float angle loses adjacent-sample precision in long captures.
        const auto carrier = body_carrier_table[(first_sample + index) % body_carrier_period_samples];
        const auto cosine = carrier.real();
        const auto negative_sine = -carrier.imag();
        const auto sample = samples[first_sample + index];
        ce += cosine * cosine;
        se += negative_sine * negative_sine;
        xe += cosine * negative_sine;
        cc += sample * cosine;
        sc += sample * negative_sine;
    }

    const auto determinant = ce * se - xe * xe;
    return {(se * cc - xe * sc) / determinant, (ce * sc - xe * cc) / determinant};
}

void mix_to_complex_baseband(SampleSpan samples, std::size_t first_sample, std::size_t last_sample, std::vector<IQSample>& output)
{
    const auto count = last_sample > first_sample ? last_sample - first_sample : 0U;
    output.resize(count);

    for (std::size_t index = 0U; index < count; ++index)
    {
        const auto carrier = body_carrier_table[(first_sample + index) % body_carrier_period_samples];
        output[index] = 2.0F * samples[first_sample + index] * std::conj(carrier);
    }
}

void demodulate_symbols(SampleSpan samples, std::size_t first_sample, std::size_t last_sample, std::size_t timing_phase, std::vector<IQSample>& output)
{
    const auto aligned_first = first_sample + timing_phase;
    const auto count = last_sample > aligned_first ? (last_sample - aligned_first) / samples_per_symbol : 0U;
    output.resize(count);

    for (std::size_t symbol = 0U; symbol < count; ++symbol)
    {
        output[symbol] = demodulate_symbol(samples, aligned_first + symbol * samples_per_symbol);
    }
}

BodyAcquisitionConfig acquisition_config(BodyDataEqualizer engine, std::size_t start_symbols) noexcept
{
    BodyAcquisitionConfig config{body_symbol_rate.per_second_real(), 0.35F, 120.0F, start_symbols};
    config.anchor_earliest_path = true;
    if (engine != BodyDataEqualizer::adaptive)
    {
        config.anchor_minimum_path_delay_symbols = 3U;
    }
    return config;
}

// -----------------------------------------------------------------------------
// BURST LENGTH: NO CAP HERE, BY DESIGN. Read this before "fixing" these vectors.
// -----------------------------------------------------------------------------
// The acquire buffers (baseband and filtered in acquire_fractional, the symbol and
// T/2 streams in Acquired, candidate_symbols in the symbol-spaced fallback) are sized
// from the audio actually passed in, allocated once per decode_serial_burst call and
// freed on return. Do not replace them with fixed arrays sized to a maximum burst
// length, and do not add a length check that rejects long audio.
//
// Why: burst length is set by the traffic, not by the waveform. A serial-tone
// transmission runs until its EOM, real messages run for minutes, and the product
// host captures up to 240 s in the described host configuration and hands
// the whole window to this function. Only the per-block scratch
// (SerialBurstDecodeScratch) is bounded by mode geometry; these buffers are bounded
// only by the recording.
//
// Consequences, already paid: a fixed 34 s cap (serial_burst_max_seconds) made every
// 4800 bps whole-block burst longer than about 33 s fail in the product with
// buffer_too_small ("STW_WHOLE_BLOCK decode failed"). The previous code had decoded
// those bursts exactly, and the cap's "longest legal burst" rationale had no source.
// Sizing fixed arrays to the product's 240 s instead would zero-fill about 200 MB on
// every call: about 0.83 MB per second of audio (two 48 kHz complex<float> streams
// plus the symbol and T/2 streams).
//
// Why it slipped through: the ctest gate never calls this function. The
// modem.m110a.serial_burst.* goldens drive tests/tools/m110a/rx_decode.cpp's own
// pipeline, so a length regression here passes every test and fails only in the
// product. Prove any change to burst-length handling with a burst LONGER than the
// old or proposed bound, decoded through decode_serial_burst itself.
//
// If a target ever truly needs a bound (a small MCU), put it in the host's capture
// configuration (SerialBurstAudioCapture::configure). That ring already reports an
// over-long burst as a truncated/dropped window the host can log. Never reject
// silently here.
// -----------------------------------------------------------------------------
struct Acquired
{
    BodyAcquisition acquisition{};
    std::vector<IQSample> symbols;
    std::vector<IQSample> half_symbols; // empty => symbol-spaced fallback
    bool valid{};
};

// Fractionally-spaced acquisition (primary), matching rx_decode.
Acquired acquire_fractional(SampleSpan audio, BodyDataEqualizer engine, std::size_t start_symbols)
{
    Acquired result;
    std::vector<IQSample> baseband;
    mix_to_complex_baseband(audio, 0U, audio.size(), baseband);

    if (baseband.size() < timing_taps + samples_per_symbol)
    {
        return result;
    }

    // The rendered burst already includes its transmit filter tail. Supply the
    // receive filter's group delay as zeros so its final real symbols can leave
    // the filter without requiring the caller to append silence to the capture.
    baseband.resize(baseband.size() + (timing_taps - 1U) / 2U, IQSample{});

    std::array<float, timing_taps> taps{};

    if (!make_root_raised_cosine_taps(samples_per_symbol, 0.35F, taps).is_ok())
    {
        return result;
    }

    std::vector<IQSample> filtered(baseband.size());
    const auto capacity = baseband.size() / samples_per_symbol;
    result.symbols.resize(capacity);
    result.half_symbols.resize(capacity * 2U);
    const TimingRecoveryConfig config{samples_per_symbol, timing_taps - 1U, std::min<std::size_t>(1200U, capacity), 0.08F, 0.20F};
    const auto timing = matched_filter_and_recover_timing(baseband, taps, config, filtered, result.symbols, result.half_symbols);

    if (!timing)
    {
        result.symbols.clear();
        result.half_symbols.clear();
        return result;
    }

    result.symbols.resize(timing.value().symbols_written);
    result.half_symbols.resize(timing.value().symbols_written * 2U);
    const auto acquisition = acquire_body_preamble(result.symbols, acquisition_config(engine, start_symbols));

    if (!acquisition)
    {
        return result;
    }

    result.acquisition = acquisition.value();
    result.valid = true;
    return result;
}

// Symbol-spaced acquisition (fallback), matching rx_decode.
Acquired acquire_symbol_spaced(SampleSpan audio, BodyDataEqualizer engine, std::size_t start_symbols)
{
    Acquired result;
    float best_correlation = -std::numeric_limits<float>::infinity();
    std::size_t best_phase = 0U;
    std::vector<IQSample> candidate_symbols;

    for (std::size_t phase = 0U; phase < samples_per_symbol; ++phase)
    {
        demodulate_symbols(audio, 0U, audio.size(), phase, candidate_symbols);
        const auto acquisition = acquire_body_preamble(candidate_symbols, acquisition_config(engine, start_symbols));

        if (acquisition && acquisition.value().normalized_correlation > best_correlation)
        {
            best_correlation = acquisition.value().normalized_correlation;
            best_phase = phase;
            result.acquisition = acquisition.value();
            result.valid = true;
        }
    }

    if (result.valid)
    {
        demodulate_symbols(audio, 0U, audio.size(), best_phase, result.symbols);
    }

    return result;
}

// Move every position of an acquired burst `shift` symbols earlier and retard
// the coherent phase reference by the acquired frequency ramp over that span
// (mirrors rx_decode::shift_acquisition_earlier). Countdown, mode and preamble
// length are unchanged. False (nothing changed) when the anchor is too close to
// the buffer start.
bool shift_acquisition_earlier(BodyAcquisition& acquisition, std::size_t shift) noexcept
{
    if (acquisition.first_preamble_symbol < shift || acquisition.detected_segment_symbol < shift || acquisition.first_body_symbol < shift)
    {
        return false;
    }

    const auto frequency_radians = acquisition.frequency_offset_hz * two_pi / acquisition.symbol_rate_hz;
    acquisition.first_preamble_symbol -= shift;
    acquisition.detected_segment_symbol -= shift;
    acquisition.first_body_symbol -= shift;
    acquisition.carrier_phase_radians -= frequency_radians * as_real(shift);
    return true;
}

// One whole-burst decode attempt under (anchor, forced geometry): train under
// the measured delay-spread geometry (or the forced one), decode each block,
// stop at the EOM. Records the per-block probe residual for the policy.
struct Attempt
{
    Status status{};
    std::vector<std::uint8_t> decoded;
    std::size_t blocks{};
    std::size_t delay_spread_symbols{};
    float frequency_offset_hz{};
    std::vector<float> block_probe_errors;
    std::vector<float> block_coded_mismatch;
    AgreementCount agreement{}; // the turbo decoder's, when decode_attempt_turbo ran
    std::size_t first_body_symbol{};
    std::size_t block_symbols{};
    std::size_t shift{};
    int geometry{};
    bool usable{};
    // What the training left for the turbo payload (SerialBurstDecodeOptions::
    // turbo_payload), snapshotted before the walk advances the receiver's channel
    // state: the preamble channel seed, the geometry and the newest preamble
    // tribits.
    BodyAdaptiveReceiver::CirChannelSeed seed{};
    std::size_t feedforward_taps{};
    std::size_t cursor{};
    std::array<std::uint8_t, turbo_burst_preamble_tail_symbols> preamble_tail{};
    std::size_t preamble_tail_size{};

    [[nodiscard]] float worst() const noexcept
    {
        float value{};

        for (const auto error : block_probe_errors)
        {
            value = std::max(value, error);
        }

        return value;
    }

    [[nodiscard]] float mean() const noexcept
    {
        if (block_probe_errors.empty())
        {
            return 0.0F;
        }

        float sum{};

        for (const auto error : block_probe_errors)
        {
            sum += error;
        }

        return sum / approx_real(block_probe_errors.size()); // one entry per decoded block: grows with the burst
    }
};

Attempt decode_attempt(IQSampleSpan symbols, IQSampleSpan half_symbols, const BodyAcquisition& acquired, const BodyBlockPlan& plan, const SerialBurstDecodeOptions& options, std::size_t shift,
                       int forced_geometry, SerialBurstDecodeScratch& scratch) noexcept
{
    Attempt attempt{};
    attempt.shift = shift;
    attempt.geometry = forced_geometry;
    const auto acquired_mode = acquired.recognition.mode;
    const bool fractional = !half_symbols.empty();

    const auto preamble_symbols = body_preamble_symbols(acquired_mode.interleave);
    const auto first_body_symbol = acquired.first_body_symbol;
    const auto training_first_symbol = acquired.preamble_start_in_buffer ? acquired.first_preamble_symbol : acquired.detected_segment_symbol;

    if (first_body_symbol <= training_first_symbol || first_body_symbol - training_first_symbol > preamble_symbols)
    {
        attempt.status = Status{StatusCode::invalid_argument, "acquired body boundary inconsistent with preamble"};
        return attempt;
    }

    const auto training_symbols = first_body_symbol - training_first_symbol;
    const auto expected_preamble_offset = preamble_symbols - training_symbols;

    if (first_body_symbol + plan.transmitted_symbols > symbols.size() || (fractional && (first_body_symbol + plan.transmitted_symbols) * 2U > half_symbols.size()))
    {
        attempt.status = Status{StatusCode::buffer_too_small, "capture ends before the first complete body block"};
        return attempt;
    }

    // Prepared reference preamble (generate_body_preamble fully writes preamble_symbols
    // entries, so no pre-zero needed for byte-exactness).
    const auto expected_preamble = std::span{scratch.expected_preamble}.first(preamble_symbols);
    auto status = generate_body_preamble(acquired_mode, expected_preamble);
    if (!status.is_ok())
    {
        attempt.status = status;
        return attempt;
    }

    BodyAdaptiveReceiver receiver;
    status = receiver.select_data_equalizer(options.equalizer_engine);
    if (!status.is_ok())
    {
        attempt.status = status;
        return attempt;
    }
    receiver.set_preamble_race_enabled(true);
    receiver.set_collapse_absolute_threshold(body_receiver_collapse_absolute_threshold);
    receiver.set_sequence_detector_enabled(options.sequence_detector);

    const auto expected_training = std::span<const std::uint8_t>{expected_preamble}.subspan(expected_preamble_offset, training_symbols);
    auto local_acquisition = acquired;
    local_acquisition.first_preamble_symbol = 0U;
    local_acquisition.detected_segment_symbol = 0U;
    local_acquisition.first_body_symbol = training_symbols;
    local_acquisition.preamble_start_in_buffer = true;

    const auto eq_step = body_receiver_equalizer_step_for(acquired_mode.data_rate);
    const auto configure_and_train = [&](const BodyReceiverGeometry& geometry) -> Status
    {
        const auto feedback_taps = acquired_mode.data_rate == DataRate::bps75 ? 0U : geometry.feedback_taps;
        auto inner = fractional ? receiver.configure_fractionally_spaced(geometry.feedforward_taps, feedback_taps, eq_step, body_receiver_carrier_proportional_gain,
                                                                         body_receiver_carrier_integral_gain, geometry.cursor)
                                : receiver.configure(geometry.feedforward_taps, eq_step, body_receiver_carrier_proportional_gain, body_receiver_carrier_integral_gain, feedback_taps);
        if (!inner.is_ok())
        {
            return inner;
        }
        return fractional ? receiver.train_preamble_fractional(half_symbols.subspan(training_first_symbol * 2U, training_symbols * 2U), expected_training, local_acquisition)
                          : receiver.train_preamble(symbols.subspan(training_first_symbol, training_symbols), expected_training, local_acquisition);
    };

    status = configure_and_train(select_body_receiver_geometry(0U));
    if (!status.is_ok())
    {
        attempt.status = status;
        return attempt;
    }

    auto estimator_acquisition = acquired;
    estimator_acquisition.frequency_offset_hz = receiver.selected_training_frequency_radians() * acquired.symbol_rate_hz / two_pi;
    std::size_t delay_spread_symbols = 0U;
    const auto delay_estimate = estimate_body_preamble_delay_spread(symbols, estimator_acquisition, 15U, nullptr);
    if (delay_estimate)
    {
        delay_spread_symbols = delay_estimate.value();
    }

    attempt.frequency_offset_hz = estimator_acquisition.frequency_offset_hz;
    attempt.delay_spread_symbols = delay_spread_symbols;
    attempt.first_body_symbol = first_body_symbol;
    attempt.block_symbols = plan.transmitted_symbols;

    const auto geometry = forced_geometry == 1 ? select_body_receiver_geometry(0U) : forced_geometry == 2 ? select_body_receiver_geometry(24U) : select_body_receiver_geometry(delay_spread_symbols);
    if (geometry.feedforward_taps != receiver.equalizer().feedforward_taps() || geometry.cursor != receiver.equalizer().cursor())
    {
        status = configure_and_train(geometry);
        if (!status.is_ok())
        {
            attempt.status = status;
            return attempt;
        }
    }

    attempt.seed = receiver.cir_channel_seed();
    attempt.feedforward_taps = receiver.equalizer().feedforward_taps();
    attempt.cursor = receiver.equalizer().cursor();
    const auto tail = expected_training.last(std::min(expected_training.size(), attempt.preamble_tail.size()));
    std::ranges::copy(tail, attempt.preamble_tail.begin());
    attempt.preamble_tail_size = tail.size();

    // Per-block decode: equalize (engine) -> decode_body_block -> EOM stop. The
    // coded iterative / soft-metric / continuous-Viterbi passes (rx_decode) do
    // not run for 4800 and are intentionally omitted here (whole-block, per-block
    // decode). block_bits is packed at the end.
    // Caller-owned prepared scratch (allocated once), sliced to this mode's exact
    // per-block counts via body_scratch_max-sized fields. Re-zeroed per attempt so
    // it reproduces the fresh, value-initialized std::vectors this replaced
    // (byte-exact); heap-free on the per-block / per-attempt path.
    const auto survivors_count = plan.mode.data_rate == DataRate::bps4800 ? 0U : plan.information_bits * 64U;
    const auto equalized = std::span{scratch.equalized}.first(plan.transmitted_symbols);
    const auto interleaved_soft = std::span{scratch.interleaved_soft}.first(plan.coded_bits);
    const auto soft_matrix = std::span{scratch.soft_matrix}.first(plan.coded_bits);
    const auto coded_soft = std::span{scratch.coded_soft}.first(plan.coded_bits);
    const auto rate_half_soft = std::span{scratch.rate_half_soft}.first(plan.information_bits * 2U);
    const auto survivors = std::span{scratch.survivors}.first(survivors_count);
    const auto block_bits = std::span{scratch.block_bits}.first(plan.information_bits);
    std::ranges::fill(equalized, IQSample{});
    std::ranges::fill(interleaved_soft, 0.0F);
    std::ranges::fill(soft_matrix, 0.0F);
    std::ranges::fill(coded_soft, 0.0F);
    std::ranges::fill(rate_half_soft, 0.0F);
    std::ranges::fill(survivors, std::uint8_t{0U});
    std::ranges::fill(block_bits, std::uint8_t{0U});

    const auto available_symbols = fractional ? half_symbols.size() / 2U : symbols.size();
    const auto available_blocks = (available_symbols - first_body_symbol) / plan.transmitted_symbols;
    attempt.decoded.reserve(available_blocks * plan.information_bits);
    BodyDecodeState decode_state{};

    for (std::size_t block = 0U; block < available_blocks; ++block)
    {
        const auto first_block_symbol = first_body_symbol + block * plan.transmitted_symbols;
        status = fractional ? receiver.equalize_block_fractional(half_symbols.subspan(first_block_symbol * 2U, plan.transmitted_symbols * 2U), plan, equalized)
                            : receiver.equalize_block(symbols.subspan(first_block_symbol, plan.transmitted_symbols), plan, equalized);
        if (!status.is_ok())
        {
            attempt.status = status;
            return attempt;
        }

        attempt.block_probe_errors.push_back(receiver.last_block_probe_error());
        const auto mismatches_before = decode_state.coded_bit_mismatches;
        const auto compared_before = decode_state.coded_bits_compared;

        status = decode_body_block(equalized, plan, {interleaved_soft, soft_matrix, coded_soft, rate_half_soft, survivors}, block_bits, decode_state);
        if (!status.is_ok())
        {
            attempt.status = status;
            return attempt;
        }

        if (decode_state.coded_bits_compared > compared_before)
        {
            attempt.block_coded_mismatch.push_back(approx_real(decode_state.coded_bit_mismatches - mismatches_before) / approx_real(decode_state.coded_bits_compared - compared_before));
        }

        attempt.decoded.insert(attempt.decoded.end(), block_bits.begin(), block_bits.end());
        ++attempt.blocks;

        if (find_body_eom(attempt.decoded).bit_errors <= 2U)
        {
            break;
        }
    }

    attempt.status = Status::success();
    attempt.usable = !attempt.block_probe_errors.empty();
    return attempt;
}

// Per block of information_bits, the share of the rate-1/2 code bits that the decoded
// information re-encodes (from the burst's first bit, the encoder's zero state) to
// disagreeing with the decoder's channel soft bits (positive favours 0, T1 before T2).
// A soft value of exactly zero carries no decision and is not compared.
std::vector<float> block_mismatch_against(BitSpan decoded, std::span<const float> channel_soft, std::size_t information_bits)
{
    std::vector<float> per_block;
    ConvolutionalEncoderK7 encoder{};
    WindowQuality block{};
    const auto bits = std::min(decoded.size(), channel_soft.size() / 2U);

    for (std::size_t bit = 0U; bit < bits; ++bit)
    {
        const auto pair = encoder.push(decoded[bit] & 1U);
        block.add(pair.t1, channel_soft[2U * bit]);
        block.add(pair.t2, channel_soft[(2U * bit) + 1U]);

        if ((bit + 1U) % information_bits == 0U)
        {
            per_block.push_back(block.fraction());
            block = WindowQuality{};
        }
    }

    return per_block;
}

// The adopted attempt decoded again by the turbo equalizer (SerialBurstDecodeOptions::
// turbo_payload): the TurboBurstDecoder schedule m110_rx_decode --equalizer siso runs,
// over every block the capture holds, from the seed and geometry the attempt trained.
// Replaces the attempt's decisions, block count and per-block re-encode mismatch with
// the turbo decoder's; the walk's probe residuals stay. The workspace is allocated per
// call, as the acquire buffers are: host-only, once per decoded burst.
Status decode_attempt_turbo(Attempt& attempt, IQSampleSpan half_symbols, const BodyBlockPlan& plan, const TurboBurstOptions& options)
{
    if (!attempt.seed.seeded)
    {
        return {StatusCode::unavailable, "the turbo payload needs the preamble channel seed"};
    }

    const auto available_symbols = half_symbols.size() / 2U;
    const auto available_blocks = available_symbols > attempt.first_body_symbol ? (available_symbols - attempt.first_body_symbol) / plan.transmitted_symbols : 0U;

    if (available_blocks == 0U)
    {
        return {StatusCode::buffer_too_small, "capture ends before the first complete body block"};
    }

    const auto layout_result = turbo_burst_layout(plan, available_blocks);

    if (!layout_result)
    {
        return layout_result.error();
    }

    const auto& layout = layout_result.value();
    std::vector<float> apriori_bits(layout.apriori_bits);
    std::vector<float> demapper_extrinsic(layout.demapper_extrinsic);
    std::vector<float> coded_extrinsic(layout.coded_extrinsic);
    std::vector<float> coded_apriori(layout.coded_apriori);
    std::vector<float> interleaver_scratch(layout.interleaver_scratch);
    std::vector<float> decoder_channel(layout.decoder_channel);
    std::vector<float> decoder_extrinsic(layout.decoder_extrinsic);
    std::vector<float> alpha_scratch(layout.alpha_scratch);
    std::vector<std::uint8_t> previous_decoded(layout.previous_decoded);
    std::vector<std::uint8_t> scramble(layout.scramble);
    std::vector<IQSample> symbol_mean(layout.symbol_mean);
    std::vector<float> symbol_variance(layout.symbol_variance);
    std::vector<IQSample> anchor_channel(layout.anchor_channel);
    std::vector<TurboAnchor> anchors(layout.anchors);
    std::vector<std::uint8_t> bits(layout.decoded);
    std::vector<IQSample> equalized(layout.equalized);
    const TurboEqualizerWorkspace workspace{apriori_bits,  demapper_extrinsic, coded_extrinsic, coded_apriori, interleaver_scratch, decoder_channel, decoder_extrinsic,
                                            alpha_scratch, previous_decoded,   scramble,        symbol_mean,   symbol_variance,     anchor_channel,  anchors};
    // ~30 KiB of solver scratch: off the stack.
    std::vector<TurboEqualizer> engine(1U);
    const TurboBurstInputs inputs{attempt.seed, attempt.feedforward_taps, attempt.cursor, plan, available_blocks, BitSpan{attempt.preamble_tail}.first(attempt.preamble_tail_size)};
    const TurboBurstStorage storage{workspace, bits, equalized, &engine.front()};
    TurboBurstDecoder decoder;
    const auto configured = decoder.configure(inputs, storage, options);

    if (!configured.is_ok())
    {
        return configured;
    }

    const auto outcome = decode_body_burst_turbo(decoder, half_symbols, attempt.first_body_symbol, available_blocks);

    if (!outcome)
    {
        return outcome.error();
    }

    const auto decided = decoder.decoded_bits();
    attempt.decoded.assign(decided.begin(), decided.end());
    attempt.blocks = outcome.value().blocks;
    attempt.block_coded_mismatch = block_mismatch_against(decided, decoder_channel, plan.information_bits);
    attempt.agreement = engine.front().decoder_agreement_count();
    return Status::success();
}

} // namespace

Result<SerialBurstDecodeResult> decode_serial_burst(SampleSpan audio, const SerialBurstDecodeOptions& options) noexcept
{
    SerialBurstDecodeResult out{};

    const auto start_symbols = std::max<std::size_t>(options.acquisition_start_symbols, 1U);
    Acquired acq = acquire_fractional(audio, options.equalizer_engine, start_symbols);
    if (!acq.valid)
    {
        acq = acquire_symbol_spaced(audio, options.equalizer_engine, start_symbols);
    }
    if (!acq.valid)
    {
        return Status{StatusCode::unavailable, "serial burst preamble did not acquire"};
    }
    out.acquired = true;

    const auto& acquired = acq.acquisition;
    if (acquired.recognition.state != BodyDesignatorState::supported)
    {
        return Status{StatusCode::unavailable, "serial burst mode designators were not recognized"};
    }

    const auto acquired_mode = acquired.recognition.mode;
    const auto plan_result = body_block_plan(acquired_mode);
    if (!plan_result)
    {
        return plan_result.error();
    }
    const auto plan = plan_result.value();

    out.fractionally_spaced = !acq.half_symbols.empty();

    // Per-burst input normalisation (input_normalization.hpp): one
    // gain over the preamble training span, applied to the owned sample vectors before
    // any attempt reads them, so the whole-burst decoder sees the level the receive
    // constants were designed for, as the streaming receiver does from commit on.
    {
        const auto training_first_symbol = acquired.preamble_start_in_buffer ? acquired.first_preamble_symbol : acquired.detected_segment_symbol;
        const auto first_body_symbol = acquired.first_body_symbol;

        if (first_body_symbol > training_first_symbol && first_body_symbol - training_first_symbol <= body_preamble_symbols(acquired_mode.interleave))
        {
            const auto training_symbols = first_body_symbol - training_first_symbol;
            IQSampleSpan training{};

            if (out.fractionally_spaced && first_body_symbol * 2U <= acq.half_symbols.size())
            {
                training = IQSampleSpan{acq.half_symbols}.subspan(training_first_symbol * 2U, training_symbols * 2U);
            }
            else if (!out.fractionally_spaced && first_body_symbol <= acq.symbols.size())
            {
                training = IQSampleSpan{acq.symbols}.subspan(training_first_symbol, training_symbols);
            }

            out.input_gain = input_normalization_gain(training);

            for (auto& sample : acq.symbols)
            {
                sample *= out.input_gain;
            }

            for (auto& sample : acq.half_symbols)
            {
                sample *= out.input_gain;
            }
        }
    }

    const IQSampleSpan symbols{acq.symbols};
    const IQSampleSpan half_symbols{acq.half_symbols};

    // One prepared scratch for the whole decode, allocated once off the hot path and
    // shared by every attempt (incumbent + geometry-race / re-anchor candidates).
    // make_unique, not a stack local: SerialBurstDecodeScratch is ~1.2 MB (720 KB of
    // it the Viterbi survivors), far too large to sit on the stack.
    auto scratch = std::make_unique<SerialBurstDecodeScratch>();

    // The incumbent: the plain decode (as acquired, auto geometry).
    auto best = decode_attempt(symbols, half_symbols, acquired, plan, options, 0U, 0, *scratch);
    const auto original_mean = best.mean();
    out.provisional = best.status.is_ok() && best.delay_spread_symbols == 0U;
    out.original_mean_probe_error = original_mean;

    const bool whole_burst_policy = options.data_aided_reanchor || options.geometry_race;

    // Single-path gate (SerialBurstDecodeOptions::single_path_gate): a provisional
    // 4800 burst whose every block passed the clean content check is a confirmed
    // single path - adopt the plain-engine decode and skip the race / re-anchor.
    // The incumbent above is decoded exactly as before, so every burst the gate
    // does not confirm takes the unchanged policy path below. The plain re-decode
    // must itself stay under the bound to be adopted.
    if (whole_burst_policy && options.single_path_gate && acquired_mode.data_rate == DataRate::bps4800 && out.provisional && best.usable && best.worst() <= options.single_path_confirm_residual)
    {
        if (!options.sequence_detector)
        {
            out.single_path_confirmed = true; // the incumbent already is the plain decode
        }
        else
        {
            auto plain_options = options;
            plain_options.sequence_detector = false;
            auto plain = decode_attempt(symbols, half_symbols, acquired, plan, plain_options, 0U, 0, *scratch);

            if (plain.status.is_ok() && plain.usable && plain.worst() <= options.single_path_confirm_residual)
            {
                best = std::move(plain);
                out.single_path_confirmed = true;
            }
        }
    }

    if (whole_burst_policy && !out.single_path_confirmed)
    {
        // Mirrors rx_decode::decode_burst: candidates are the other geometries
        // at the acquired anchor (race) and, when the provisional burst failed
        // its content check, the earlier anchors; selection is the measured mean
        // probe residual; a re-anchored candidate must also cut it to
        // reanchor_ratio of the incumbent's so a well-anchored burst never moves.
        const bool triggered = options.data_aided_reanchor && best.status.is_ok() && out.provisional && best.usable && best.worst() > options.reanchor_trigger;
        std::vector<std::pair<std::size_t, int>> candidates;

        if (options.geometry_race)
        {
            candidates.emplace_back(0U, 1);
            candidates.emplace_back(0U, 2);
        }

        if (triggered)
        {
            // Bounded search (a shift beyond the delay-spread table is meaningless
            // and an unbounded range would wrap / exhaust memory).
            const auto shift_max = std::min<std::size_t>(options.reanchor_shift_max, 64U);

            for (std::size_t shift = std::max<std::size_t>(1U, options.reanchor_shift_min); shift <= shift_max; ++shift)
            {
                if (options.geometry_race)
                {
                    candidates.emplace_back(shift, 1);
                    candidates.emplace_back(shift, 2);
                }
                else
                {
                    candidates.emplace_back(shift, 0);
                }
            }
        }

        for (const auto& [shift, geometry] : candidates)
        {
            auto shifted = acquired;

            if (shift > 0U && !shift_acquisition_earlier(shifted, shift))
            {
                continue;
            }

            auto candidate = decode_attempt(symbols, half_symbols, shifted, plan, options, shift, geometry, *scratch);

            if (!candidate.status.is_ok() || !candidate.usable)
            {
                continue;
            }

            const auto candidate_mean = candidate.mean();
            const bool passes_gate = shift == 0U || candidate_mean < options.reanchor_ratio * original_mean;

            if (passes_gate && (!(best.status.is_ok() && best.usable) || candidate_mean < best.mean()))
            {
                best = std::move(candidate);
            }
        }
    }

    if (!best.status.is_ok())
    {
        return best.status;
    }

    if (options.turbo_payload && acquired_mode.data_rate != DataRate::bps4800 && out.fractionally_spaced)
    {
        out.turbo_decoded = decode_attempt_turbo(best, half_symbols, plan, options.turbo).is_ok();
    }

    out.blocks = best.blocks;
    out.delay_spread_symbols = best.delay_spread_symbols;
    out.frequency_offset_hz = best.frequency_offset_hz;
    out.reanchor_shift = best.shift;
    out.geometry = best.geometry;
    out.mean_probe_error = best.mean();
    out.block_probe_errors = best.block_probe_errors;
    out.block_coded_mismatch = best.block_coded_mismatch;
    out.agreement = out.turbo_decoded ? best.agreement : AgreementCount{};
    out.first_body_symbol = best.first_body_symbol;
    out.block_symbols = best.block_symbols;

    const auto eom = find_body_eom(best.decoded);
    out.eom_found = eom.bit_errors <= 2U;
    out.eom_bit_errors = eom.bit_errors;
    out.payload.resize(body_payload_bits(best.decoded, eom, 2U) / 8U);
    const auto packed = pack_body_payload(best.decoded, 0U, out.payload);

    if (!packed.is_ok())
    {
        return packed;
    }

    return out;
}

} // namespace modem::m110a

#endif // M110_BODY_RECEIVER_CIR_ENGINE
