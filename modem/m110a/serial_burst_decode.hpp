// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

// =============================================================================
// serial_burst_decode.hpp - whole-block decode of one complete serial-tone burst
// =============================================================================
// Decode one complete 48 kHz capture: acquire, train, equalize, decode
// blocks, locate EOM and pack payload bytes. Coded modes can request the
// iterative decoder; uncoded 4800 bit/s uses the whole-block path.
// Whole-burst 4800 policies (re-anchor, geometry comparison, sequence
// detection and single-path gate) default ON in SerialBurstDecodeOptions.
// These policies can reprocess a capture and belong on a hosted worker.
// Caller guidance: docs/m110a/receive-api.md. Requires the CIR feature.
// =============================================================================

#include "modem/common/status.hpp"
#include "modem/common/types.hpp"
#include "modem/m110a/receiver.hpp"
#include "modem/m110a/turbo_burst_decoder.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace modem::m110a
{

using ::modem::common::Result;
using ::modem::common::SampleSpan;

#if M110_BODY_RECEIVER_CIR_ENGINE

struct SerialBurstDecodeOptions
{
    // Data equalizer for the per-block decode. cir_mmse is the whole-block
    // CIR-MMSE engine; adaptive is the shipped gradient DFE. lmmse_siso (turbo)
    // is not an engine here: turbo_payload below adds it after the walk.
    BodyDataEqualizer equalizer_engine{BodyDataEqualizer::cir_mmse};

    // Coded modes: decode the adopted attempt once more with the turbo equalizer
    // (TurboBurstDecoder, the product's decoder; the schedule m110_rx_decode
    // --equalizer siso runs), from the preamble channel seed and geometry that
    // attempt trained, and report the turbo decisions as the payload and the turbo
    // decoder's re-encode mismatch per block (block_coded_mismatch). The per-block
    // walk still runs: it chooses among the policy attempts and gives the probe
    // residuals. Off by default (the reference decode). The host's capture-gap
    // repair turns it on: on the first bench stall's 600S
    // render at 7 dB the walk read 459 bit errors with no gap cut at all, where
    // the turbo path read 35 to 142, so every repair hypothesis looked alike.
    // Needs the fractional (T/2) acquisition; a symbol-spaced fallback, or a turbo
    // decode that fails, keeps the walk's decode (turbo_decoded false).
    bool turbo_payload{false};
    // The turbo decoder's options when turbo_payload is on (a host passes its own
    // engine settings; the burst-level EOM search and re-run apply as in rx_decode).
    TurboBurstOptions turbo{};

    // Whole-burst data-aided re-anchor. A burst whose preamble shows a single
    // path (delay spread 0) is PROVISIONAL: on a two-path fading channel it may
    // be anchored on the ECHO with the direct path in a fade, and when the
    // direct emerges mid-burst it sits ~10 T/2 taps before the cursor, outside
    // the CIR support, and the decode collapses. The receiver's own known-
    // content check (the per-block probe residual the CIR walk measures on the
    // known probe symbols) exposes the collapse without a reference. When a
    // provisional burst's worst block residual exceeds reanchor_trigger, the
    // burst is re-decoded under anchors reanchor_shift_min..max symbols earlier
    // and the candidate that cuts the MEAN residual to reanchor_ratio of the
    // original (and is the lowest) is adopted; otherwise the original stands.
    // Trigger 0.15 (measured, 40 seeds x 2 SNRs): a collapsed block reads
    // 0.25-0.85 on the known probes, a healthy provisional block at most 0.046;
    // the earlier 0.5 relied on the post-EOM garbage block, which a window that
    // ends at the receiver's burst end does not contain (seed 27).
    // Default policy: the three levers below are the
    // product default for the 4800 bps whole-block decode. Set them false to
    // reproduce the plain reference decode (m110_serial_burst_probe --plain-4800).
    bool data_aided_reanchor{true};
    float reanchor_trigger{0.15F};
    float reanchor_ratio{0.5F};
    std::size_t reanchor_shift_min{3U};
    std::size_t reanchor_shift_max{8U};

    // Whole-burst geometry race: decode under BOTH equalizer geometries (short
    // 24/12/8 and long 32/6/14) and keep the lower measured probe residual. On
    // the 2 ms channel the echo's raised-cosine tail sits at the edge of the
    // short window; the long window holds it but loses on deep-fade blocks, and
    // neither wins everywhere (measured). Re-anchor candidates race both too.
    bool geometry_race{true};

    // Whole-burst in-walk sequence detector for the uncoded 4800 block
    // (BodyAdaptiveReceiver::set_sequence_detector_enabled): the reduced-state
    // detector replaces the MMSE-DFE's data decisions on the walk's tracked CIR.
    bool sequence_detector{true};

    // SINGLE-PATH GATE (4800 only; part of the whole-burst policy, so it acts
    // only when data_aided_reanchor or geometry_race is on). The levers above
    // exist for the two-path channel and cost accuracy on a single path: the
    // race's long geometry reads a lower probe residual on AWGN (its 14 feedback
    // taps fit the known probes) yet makes more data errors, and the sequence
    // detector's trellis runs on the walk's noisy tracked CIR where there is no
    // ISI to resolve (measured, 4800U AWGN at the governed 16.6 dB, 40 seeds:
    // plain 1.1e-4, race 5.9e-4, detector 5.0e-4, both 2.5e-3). A PROVISIONAL
    // burst (preamble delay spread 0) whose EVERY block probe residual is at or
    // below single_path_confirm_residual is a confirmed single path: its own
    // content check shows no echo emerged anywhere in the burst, so it is
    // decoded with the plain engine (no detector, measured geometry) and the
    // race and re-anchor are skipped. A burst whose preamble shows multipath,
    // or whose residual rises above the bound on any block, keeps every lever.
    bool single_path_gate{true};
    // 0.025 = twice (3 dB above) the per-block probe residual of a single path
    // at the 4800 AWGN spec point (mean 0.0125; worst block 0.011-0.014 over
    // 80 seeds at the governed 16.6 dB): a true single path at or above the
    // spec SNR reads under it with margin for block-to-block variance. Every
    // provisional 2-fading burst on which the levers beat the plain engine read
    // above it (lowest 0.028, collapses 0.27-1.24; 80 seeds at the governed
    // 26.6 dB), and it is far below reanchor_trigger, so no burst the re-anchor
    // can act on is ever gated.
    float single_path_confirm_residual{0.025F};

    // How far into the audio (symbols) the preamble start is searched. 1200
    // (0.5 s) is the reference tool's contract for a burst that starts near the
    // capture start; a host capture window with a lead margin passes
    // SerialBurstAudioCapture::acquisition_scan_symbols() (1 s).
    std::size_t acquisition_start_symbols{1200U};
};

struct SerialBurstDecodeResult
{
    std::vector<std::uint8_t> payload;  // packed payload bytes (find_body_eom + pack_body_payload)
    std::size_t blocks{};               // body blocks consumed (up to the EOM)
    bool eom_found{};                   // EOM matched within 2 bits
    std::size_t eom_bit_errors{};       // bit errors of the best EOM match (0 = exact)
    bool acquired{};                    // preamble acquisition succeeded
    bool fractionally_spaced{};         // true = fractional acquisition; false = symbol-spaced fallback
    std::size_t delay_spread_symbols{}; // measured preamble delay spread that drove the geometry (of the adopted decode)
    float frequency_offset_hz{};        // acquired carrier offset
    // Whole-burst policy diagnostics (Whole-burst/03): the adopted anchor shift
    // (0 = as acquired), the adopted geometry (0 auto, 1 short, 2 long), the
    // adopted decode's mean per-block probe residual and the original decode's.
    std::size_t reanchor_shift{};
    int geometry{};
    float mean_probe_error{};
    float original_mean_probe_error{};
    bool provisional{};
    bool single_path_confirmed{}; // the single-path gate adopted the plain decode (race / re-anchor skipped)
    float input_gain{1.0F};       // per-burst input normalisation gain applied before decoding (input_normalization.hpp)
    // The adopted decode's per-block probe residuals (mean_probe_error is their mean),
    // the symbol at which its first block begins (symbols counted from the capture's
    // first sample, body_audio_samples_per_symbol apart), and the symbols per block:
    // the capture-gap repair compares its hypotheses on the blocks after a cut
    // (serial_gap_repair.cpp).
    std::vector<float> block_probe_errors;
    std::size_t first_body_symbol{};
    std::size_t block_symbols{};
    // Per block, the fraction of the rate-1/2 code bits that the decoded information
    // re-encodes to disagreeing with the received hard decisions
    // (BodyDecodeState::coded_bit_mismatches): the FEC's own view of the block, which the
    // probes cannot give (a fill that scrambles a block's deinterleaving leaves the
    // probes fitting). Empty for the uncoded 4800 bps mode. With turbo_decoded, the
    // turbo decoder's figure: its channel soft bits against its re-encoded decisions.
    std::vector<float> block_coded_mismatch;
    // The payload, blocks and block_coded_mismatch are the turbo decoder's
    // (SerialBurstDecodeOptions::turbo_payload).
    bool turbo_decoded{};
    // With turbo_decoded, the turbo decoder's agreement over every block it ran: the
    // figure its observer reports as decoder_agreement, as counts
    //. Empty otherwise.
    AgreementCount agreement{};
};

// Per-block receive scratch for the whole-burst decoder, sized to the compile-time
// worst case over every serial-tone mode (body_scratch_max, folded and static_assert
// -pinned in body_waveform.hpp) and value-initialized. Owned by the caller and
// allocated ONCE (decode_serial_burst does it via make_unique): heap-free on the
// per-block / per-attempt path, and far too large for the stack - the survivor field
// alone is 720 KB at 2400-long. std::array, never a raw byte blob, so the bounds ride
// the type and a mode that outgrew them fails the static_assert at compile time, not
// a buffer here at runtime. The decoder re-zeroes the used prefix of each field per
// attempt, matching the fresh-allocation semantics this replaced (byte-exact).
//
// WHY SEVERAL TYPED FIELDS AND NOT ONE WORST-CASE BUFFER
// ------------------------------------------------------
// The field COUNT is set by the decode pipeline, not by the number of modes. This one
// struct already serves every mode and speed (75..4800, short/long): a smaller mode
// just uses a shorter .first(count) prefix, so there is exactly ONE worst-case set for
// all of them, never a set per mode. What it is not is a single shared buffer, and it
// cannot be, for two independent reasons:
//
//   1. Concurrent liveness. A block decode is a pipeline whose stages are alive at the
//      same instant, each reading one field while writing the next:
//        equalized -> interleaved_soft -(+interleaver_matrix)-> coded_soft
//                  -> rate_half_soft -(Viterbi)-> survivors + block_bits
//      Deinterleaving scatters every soft bit from interleaved_soft into coded_soft, so
//      both are live at once; the Viterbi reads rate_half_soft while filling survivors
//      and emitting block_bits. Alias any of these onto shared storage and you clobber
//      a value you are still reading. In-place is not an option.
//   2. Type safety. The fields are IQSample (complex), float, and byte. Folding them
//      into one buffer means a raw byte blob with reinterpret_cast views per stage,
//      which is strict-aliasing UB and throws away the type system: the one move this
//      typed-storage rule prohibits (typed-storage rule, "never a raw uint8_t[] you cast
//      views into").
//
// Acquisition buffers scale with the capture length and are allocated per call.
// This is a synchronous hosted decoder; those allocations are outside the live
// receiver callback. The caller must bound capture length, available memory and
// worker time. Allocation failure is not converted into a Status error.
// Per-block fields below use fixed worst-case geometry and are reused across
// blocks and attempts; they do not alias acquisition buffers or each other.
struct SerialBurstDecodeScratch
{
    std::array<::modem::common::IQSample, body_scratch_max.transmitted_symbols> equalized{};
    std::array<float, body_scratch_max.coded_bits> interleaved_soft{};
    std::array<float, body_scratch_max.coded_bits> soft_matrix{};
    std::array<float, body_scratch_max.coded_bits> coded_soft{};
    std::array<float, body_scratch_max.rate_half_soft> rate_half_soft{};
    std::array<std::uint8_t, body_scratch_max.survivors> survivors{};
    std::array<std::uint8_t, body_scratch_max.information_bits> block_bits{};
    // The reference preamble the attempt trains against - bounded by the longest
    // preamble (long-block, 24 segments = 11520 symbols), the same table body_block_plan
    // folds from. Per-burst rather than per-block, but prepared here with the rest.
    std::array<std::uint8_t, body_preamble_symbols(BodyInterleave::long_block)> expected_preamble{};
};

// Decode one complete buffered serial-tone burst (48 kHz mono float PCM, one
// burst = preamble + data). Acquires the preamble, trains under the measured
// delay-spread geometry, decodes each body block with the selected engine, stops
// at the EOM, and packs the payload. Returns unavailable if the burst does not
// acquire or the designators are unrecognized.
// A capture ending at the renderer's last sample is sufficient: the decoder
// supplies the receive filter's 80-sample group delay internally. This drains
// the filter; it cannot replace missing transmitted symbols. Carrier phase is
// indexed modulo its 80-sample period, so long leading captures keep precision.
//
// NO LENGTH LIMIT, on purpose: the whole buffer is decoded however long it is. The
// acquire buffers grow with it (about 0.83 MB per second of audio, allocated per call
// and freed on return), and the caller's capture ring is the only bound. A 34 s cap
// here once broke the product's long 4800 bps bursts while every test stayed green;
// read "BURST LENGTH" in serial_burst_decode.cpp before adding any limit.
[[nodiscard]] Result<SerialBurstDecodeResult> decode_serial_burst(SampleSpan audio, const SerialBurstDecodeOptions& options = {}) noexcept;

#endif // M110_BODY_RECEIVER_CIR_ENGINE

} // namespace modem::m110a
