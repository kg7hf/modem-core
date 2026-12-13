// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

/*
================================================================================
M110A serial-tone receiver notes
File: turbo_burst_decoder.cpp
================================================================================

50,000 foot view
----------------
This file implements the scheduling wrapper around TurboEqualizer.  It does not
perform the LMMSE math itself.  Instead, it answers the practical question:

    "How many body blocks should the expensive whole-burst turbo equalizer run?"

It first runs cheap one-iteration probe passes over growing block counts to find
where the EOM appears.  Then it runs the full configured turbo loop over the
selected count.  If the first search did not see the EOM but the final turbo
iteration reveals it, the decoder can re-run on exactly the EOM-bounded burst so
post-burst noise does not poison the final trellis tail.

5th-grade version
-----------------
The equalizer is a very smart but slow reader.  This file is the librarian who
says, "Read only the pages that are part of the story.  Stop after THE END.
Do not waste time reading the blank/noisy pages after the story is over."


Worked example: how TurboBurstDecoder finds the useful part of a burst
----------------------------------------------------------------------
This is the "long division" view of the burst scheduler.  The actual decode is
more complex, but the control flow is simple.

Assume the host has captured enough samples for up to 4 body blocks:

    available_blocks = 4
    EOM pattern      = the modem's "end of message" marker
    tolerance        = options.eom_maximum_bit_errors, commonly 2

Step 1: configure() prepares the decoder.
    It validates the options, checks that storage is large enough, configures
    the underlying TurboEqualizer, and saves the last known preamble-tail
    symbols so the first body symbols can cancel known history.

Step 2: decode_body_burst_turbo() starts the search.
    It does not immediately run the expensive full turbo loop over all 4 blocks.
    Instead, it probes block counts in increasing order.

Step 3: probe 1 block.
    probe() runs TurboEqualizer::run() with search_options(), which forces a
    one-iteration no-prior pass.  Then eom_of(1) searches the decoded bits for
    the EOM pattern.  If no acceptable EOM is found, continue.

Step 4: probe 2 blocks.
    The equalizer may reuse memoized iteration-1 work from block 1, so the
    growing search does not throw away everything already computed.  eom_of(2)
    searches the first two decoded blocks.

Step 5: stop when EOM is found.
    Suppose the EOM appears in block 2 within the allowed bit-error tolerance.
    The scheduler selects block_count = 2 and does not spend full-turbo compute
    on blocks 3 and 4.

Step 6: finish() runs the real decode.
    finish() runs the configured multi-iteration TurboEqualizer over exactly
    the selected two blocks.

Step 7: optionally rerun if the full loop discovers an EOM earlier.
    If the cheap search did not find EOM, but the final turbo decisions do,
    finish() can compute the exact EOM-bounded block count and rerun.  This
    prevents post-message noise from influencing the trellis tail.

Step 8: payload is bounded and packed.
    The final decoded bits are searched for EOM.  Bits before EOM are payload.
    EOM and flush bits are control material and are not returned by
    copy_payload().

================================================================================
*/

#include "modem/m110a/turbo_burst_decoder.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>

#include "modem/common/status.hpp"
namespace modem::m110a
{

using ::modem::common::BitSpan;
using ::modem::common::cir_maximum_taps;
using ::modem::common::IQSampleSpan;
using ::modem::common::MutableBitSpan;
using ::modem::common::Result;
using ::modem::common::Status;
using ::modem::common::StatusCode;

#if M110_BODY_RECEIVER_CIR_ENGINE

// -----------------------------------------------------------------------------
// turbo_burst_layout
// -----------------------------------------------------------------------------
// Returns the complete storage requirement for the burst decoder: the wrapped
// TurboEqualizer workspace plus output buffers for decoded bits and equalized
// symbols.  This keeps the burst layer allocation-free while still making host
// allocation straightforward.
// -----------------------------------------------------------------------------

Result<TurboBurstLayout> turbo_burst_layout(const BodyBlockPlan& plan, std::size_t block_capacity) noexcept
{
    const auto engine = turbo_equalizer_layout(plan, block_capacity);

    if (!engine)
    {
        return engine.error();
    }

    // The engine's workspace minimums (TurboEqualizer::configure checks
    // exactly these), spelled out per span so a host allocates from one
    // record.
    const auto& sizes = engine.value();
    TurboBurstLayout layout{};
    layout.engine = sizes;
    layout.apriori_bits = sizes.coded_total;
    layout.demapper_extrinsic = sizes.coded_total;
    layout.coded_extrinsic = sizes.coded_total;
    layout.coded_apriori = plan.coded_bits;
    layout.interleaver_scratch = plan.coded_bits;
    layout.decoder_channel = 2U * sizes.information_total;
    layout.decoder_extrinsic = 2U * sizes.information_total;
    layout.alpha_scratch = sizes.alpha_floats;
    layout.previous_decoded = sizes.information_total;
    layout.scramble = plan.transmitted_symbols;
    layout.symbol_mean = sizes.symbols_total;
    layout.symbol_variance = sizes.symbols_total;
    layout.anchor_channel = sizes.anchors_total * cir_maximum_taps;
    layout.anchors = sizes.anchors_total;
    layout.decoded = sizes.information_total;
    layout.equalized = sizes.symbols_total;
    return layout;
}

// -----------------------------------------------------------------------------
// TurboBurstDecoder::configure
// -----------------------------------------------------------------------------
// Prepares a per-burst decoder instance.  It validates options and buffers,
// configures the underlying TurboEqualizer, copies the preamble tail needed by
// the first equalizer windows, and resets finished/result state.
//
// 5th-grade view:
// Check the supplied buffers and initial position, then retain the symbols
// immediately before the body so the first equalizer window has its context.
// -----------------------------------------------------------------------------

Status TurboBurstDecoder::configure(const TurboBurstInputs& inputs, const TurboBurstStorage& storage, const TurboBurstOptions& options) noexcept
{
    mConfigured = false;
    mFinished = false;
    mResult = TurboBurstResult{};
    const auto layout = turbo_burst_layout(inputs.plan, inputs.block_capacity);

    if (!layout)
    {
        return layout.error();
    }

    if (storage.engine == nullptr)
    {
        return {StatusCode::invalid_argument, "turbo burst decoder needs a caller-owned engine instance"};
    }

    // A zero-iteration loop would only fail inside finish(), after the
    // search passes were spent; a tolerance above the EOM's length would
    // accept any window.
    if (options.engine.iterations == 0U || options.eom_maximum_bit_errors > body_eom_bits)
    {
        return {StatusCode::invalid_argument, "turbo burst decoder options are invalid"};
    }

    if (storage.decoded.size() < layout.value().decoded || storage.equalized.size() < layout.value().equalized)
    {
        return {StatusCode::buffer_too_small, "turbo burst decoder output buffers are too small"};
    }

    const auto status = storage.engine->configure(inputs.seed, inputs.feedforward_taps, inputs.cursor, inputs.plan, inputs.block_capacity, storage.workspace);

    if (!status.is_ok())
    {
        return status;
    }

    mPlan = inputs.plan;
    mLayout = layout.value();
    mStorage = storage;
    mOptions = options;
    // The preamble tail the first windows reach back into: the newest
    // turbo_burst_preamble_tail_symbols of whatever the host holds
    // (rx_decode hands the whole training span).
    const auto tail = inputs.preamble_tail.last(std::min<std::size_t>(inputs.preamble_tail.size(), turbo_burst_preamble_tail_symbols));
    mTailSize = tail.size();

    for (std::size_t index = 0U; index < mTailSize; ++index)
    {
        mTail[index] = tail[index];
    }

    mConfigured = true;
    return Status::success();
}

// -----------------------------------------------------------------------------
// TurboBurstDecoder::validate_pass
// -----------------------------------------------------------------------------
// Common guard for probe() and finish().  It rejects calls before configure()
// and rejects impossible block counts.
// -----------------------------------------------------------------------------

Status TurboBurstDecoder::validate_pass(std::size_t block_count) const noexcept
{
    if (!mConfigured)
    {
        return {StatusCode::invalid_configuration, "turbo burst decoder is not configured"};
    }

    if (block_count == 0U || block_count > mLayout.engine.blocks)
    {
        return {StatusCode::invalid_argument, "turbo burst decoder block count exceeds the configured capacity"};
    }

    return Status::success();
}

// -----------------------------------------------------------------------------
// TurboBurstDecoder::search_options
// -----------------------------------------------------------------------------
// Creates the cheap search-pass options.  A search pass uses only one turbo
// iteration and disables iteration observers because its only job is to answer:
// "Does the decoded bitstream contain the EOM yet?"
// -----------------------------------------------------------------------------

TurboEqualizerOptions TurboBurstDecoder::search_options() const noexcept
{
    // A search pass is the final loop's no-prior iteration, run silent: the
    // host's per-iteration observer sees only the final loop, as the pre-S6
    // loop reported it.
    auto options = mOptions.engine;
    options.iterations = 1U;
    options.observer = nullptr;
    return options;
}

// -----------------------------------------------------------------------------
// TurboBurstDecoder::run_pass
// -----------------------------------------------------------------------------
// Thin wrapper around TurboEqualizer::run().  It supplies the saved preamble
// tail and shared decoded/equalized storage so probe() and finish() use the same
// engine path.
// -----------------------------------------------------------------------------

Status TurboBurstDecoder::run_pass(IQSampleSpan half_symbols, std::size_t first_body_symbol, std::size_t block_count, const TurboEqualizerOptions& options, TurboEqualizerResult& result) noexcept
{
    return mStorage.engine->run(half_symbols, first_body_symbol, BitSpan{mTail.data(), mTailSize}, block_count, options, mStorage.decoded, mStorage.equalized, result);
}

// -----------------------------------------------------------------------------
// TurboBurstDecoder::eom_of
// -----------------------------------------------------------------------------
// Searches the currently decoded information bits for the body EOM pattern.
// The caller decides whether the best match is close enough by comparing the
// returned bit-error count to eom_maximum_bit_errors.
// -----------------------------------------------------------------------------

BodyEomMatch TurboBurstDecoder::eom_of(std::size_t block_count) const noexcept
{
    return find_body_eom(BitSpan{mStorage.decoded.data(), block_count * mPlan.information_bits});
}

// -----------------------------------------------------------------------------
// TurboBurstDecoder::probe
// -----------------------------------------------------------------------------
// Runs a one-iteration search pass over a proposed block count and reports
// whether the decoded bits contain the EOM.  This is how a batch or streaming
// host can grow the suspected burst length without immediately paying for the
// full turbo loop.
// -----------------------------------------------------------------------------

Result<TurboBurstProbe> TurboBurstDecoder::probe(IQSampleSpan half_symbols, std::size_t first_body_symbol, std::size_t block_count) noexcept
{
    const auto valid = validate_pass(block_count);

    if (!valid.is_ok())
    {
        return valid;
    }

    // A search pass overwrites the decisions a finished burst left behind.
    mFinished = false;
    TurboBurstProbe probe{};
    probe.blocks = block_count;
    const auto status = run_pass(half_symbols, first_body_symbol, block_count, search_options(), probe.engine);

    if (!status.is_ok())
    {
        return status;
    }

    const auto eom = eom_of(block_count);
    probe.eom_found = eom.bit_errors <= mOptions.eom_maximum_bit_errors;
    probe.eom_first_bit = eom.first_bit;
    probe.eom_bit_errors = eom.bit_errors;
    return probe;
}

// -----------------------------------------------------------------------------
// TurboBurstDecoder::finish
// -----------------------------------------------------------------------------
// 50K view:
// Runs the real turbo decode over the selected burst and extracts the payload.
//
// Detailed view:
// finish() executes the configured multi-iteration TurboEqualizer.  If no search
// pass found an EOM, the full turbo pass may reveal one.  In that case, optional
// EOM-bounded rerun limits the final trellis to exactly the blocks that contain
// the message, avoiding post-burst noise.  Finally it finds the EOM in the final
// decoded bits, excludes EOM/flush from payload, records payload bit/octet
// counts, and marks the decoder finished.
//
// 5th-grade view:
// After the search establishes the block count, this runs the final
// final read.  If the careful read finds "THE END" earlier than expected, it
// rereads only the true story pages and ignores the noisy pages after the end.
// -----------------------------------------------------------------------------

Result<TurboBurstResult> TurboBurstDecoder::finish(IQSampleSpan half_symbols, std::size_t first_body_symbol, std::size_t block_count, bool eom_found) noexcept
{
    const auto valid = validate_pass(block_count);

    if (!valid.is_ok())
    {
        return valid;
    }

    mFinished = false;
    TurboBurstResult result{};
    result.blocks = block_count;
    auto status = run_pass(half_symbols, first_body_symbol, block_count, mOptions.engine, result.engine);

    if (!status.is_ok())
    {
        return status;
    }

    if (!eom_found && mOptions.eom_bounded_rerun)
    {
        // Iteration 1 could not read the EOM (the bursts the loop exists
        // for), so the loop ran to the end of what the host offered and its
        // free-end trellis continued through post-burst noise whose LLRs
        // can flip the last real block's trailing bits. Bound the burst by
        // the EOM the turbo decisions now carry and re-run on exactly those
        // blocks, as the per-block path stops at the block completing it.
        const auto eom = eom_of(block_count);

        if (eom.bit_errors <= mOptions.eom_maximum_bit_errors)
        {
            const auto eom_blocks = (eom.first_bit + body_eom_bits + mPlan.information_bits - 1U) / mPlan.information_bits;

            if (eom_blocks < block_count)
            {
                if (mOptions.schedule_observer != nullptr)
                {
                    TurboBurstScheduleReport report{};
                    report.event = TurboBurstScheduleEvent::eom_bounded_rerun;
                    report.blocks = eom_blocks;
                    report.available_blocks = block_count;
                    report.eom_found = true;
                    mOptions.schedule_observer->on_schedule(report);
                }

                result.eom_bounded_rerun = true;
                result.blocks = eom_blocks;
                status = run_pass(half_symbols, first_body_symbol, eom_blocks, mOptions.engine, result.engine);

                if (!status.is_ok())
                {
                    return status;
                }
            }
        }
    }

    // The payload is the final decisions up to the EOM they carry, or all
    // of them without one: the EOM and flush are never payload.
    const auto bits = BitSpan{mStorage.decoded.data(), result.blocks * mPlan.information_bits};
    const auto eom = find_body_eom(bits);
    result.eom_found = eom.bit_errors <= mOptions.eom_maximum_bit_errors;
    result.eom_first_bit = eom.first_bit;
    result.eom_bit_errors = eom.bit_errors;
    result.payload_bits = body_payload_bits(bits, eom, mOptions.eom_maximum_bit_errors);
    result.payload_octets = result.payload_bits / 8U;
    mResult = result;
    mFinished = true;
    return result;
}

// -----------------------------------------------------------------------------
// TurboBurstDecoder::copy_payload
// -----------------------------------------------------------------------------
// Copies finished payload bytes to the caller.  The payload is packed LSB-first
// and excludes EOM/flush.  The function supports chunked reads by accepting a
// first output octet index.
// -----------------------------------------------------------------------------

Status TurboBurstDecoder::copy_payload(std::size_t first_octet, MutableBitSpan octets) const noexcept
{
    if (!mFinished)
    {
        return {StatusCode::invalid_configuration, "turbo burst decoder has no finished burst"};
    }

    if (first_octet > mResult.payload_octets || octets.size() > mResult.payload_octets - first_octet)
    {
        return {StatusCode::invalid_argument, "turbo burst decoder payload range is out of bounds"};
    }

    return pack_body_payload(decoded_bits(), first_octet, octets);
}

// -----------------------------------------------------------------------------
// TurboBurstDecoder::decoded_bits
// -----------------------------------------------------------------------------
// Diagnostic accessor.  After finish(), returns all final hard information bits
// for the decoded blocks, including EOM and flush.  Before finish(), returns an
// empty span so callers cannot accidentally consume stale search-pass bits.
// -----------------------------------------------------------------------------

BitSpan TurboBurstDecoder::decoded_bits() const noexcept
{
    return mFinished ? BitSpan{mStorage.decoded.data(), mResult.blocks * mPlan.information_bits} : BitSpan{};
}

// -----------------------------------------------------------------------------
// TurboBurstDecoder::equalized_symbols
// -----------------------------------------------------------------------------
// Diagnostic accessor.  After finish(), returns the final CSI-scaled equalized
// symbols for the decoded blocks.  These are useful for debug plots and
// reference diagnostics, not for payload extraction.
// -----------------------------------------------------------------------------

IQSampleSpan TurboBurstDecoder::equalized_symbols() const noexcept
{
    return mFinished ? IQSampleSpan{mStorage.equalized.data(), mResult.blocks * mPlan.transmitted_symbols} : IQSampleSpan{};
}

// -----------------------------------------------------------------------------
// decode_body_burst_turbo
// -----------------------------------------------------------------------------
// Batch-mode convenience schedule.  It assumes the host already has the whole
// burst/capture available.  It probes block counts 1..available_blocks until an
// EOM appears, reports the chosen count, and then calls finish().
//
// 5th-grade view:
// Try reading one page, then two, then three, until "THE END" is found.  Then
// do the careful final read on just that much story.
// -----------------------------------------------------------------------------

Result<TurboBurstResult> decode_body_burst_turbo(TurboBurstDecoder& decoder, IQSampleSpan half_symbols, std::size_t first_body_symbol, std::size_t available_blocks) noexcept
{
    if (!decoder.is_configured())
    {
        return Status{StatusCode::invalid_configuration, "turbo burst decoder is not configured"};
    }

    if (available_blocks == 0U || available_blocks > decoder.layout().engine.blocks)
    {
        return Status{StatusCode::invalid_argument, "turbo burst decoder block count exceeds the configured capacity"};
    }

    // The block count the way the per-block loop finds it: stop at the
    // first count whose no-prior decode carries the EOM; without one, the
    // whole offer (finish() then bounds the burst by the EOM the full loop
    // reads).
    auto block_count = available_blocks;
    bool eom_found = false;

    for (std::size_t count = 1U; count <= available_blocks; ++count)
    {
        const auto probe = decoder.probe(half_symbols, first_body_symbol, count);

        if (!probe)
        {
            return probe.error();
        }

        if (probe.value().eom_found)
        {
            block_count = count;
            eom_found = true;
            break;
        }
    }

    const auto& options = decoder.options();

    if (options.schedule_observer != nullptr)
    {
        TurboBurstScheduleReport report{};
        report.event = TurboBurstScheduleEvent::search_complete;
        report.blocks = block_count;
        report.available_blocks = available_blocks;
        report.eom_found = eom_found;
        options.schedule_observer->on_schedule(report);
    }

    return decoder.finish(half_symbols, first_body_symbol, block_count, eom_found);
}

#endif // M110_BODY_RECEIVER_CIR_ENGINE

} // namespace modem::m110a
