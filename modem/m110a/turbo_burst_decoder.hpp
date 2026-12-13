// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

/*
================================================================================
M110A serial-tone receiver notes
File: turbo_burst_decoder.hpp
================================================================================

50,000 foot view
----------------
This file declares the "burst scheduler" that wraps the TurboEqualizer.
The TurboEqualizer can decode N body blocks if somebody tells it how many
blocks to decode.  The true burst length is established only when the decoder finds the End Of Message (EOM) pattern inside the decoded
bits.

TurboBurstDecoder solves that practical problem:

    - try one block, look for EOM,
    - try two blocks, look for EOM,
    - keep growing until EOM is found or the host's available block limit is hit,
    - run the full turbo equalizer over the selected block count,
    - strip EOM and flush bits,
    - pack the payload into bytes.

5th-grade version
-----------------
Imagine pages of a story arrive one at a time, but the last page says "THE END."
You do not know how many pages are in the story.  So you read page 1 and look
for "THE END."  If it is not there, read pages 1-2.  Then 1-3.  When you find
"THE END," you know where the real story stops.  That is what the turbo burst
decoder does with modem blocks.

Why this wrapper exists
-----------------------
The turbo equalizer is expensive and transmission-scope.  It is not suitable to
run directly inside an audio callback or a small per-block receiver API.  This
wrapper creates a repeatable schedule that a batch test program or a streaming
application can use without duplicating the scheduling logic.

Important design choices
------------------------
1. Allocation-free core.
   Like TurboEqualizer, this object expects caller-owned storage.

2. Reuses iteration-1 work.
   The search passes use a one-iteration no-prior decode.  The equalizer can
   memoize earlier blocks so growing the search from one block to two blocks
   does not fully redo everything.

3. EOM tolerance.
   Because faded channels can flip a few bits, EOM search allows a configurable
   Hamming-distance tolerance.

4. Payload discipline.
   EOM and flush are control material, not payload.  copy_payload() exposes only
   whole packed payload octets.
================================================================================
*/

#include "modem/common/status.hpp"
#include "modem/common/types.hpp"
#include "modem/m110a/body_waveform.hpp"
#include "modem/m110a/receiver.hpp"
#include "modem/m110a/turbo_equalizer.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace modem::m110a
{

using ::modem::common::BitSpan;
using ::modem::common::IQSampleSpan;
using ::modem::common::MutableBitSpan;
using ::modem::common::MutableIQSampleSpan;
using ::modem::common::Result;
using ::modem::common::Status;

#if M110_BODY_RECEIVER_CIR_ENGINE

// - the whole-burst turbo decode schedule as a core,
// allocation-free burst decoder.
//
// The turbo engine (TurboEqualizer) is transmission-scope: it needs the
// frozen T/2 stream of the whole burst, the trained receiver's preamble
// seed, and a block count established only after EOM or the supplied limit. The
// schedule that turns it into a payload - find the block count with
// memoized iteration-1 passes over a growing count (stop at the first count
// whose decode carries the EOM), run the full loop over exactly those
// blocks, bound the burst by the EOM the turbo decisions carry when no
// search pass read it and re-run on those blocks, then strip the EOM and
// flush and pack the bits LSB-first - was m110_rx_decode's, and every sealed
// S5 campaign ran it there. The application's receive chain needs the same
// schedule off the audio callback (one 300L burst costs seconds of host
// time), so it lives here, written to be driven from any host: a batch tool
// that holds the capture (decode_body_burst_turbo), or a streaming host that
// calls probe() as each block completes and finish() when the burst ends.
// Storage is the caller's (heap in a tool, static or pooled in the
// application; turbo_burst_layout reports every span); the decoder
// allocates nothing and carries no large state of its own.
//
// m110_rx_decode --equalizer siso is a client of this decoder and prints
// byte-identical output to the pre-S6 inline loop on the retained S5
// bursts, which is the refactor's proof.

// Transmitted tribits before the body the engine is handed: the most its
// first windows reach back into, with margin (rx_decode passed this many
// of the training span). A longer span is truncated to its newest entries
// and copied, so a streaming host's reused training buffer may move on.
inline constexpr std::size_t turbo_burst_preamble_tail_symbols = 64U;

// Inputs that define one burst decode.  These are the fixed facts the burst
// scheduler needs before it can run the expensive TurboEqualizer.

struct TurboBurstInputs
{
    // The trained receiver's cir_channel_seed() (must be seeded) and its
    // equalizer geometry (feedforward_taps/cursor after any delay-spread
    // retrain), snapshotted when training completes: the seed is a copy of
    // live tracker state that an adaptive frame walk would advance.
    BodyAdaptiveReceiver::CirChannelSeed seed{};
    std::size_t feedforward_taps{};
    std::size_t cursor{};
    BodyBlockPlan plan{};
    // The most blocks probe()/finish() will be asked for: sizes the
    // workspace (turbo_burst_layout) and bounds every block count. It does
    // not enter the arithmetic, so a host may size for its payload cap.
    std::size_t block_capacity{};
    // Transmitted tribits immediately before the body, newest last (the
    // whole training span or its tail); only the last
    // turbo_burst_preamble_tail_symbols are kept.
    BitSpan preamble_tail{};
};

// Every span the caller must provide for (plan, block_capacity): the engine
// workspace entry by entry plus the decoded/equalized outputs, so a host can
// allocate once. Larger spans are fine.

// Storage-size report for the whole burst wrapper, including both the internal
// TurboEqualizer workspace and the output spans exposed by this wrapper.

struct TurboBurstLayout
{
    TurboEqualizerLayout engine{};
    std::size_t apriori_bits{};
    std::size_t demapper_extrinsic{};
    std::size_t coded_extrinsic{};
    std::size_t coded_apriori{};
    std::size_t interleaver_scratch{};
    std::size_t decoder_channel{};
    std::size_t decoder_extrinsic{};
    std::size_t alpha_scratch{};
    std::size_t previous_decoded{};
    std::size_t scramble{};
    std::size_t symbol_mean{};
    std::size_t symbol_variance{};
    std::size_t anchor_channel{};
    std::size_t anchors{};
    std::size_t decoded{};
    std::size_t equalized{};
};

[[nodiscard]] Result<TurboBurstLayout> turbo_burst_layout(const BodyBlockPlan& plan, std::size_t block_capacity) noexcept;

// Caller-supplied storage (sizes from turbo_burst_layout).

// Caller-owned buffers and engine instance.  This keeps TurboBurstDecoder small
// and allocation-free so it can be used by batch tools, streaming apps, static
// storage, or object pools.

struct TurboBurstStorage
{
    TurboEqualizerWorkspace workspace{};
    // The current pass's hard information bits (layout.decoded) and
    // CSI-scaled equalized symbols (layout.equalized); probe() and finish()
    // both write them, and the payload accessors read `decoded` in place.
    MutableBitSpan decoded{};
    MutableIQSampleSpan equalized{};
    // The engine instance (~30 KiB of solver scratch), caller-owned so the
    // decoder itself is small enough for any host's stack or static storage;
    // configure() (re)configures it, which is also the engine's memo reset.
    TurboEqualizer* engine{nullptr};
};

// Host trace of the schedule's decisions (diagnostics only; the engine's
// per-iteration observer is separate and sees only the final loop).

// Events reported by the burst scheduler.  These tell the host why a particular
// block count was selected and whether finish() needed an EOM-bounded rerun.

enum class TurboBurstScheduleEvent : std::uint8_t
{
    // decode_body_burst_turbo: the search settled on the block count the
    // final loop runs over. blocks = that count, available_blocks = the
    // blocks the host offered, eom_found = whether a search pass read the
    // EOM (otherwise the count is the whole offer).
    search_complete,
    // finish(): the final loop is about to re-run on the EOM-bounded burst.
    // blocks = the bounded count, available_blocks = the count the first
    // final loop ran over, eom_found = true.
    eom_bounded_rerun,
};

struct TurboBurstScheduleReport
{
    TurboBurstScheduleEvent event{TurboBurstScheduleEvent::search_complete};
    std::size_t blocks{};
    std::size_t available_blocks{};
    bool eom_found{};
};

// Receives each schedule report (host trace only). A typed interface rather
// than a function pointer plus void* context, so the host's trace object is
// never recovered by a cast: this API never crosses the C ABI, and void*
// belongs only there (modem/api).
class TurboBurstScheduleObserver
{
public:
    virtual void on_schedule(const TurboBurstScheduleReport& report) noexcept = 0;

protected:
    TurboBurstScheduleObserver() = default;
    TurboBurstScheduleObserver(const TurboBurstScheduleObserver&) = default;
    TurboBurstScheduleObserver& operator=(const TurboBurstScheduleObserver&) = default;
    TurboBurstScheduleObserver(TurboBurstScheduleObserver&&) = default;
    TurboBurstScheduleObserver& operator=(TurboBurstScheduleObserver&&) = default;
    ~TurboBurstScheduleObserver() = default;
};

// Options for the wrapper schedule.  The nested TurboEqualizerOptions control
// the full final turbo loop; the burst options control EOM tolerance and whether
// to rerun on an EOM-bounded block count.

struct TurboBurstOptions
{
    // The engine's options for the final loop (iterations, seed-frequency
    // source, held seed noise, probe rows, re-estimation, per-iteration
    // observer, plus the opt-in/default-off campaign levers probe_noise_tracking
    // / extrinsic_damping / log_map; see TurboEqualizerOptions for the full
    // list, defaults and CLI flags). A search pass runs one iteration of the
    // same options with no observer, as the pre-S6 loop ran it.
    TurboEqualizerOptions engine{};
    // Hamming tolerance of the EOM search: <= 2 on every sealed turbo
    // campaign (rx_decode); the streaming adaptive path matches exactly.
    // At most body_eom_bits.
    std::size_t eom_maximum_bit_errors{2U};
    // finish() told that no search pass read the EOM: bound the burst by
    // the EOM the final decisions carry and re-run on exactly those blocks.
    bool eom_bounded_rerun{true};
    // The schedule's decision trace, not owned. Default null = none.
    TurboBurstScheduleObserver* schedule_observer{nullptr};
};

// What one search pass found.

// Result from one cheap growing-count search pass.

struct TurboBurstProbe
{
    // The blocks the pass decoded.
    std::size_t blocks{};
    // An EOM within eom_maximum_bit_errors among those blocks' bits, and
    // the best match's position and distance (find_body_eom).
    bool eom_found{};
    std::size_t eom_first_bit{};
    std::size_t eom_bit_errors{};
    TurboEqualizerResult engine{};
};

// What finish() produced.

// Final result from finish(): selected block count, EOM match, payload bounds,
// whether a bounded rerun occurred, and the equalizer's final engine result.

struct TurboBurstResult
{
    // The blocks the final loop decoded (after any EOM-bounded re-run).
    std::size_t blocks{};
    // The EOM search over the final decisions.
    bool eom_found{};
    std::size_t eom_first_bit{};
    std::size_t eom_bit_errors{};
    // The payload's extent: the bits before an accepted EOM, or every
    // decoded bit without one (EOM and flush are never payload), and the
    // whole octets it packs to.
    std::size_t payload_bits{};
    std::size_t payload_octets{};
    // finish() re-ran on the EOM-bounded burst.
    bool eom_bounded_rerun{};
    // The last pass's engine result (iterations run, early exit, changed
    // bits, the seed-frequency source used and its arbitration scores).
    TurboEqualizerResult engine{};
};

// Practical burst-level wrapper around TurboEqualizer.  It solves the unknown
// burst-length problem by probing for EOM and then running the full turbo loop.

// -----------------------------------------------------------------------------
// Worked example: host-level flow
// -----------------------------------------------------------------------------
// 1. The host receives/captures a body burst and supplies the maximum block count
//    it is willing to decode.
// 2. The host calls turbo_burst_layout(plan, block_capacity) and allocates the
//    required spans.
// 3. The host fills TurboBurstInputs with the trained preamble seed, equalizer
//    geometry, body plan, block capacity, and preamble tail.
// 4. The host calls TurboBurstDecoder::configure().
// 5. A batch host calls decode_body_burst_turbo(); a streaming host may call
//    probe() as blocks become available and finish() when the burst is bounded.
// 6. After finish(), copy_payload() returns only payload octets.  decoded_bits()
//    and equalized_symbols() remain available for diagnostics.
// -----------------------------------------------------------------------------

class TurboBurstDecoder
{
public:
    // Validates the options and the output spans, configures the engine
    // (which validates the seed, the geometry and its workspace) and copies
    // the preamble tail. Also the per-burst reset: a streaming host
    // configures once per burst with that burst's seed.
    [[nodiscard]] Status configure(const TurboBurstInputs& inputs, const TurboBurstStorage& storage, const TurboBurstOptions& options) noexcept;

    // One search pass: the memoized no-prior (iteration-1) pass over the
    // first block_count blocks of the body starting at symbol
    // first_body_symbol of half_symbols (the engine's T/2 convention:
    // cursor sample of body symbol k at index 2 * (first_body_symbol + k)
    // + 1), then the EOM search over its bits. Consecutive calls with a
    // growing count reuse the blocks already equalized; the stream, its
    // offset and the storage must not change while the memo is relied on.
    // A pass over count b reads up to the engine's lag reach past block b
    // (zero beyond the span), so a streaming host that requires the batch
    // schedule's exact values holds those symbols before probing.
    [[nodiscard]] Result<TurboBurstProbe> probe(IQSampleSpan half_symbols, std::size_t first_body_symbol, std::size_t block_count) noexcept;

    // The final loop over block_count blocks (from the memo when the search
    // built one), the EOM-bounded re-run when eom_found is false and the
    // option is on, and the payload bound. eom_found: whether a search pass
    // read the EOM (the batch schedule stops at that count).
    [[nodiscard]] Result<TurboBurstResult> finish(IQSampleSpan half_symbols, std::size_t first_body_symbol, std::size_t block_count, bool eom_found) noexcept;

    [[nodiscard]] bool is_configured() const noexcept { return mConfigured; }

    // finish() has produced a payload that no later probe() has overwritten.
    [[nodiscard]] bool is_finished() const noexcept { return mFinished; }

    [[nodiscard]] const TurboBurstLayout& layout() const noexcept { return mLayout; }

    [[nodiscard]] const TurboBurstOptions& options() const noexcept { return mOptions; }

    [[nodiscard]] const TurboBurstResult& result() const noexcept { return mResult; }

    // Payload access after finish(): whole octets, LSB-first (the first
    // decoded bit is bit 0 of the octet), EOM and flush stripped - exactly
    // rx_decode's extract_payload. copy_payload fills octets from payload
    // octet first_octet on, so a host can hand the payload out in chunks;
    // invalid_argument past the payload, invalid_configuration before a
    // finished burst.
    [[nodiscard]] std::size_t payload_octets() const noexcept { return mFinished ? mResult.payload_octets : 0U; }

    [[nodiscard]] Status copy_payload(std::size_t first_octet, MutableBitSpan octets) const noexcept;

    // The final loop's hard bits (blocks * information_bits, EOM and flush
    // included) and CSI-scaled equalized symbols (blocks *
    // transmitted_symbols) for a host's own diagnostics; empty before
    // finish().
    [[nodiscard]] BitSpan decoded_bits() const noexcept;
    [[nodiscard]] IQSampleSpan equalized_symbols() const noexcept;

private:
    [[nodiscard]] Status validate_pass(std::size_t block_count) const noexcept;
    [[nodiscard]] TurboEqualizerOptions search_options() const noexcept;
    [[nodiscard]] Status run_pass(IQSampleSpan half_symbols, std::size_t first_body_symbol, std::size_t block_count, const TurboEqualizerOptions& options, TurboEqualizerResult& result) noexcept;
    [[nodiscard]] BodyEomMatch eom_of(std::size_t block_count) const noexcept;

    BodyBlockPlan mPlan{};
    TurboBurstLayout mLayout{};
    TurboBurstStorage mStorage{};
    TurboBurstOptions mOptions{};
    std::array<std::uint8_t, turbo_burst_preamble_tail_symbols> mTail{};
    std::size_t mTailSize{};
    TurboBurstResult mResult{};
    bool mConfigured{};
    bool mFinished{};
};

// The batch schedule for a host that holds the whole burst: search passes
// over a growing block count (stop at the first count whose decode carries
// the EOM; without one, every available block), the search_complete report,
// then finish() over that count. available_blocks is at most the configured
// capacity. This is the schedule m110_rx_decode ran inline.
[[nodiscard]] Result<TurboBurstResult> decode_body_burst_turbo(TurboBurstDecoder& decoder, IQSampleSpan half_symbols, std::size_t first_body_symbol, std::size_t available_blocks) noexcept;

#endif // M110_BODY_RECEIVER_CIR_ENGINE

} // namespace modem::m110a
