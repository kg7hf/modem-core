// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once
#include "modem/common/status.hpp"
#include "modem/common/types.hpp"

/*
50K view
---------
Ale2GReceiveStream accepts 48 kHz float audio in blocks of any size and delivers
accepted words synchronously to a caller-owned sink. It retains bounded audio
history, symbol staging, decoder state and SNR history. Storage does not grow
with the duration of a transmission.

Detailed view
-------------
The searching state scores candidate symbol boundaries over recent audio. The
tracking state fills one symbol at the chosen phase and passes its tone energies
to Ale2GWordTracker. The batch receiver uses the same timing and word-decoding
components; this class owns the additional scheduling and history for a live input.

A new transmitter need not share the previous transmitter's symbol boundaries.
Periodic searches compare candidate phases on the same window. A dead band and
acquisition grace prevent small timing changes from repeatedly discarding a
partially assembled word. Loss of an established word lock returns to search;
release_alignment() also permits the frame layer to signal a completed burst.

Adopting a phase replays retained audio, with a replay floor at the last emitted
word. This preserves early samples needed for acquisition without delivering the
same word twice. The SNR learner consumes each raw input sample once, independently
of that replay, so acquisition cannot turn one quiet interval into multiple
baseline observations.

Tone dominance selects an alignment; it is not proof of an ALE transmission.
Noise and interference can also produce a dominant tone. Word acceptance remains
with the tracker's coding and structure checks. The very low mean-square gate
only avoids timing searches across digital silence or a muted input.

Samples enter staging one at a time. Caller block boundaries therefore do not
select symbol boundaries, reset acquisition or change the sample chronology.
Callbacks run inside process_audio(): they must be bounded, must not block, and
must not recursively process audio or destroy this receiver. Serialize all calls to one instance.

Storage and execution
---------------------
Use sizeof(Ale2GReceiveStream) from the intended build when reserving object
storage; compiler layout and the selected member types determine its size.
Prefer static storage, a fixed pool, or allocation during setup. Do not place the
receiver on a small task stack. Member storage is fixed, but this does not bound
the stack or execution time of the caller's sink.

Acquisition costs more CPU than locked reception: the timing search scores many
phases, and soft decoding may examine every candidate word phase. Fixed memory
alone does not establish a target's real-time budget. Measure worst-case callback
and search time on the intended processor and decoder configuration.

5th-grade view
--------------
Feed each audio sample once and collect the words as they become available. The
receiver keeps enough recent sound to find the next station's timing; it does not
save the whole transmission. A channel or input change needs an explicit reset or
SNR fence, as appropriate, so old samples cannot become new-channel evidence.
*/

#include "modem/m141/profiles/ale_2g_profile.hpp"
#include "modem/m141/rx/receive_types.hpp"
#include "modem/m141/rx/symbol_timing.hpp"
#include "modem/m141/rx/tone_snr.hpp"
#include "modem/m141/rx/word_tracker.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace modem::m141
{

// Symbols the timing search scores, plus the one symbol of candidate offsets it slides
// over. The search needs `offset + 16 symbols` of audio for every offset in [0, 384).
inline constexpr std::size_t ale_stream_search_symbols = ale_timing_search_symbols + 1U;
inline constexpr std::size_t ale_stream_search_samples = ale_stream_search_symbols * ale_samples_per_symbol;

// The raw history the stream keeps in BOTH states: two search windows and a symbol.
//
// When a new alignment is adopted, everything in the history is replayed from it, so a
// transmission that began while the stream sat on an alignment taken from noise or
// silence keeps its first word. Two windows, because the burst can begin up to one
// retime period (one search window) before the search that finds it, and that search
// needs a whole window of the burst; the spare symbol keeps a whole symbol-aligned
// window present whatever the phase, as the history slides a symbol at a time.
// Replaying only the newest searched window can omit the start of a burst that
// arrived during the preceding search interval.
inline constexpr std::size_t ale_stream_history_symbols = (2U * ale_stream_search_symbols) + 1U;
inline constexpr std::size_t ale_stream_history_samples = ale_stream_history_symbols * ale_samples_per_symbol;

// Grace given to word-phase acquisition after symbol timing is acquired, before the
// alignment is judged wrong and the search runs again.
//
// SIZED FROM THE WORST CASE, not chosen. Word-phase acquisition cannot emit until the
// 49-symbol ring has filled (49), the first acceptable candidate may not appear until
// the end of the following word period (+49), and acquisition then ranks candidates to
// a deadline a full period after that one (+49) before committing - about 147 symbols
// in the worst case. A two-period grace would expire before that commitment and
// restart acquisition. Four periods allows the candidate ranking to finish.
//
// AFTER a lock has been held, this does not apply - loss of lock is the trigger. See
// receive_stream.cpp: a fixed idle count longer than a transmitter turnaround (Tt, one
// second) cannot re-acquire between two legs of a handshake.
inline constexpr std::size_t ale_stream_acquire_symbols = 4U * ale_symbols_per_word;

// Mean-square below which a search window is treated as silence and not searched. This
// is an efficiency gate, NOT a detection threshold - see the header comment for why no
// threshold here can be one. This absolute input-scale limit also rejects very small
// inputs; it is not a calibrated RF sensitivity limit.
inline constexpr float ale_stream_silence_power = 1.0e-9F;

// How often the timing search is re-run while word phase has NOT yet locked. One search
// window: a transmission that starts while the stream is sitting on an alignment taken
// from noise can be reconsidered every search window instead of waiting out the
// acquisition grace. This is a search cadence, not a guaranteed detection latency.
inline constexpr std::size_t ale_stream_retime_symbols = ale_stream_search_symbols;

// How often the timing search is re-run once word phase HAS locked. Much rarer than
// the unlocked cadence: a search scores candidate offsets over a multi-symbol window, and a lock
// that is producing words is evidence the alignment is serviceable. A four-word-period interval
// reduces search overhead while still allowing correction of an alignment acquired
// from a poor initial window. A word lock alone does not prove the timing is optimal.
inline constexpr std::size_t ale_stream_locked_retime_symbols = 4U * ale_symbols_per_word;

// How much better a challenging alignment must score before it displaces the one being
// held, as a ratio. A different alignment is not automatically a better one: without a
// margin, search jitter restarts word-phase acquisition for nothing, and a momentary
// fade could hand the receiver a worse alignment than it already had.
//
// The margin is a receiver policy. Raising it resists jitter but can retain a worse
// phase; lowering it permits more reacquisitions. Validate changes with both noise
// and fading channels, rather than treating it as a conformance constant.
inline constexpr float ale_stream_retime_margin = 1.05F;

// While no lock is held, a challenger also displaces the held alignment when the held
// one falls short of a perfect score (1) by more than this many times the challenger's
// shortfall. On a clean signal both scores sit near 1 and the ratio above cannot open
// up. Comparing distance from 1 makes a small improvement near that ceiling visible.
// This additional test is restricted to acquisition to protect an established lock.
inline constexpr float ale_stream_retime_shortfall_ratio = 2.0F;

// How the held alignment's recent best score fades, per retime (one search window,
// about 136 ms, while unlocked). A challenger must beat that best, so a fade cannot
// immediately replace an established score with a weak current window. Decay lets
// the reference adapt when the channel changes instead of retaining that peak forever.
inline constexpr float ale_stream_held_peak_decay = 0.85F;

// How far a re-searched alignment must move before it is adopted, in samples.
//
// A tolerance is REQUIRED, not a refinement: word-phase acquisition needs about 147
// uninterrupted symbols, and adopting an alignment resets it. Without a dead band the
// search's own sample-level jitter would restart acquisition every 17 symbols and word
// phase could never lock at all. The tolerance trades timing precision for a stable
// acquisition interval; it is an implementation policy.
inline constexpr std::size_t ale_stream_retime_tolerance = 8U;

// How far a re-searched alignment may be from the held one and still be taken as a
// NUDGE: the symbol boundaries move and the tracker keeps its word phase, rather than
// adopting (which restarts it). The one-eighth-symbol bound allows small corrections
// while preserving word phase; larger changes require a new acquisition.
inline constexpr std::size_t ale_stream_nudge_samples = ale_samples_per_symbol / 8U;

enum class Ale2GStreamState : std::uint8_t
{
    searching, // looking for symbol alignment
    tracking   // alignment held; demodulating symbol by symbol
};

// Receives each accepted word, called from inside process_audio(). Must not block. A typed
// interface rather than a function pointer plus void* context, so the receiver of a word is
// never recovered by a cast.
class Ale2GWordSink
{
public:
    virtual void on_word(const Ale2GReceivedWord& word) noexcept = 0;

protected:
    Ale2GWordSink() = default;
    Ale2GWordSink(const Ale2GWordSink&) = default;
    Ale2GWordSink& operator=(const Ale2GWordSink&) = default;
    Ale2GWordSink(Ale2GWordSink&&) = default;
    Ale2GWordSink& operator=(Ale2GWordSink&&) = default;
    ~Ale2GWordSink() = default;
};

struct Ale2GStreamStatistics
{
    std::size_t samples_consumed{};
    std::size_t symbols_demodulated{};
    std::size_t words_emitted{};
    std::size_t acquisitions{};  // times symbol timing was (re-)acquired
    std::size_t nudges{};        // times the held alignment was moved slightly, word phase kept
    std::size_t timing_offset{}; // the alignment currently held, 0..383
    float timing_dominance{};    // its score when acquired
};

class Ale2GReceiveStream
{
public:
    // `sink` may be null, in which case words are counted but not delivered.
    [[nodiscard]] ::modem::common::Status open(const Ale2GReceiveOptions& options, Ale2GWordSink* sink) noexcept;

    // Feed contiguous 48 kHz float audio of any length, including zero, after open().
    // The span is borrowed for this call only. Accepted-word callbacks are synchronous.
    // Calls before open() are ignored; discontinuities require the caller to reset().
    void process_audio(std::span<const float> audio) noexcept;

    // Discard timing, decoder, raw history, statistics and SNR state, including the
    // input cursor. Keep the configuration and borrowed sink. Use between unrelated
    // recordings or after a source discontinuity; this starts a new sample timeline.
    void reset() noexcept;

    // The protocol layer's end-of-transmission notice: drop the held symbol
    // alignment and word-phase lock and return to search, so the NEXT burst is
    // acquired from its own start instead of being consumed at the stale phase
    // (the tracker otherwise needs ale_sync_loss_words empty word slots to let
    // go, which blinds it to a short-turnaround reply). Only the layer that
    // reassembles frames can identify a concluded transmission - this stream sees
    // words, never conclusions - so the knowledge arrives through this call.
    // Keeps the configuration, the sink, the statistics and the raw SNR
    // baseline learner (silence between bursts is baseline evidence, not a
    // channel change). No-op while searching or before open.
    void release_alignment() noexcept;

    // The host's fence for a KNOWN source, channel or gain change: forgets the
    // estimated-SNR baseline and every pending measurement, and nothing else -
    // the decoder, its alignment, the tracker's word phase and the input
    // cursor are untouched. A word accepted after the fence whose symbols
    // predate it simply carries no figure.
    void invalidate_snr_baseline() noexcept;

    // The host's per-channel baseline cache seam, passed through to the
    // quiet-baseline learner against this stream's own input cursor. Export
    // succeeds only from trusted quiet; import is arrival-only after the
    // fence and a refusal clears any installed seed; clear_seed forgets only
    // the imported seed. The seed contract lives on Ale2GToneSnrBaseline.
    [[nodiscard]] bool export_snr_baseline_seed(Ale2GToneSnrBaselineSeed& out) const noexcept;
    [[nodiscard]] bool import_snr_baseline_seed(const Ale2GToneSnrBaselineSeed& seed) noexcept;
    void clear_snr_baseline_seed() noexcept;

    [[nodiscard]] Ale2GStreamState state() const noexcept { return mState; }
    [[nodiscard]] const Ale2GStreamStatistics& statistics() const noexcept { return mStatistics; }

private:
    void consume(float sample) noexcept;
    void push_symbol() noexcept;
    void adopt(std::size_t phase, float dominance) noexcept;
    void maybe_retime() noexcept;
    void begin_search() noexcept;
    void nudge(std::size_t phase) noexcept;
    [[nodiscard]] bool adopt_deferred() const noexcept;
    void push_history(float sample) noexcept;
    [[nodiscard]] std::span<const float> newest_window() const noexcept;
    [[nodiscard]] std::uint64_t window_start_sample() const noexcept;
    [[nodiscard]] static bool window_has_signal(std::span<const float> window) noexcept;

    Ale2GReceiveOptions mOptions{};
    Ale2GWordSink* mSink{};

    Ale2GWordTracker mTracker{};
    Ale2GStreamState mState{Ale2GStreamState::searching};

    // The most recent raw audio, in both states: searched for alignment, and replayed
    // from a newly adopted one (see ale_stream_history_symbols). It slides a symbol at
    // a time and is never cleared by a retime or a new search.
    std::array<float, ale_stream_history_samples> mHistory{};
    std::size_t mHistoryFilled{};
    // Searching: samples still to arrive before the next search (a search window's
    // worth after a search begins, then a symbol at a time over digital silence).
    std::size_t mSearchWait{ale_stream_search_samples};
    // Replay never starts before this input sample: the end of the last word emitted,
    // so a word is never delivered twice.
    std::uint64_t mReplayFloor{};

    // Tracking: one symbol of staging, filled at the acquired alignment.
    std::array<float, ale_samples_per_symbol> mStaging{};
    std::size_t mStagingFilled{};
    std::size_t mIdleSymbols{};
    std::size_t mSymbolsSinceRetime{};
    std::size_t mOffset{};      // the alignment held, as an input phase: symbols start where cursor % 384 == mOffset
    bool mHeldLock{};           // word phase has locked at least once on this alignment
    float mHeldPeak{};          // the held alignment's recent best score, decaying (ale_stream_held_peak_decay)
    std::size_t mStagingSkip{}; // samples to skip before staging resumes (a nudge to a later boundary)

    // The last word this alignment emitted: its re-encode residual, and how many symbols
    // ago it arrived. maybe_retime() needs both to tell a frame that is still arriving
    // CLEANLY from one that is not, because adopting a new alignment mid-frame resets word
    // phase and costs about three words while it re-acquires - which a five-word
    // acknowledgment cannot absorb. Reset by adopt(), since they describe one alignment.
    std::uint8_t mLastWordMismatches{ale_acquisition_maximum_mismatches};
    std::size_t mSymbolsSinceWord{};
    bool mHaveWord{};

    Ale2GStreamStatistics mStatistics{};
    bool mOpen{};

    // ---- estimated SNR (passive observers; no decoder decision reads these) ----
    //
    // The input cursor advances once per raw sample inside consume(), unlike
    // statistics.samples_consumed which moves only after a whole caller block;
    // every measurement position below is this cursor's value. Replay inside
    // adopt() re-reads samples already counted and never advances it.
    std::uint64_t mInputCursor{};
    // The fixed-phase 8 ms baseline block, cut from the raw input regardless
    // of state, alignment or chunking.
    std::array<float, ale_snr_block_samples> mSnrBlock{};
    std::size_t mSnrBlockFilled{};
    Ale2GToneSnrBaseline mSnrBaseline{};
    // The raw-input position of the first sample in mStaging, so an accepted
    // word's 49 symbols can be located on the input; replayed symbols get it
    // from the search window's own position.
    std::uint64_t mStagingStartSample{};
    // Per aligned pushed symbol: its 8-bin power and first sample, keyed by
    // the tracker's own symbol ordinal. 128 covers a 49-symbol word delivered
    // up to 48 symbols late, with margin. Cleared whenever the aligned
    // history restarts (adopt, begin_search, reset, the SNR fence) - never
    // the raw learner on a retime.
    struct SnrSymbolSummary
    {
        double power{};
        std::uint64_t first_sample{};
        std::size_t ordinal{};
        bool valid{};
    };
    static constexpr std::size_t snr_symbol_summary_ring = 128U;
    std::array<SnrSymbolSummary, snr_symbol_summary_ring> mSnrSymbols{};

    void clear_snr_symbols() noexcept;
    void push_snr_block_sample(float sample) noexcept;
    void attach_tone_snr(Ale2GReceivedWord& word) noexcept;
};

} // namespace modem::m141
