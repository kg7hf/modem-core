// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once
#include "modem/common/status.hpp"

#include "modem/m141/rx/frame_assembler.hpp"
#include "modem/m141/rx/receive_stream.hpp"
#include "modem/m141/rx/reception.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

// =============================================================================
// reception_decoder.hpp - a station's receive path: audio in, receptions out
// =============================================================================
// Ale2GReceptionDecoder feeds a station's audio, in blocks of any size, to
// Ale2GReceiveStream through a fixed symbol-sized staging block, so a station sees
// the same words at the same sample positions however its source delivers audio.
// Ale2GReceptionFramer turns the accepted words into receptions (reception.hpp):
// it assembles them, flushes a frame after silence (one word slot once the frame
// has concluded, the assembler's longer gap budget before), classifies it, decodes
// its orderwire, and measures it.
//
// Two receive behaviours live here because both a host station and the embedded
// modem need them:
//   - after the silence that ends intact addressed AMD concluding in TIS, the
//     receiver's alignment is released, so a termination sent as little as 530 ms
//     later is acquired from its own start rather than lost to the stale phase;
//   - a symbol staged while the level changed is decoded but its SNR evidence is
//     discarded (invalidate_snr_baseline).
//
// No allocation and no clocks: sample positions come from the caller's source.
// One processing owner; the sink must outlive every call. The shared sample
// and frame path gives hosted and embedded integrations the same decisions.
// =============================================================================

namespace modem::m141
{

// Accepted words to receptions. Does not consume audio.
class Ale2GReceptionFramer
{
public:
    void bind(Ale2GReceptionSink& sink) noexcept;
    void accept_word(const Ale2GReceivedWord& word, Ale2GSamplePosition position, bool include_snr = true) noexcept;
    void invalidate_snr_baseline() noexcept { mSnr = {}; }
    // True after the silence flush of intact addressed AMD ending in TIS: the
    // caller releases the receiver's alignment (Ale2GReceiveStream::release_alignment).
    [[nodiscard]] bool advance(Ale2GSamplePosition position) noexcept;
    void flush() noexcept;
    void discontinuity(Ale2GSamplePosition next_position) noexcept;
    [[nodiscard]] ::modem::common::Status status() const noexcept { return mPublishError; }
    // Segment 0 never carries an accepted word.
    [[nodiscard]] std::optional<Ale2GSamplePosition> last_accepted_word() const noexcept { return mLastWord.segment == 0U ? std::optional<Ale2GSamplePosition>{} : std::optional{mLastWord}; }

private:
    struct SnrPowers
    {
        double signal_plus_noise{};
        double noise{};
        std::size_t signal_symbols{};
        std::size_t minimum_baseline_symbols{};
    };

    struct Verdict
    {
        bool intact{};      // concluded, addresses whole, nothing broken, cut short or interrupted
        bool complete{};    // intact, and heard from its start or a sounding
        bool can_release{}; // intact addressed TIS: its AMD may release the alignment
    };

    void add_snr(const Ale2GToneSnr& estimate) noexcept;
    [[nodiscard]] std::optional<Ale2GEstimatedSnr> estimate_snr() const noexcept;
    void describe_frame(const Ale2GReceivedFrame& frame) noexcept;
    [[nodiscard]] Verdict judge(const Ale2GReceivedFrame& frame, bool interrupted) const noexcept;
    void measure() noexcept;
    [[nodiscard]] bool decode_commands(const Ale2GReceivedFrame& frame, bool complete, bool can_release) noexcept;
    void emit_frame(bool interrupted) noexcept;
    void latch(::modem::common::Status published) noexcept;

    Ale2GFrameAssembler mAssembler{};
    Ale2GReceptionSink* mSink{};
    Ale2GSamplePosition mLastWord{};
    Ale2GReceptionDetails mDetails{};
    std::size_t mVoteSum{};
    std::size_t mMissedWords{};    // words lost inside the current frame, each worth 48 votes
    std::size_t mPreviousSymbol{}; // symbol index of the word before, for the spacing
    bool mHavePreviousSymbol{};
    SnrPowers mSnr{};
    ::modem::common::Status mPublishError{};
    bool mEmittedAddressedAmd{};
};

// Audio to receptions: one receiver per source.
class Ale2GReceptionDecoder final : private Ale2GWordSink
{
public:
    static constexpr std::size_t maximum_input_samples = 4096U;
    static constexpr auto sample_rate_hz = ale_audio_sample_rate_hz.hertz();

    Ale2GReceptionDecoder() noexcept = default;
    Ale2GReceptionDecoder(const Ale2GReceptionDecoder&) = delete;
    Ale2GReceptionDecoder& operator=(const Ale2GReceptionDecoder&) = delete;
    Ale2GReceptionDecoder(Ale2GReceptionDecoder&&) = delete;
    Ale2GReceptionDecoder& operator=(Ale2GReceptionDecoder&&) = delete;
    ~Ale2GReceptionDecoder() = default;

    // segment: the first segment's number, nonzero.
    [[nodiscard]] ::modem::common::Status open(Ale2GReceptionSink& sink, std::uint64_t segment = 1U) noexcept;
    // 48 kHz mono, at most maximum_input_samples per call.
    [[nodiscard]] ::modem::common::Status process_audio(std::span<const float> samples) noexcept;
    // The input jumped: a forward offset in this segment, or a new segment.
    [[nodiscard]] ::modem::common::Status notify_gap(Ale2GSamplePosition next_position) noexcept;
    [[nodiscard]] ::modem::common::Status finish() noexcept;
    // Discards measurement state without resetting decode (the level changed).
    void invalidate_snr_baseline() noexcept;
    // A per-channel noise baseline. Export first runs any staged samples, so it
    // judges the whole visit, then reads its newest trusted quiet; import is on
    // arrival only, before the first sample of the visit; clear drops only the seed.
    [[nodiscard]] bool export_snr_baseline(Ale2GToneSnrBaselineSeed& out) noexcept;
    [[nodiscard]] bool import_snr_baseline(const Ale2GToneSnrBaselineSeed& seed) noexcept;
    void clear_snr_baseline_seed() noexcept;
    [[nodiscard]] std::optional<Ale2GSamplePosition> last_accepted_word() const noexcept { return mFramer.last_accepted_word(); }

private:
    void on_word(const Ale2GReceivedWord& word) noexcept override;
    void process_staged() noexcept;

    Ale2GReceiveStream mReceiver{};
    Ale2GReceptionFramer mFramer{};
    std::array<float, ale_samples_per_symbol> mStaged{};
    Ale2GSamplePosition mPosition{};
    std::size_t mStagedCount{};
    bool mOpen{};
    bool mMixedGainSymbol{};
};

} // namespace modem::m141
