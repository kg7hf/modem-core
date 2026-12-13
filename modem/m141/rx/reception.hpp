// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once
#include "modem/common/status.hpp"

#include "modem/m141/rx/frame_assembler.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string_view>

// =============================================================================
// reception.hpp - what a station heard: one assembled 2G ALE frame, described
// =============================================================================
// The words the receiver accepts become frames in Ale2GFrameAssembler. A station
// shows and acts on more than the frame: whether each address arrived whole,
// whether the chain broke or was cut short, whether the receiver joined mid-chain,
// the orderwire commands decoded with the core's own AMD and LQA checks, the mean
// vote disagreement and the symbol-weighted SNR. Ale2GReceptionDetails carries those,
// and Ale2GReception is one finished frame with them, lent to an
// Ale2GReceptionSink (reception_decoder.hpp produces them).
//
// Hosted and embedded stations use the same reception description. Application
// sessions, channel identities, capture tags and clock mappings remain with the
// station owner.
// =============================================================================

namespace modem::m141
{

// The origin's conclusion word: which kind of frame this was.
enum class Ale2GConclusion : std::uint8_t
{
    none,
    tis,
    twas,
    from
};

// A CMD element's orderwire: an AMD message, an LQA report, or neither.
enum class Ale2GCommandKind : std::uint8_t
{
    unknown,
    amd,
    lqa
};

// What a reception is: a complete sounding, a complete call, or anything less.
enum class Ale2GReceptionKind : std::uint8_t
{
    sounding,
    call,
    partial_frame
};

// A position in the receiver's input: a segment (a new one after each gap or
// capture boundary) and the sample index within the source.
struct Ale2GSamplePosition
{
    std::uint64_t segment{};
    std::uint64_t sample_index{};
};

// An LQA report the peer sent. A field the peer did not measure is absent, never 0.
struct Ale2GPeerLqa
{
    bool report_requested{};
    std::optional<std::uint32_t> ber_code{};
    std::optional<std::uint32_t> sinad_db{};
    std::optional<std::uint32_t> multipath_ms{};
};

// This station's own measure of the frame: the mean of the non-unanimous votes (out of 48) over its
// words, as A.5.4.1.1 defines it. A word the receiver could not decode, seen as a gap between two
// accepted words of the same transmission, counts 48. `word_count` is the accepted words only, and
// `missed_word_count` the gaps, so the mean's divisor is their sum.
struct Ale2GLocalQuality
{
    std::size_t mean_vote_disagreements{};
    std::size_t word_count{};
    std::size_t missed_word_count{};
};

// The frame's SNR from the shared tone estimator, its powers weighted by the
// accepted signal symbols, with the least quiet evidence any word had.
struct Ale2GEstimatedSnr
{
    double db{};
    std::size_t signal_symbols{};
    std::size_t minimum_baseline_symbols{};
};

struct Ale2GReceivedCommand
{
    static constexpr std::size_t text_capacity = ale_max_element_characters + 1U; // a complete element and a terminator
    Ale2GCommandKind kind{};
    std::uint32_t raw_word{};
    bool valid{}; // complete, in a complete frame, and well formed for its kind
    std::array<char, text_capacity> text{};
    std::optional<Ale2GPeerLqa> peer_lqa{};
};

struct Ale2GReceptionDetails
{
    static constexpr std::size_t raw_word_capacity = 128U;
    static constexpr std::size_t command_capacity = ale_max_frame_elements;
    Ale2GConclusion conclusion{};
    bool origin_complete{};
    bool destination_complete{};
    bool chain_broken{};
    bool truncated{};
    bool acquired_mid_chain{};
    bool invites_response{};
    bool group_call{};
    std::uint64_t first_sample{};
    std::array<std::uint32_t, raw_word_capacity> raw_words{};
    std::size_t raw_word_count{};
    std::size_t raw_words_omitted{}; // past raw_word_capacity
    std::array<Ale2GReceivedCommand, command_capacity> commands{};
    std::size_t command_count{};
    std::optional<Ale2GLocalQuality> local_quality{};
    std::optional<Ale2GEstimatedSnr> estimated_snr{};
};

// One finished frame, lent to the sink for the call only.
struct Ale2GReception
{
    Ale2GReceptionKind kind{};
    Ale2GSamplePosition end{}; // the processing block that delivered its last word
    std::string_view origin_address{};
    std::string_view destination_address{};
    const Ale2GReceivedFrame* frame{};
    const Ale2GReceptionDetails* details{};
    // For a protocol consumer: the frame is complete, or it is an intact
    // addressed frame that lost only its leading repeat and the sink accepts
    // those (Ale2GReceptionSink::accept_recovered_leading_repeat). A consumer
    // must still check the exchange, identities and shape before acting on it.
    bool deliverable{};
};

class Ale2GReceptionSink
{
public:
    Ale2GReceptionSink(const Ale2GReceptionSink&) = delete;
    Ale2GReceptionSink& operator=(const Ale2GReceptionSink&) = delete;
    Ale2GReceptionSink(Ale2GReceptionSink&&) = delete;
    Ale2GReceptionSink& operator=(Ale2GReceptionSink&&) = delete;

    // A failure other than busy is latched as the decoder's status.
    [[nodiscard]] virtual ::modem::common::Status on_reception(const Ale2GReception& reception) noexcept = 0;
    // The input was interrupted; decoding resumes at next.
    [[nodiscard]] virtual ::modem::common::Status on_discontinuity(Ale2GSamplePosition next) noexcept = 0;
    // A protocol consumer that validates replies itself may take intact frames
    // that lost only their leading repeat (see Ale2GReception::deliverable).
    [[nodiscard]] virtual bool accept_recovered_leading_repeat() const noexcept { return false; }

protected:
    Ale2GReceptionSink() noexcept = default;
    ~Ale2GReceptionSink() = default;
};

} // namespace modem::m141
