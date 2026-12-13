// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

#include "modem/common/status.hpp"
#include "modem/common/types.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>

// Fixed-channel Ungerboeck sequence detector for M110A.
// Decisions and scratch are caller-owned. The search keeps undecided histories
// until traceback, including known symbols immediately before the block.

namespace modem::common
{

// Ungerboeck-metric reduced-state sequence detector geometry.
struct SequenceDetectorGeometry
{
    std::size_t block_symbols{};      // total symbols in the segment (data + pinned/known)
    std::size_t channel_memory{};     // L: max symbol lag with significant autocorrelation R[l]
    std::size_t state_symbols{};      // K <= L: symbols held in the trellis state (8^K... = M^K states);
                                      // lags in (K, L] are cancelled per-survivor (DDFSE). K == L is full MLSE.
    std::size_t constellation_size{}; // M (8 for 8-PSK)
    bool soft_output{};               // emit per-symbol LLRs (seam; off for uncoded)
};

// The fixed channel supplies matched-filter samples, one autocorrelation
// vector and known constellation indices.

// Scratch sizing (caller-owned; no allocation inside the detector). Returns the
// number of std::uint8_t bytes and IQSample/float slots the detector needs.
struct SequenceDetectorScratchSizes
{
    std::size_t states{};          // M^K
    std::size_t metric_floats{};   // 2 * states (double-buffered path metrics)
    std::size_t survivor_bytes{};  // states * (channel_memory) decided-symbol registers, double-buffered
    std::size_t traceback_bytes{}; // states * block_symbols (per-symbol survivor input)
};

[[nodiscard]] constexpr SequenceDetectorScratchSizes sequence_detector_scratch_sizes(const SequenceDetectorGeometry& geometry) noexcept;

// Caller-owned scratch, spans sized per sequence_detector_scratch_sizes.
struct SequenceDetectorScratch
{
    std::span<float> path_metric;      // >= 2 * states
    std::span<std::uint8_t> survivors; // >= 2 * states * channel_memory
    std::span<std::uint8_t> traceback; // >= states * block_symbols
};

// Constellation indices travel as bytes, with this value reserved for "no symbol" (an unknown
// position, an empty register slot), so an alphabet holds at most this many points.
inline constexpr std::uint8_t sequence_detector_no_symbol = 0xFFU;
inline constexpr std::size_t sequence_detector_maximum_points = sequence_detector_no_symbol;

// A concrete fixed-CIR channel model: precomputed matched-filter outputs z[k] and
// autocorrelation R[l], a caller-supplied constellation, and a pinned-symbol map.
// This is the fixed-channel 4800 bit/s path.
struct FixedCirChannel
{
    static constexpr bool per_survivor = false;

    std::span<const IQSample> matched_filter_outputs; // z[k], one per block symbol
    std::span<const IQSample> autocorrelation_taps;   // R[l], l = 0..channel_memory
    std::span<const IQSample> constellation;          // M points, index = tribit/symbol value
    std::span<const std::uint8_t> known_index;        // per symbol: constellation index if pinned, else 0xFF
    // Known symbols immediately BEFORE the segment (index 0 = symbol k-1, 1 = k-2,
    // ...), as constellation indices. When at least state_symbols are supplied the
    // trellis starts in the single state they define, with its survivor register
    // carrying them, so the segment's first symbols see the true ISI from the
    // symbols before it (the probe symbols ending the previous frame, or the
    // preamble tail) instead of no ISI at all. Empty (the default) = unknown start.
    std::span<const std::uint8_t> initial_history;
    [[nodiscard]] IQSample matched_filter(std::size_t k) const noexcept { return matched_filter_outputs[k]; }
    [[nodiscard]] IQSample autocorrelation(std::size_t lag) const noexcept { return autocorrelation_taps[lag]; }
    [[nodiscard]] bool symbol_known(std::size_t k) const noexcept { return known_index[k] != sequence_detector_no_symbol; }
    [[nodiscard]] std::uint8_t known_symbol_index(std::size_t k) const noexcept { return known_index[k]; }
    [[nodiscard]] IQSample point(std::uint8_t index) const noexcept { return constellation[index]; }
    [[nodiscard]] std::size_t constellation_size() const noexcept { return constellation.size(); }
};

// Shared helpers (header-local so the templated detect_sequence below and
// sequence_detector_scratch_sizes in the .cpp both see them).

[[nodiscard]] inline constexpr std::size_t sequence_detector_integer_power(std::size_t base, std::size_t exponent) noexcept
{
    std::size_t result = 1U;

    for (std::size_t index = 0U; index < exponent; ++index)
    {
        result *= base;
    }

    return result;
}

// Pure geometry -> scratch sizes. constexpr (definition in the header) so a caller can
// fold the per-mode maximum at compile time and static_assert a fixed-array bound EQUAL
// to the high-water mark: the size function IS the bound, checked at build time.
[[nodiscard]] constexpr SequenceDetectorScratchSizes sequence_detector_scratch_sizes(const SequenceDetectorGeometry& geometry) noexcept
{
    SequenceDetectorScratchSizes sizes{};
    sizes.states = sequence_detector_integer_power(geometry.constellation_size, geometry.state_symbols);
    const auto register_length = std::max(geometry.channel_memory, std::size_t{1});
    sizes.metric_floats = 2U * sizes.states;
    sizes.survivor_bytes = 2U * sizes.states * register_length;
    sizes.traceback_bytes = sizes.states * geometry.block_symbols;
    return sizes;
}

// Compile-time self-check: the sizer must be constant-evaluable, since its whole purpose
// is for callers to static_assert a fixed buffer bound against it (an 8-point ring at
// K = 1: 8^1 states = 8).
inline constexpr std::size_t sequence_detector_self_check_points = 8U;
static_assert(sequence_detector_scratch_sizes(
                  SequenceDetectorGeometry{.block_symbols = sequence_detector_self_check_points, .channel_memory = 1U, .state_symbols = 1U, .constellation_size = sequence_detector_self_check_points})
                  .states == sequence_detector_self_check_points);

namespace sequence_detector_detail
{
// Initialize every metric and history register before the first symbol. A known
// initial state restricts the live starts; an incomplete state remains unknown.
template <class Channel>
void initialize_survivors(const Channel& channel, const SequenceDetectorGeometry& geometry, std::size_t register_length, std::span<float> current_metric,
                          std::span<std::uint8_t> current_register) noexcept
{
    const auto no_symbol = sequence_detector_no_symbol;
    const auto constellation = geometry.constellation_size;
    const auto state_symbols = geometry.state_symbols;
    const auto states = current_metric.size();
    const float negative_infinity = -std::numeric_limits<float>::infinity();

    // Initial history. Unknown (no initial_history, the default): every state is a
    // valid start (metric 0), registers filled with no_symbol so the first symbols
    // see no phantom ISI. Known (initial_history supplies >= state_symbols valid
    // indices): only the state those symbols define starts (the newest symbol is
    // the lowest state digit, matching the extension rule below) and its register
    // carries the history so the first symbols see the true pre-segment ISI.
    std::size_t start_state = states; // == states: unknown start

    if (channel.initial_history.size() >= state_symbols)
    {
        start_state = 0U;
        std::size_t digit_weight = 1U;

        for (std::size_t index = 0U; index < state_symbols; ++index)
        {
            const auto history_index = channel.initial_history[index];

            if (history_index >= constellation)
            {
                start_state = states;
                break;
            }

            start_state += static_cast<std::size_t>(history_index) * digit_weight;
            digit_weight *= constellation;
        }
    }

    for (std::size_t state = 0U; state < states; ++state)
    {
        const bool starts = start_state == states || state == start_state;
        current_metric[state] = starts ? 0.0F : negative_infinity;

        for (std::size_t index = 0U; index < register_length; ++index)
        {
            const bool known = start_state != states && index < channel.initial_history.size() && channel.initial_history[index] < constellation;
            current_register[state * register_length + index] = known ? channel.initial_history[index] : no_symbol;
        }
    }
}

// Sum this survivor's interference in lag order before evaluating hypotheses.
template <class Channel> [[nodiscard]] IQSample survivor_residual(const Channel& channel, std::size_t memory, std::span<const std::uint8_t> history, IQSample matched) noexcept
{
    const auto no_symbol = sequence_detector_no_symbol;
    // ISI from this survivor's decided history: sum_{l=1..L} R[l] * point(s[k-l])
    // (Ungerboeck).
    IQSample interference{};

    for (std::size_t lag = 1U; lag <= memory; ++lag)
    {
        const auto symbol_index = history[lag - 1U];

        if (symbol_index != no_symbol)
        {
            IQSample tap;

            tap = channel.autocorrelation(lag);

            interference += tap * channel.point(symbol_index);
        }
    }

    // Ungerboeck: residual = z[k] - ISI, branch = Re{conj(a) residual} - 1/2 R0 |a|^2.
    // The constant-modulus energy term is zero.
    const auto residual = [&]() noexcept -> IQSample { return matched - interference; }();
    return residual;
}

// Choose the first best terminal state and reconstruct predecessors backwards.
[[nodiscard]] inline Status finish_traceback(const SequenceDetectorGeometry& geometry, std::size_t high_digit_weight, std::span<const float> current_metric, std::span<const std::uint8_t> traceback,
                                             std::span<std::uint8_t> decisions) noexcept
{
    const auto states = current_metric.size();
    const auto constellation = geometry.constellation_size;
    const auto symbols = geometry.block_symbols;
    const float negative_infinity = -std::numeric_limits<float>::infinity();
    // Best terminal state.
    std::size_t best_state = 0U;
    float best_metric = negative_infinity;

    for (std::size_t state = 0U; state < states; ++state)
    {
        if (current_metric[state] > best_metric)
        {
            best_metric = current_metric[state];
            best_state = state;
        }
    }

    if (best_metric == negative_infinity)
    {
        return {StatusCode::internal_error, "sequence detector found no surviving path"};
    }

    // Traceback: decision at k is the newest state digit; the stored dropped digit
    // rebuilds the predecessor state (new = a + M*(old mod M^(K-1)); a = new mod M;
    // old = new/M + M^(K-1)*dropped).
    auto state = best_state;

    for (std::size_t index = symbols; index-- > 0U;)
    {
        decisions[index] = static_cast<std::uint8_t>(state % constellation);
        const auto dropped = traceback[index * states + state];
        state = state / constellation + high_digit_weight * dropped;
    }

    return Status::success();
}
} // namespace sequence_detector_detail

// Detect the symbol sequence. Writes one constellation INDEX per block symbol into
// decisions (known/pinned positions echo their known index). Optional soft_llr (when
// geometry.soft_output) receives per-symbol reliability; leave empty otherwise.
// Returns invalid_argument if the geometry or scratch spans are too small.
//
// Only the fixed-channel model is supported by this package.
template <class Channel>
[[nodiscard]] Status detect_sequence(const Channel& channel, const SequenceDetectorGeometry& geometry, SequenceDetectorScratch scratch, std::span<std::uint8_t> decisions,
                                     std::span<float> soft_llr = {}) noexcept
{
    static_assert(!Channel::per_survivor);
    const auto constellation = geometry.constellation_size;
    const auto state_symbols = geometry.state_symbols;
    const auto memory = geometry.channel_memory;
    const auto symbols = geometry.block_symbols;

    // Indices travel as bytes with 0xFF reserved for an unknown symbol.
    if (constellation == 0U || constellation > sequence_detector_maximum_points || state_symbols == 0U || memory == 0U || state_symbols > memory || symbols == 0U ||
        channel.constellation.size() < constellation)
    {
        return {StatusCode::invalid_argument, "sequence detector geometry is invalid"};
    }

    const std::size_t data_alphabet = constellation;

    const auto sizes = sequence_detector_scratch_sizes(geometry);
    const auto states = sizes.states;
    const auto register_length = std::max(memory, std::size_t{1});

    if (scratch.path_metric.size() < sizes.metric_floats || scratch.survivors.size() < sizes.survivor_bytes || scratch.traceback.size() < sizes.traceback_bytes || decisions.size() < symbols)
    {
        return {StatusCode::invalid_argument, "sequence detector scratch is too small"};
    }

    // Double-buffered path metrics and per-survivor registers.
    std::span<float> current_metric = scratch.path_metric.subspan(0U, states);
    std::span<float> next_metric = scratch.path_metric.subspan(states, states);
    std::span<std::uint8_t> current_register = scratch.survivors.subspan(0U, states * register_length);
    std::span<std::uint8_t> next_register = scratch.survivors.subspan(states * register_length, states * register_length);

    const float negative_infinity = -std::numeric_limits<float>::infinity();
    const auto high_digit_weight = sequence_detector_integer_power(constellation, state_symbols - 1U);

    sequence_detector_detail::initialize_survivors(channel, geometry, register_length, current_metric, current_register);

    for (std::size_t symbol = 0U; symbol < symbols; ++symbol)
    {
        const bool pinned = channel.symbol_known(symbol);
        const auto pinned_index = pinned ? channel.known_symbol_index(symbol) : std::uint8_t{0};
        const auto matched = channel.matched_filter(symbol);
        // Retain the constant-modulus branch arithmetic and its operation order.
        const float energy_weight = 0.0F;

        for (std::size_t state = 0U; state < states; ++state)
        {
            next_metric[state] = negative_infinity;
        }

        for (std::size_t old_state = 0U; old_state < states; ++old_state)
        {
            if (current_metric[old_state] == negative_infinity)
            {
                continue;
            }

            const std::span<const std::uint8_t> history = current_register.subspan(old_state * register_length, register_length);

            const auto residual = sequence_detector_detail::survivor_residual(channel, memory, history, matched);
            const std::size_t first = pinned ? pinned_index : 0U;
            const std::size_t last = pinned ? pinned_index : data_alphabet - 1U;
            const auto low_digits = old_state % high_digit_weight;
            const auto dropped_digit = static_cast<std::uint8_t>(old_state / high_digit_weight);

            for (std::size_t hypothesis = first; hypothesis <= last; ++hypothesis)
            {
                const auto point = channel.point(static_cast<std::uint8_t>(hypothesis));
                // Ungerboeck: Re{conj(point)*residual} - 1/2 R[0] |point|^2 (the energy term only for
                // non-constant-modulus alphabets; zero here).
                const auto branch = point.real() * residual.real() + point.imag() * residual.imag() - energy_weight * std::norm(point);
                const auto candidate = current_metric[old_state] + branch;
                const auto new_state = hypothesis + constellation * low_digits;

                if (candidate > next_metric[new_state])
                {
                    next_metric[new_state] = candidate;
                    scratch.traceback[symbol * states + new_state] = dropped_digit;
                    const std::span<std::uint8_t> new_history = next_register.subspan(new_state * register_length, register_length);
                    new_history[0] = static_cast<std::uint8_t>(hypothesis);

                    for (std::size_t index = 1U; index < register_length; ++index)
                    {
                        new_history[index] = history[index - 1U];
                    }
                }
            }
        }

        std::swap(current_metric, next_metric);
        std::swap(current_register, next_register);
    }

    static_cast<void>(soft_llr); // soft-output seam; unused on the hard path
    return sequence_detector_detail::finish_traceback(geometry, high_digit_weight, current_metric, scratch.traceback, decisions);
}

extern template Status detect_sequence<FixedCirChannel>(const FixedCirChannel&, const SequenceDetectorGeometry&, SequenceDetectorScratch, std::span<std::uint8_t>, std::span<float>) noexcept;

} // namespace modem::common
