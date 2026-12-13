// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

#include "modem/common/types.hpp"
#include "modem/m110a/body_waveform.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>

namespace modem::m110a
{

// A bounded search around a known body-frame position. half_symbols contains
// successive [early, on_time] samples and starts at absolute half-symbol index
// half_first. A negative shift means capture time was removed. No receiver
// state is changed by this measurement. Correlation alone cannot certify the
// payload: a periodic probe alias may score equally well when timing is badly
// under-reported. The caller must retain that confidence limitation.
struct ProbeRelockResult
{
    bool found{};
    int shift_half_symbols{};
    float score{};
    float runner_up_score{};
    bool ambiguous{}; // another separated phase has comparable probe evidence
};

struct ProbeSampleView
{
    ::modem::common::IQSampleSpan samples{};
    std::uint64_t first_half_symbol{};
    std::uint64_t last_half_symbol{};
    bool circular{}; // samples.size() must be a power of two
};

[[nodiscard]] ProbeRelockResult search_body_probes(ProbeSampleView half_symbols, std::uint64_t first_body_symbol, const BodyBlockPlan& plan, std::size_t frame_index, int minimum_shift_half_symbols,
                                                   int maximum_shift_half_symbols, float carrier_frequency_radians_per_symbol = 0.0F,
                                                   std::optional<int> preferred_shift_half_symbols = std::nullopt) noexcept;

// The 75 bps body has no explicit probe row. Its 32-symbol Walsh-spread
// dibit has only four possible sequences, so maximize over those four for
// each group and correlate several successive groups at a trial time shift.
[[nodiscard]] ProbeRelockResult search_75_groups(ProbeSampleView half_symbols, std::uint64_t first_body_symbol, const BodyBlockPlan& plan, std::size_t group_index, int minimum_shift_half_symbols,
                                                 int maximum_shift_half_symbols, float carrier_frequency_radians_per_symbol = 0.0F,
                                                 std::optional<int> preferred_shift_half_symbols = std::nullopt) noexcept;

} // namespace modem::m110a
