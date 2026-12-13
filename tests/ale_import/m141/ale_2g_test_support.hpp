// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

#include "tests/ale_import/test_support.hpp"

#include <cmath>

// The same dependency-free CHECK the portable suite and the Appendix D suite use.
#define CHECK(expression) ::modem_test::test_check(static_cast<bool>(expression), #expression, __func__, __LINE__)

// Test entry points live in the project namespace, prefixed, like the portable
// suite's helpers (SDD 16.6) - not in a second test-only namespace.
namespace modem_test
{

void run_ale_2g_address_tests() noexcept;
void run_ale_2g_profile_tests() noexcept;
void run_ale_2g_word_coding_tests() noexcept;
void run_ale_2g_receiver_tests() noexcept;
void run_ale_2g_signal_presence_tests() noexcept;
void run_ale_2g_interference_tests() noexcept;
void run_ale_2g_frame_builder_tests() noexcept;
void run_ale_2g_aqc_tests() noexcept;
void run_ale_2g_linking_protection_tests() noexcept;
void run_ale_2g_station_tests() noexcept;
void run_ale_2g_orderwire_tests() noexcept;
void run_ale_2g_dbm_tests() noexcept;
void run_ale_2g_arq_tests() noexcept;
void run_ale_2g_link_station_tests() noexcept;
void run_ale_2g_lqa_memory_tests() noexcept;
void run_ale_2g_scan_engine_tests() noexcept;
void run_ale_2g_receive_stream_tests() noexcept;

//
// modem_m141_tests)

[[nodiscard]] inline bool nearly_equal(float lhs, float rhs, float tolerance) noexcept
{
    return std::fabs(lhs - rhs) <= tolerance;
}

} // namespace modem_test
