// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#include "tests/ale_import/m141/ale_2g_test_support.hpp"

#include <cstdio>

namespace modem_test
{

static void ale_2g_report_failure(const char* expression, const char* test_name, int line) noexcept
{
    std::fprintf(stderr, "FAIL %s:%d: %s\n", test_name, line, expression);
}

} // namespace modem_test

int main()
{
    modem_test::test_begin(&modem_test::ale_2g_report_failure);
    modem_test::run_ale_2g_address_tests();
    modem_test::run_ale_2g_profile_tests();
    modem_test::run_ale_2g_word_coding_tests();
    modem_test::run_ale_2g_receiver_tests();
    modem_test::run_ale_2g_interference_tests();
    modem_test::run_ale_2g_frame_builder_tests();
    modem_test::run_ale_2g_aqc_tests();
    modem_test::run_ale_2g_orderwire_tests();
    modem_test::run_ale_2g_dbm_tests();
    modem_test::run_ale_2g_arq_tests();
    modem_test::run_ale_2g_linking_protection_tests();
    modem_test::run_ale_2g_link_station_tests();
    modem_test::run_ale_2g_station_tests();
    modem_test::run_ale_2g_lqa_memory_tests();
    modem_test::run_ale_2g_scan_engine_tests();
    modem_test::run_ale_2g_signal_presence_tests();
    modem_test::run_ale_2g_receive_stream_tests();
    const auto summary = modem_test::test_summary();

    if (summary.failures == 0U)
    {
        std::printf("Modem 2G ALE tests: PASS (%u checks)\n", summary.checks);
        return 0;
    }

    std::fprintf(stderr, "Modem 2G ALE tests: %u failure(s) across %u checks\n", summary.failures, summary.checks);
    return 1;
}
