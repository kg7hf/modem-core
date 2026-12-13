// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)
#include "tests/m110_import/test_groups.hpp"
#include "tests/m110_import/test_support.hpp"

#include <cstdio>

int main()
{
    modem_test::test_begin([](const char* expression, const char* name, int line) noexcept { std::fprintf(stderr, "%s:%d: %s\n", name, line, expression); });
    modem_test::run_110a_tests();
    const auto summary = modem_test::test_summary();
    std::printf("M110A portable: %u checks, %u failures\n", summary.checks, summary.failures);
    return summary.failures == 0U ? 0 : 1;
}
