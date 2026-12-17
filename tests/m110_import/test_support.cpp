// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#include "tests/m110_import/test_support.hpp"

namespace modem_test
{

static TestSummary summary;
static TestFailureReporter failure_reporter;

void test_begin(TestFailureReporter reporter) noexcept
{
    summary = {};
    failure_reporter = reporter;
}

void test_check(bool condition, const char* expression, const char* test_name, int line) noexcept
{
    ++summary.checks;

    if (condition)
    {
        return;
    }

    ++summary.failures;

    if (failure_reporter != nullptr)
    {
        failure_reporter(expression, test_name, line);
    }
}

TestSummary test_summary() noexcept
{
    return summary;
}

} // namespace modem_test
