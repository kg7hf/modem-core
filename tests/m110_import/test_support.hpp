// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

#include <cstdint>

namespace modem_test
{

struct TestSummary
{
    std::uint32_t checks{};
    std::uint32_t failures{};
};

using TestFailureReporter = void (*)(const char* expression, const char* test_name, int line) noexcept;

void test_begin(TestFailureReporter reporter) noexcept;
void test_check(bool condition, const char* expression, const char* test_name, int line) noexcept;
[[nodiscard]] TestSummary test_summary() noexcept;

} // namespace modem_test
