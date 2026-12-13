// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

#include "tests/m110_import/test_support.hpp"

#include <cmath>

// =============================================================================
// test_helpers.hpp - the two things every split test file needs
// =============================================================================
// CHECK is the harness entry point. It reports the failing expression, the
// enclosing function and the line, and counts every evaluation - so the TOTAL
// check count is a conserved quantity across any reorganization of these files.
// That is what the core-segregation gate compares.
//
// close() is inline rather than in an unnamed namespace on purpose: an unnamed
// -namespace helper that a translation unit does not happen to use trips
// -Wunused-function, and warnings are errors here.
// =============================================================================

#define CHECK(expression) ::modem_test::test_check(static_cast<bool>(expression), #expression, __func__, __LINE__)

namespace modem_test
{

[[nodiscard]] inline bool close(float lhs, float rhs, float tolerance = 1.0e-5F) noexcept
{
    return std::fabs(lhs - rhs) <= tolerance;
}

} // namespace modem_test
