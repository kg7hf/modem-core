// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

// =============================================================================
// test_groups.hpp - one entry point per family suite
// =============================================================================
// The portable suite is split the same way core/ is: a test lives with the code
// it exercises. tests/test_suite.cpp calls these in order and keeps the handful
// of tests whose subjects are still at core/ root.
// =============================================================================

namespace modem_test
{

void run_shared_tests() noexcept; // core/shared/**
void run_110a_tests() noexcept;   // core/MIL-STD-188-110A/**
void run_110b_tests() noexcept;   // core/MIL-STD-188-110B/**

} // namespace modem_test
