# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Paul R. Decker (KG7HF)

cmake_minimum_required(VERSION 3.25)
project(modem_core VERSION 0.3.0 LANGUAGES CXX)
include(GNUInstallDirs)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# --- Quality-tooling switches (all OFF by default; CI turns each one on in its
#     own job, so a normal local build stays fast and portable). ---
option(MODEM_WERROR      "Treat warnings as errors"                       OFF)
option(MODEM_CLANG_TIDY  "Run clang-tidy during the build (.clang-tidy)"  OFF)
option(MODEM_COVERAGE    "Instrument for gcov / llvm-cov coverage"        OFF)
# Keep detailed source-line audits at O0; routine coverage uses O1.
# Compare coverage reports only at the same optimization level.
set(MODEM_COVERAGE_OPTIMIZATION "0" CACHE STRING "Coverage optimization: 0 for source-line audits, 1 for routine coverage")
set_property(CACHE MODEM_COVERAGE_OPTIMIZATION PROPERTY STRINGS "0" "1")
if(MODEM_COVERAGE AND NOT MODEM_COVERAGE_OPTIMIZATION MATCHES "^(0|1)$")
    message(FATAL_ERROR "MODEM_COVERAGE_OPTIMIZATION must be 0 or 1")
endif()
option(MODEM_STACK_USAGE "Emit -fstack-usage .su reports (bounded stack)" OFF)
option(MODEM_BUILD_TESTS "Build the Catch2 unit tests (needs the external/catch2 submodule)" ON)

if(MODEM_CLANG_TIDY)
    # Prefer clang-tidy 19: version 18 cannot parse std::expected from libstdc++.
    find_program(CLANG_TIDY NAMES clang-tidy-19 clang-tidy REQUIRED)
    set(CMAKE_CXX_CLANG_TIDY "${CLANG_TIDY}")
endif()

include(cmake/PublicAle.cmake)
add_library(modem_core STATIC
    modem/m110a/transmitter.cpp
    modem/m110a/body_waveform.cpp
    modem/m110a/body_audio_stream_frontend.cpp
    modem/m110a/scrambler.cpp
    modem/m110a/synchronization.cpp
    modem/m110a/demapper.cpp
    modem/m110a/interleaver.cpp
    modem/m110a/equalizer.cpp
    modem/m110a/receiver.cpp
)
set_target_properties(modem_core PROPERTIES EXPORT_NAME M110A POSITION_INDEPENDENT_CODE ON)
add_library(Modem::M110A ALIAS modem_core)
target_link_libraries(modem_core PUBLIC Modem::Common)
target_include_directories(modem_core PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}> $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)

# The model-based (cir_mmse) body equalizer is a runtime choice for a host build; an embedded
# build leaves it out, with its ~14 KiB of state on every receiver (Part 6). The macro is
# PUBLIC because it changes receiver.hpp's layout, so every consumer must agree.
option(M110_BODY_RECEIVER_CIR_ENGINE "Compile the runtime-selectable channel-estimate (cir_mmse) body equalizer engine" ON)
if(M110_BODY_RECEIVER_CIR_ENGINE)
    target_compile_definitions(modem_core PUBLIC M110_BODY_RECEIVER_CIR_ENGINE=1)
endif()

# The runtime rules from "The rules I build by" travel with the library: no exceptions
# and no RTTI. They are PUBLIC, so tx_demo and any other consumer build the same way.
if(MSVC)
    target_compile_options(modem_core PUBLIC $<$<COMPILE_LANGUAGE:CXX>:/GR-> $<$<COMPILE_LANGUAGE:CXX>:/EHs-> $<$<COMPILE_LANGUAGE:CXX>:/EHc->)
    target_compile_definitions(modem_core PUBLIC $<$<COMPILE_LANGUAGE:CXX>:_HAS_EXCEPTIONS=0>)
else()
    target_compile_options(modem_core PUBLIC $<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions> $<$<COMPILE_LANGUAGE:CXX>:-fno-rtti>)
    # No fused multiply-add: a*b+c rounds twice on every target, so the float results do not
    # depend on the compiler or the optimization level (Part 3, "The compiler changed the math").
    target_compile_options(modem_core PUBLIC $<$<COMPILE_LANGUAGE:CXX>:-ffp-contract=off>)
endif()

add_executable(tx_demo tests/tx_demo.cpp)
target_link_libraries(tx_demo PRIVATE modem_core)

# MinGW on Windows: put the compiler's runtime DLLs next to each program. Windows loads a
# DLL from the program's own folder before searching the PATH, so another toolchain's older
# libstdc++ on the PATH (Git for Windows carries one) cannot be picked up by mistake.
if(MINGW)
    get_filename_component(MODEM_MINGW_BIN "${CMAKE_CXX_COMPILER}" DIRECTORY)
    foreach(dll libstdc++-6.dll libgcc_s_seh-1.dll libwinpthread-1.dll)
        if(EXISTS "${MODEM_MINGW_BIN}/${dll}")
            list(APPEND MODEM_MINGW_RUNTIME "${MODEM_MINGW_BIN}/${dll}")
        endif()
    endforeach()
endif()
function(modem_copy_runtime target)
    if(MODEM_MINGW_RUNTIME)
        add_custom_command(TARGET ${target} POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different ${MODEM_MINGW_RUNTIME} $<TARGET_FILE_DIR:${target}>
            VERBATIM)
    endif()
endfunction()
modem_copy_runtime(tx_demo)

# The demo prints with C++23 std::print. GCC 14's libstdc++ keeps the console
# support std::print needs in the separate libstdc++exp library (later releases
# fold it into libstdc++), so link it only when the toolchain needs it.
include(CheckCXXSourceCompiles)
set(MODEM_PRINT_PROBE "#include <print>\nint main() { std::println(\"{}\", 1); }")
check_cxx_source_compiles("${MODEM_PRINT_PROBE}" MODEM_PRINT_LINKS)
if(NOT MODEM_PRINT_LINKS)
    set(CMAKE_REQUIRED_LIBRARIES stdc++exp)
    check_cxx_source_compiles("${MODEM_PRINT_PROBE}" MODEM_PRINT_LINKS_WITH_STDCXXEXP)
    unset(CMAKE_REQUIRED_LIBRARIES)
    if(NOT MODEM_PRINT_LINKS_WITH_STDCXXEXP)
        message(FATAL_ERROR "C++23 std::print does not link with this toolchain (GCC 14+ or Clang 19+ required)")
    endif()
    target_link_libraries(tx_demo PRIVATE stdc++exp)
endif()

# --- The test bench (from Part 3) ---
# The bench's shared code: the support kit and the articles' walkthrough steps. The demo
# programs and the Catch2 tests both link it, so a demo prints exactly what a test checks.
add_library(modem_test_bench STATIC
    tests/support/front_end_harness.cpp
    tests/support/impairments.cpp
    tests/support/manifest_json.cpp
    tests/support/receive_chain.cpp
    tests/support/test_channel.cpp
    tests/support/test_waveform.cpp
    tests/support/wav_file.cpp
    tests/walkthrough/acquisition_steps.cpp
    tests/walkthrough/first_path_cases.cpp
    tests/walkthrough/first_path_observe.cpp
    tests/walkthrough/first_path_steps.cpp
    tests/walkthrough/equalizer_steps.cpp
    tests/walkthrough/front_end_steps.cpp)
target_link_libraries(modem_test_bench PUBLIC modem_core)
if(NOT MODEM_PRINT_LINKS)
    target_link_libraries(modem_test_bench PUBLIC stdc++exp)
endif()

# Part 3's companion program, as tx_demo is Part 2's: the walkthrough steps, numbered.
add_executable(front_end_demo tests/front_end_demo.cpp)
target_link_libraries(front_end_demo PRIVATE modem_test_bench)
modem_copy_runtime(front_end_demo)

# Part 4's companion program.
add_executable(acquisition_demo tests/acquisition_demo.cpp)
target_link_libraries(acquisition_demo PRIVATE modem_test_bench)
modem_copy_runtime(acquisition_demo)

# Part 5's companion program. Its steps run on the article's recordings, a package of its
# own: the demo and the tests look for it in test-data/first-path-v1/ beside the source,
# where a configure with MODEM_ARTICLE_DATA=ON fetches and verifies it (what to fetch, and
# the cases, are in tests/data/first-path/). Ordinary builds download nothing.
option(MODEM_ARTICLE_DATA "Fetch the article recordings into test-data/ and run the tests on them" OFF)
if(MODEM_ARTICLE_DATA)
    include(cmake/ArticleData.cmake)
    modem_article_pack("${PROJECT_SOURCE_DIR}/tests/data/first-path" "${PROJECT_SOURCE_DIR}/test-data")
endif()
add_executable(first_path_demo tests/first_path_demo.cpp)
target_link_libraries(first_path_demo PRIVATE modem_test_bench)
target_compile_definitions(first_path_demo PRIVATE MODEM_FIRST_PATH_DATA="${PROJECT_SOURCE_DIR}/test-data/first-path-v1")
modem_copy_runtime(first_path_demo)

# Part 6's walkthrough: the delay spread, the window, training, and both equalizers on the
# same recordings.
add_executable(equalizer_demo tests/equalizer_demo.cpp)
target_link_libraries(equalizer_demo PRIVATE modem_test_bench)
target_compile_definitions(equalizer_demo PRIVATE MODEM_FIRST_PATH_DATA="${PROJECT_SOURCE_DIR}/test-data/first-path-v1")
modem_copy_runtime(equalizer_demo)

# The two equalizers on the same bursts through the bench's channel, row by row.
add_executable(equalizer_compare tests/equalizer_compare.cpp)
target_link_libraries(equalizer_compare PRIVATE modem_test_bench)
modem_copy_runtime(equalizer_compare)

# The runner: every stage published so far, end to end, on your own message or a WAV file.
# Each article adds its stage.
add_executable(runner tests/runner.cpp)
target_link_libraries(runner PRIVATE modem_test_bench)
modem_copy_runtime(runner)

set(MODEM_CATCH2_SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/external/catch2" CACHE PATH "Catch2 source")
# The Catch2 tests. Catch2 is an external test tool, a git submodule in external/catch2
# fixed to one release (v3.16.0) by its commit. It builds only for the tests, never into
# the modem. The modem builds without exceptions, and so does Catch2: a failed REQUIRE
# ends that test's process, and each test case runs as its own CTest test.
if(MODEM_BUILD_TESTS)
    if(NOT EXISTS ${MODEM_CATCH2_SOURCE_DIR}/CMakeLists.txt)
        message(FATAL_ERROR "The unit tests need Catch2, a git submodule. Run\n"
                            "  git submodule update --init\n"
                            "or configure with -DMODEM_BUILD_TESTS=OFF to build without the tests.")
    endif()
    set(CATCH_CONFIG_DISABLE_EXCEPTIONS ON CACHE BOOL "Build Catch2 without exceptions, like the modem" FORCE)
    # Catch2 is not our code: clang-tidy, when it is on, checks our targets only.
    set(MODEM_SAVED_CLANG_TIDY "${CMAKE_CXX_CLANG_TIDY}")
    set(CMAKE_CXX_CLANG_TIDY "")
    add_subdirectory("${MODEM_CATCH2_SOURCE_DIR}" "${CMAKE_CURRENT_BINARY_DIR}/catch2" EXCLUDE_FROM_ALL SYSTEM)
    set(CMAKE_CXX_CLANG_TIDY "${MODEM_SAVED_CLANG_TIDY}")
    list(APPEND CMAKE_MODULE_PATH ${MODEM_CATCH2_SOURCE_DIR}/extras)
    include(Catch)

    add_executable(front_end_tests tests/front_end_tests.cpp)
    target_link_libraries(front_end_tests PRIVATE modem_test_bench Catch2::Catch2WithMain)
    # Before catch_discover_tests (below) runs the program to list its tests.
    modem_copy_runtime(front_end_tests)

    add_executable(acquisition_tests tests/acquisition_tests.cpp)
    target_link_libraries(acquisition_tests PRIVATE modem_test_bench Catch2::Catch2WithMain)
    modem_copy_runtime(acquisition_tests)

    # Part 6: the delay-spread estimate and the window it selects.
    add_executable(delay_spread_tests tests/delay_spread_tests.cpp)
    target_link_libraries(delay_spread_tests PRIVATE modem_test_bench Catch2::Catch2WithMain)
    modem_copy_runtime(delay_spread_tests)

    # Part 6's walkthrough: the clean burst always; the recordings with the article data.
    add_executable(equalizer_walkthrough_tests tests/equalizer_walkthrough_tests.cpp)
    target_link_libraries(equalizer_walkthrough_tests PRIVATE modem_test_bench Catch2::Catch2WithMain)
    target_compile_definitions(equalizer_walkthrough_tests PRIVATE MODEM_FIRST_PATH_DATA="${PROJECT_SOURCE_DIR}/test-data/first-path-v1")
    modem_copy_runtime(equalizer_walkthrough_tests)

    # Part 6: the equalizers' unit tests, on synthesized signals.
    add_executable(equalizer_tests tests/equalizer_tests.cpp)
    target_link_libraries(equalizer_tests PRIVATE modem_test_bench Catch2::Catch2WithMain)
    modem_copy_runtime(equalizer_tests)

    add_executable(first_path_tests tests/first_path_tests.cpp tests/first_path_manifest_tests.cpp)
    target_link_libraries(first_path_tests PRIVATE modem_test_bench Catch2::Catch2WithMain)
    target_compile_definitions(first_path_tests PRIVATE MODEM_FIRST_PATH_DATA="${PROJECT_SOURCE_DIR}/test-data/first-path-v1")
    modem_copy_runtime(first_path_tests)

    add_executable(runner_tests tests/runner_tests.cpp)
    target_link_libraries(runner_tests PRIVATE modem_test_bench Catch2::Catch2WithMain)
    modem_copy_runtime(runner_tests)

    # Part 2's transmit chain, on the same bench.
    add_executable(transmit_chain_tests tests/transmit_chain_tests.cpp)
    target_link_libraries(transmit_chain_tests PRIVATE modem_core Catch2::Catch2WithMain)
    if(NOT MODEM_PRINT_LINKS)
        target_link_libraries(transmit_chain_tests PRIVATE stdc++exp)
    endif()
    modem_copy_runtime(transmit_chain_tests)

    # Part 2's strong quantity types: the units headers, checked at compile time and at run time.
    add_executable(units_tests tests/common/units_tests.cpp)
    target_link_libraries(units_tests PRIVATE modem_core Catch2::Catch2WithMain)
    modem_copy_runtime(units_tests)
endif()

# --- Apply the warning/tooling flags to our own targets (GCC/Clang). ---
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    set(MODEM_OWN_TARGETS modem_common modem_m141 modem_core tx_demo modem_test_bench front_end_demo acquisition_demo first_path_demo equalizer_demo equalizer_compare runner)
    if(MODEM_BUILD_TESTS)
        list(APPEND MODEM_OWN_TARGETS front_end_tests acquisition_tests delay_spread_tests first_path_tests equalizer_walkthrough_tests equalizer_tests runner_tests transmit_chain_tests units_tests)
    endif()
    foreach(target ${MODEM_OWN_TARGETS})
        target_compile_options(${target} PRIVATE -Wall -Wextra)
        if(MODEM_WERROR)
            target_compile_options(${target} PRIVATE -Werror)
        endif()
        if(MODEM_COVERAGE)
            target_compile_options(${target} PRIVATE --coverage -fprofile-update=atomic -O${MODEM_COVERAGE_OPTIMIZATION} -g)
            target_link_options(${target} PRIVATE --coverage)
        endif()
        # The stack bound is a claim about the modem library and tx_demo; the bench and its
        # programs may hold a whole front end on the stack, so they are not part of it.
        if(MODEM_STACK_USAGE AND (target STREQUAL "modem_core" OR target STREQUAL "modem_common" OR target STREQUAL "modem_m141" OR target STREQUAL "tx_demo"))
            target_compile_options(${target} PRIVATE -fstack-usage)
        endif()
    endforeach()
endif()

# --- Golden regression tests for the 600L "Hi" burst. tx_golden_symbols checks
#     every transmitted tribit (an integer hash, the same on every platform), so
#     one changed bit in framing, coding, interleaving, mapping, probes or
#     scrambling fails it. tx_golden checks the rendered audio's length and first
#     samples, printed to five decimals; the transmit tests check every sample's
#     bits, as a hash of the whole burst's audio. ---
enable_testing()
add_test(NAME article_pack_validation COMMAND ${CMAKE_COMMAND}
    "-DTEST_DIR=${CMAKE_CURRENT_BINARY_DIR}/article-pack-validation"
    -P "${CMAKE_CURRENT_SOURCE_DIR}/tests/article_pack_validation.cmake")
add_test(NAME tx_golden COMMAND tx_demo Hi)
set_tests_properties(tx_golden PROPERTIES
    PASS_REGULAR_EXPRESSION "rendered 460800 samples.*first: 0\\.39122 0\\.45497 0\\.49206")
add_test(NAME tx_golden_symbols COMMAND tx_demo Hi)
set_tests_properties(tx_golden_symbols PROPERTIES
    PASS_REGULAR_EXPRESSION "23040 transmitted tribits, FNV-1a 6097e9da9fbb6255")
# Part 3's demo runs every walkthrough step and exits non-zero if one cannot.
add_test(NAME front_end_demo COMMAND front_end_demo)
# Part 4's demo, the same way, and the runner on the walkthrough's line.
add_test(NAME acquisition_demo COMMAND acquisition_demo)
add_test(NAME runner COMMAND runner "Hi" --snr 10 --carrier 37)
# Part 5's demo runs on the recordings, so it runs only with the article data on.
if(MODEM_ARTICLE_DATA)
    add_test(NAME first_path_demo COMMAND first_path_demo)
    set_tests_properties(first_path_demo PROPERTIES LABELS first-path)
endif()

# Every Catch2 test case is its own CTest test, so each shows up in VS Code's Testing
# panel. Hidden cases run only when asked for: ctest -L long, or ctest -L report.
if(MODEM_BUILD_TESTS)
    catch_discover_tests(front_end_tests TEST_PREFIX "front_end: ")
    catch_discover_tests(front_end_tests TEST_SPEC "[long]" TEST_PREFIX "long: " PROPERTIES LABELS long)
    catch_discover_tests(front_end_tests TEST_SPEC "[report]" TEST_PREFIX "report: " PROPERTIES LABELS report)
    catch_discover_tests(acquisition_tests TEST_PREFIX "acquisition: ")
    catch_discover_tests(delay_spread_tests TEST_PREFIX "delay_spread: ")
    catch_discover_tests(equalizer_tests TEST_PREFIX "equalizer_unit: ")
    catch_discover_tests(equalizer_walkthrough_tests TEST_SPEC "~[recordings]" TEST_PREFIX "equalizer: ")
    catch_discover_tests(first_path_tests TEST_SPEC "~[recordings]" TEST_PREFIX "first_path: ")
    # The recordings' tests: with the article data on, a missing or unusable package fails them.
    if(MODEM_ARTICLE_DATA)
        catch_discover_tests(first_path_tests TEST_SPEC "[recordings]" TEST_PREFIX "first-path: " PROPERTIES LABELS first-path)
        catch_discover_tests(equalizer_walkthrough_tests TEST_SPEC "[recordings]" TEST_PREFIX "equalizer-recordings: " PROPERTIES LABELS first-path)
    endif()
    catch_discover_tests(runner_tests TEST_PREFIX "runner: ")
    catch_discover_tests(transmit_chain_tests TEST_PREFIX "transmit: ")
    catch_discover_tests(units_tests TEST_PREFIX "units: ")
endif()

include(cmake/PublicM110Release.cmake)
include(cmake/PublicAleTests.cmake)
include(cmake/PublicInstall.cmake)
