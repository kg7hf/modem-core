# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Paul R. Decker (KG7HF)
cmake_minimum_required(VERSION 3.25)
if(NOT DEFINED TEST_DIR OR TEST_DIR STREQUAL "")
    message(FATAL_ERROR "TEST_DIR is required")
endif()
string(RANDOM LENGTH 12 ALPHABET 0123456789abcdef token)
set(base "${TEST_DIR}/run-${token}")
set(root cw-reference-v1)
file(MAKE_DIRECTORY "${base}/module/cmake" "${base}/module/tests/data/cw" "${base}/seed/${root}")
configure_file("${CMAKE_CURRENT_LIST_DIR}/../cmake/PublicM110Data.cmake"
    "${base}/module/cmake/PublicM110Data.cmake" COPYONLY)
file(WRITE "${base}/seed/${root}/input.txt" "Synthetic package input\n")
file(SIZE "${base}/seed/${root}/input.txt" bytes)
file(SHA256 "${base}/seed/${root}/input.txt" hash)
file(WRITE "${base}/seed/${root}/INDEX.sha256" "${hash}  input.txt\n")
file(SHA256 "${base}/seed/${root}/INDEX.sha256" index_hash)
execute_process(COMMAND "${CMAKE_COMMAND}" -E tar cf "${base}/seed.zip" --format=zip
    "${root}/input.txt" "${root}/INDEX.sha256" WORKING_DIRECTORY "${base}/seed"
    RESULT_VARIABLE packed)
if(NOT packed EQUAL 0)
    message(FATAL_ERROR "Cannot create synthetic package")
endif()
file(SIZE "${base}/seed.zip" archive_bytes)
file(SHA256 "${base}/seed.zip" archive_hash)
file(WRITE "${base}/module/tests/data/cw/pack.json"
    "{\"url\":\"https://github.com/kg7hf/modem-core/releases/download/test-only/test.zip\","
    "\"root\":\"${root}\",\"archive_bytes\":${archive_bytes},\"archive_sha256\":\"${archive_hash}\","
    "\"index_sha256\":\"${index_hash}\",\"files\":[{\"path\":\"input.txt\",\"bytes\":${bytes},\"sha256\":\"${hash}\"}]}\n")
file(WRITE "${base}/worker.cmake" "set(MODEM_CW_REFERENCE_DATA \"\")\n"
    "include(\"${base}/module/cmake/PublicM110Data.cmake\")\n"
    "modem_resolve_cw_reference(resolved)\n"
    "if(NOT resolved STREQUAL \"\${CMAKE_BINARY_DIR}/test-data/${root}\")\n"
    " message(FATAL_ERROR \"Unexpected resolved directory\")\nendif()\n")
function(new_case name)
    file(MAKE_DIRECTORY "${base}/${name}/test-data")
    configure_file("${base}/seed.zip" "${base}/${name}/test-data/${root}.zip" COPYONLY)
endfunction()
function(run_case name expected)
    execute_process(COMMAND "${CMAKE_COMMAND}" -P "${base}/worker.cmake"
        WORKING_DIRECTORY "${base}/${name}" RESULT_VARIABLE result
        OUTPUT_VARIABLE output ERROR_VARIABLE error TIMEOUT 20)
    if(expected STREQUAL "success")
        if(NOT result STREQUAL "0")
            message(FATAL_ERROR "${name} failed: ${result}\n${output}\n${error}")
        endif()
    elseif(result STREQUAL "0" OR NOT error MATCHES "${expected}")
        message(FATAL_ERROR "${name} did not reject as expected: ${result}\n${error}")
    endif()
endfunction()
function(require_text path expected)
    file(READ "${path}" actual)
    if(NOT actual STREQUAL expected)
        message(FATAL_ERROR "Existing path changed: ${path}")
    endif()
endfunction()

new_case(cold)
run_case(cold success)
file(WRITE "${base}/cold/test-data/${root}/keep.txt" "preserve")
run_case(cold success)
require_text("${base}/cold/test-data/${root}/keep.txt" "preserve")
file(GLOB staging "${base}/cold/test-data/cw-staging-*")
if(staging)
    message(FATAL_ERROR "Successful installation left staging directories")
endif()

new_case(conflicting_file)
file(WRITE "${base}/conflicting_file/test-data/${root}" "preserve")
run_case(conflicting_file "must name an extracted")
require_text("${base}/conflicting_file/test-data/${root}" "preserve")
new_case(conflicting_directory)
file(MAKE_DIRECTORY "${base}/conflicting_directory/test-data/${root}")
file(WRITE "${base}/conflicting_directory/test-data/${root}/input.txt" "preserve")
run_case(conflicting_directory "size/hash mismatch")
require_text("${base}/conflicting_directory/test-data/${root}/input.txt" "preserve")
new_case(corrupt_archive)
file(WRITE "${base}/corrupt_archive/test-data/${root}.zip" "corrupt")
run_case(corrupt_archive "archive size/hash mismatch")
if(EXISTS "${base}/corrupt_archive/test-data/${root}")
    message(FATAL_ERROR "Corrupt input created a destination")
endif()

new_case(concurrent)
execute_process(COMMAND "${CMAKE_COMMAND}" -P "${base}/worker.cmake"
    COMMAND "${CMAKE_COMMAND}" -P "${base}/worker.cmake"
    WORKING_DIRECTORY "${base}/concurrent" RESULTS_VARIABLE results
    OUTPUT_VARIABLE output ERROR_VARIABLE error TIMEOUT 20)
if(NOT results STREQUAL "0;0")
    message(FATAL_ERROR "Concurrent installers failed: ${results}\n${output}\n${error}")
endif()
run_case(concurrent success)

# Hold the same lock, then publish a verified directory before the waiting caller
# can enter. The caller must recheck and reuse it, preserving the extra marker.
new_case(waiting)
file(WRITE "${base}/holder.cmake"
    "file(LOCK \"${base}/waiting/test-data/${root}.install.lock\" GUARD PROCESS TIMEOUT 5)\n"
    "file(WRITE \"${base}/ready\" \"ready\")\n"
    "execute_process(COMMAND \"${CMAKE_COMMAND}\" -E sleep 1)\n"
    "if(EXISTS \"${base}/waiting/test-data/${root}\")\n message(FATAL_ERROR \"Caller ignored the lock\")\nendif()\n"
    "file(COPY \"${base}/seed/${root}\" DESTINATION \"${base}/waiting/test-data\")\n"
    "file(WRITE \"${base}/waiting/test-data/${root}/keep.txt\" \"preserve\")\n")
file(WRITE "${base}/waiting-worker.cmake"
    "foreach(i RANGE 0 100)\n if(EXISTS \"${base}/ready\")\n break()\n endif()\n"
    " execute_process(COMMAND \"${CMAKE_COMMAND}\" -E sleep 0.05)\nendforeach()\n"
    "if(NOT EXISTS \"${base}/ready\")\n message(FATAL_ERROR \"Lock holder did not start\")\nendif()\n"
    "include(\"${base}/worker.cmake\")\n")
execute_process(COMMAND "${CMAKE_COMMAND}" -P "${base}/holder.cmake"
    COMMAND "${CMAKE_COMMAND}" -P "${base}/waiting-worker.cmake"
    WORKING_DIRECTORY "${base}/waiting" RESULTS_VARIABLE results
    OUTPUT_VARIABLE output ERROR_VARIABLE error TIMEOUT 20)
if(NOT results STREQUAL "0;0")
    message(FATAL_ERROR "Locked publication failed: ${results}\n${output}\n${error}")
endif()
require_text("${base}/waiting/test-data/${root}/keep.txt" "preserve")

if(UNIX)
    new_case(symlink)
    execute_process(COMMAND "${CMAKE_COMMAND}" -E create_symlink "${base}/seed/${root}"
        "${base}/symlink/test-data/${root}" RESULT_VARIABLE linked)
    if(NOT linked EQUAL 0)
        message(FATAL_ERROR "Cannot construct symlink test")
    endif()
    run_case(symlink "destination must not be a symlink")
    if(NOT IS_SYMLINK "${base}/symlink/test-data/${root}")
        message(FATAL_ERROR "Existing symlink was replaced")
    endif()
endif()
message(STATUS "CW installation: cold/warm, corrupt input, conflicts, concurrent and locked publication checks passed")
