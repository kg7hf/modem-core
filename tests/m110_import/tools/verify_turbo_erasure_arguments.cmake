# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Paul R. Decker (KG7HF)
# Invalid experiment inputs must fail before a CSV measurement row is emitted.
if(NOT DEFINED SWEEP)
    message(FATAL_ERROR "SWEEP is required")
endif()

function(reject_arguments expected diagnostic)
    execute_process(
        COMMAND "${SWEEP}" --mode 600L --quiet ${ARGN}
        RESULT_VARIABLE result OUTPUT_VARIABLE output ERROR_VARIABLE errors TIMEOUT 30)
    if(NOT "${result}" STREQUAL "${expected}" OR NOT errors MATCHES "${diagnostic}")
        message(FATAL_ERROR "Invalid arguments ${ARGN}: exit ${result}\n${output}\n${errors}")
    endif()
    if(output MATCHES "600L,")
        message(FATAL_ERROR "Invalid arguments produced a measurement row: ${output}")
    endif()
endfunction()

reject_arguments(1 "outside the 1 body blocks" --fade-block 1)
reject_arguments(2 "cannot read" --attenuate nan)
reject_arguments(2 "cannot read" --fade inf)
reject_arguments(2 "cannot read" --position nan)
reject_arguments(2 "cannot read" --snr -inf)
reject_arguments(2 "cannot read" --cir-smoothing nan)
reject_arguments(2 "cannot read" --cir-adaptive inf)
reject_arguments(2 "cannot read" --fade -0.5)
reject_arguments(2 "cannot read" --attenuate -6)

# A finite request longer than a block retains the documented block-length cap.
# With the mask off, this must still be an exact decode rather than a conversion failure.
execute_process(
    COMMAND "${SWEEP}" --mode 600L --snr 15 --fade 1e30 --mask off --require-exact --quiet
    RESULT_VARIABLE result OUTPUT_VARIABLE output ERROR_VARIABLE errors TIMEOUT 30)
if(NOT "${result}" STREQUAL "0" OR NOT output MATCHES "11520,1\\.0000,")
    message(FATAL_ERROR "Oversized finite fade did not cap at one block: ${result}\n${output}\n${errors}")
endif()

# Block 1 is valid when the payload actually occupies a second block.
execute_process(
    COMMAND "${SWEEP}" --mode 600L --snr 15 --octets 400 --fade-block 1 --fade 0.5 --require-exact --quiet
    RESULT_VARIABLE result OUTPUT_VARIABLE output ERROR_VARIABLE errors TIMEOUT 30)
if(NOT "${result}" STREQUAL "0" OR NOT output MATCHES "600L,awgn,0\\.0,0\\.00,15\\.0,400,2,")
    message(FATAL_ERROR "Valid second-block fade failed: ${result}\n${output}\n${errors}")
endif()
