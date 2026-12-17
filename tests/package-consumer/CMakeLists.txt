# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Paul R. Decker (KG7HF)

cmake_minimum_required(VERSION 3.25)
project(PublicCoreConsumer LANGUAGES CXX C)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
find_package(ModemCore 0.3 CONFIG REQUIRED COMPONENTS Common RuntimeOptions Api M110A M141)
add_library(public_core_consumer SHARED consumer.cpp abi.c)
target_link_libraries(public_core_consumer PRIVATE Modem::M110A Modem::M141 Modem::Api)
add_executable(public_core_check consumer.cpp abi.c)
target_link_libraries(public_core_check PRIVATE Modem::M110A Modem::M141 Modem::Api)
add_library(public_abi OBJECT abi.c)
target_link_libraries(public_abi PRIVATE Modem::Api)
enable_testing()
add_test(NAME public-core-installed COMMAND public_core_check)

add_executable(ale_usage ale_usage.cpp)
target_link_libraries(ale_usage PRIVATE Modem::M141)
add_test(NAME ale-usage COMMAND ale_usage)

# Compile a real C source on each mixed target with warnings as errors. Linking
# only the C ABI interface would not detect C++ flags leaking from the libraries.
foreach(target public_core_consumer public_core_check)
    if(MSVC)
        target_compile_options(${target} PRIVATE /W4 /WX)
    else()
        target_compile_options(${target} PRIVATE -Wall -Wextra -Werror)
    endif()
endforeach()
