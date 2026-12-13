# Copyright (C) 2026 Paul R. Decker (KG7HF)

# SPDX-License-Identifier: GPL-3.0-or-later
add_library(modem_runtime_options INTERFACE)
set_target_properties(modem_runtime_options PROPERTIES EXPORT_NAME RuntimeOptions)
add_library(Modem::RuntimeOptions ALIAS modem_runtime_options)
target_compile_features(modem_runtime_options INTERFACE cxx_std_23)
if(MSVC)
    target_compile_options(modem_runtime_options INTERFACE
        $<$<COMPILE_LANGUAGE:CXX>:/GR->
        $<$<COMPILE_LANGUAGE:CXX>:/EHs->
        $<$<COMPILE_LANGUAGE:CXX>:/EHc->)
    target_compile_definitions(modem_runtime_options INTERFACE $<$<COMPILE_LANGUAGE:CXX>:_HAS_EXCEPTIONS=0>)
else()
    target_compile_options(modem_runtime_options INTERFACE
        $<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions>
        $<$<COMPILE_LANGUAGE:CXX>:-fno-rtti>
        $<$<COMPILE_LANGUAGE:CXX>:-ffp-contract=off>)
endif()
add_library(modem_project_options INTERFACE)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(modem_project_options INTERFACE -Wall -Wextra)
    if(MODEM_WERROR)
        target_compile_options(modem_project_options INTERFACE -Werror)
    endif()
endif()
include(cmake/PublicCommonSources.cmake)
add_library(modem_common STATIC ${public_common_sources})
set_target_properties(modem_common PROPERTIES EXPORT_NAME Common POSITION_INDEPENDENT_CODE ON)
add_library(Modem::Common ALIAS modem_common)
target_link_libraries(modem_common PUBLIC Modem::RuntimeOptions PRIVATE $<BUILD_INTERFACE:modem_project_options>)
target_include_directories(modem_common PUBLIC $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}> $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)
add_library(modem_api INTERFACE)
set_target_properties(modem_api PROPERTIES EXPORT_NAME Api)
add_library(Modem::Api ALIAS modem_api)
target_include_directories(modem_api INTERFACE $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}> $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)
add_subdirectory(modem/m141)
