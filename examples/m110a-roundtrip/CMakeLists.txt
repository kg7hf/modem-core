# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Paul R. Decker (KG7HF)

cmake_minimum_required(VERSION 3.25)
project(m110a_roundtrip LANGUAGES CXX)
find_package(ModemCore 0.3 CONFIG REQUIRED COMPONENTS M110A)
add_executable(m110a_roundtrip main.cpp)
target_link_libraries(m110a_roundtrip PRIVATE Modem::M110A)
enable_testing()
add_test(NAME m110a.installed_roundtrip COMMAND m110a_roundtrip)
