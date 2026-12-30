# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
#
# Builds rby1-sdk's C++ example 34 (real-time control) against an installed rby1-sdk, for the consumer smoke (P3.18).
#   cmake -S . -B BUILD -DEXAMPLE_SOURCE=<rby1-sdk>/examples/cpp/34_real_time_control.cpp && cmake --build BUILD
cmake_minimum_required(VERSION 3.16)
project(rby1_sim_consumer_rt34 CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(EXAMPLE_SOURCE "" CACHE FILEPATH "34_real_time_control.cpp of the rby1-sdk release under test")
if(NOT EXISTS "${EXAMPLE_SOURCE}")
  message(FATAL_ERROR "EXAMPLE_SOURCE='${EXAMPLE_SOURCE}' does not exist")
endif()

find_package(rby1-sdk REQUIRED)
add_executable(example_34_real_time_control "${EXAMPLE_SOURCE}")
target_link_libraries(example_34_real_time_control PRIVATE rby1-sdk::rby1-sdk)
