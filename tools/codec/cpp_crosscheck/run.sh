#!/usr/bin/env bash
# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
#
# Builds the rby1-sdk C++ real-time protocol codec into a small batch driver and
# runs the bit-exact cross-check against src/rby1_sim/common/rt_protocol.py.
#
#   tools/codec/cpp_crosscheck/run.sh <rby1-sdk checkout> [pytest args...]
#
# Only two SDK files are compiled, so a sparse checkout of them and export.h is enough: include/rby1-sdk/
#   {export.h, net/real_time_control_protocol.h}, src/net/real_time_control_protocol.cpp
# Environment: PYTHON (default python3), CXX (default g++), BUILD_DIR (default: a temp dir).
set -euo pipefail

if [[ $# -lt 1 ]]; then
  sed -n '5,12p' "$0" >&2
  exit 2
fi

sdk_dir=$(cd "$1" && pwd)
shift
script_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
repo_dir=$(cd "$script_dir/../../.." && pwd)
build_dir=${BUILD_DIR:-$(mktemp -d)}
harness="$build_dir/rt_protocol_sdk_harness"

cxx=${CXX:-g++}
# The SDK source is compiled as-is, so its own warnings are not ours to fix here.
"$cxx" -std=c++17 -O2 -w -I"$sdk_dir/include" -c "$sdk_dir/src/net/real_time_control_protocol.cpp" \
  -o "$build_dir/real_time_control_protocol.o"
"$cxx" -std=c++17 -O2 -Wall -Wextra -Werror -I"$sdk_dir/include" -c "$script_dir/main.cpp" \
  -o "$build_dir/main.o"
"$cxx" "$build_dir/main.o" "$build_dir/real_time_control_protocol.o" -o "$harness"

cd "$repo_dir"
RBY1_RT_HARNESS="$harness" "${PYTHON:-python3}" -m pytest tests/codec/test_cpp_crosscheck.py "$@"
