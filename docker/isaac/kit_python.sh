#!/bin/bash
# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
#
# Isaac Sim's python.sh that keeps the exit code: `kit_python.sh [python arguments...]` runs Kit's Python with the
# environment python.sh sets up and exits with Python's own code (DEC-08: 3 configuration, 4 mismatch, 5 peer lost,
# 70 internal, 130 Ctrl-C), where python.sh ends with `$python_exe ... || error_exit` and turns every one into 1.
#
# For tools that run a script of their own in an engine image (tools/acceptance/plant_replay.sh, the P0 harness),
# as their entry point or with docker exec. The image's own entry point (entrypoint.sh) keeps the plant's code with
# kit_python_status.sh. An engine image has this file at /opt/rby1/sim/bin/kit_python.sh; tools mount it from the
# checkout into images that do not (the 0.12.0 images among them).
#
# python.sh is sourced, not copied, so NVIDIA's environment setup stays the one of the image (paths, LD_PRELOAD, ROS
# setup, Vulkan check, its own arguments). python.sh runs $PYTHONEXE instead of Kit's Python when it is set, and a
# command word that names a shell function runs the function: the function below replaces this shell with Kit's
# Python (exec), so the `|| error_exit` after it never runs. With no shell in between, signals reach Python directly
# (docker run's INT, docker stop's TERM), and as PID 1 Python gets what its handlers ask for.
#
# A python.sh that ignores PYTHONEXE runs Kit's Python itself and exits with its 1, as before: no worse than now.

# Names of this script start with RBY1_/rby1_: python.sh runs in this shell and must find none of its own taken.
readonly RBY1_PYTHON_SH="${ISAAC_PATH:-/isaac-sim}/python.sh"
# python.sh's own default interpreter, derived here rather than from python.sh's variables.
readonly RBY1_KIT_PYTHON="${RBY1_PYTHON_SH%/*}/kit/python/bin/python3"

rby1_exec_kit_python() {
    # An exported PYTHONEXE (docker/run.sh sets one) must not reach Python: a python.sh started from it would look
    # for this function, which does not exist there.
    unset PYTHONEXE
    exec "${RBY1_KIT_PYTHON}" "$@"
}

[[ -r "${RBY1_PYTHON_SH}" ]] || { echo "kit_python.sh: ${RBY1_PYTHON_SH} not found (not an Isaac Sim image?)" >&2; exit 3; }
# Unset first, which also drops an export: python.sh reads it as a shell variable, nothing started here sees it.
unset PYTHONEXE
# shellcheck disable=SC2034  # read by the python.sh sourced below
PYTHONEXE=rby1_exec_kit_python
# shellcheck source=/dev/null  # NVIDIA's file, in the image only
source "${RBY1_PYTHON_SH}" "$@"
