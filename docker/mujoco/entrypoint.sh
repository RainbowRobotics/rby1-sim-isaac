#!/bin/bash
# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
#
# Entry point of the MuJoCo engine image: a whole simulator, the MuJoCo plant and rby1 Core (DEC-93), with
#     docker run -p 127.0.0.1:50051:50051 IMAGE [plant arguments]
# docs/docker.md describes it. RBY1_SIM_CORE=external runs the plant alone: `rby1-sim run` starts Core itself.
set -u

# Internal overrides for the entry point tests, which have no image file system.
readonly PYTHON="${RBY1_PLANT_PYTHON:-/opt/rby1/sim/venv/bin/python}"
readonly TINI="${RBY1_TINI:-/usr/bin/tini}"

# Help starts no simulator, so nothing has to be supervised.
for argument in "$@"; do
    if [[ "${argument}" == -h || "${argument}" == --help ]]; then
        exec "${PYTHON}" -m rby1_sim.mujoco "$@"
    fi
done

# For this plant only, not for the whole image (rby1_sim.common.link_status).
export RBY1_LINK_STATUS_FILE=/tmp/rby1-sim/link.json
case "${RBY1_SIM_CORE:-internal}" in
    external)
        # tini: PID 1 that forwards TERM/INT to the plant and returns its exit code (DEC-08).
        exec "${TINI}" -g -- "${PYTHON}" -m rby1_sim.mujoco "$@"
        ;;
    internal)
        # The supervisor is a PID 1 itself: it forwards signals and collects ended processes.
        exec "${PYTHON}" -m rby1_sim.container.supervisor -- "${PYTHON}" -m rby1_sim.mujoco "$@"
        ;;
    *)
        echo "[entrypoint] ERROR: RBY1_SIM_CORE=${RBY1_SIM_CORE}: internal (default, this image's rby1 core) or external" >&2
        exit 3
        ;;
esac
