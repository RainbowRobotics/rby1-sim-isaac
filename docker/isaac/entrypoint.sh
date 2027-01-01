#!/bin/bash
# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
#
# Entry point of the Isaac Sim engine image: a whole simulator, the Isaac Sim plant and rby1 Core (DEC-93), with
#     docker run --gpus all -e ACCEPT_EULA=Y -p 127.0.0.1:50051:50051 IMAGE [plant arguments]
# docs/docker.md describes it. Two callers want the plant alone:
# - RBY1_SIM_CORE=external: `rby1-sim run` starts Core itself with docker exec;
# - `renderer` as the first argument: the second container of a session with a separate renderer.
#
# An old checkout that mounts its src/ at the legacy path cannot run here: the image runs its own package, and the
# mounted sources would be silently ignored. That combination exits 4 with what to use instead (DEC-08).
set -u

BIN_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
readonly BIN_DIR
readonly PLANT="${BIN_DIR}/isaac_plant.sh"
# Kit's Python without python.sh: the supervisor needs the standard library only, and no Isaac Sim environment.
readonly PYTHON="${ISAAC_PATH:-/isaac-sim}/kit/python/bin/python3"
# Internal override for the entry point tests, which have no image file system.
readonly LEGACY_APP_DIR="${RBY1_LEGACY_APP_DIR:-/opt/rby1-sim-isaac/app}"
readonly LICENSE_URL="https://www.nvidia.com/en-us/agreements/enterprise-software/isaac-sim-additional-software-and-materials-license/"
readonly EXIT_CONFIG=3 EXIT_MISMATCH=4

if [[ -e "${LEGACY_APP_DIR}" ]]; then
    {
        echo "[entrypoint] ERROR: ${LEGACY_APP_DIR} is mounted: this image runs the rby1_sim package built into it"
        echo "[entrypoint]   (rby1-sim ${RBY1_SIM_VERSION:-of this image}) and never a mounted src/ of a checkout."
        echo "[entrypoint]   Start it with rby1-sim ${RBY1_SIM_VERSION:-of this image} or newer (rby1-sim run), or keep"
        echo "[entrypoint]   that checkout and start an image of its release: its README \"Supported images\" names"
        echo "[entrypoint]   them (for example repository tag v0.12.0-isaac6.2.0 runs the 0.12.0 images)."
    } >&2
    exit "${EXIT_MISMATCH}"
fi

# What a whole simulator adds to the plant's own defaults. First, so that the same flag from the user (or its opposite)
# comes later and wins. Not for the plant alone, whose caller says everything itself.
defaults=()
if [[ "${RBY1_SIM_CORE:-internal}" == internal && "${1:-}" != renderer ]]; then
    defaults+=(--udp)
    if [[ -z "${DISPLAY:-}" ]]; then
        defaults+=(--headless)
    fi
fi

# Help and --print-config start no Isaac Sim. With --kit-args, whose value may look like any flag, nothing is assumed.
only_prints=0
for argument in "$@"; do
    case "${argument}" in
        -h | --help | --print-config) only_prints=1 ;;
        --kit-args | --kit-args=*) only_prints=0; break ;;
    esac
done
if ((only_prints)); then
    exec "${PLANT}" ${defaults[@]+"${defaults[@]}"} "$@"
fi

# DEC-94: the value on the docker command line is the consent, so the image never sets it. rby1-sim run passes it on once
# it has the user's own.
if [[ "${ACCEPT_EULA:-}" != Y ]]; then
    {
        echo "[entrypoint] ERROR: Isaac Sim starts only after you accept the NVIDIA Isaac Sim Additional Software and"
        echo "[entrypoint]   Materials License: ${LICENSE_URL}"
        echo "[entrypoint]   If you accept it, add to docker run: -e ACCEPT_EULA=Y"
    } >&2
    exit "${EXIT_CONFIG}"
fi

if [[ "${1:-}" == renderer ]]; then
    exec "${PLANT}" "$@"
fi
# For this plant only, not for the whole image (rby1_sim.common.link_status).
export RBY1_LINK_STATUS_FILE=/tmp/rby1-sim/link.json
case "${RBY1_SIM_CORE:-internal}" in
    external)
        exec "${PLANT}" "$@"
        ;;
    internal) ;;
    *)
        echo "[entrypoint] ERROR: RBY1_SIM_CORE=${RBY1_SIM_CORE}: internal (default, this image's rby1 core) or external" >&2
        exit "${EXIT_CONFIG}"
        ;;
esac

exec "${PYTHON}" -m rby1_sim.container.supervisor -- "${PLANT}" "${defaults[@]}" "$@"
