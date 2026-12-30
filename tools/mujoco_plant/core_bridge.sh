#!/usr/bin/env bash
# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
#
# Developer check of the MuJoCo torque plant (P4.03, [sim]) against the rby1 Core of a Core image (P2 or newer, in
# isaac torque mode). Builds the check image (core_bridge.Dockerfile) from CORE_IMAGE and runs Core, the plant and
# an rby1-sdk client in ONE container on an internal Docker network with no published port: Core keeps its default
# ports (gRPC 50051, UDP 5005/5006) inside the container, so nothing binds or reaches the host's (DEC-18).
#
#   core_bridge.sh CORE_IMAGE OUT_DIR [core_bridge_check.py options]
#   core_bridge.sh CORE_IMAGE OUT_DIR --pytest [pytest arguments]   # the MuJoCo plant tests in the same image
#
# The image's robot model comes from the Core image labels. This checkout is mounted read-only. The check writes
# OUT_DIR/summary.json, plant.json, plant.log and core.log; exit 0 when it passes.
set -euo pipefail

if [[ $# -lt 2 ]]; then
    sed -n '9,13p' "${BASH_SOURCE[0]}" >&2
    exit 2
fi
readonly CORE_IMAGE=$1 OUT_DIR=$2
shift 2
REPO_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
readonly REPO_DIR NETWORK=rby1-mujoco-bridge

label() { docker image inspect --format "{{ index .Config.Labels \"com.rainbow-robotics.rby1.$1\" }}" "$CORE_IMAGE"; }
robot=$(label robot) version=$(label model_version) commit=$(label core.commit)
if [[ -z "$robot" ]]; then
    echo "core_bridge: $CORE_IMAGE has no rby1 robot label; use a Core image built by the simulator image recipe" >&2
    exit 3
fi
readonly TAG="rby1-sim-mujoco-bridge:${commit:0:7}-${robot}_v${version}"

context=$(mktemp -d)
trap 'rm -rf "$context"' EXIT
docker build --pull=false -f "${REPO_DIR}/tools/mujoco_plant/core_bridge.Dockerfile" \
    --build-arg CORE_IMAGE="$CORE_IMAGE" --build-arg ROBOT_MODEL_NAME="$robot" \
    --build-arg ROBOT_MODEL_VERSION="$version" -t "$TAG" "$context" >&2

docker network inspect "$NETWORK" >/dev/null 2>&1 || docker network create --internal "$NETWORK" >/dev/null
mkdir -p "$OUT_DIR"
run=(docker run --rm --name "rby1-mujoco-bridge-$$" --network "$NETWORK" --ulimit rtprio=10
     --user "$(id -u):$(id -g)" -e HOME=/tmp -e RBY1_HOME=/tmp/rby1
     -v "${REPO_DIR}:/opt/rby1/sim:ro" -v "$(cd "$OUT_DIR" && pwd):/out" "$TAG")
if [[ "${1:-}" == "--pytest" ]]; then
    shift
    exec "${run[@]}" python3 -m pytest -p no:cacheprovider "$@"
fi
exec "${run[@]}" python3 /opt/rby1/sim/tools/mujoco_plant/core_bridge_check.py --out /out "$@"
