#!/usr/bin/env bash
# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
#
# Run torque_replay_plant.py in an engine image (P3.16 a/b): one container, one plant process, one sequence.
#
#   tools/acceptance/plant_replay.sh IMAGE MODEL IN.npz OUT.npz [torque_replay_plant.py options...]
#
# The container joins a private bridge network without published ports (Isaac Sim fetches its default ground plane,
# so --network none does not work) and talks to the scripted Core on its own loopback: nothing binds a host port.
# IN.npz and OUT.npz must be in the same directory, which is mounted at /data; this checkout's tools/ is mounted
# read-only. The NVIDIA EULA needs explicit consent (DEC-45): P3A_ACCEPT_NVIDIA_EULA=1.
#
# Environment:
#   P3A_NETWORK       bridge network (default rby1-p3acc; created when missing, labelled, never removed here)
#   P3A_CACHE_PREFIX  named cache volumes <prefix>-{cache,compute-cache,kit-cache,ov-data} (default rby1-p3acc-cache);
#                     copy warm caches into them first, a cold start compiles shaders for minutes
#   P3A_GPU_LOCK      flock file held for the container's lifetime (default: none; read access is enough)
#
# Exit codes: the tool's (0 ok, 3 output not written, 4 the plant went to FAULT or its HELLO was refused, 70 an
# error while stepping, 130 Ctrl-C), 2 usage, 3 environment (a GPU lock file that cannot be opened, an image that is
# not present locally: it is never pulled, and a run that exits 0 without writing OUT.npz: nothing to compare). The
# tool runs under this checkout's docker/isaac/kit_python.sh, not Isaac Sim's python.sh, which reports every failure
# as 1; Ctrl-C reaches it through docker run (the tool writes the states so far, closes Kit and exits 130).
set -euo pipefail

usage() { sed -n '6,24p' "$0" | sed 's/^# \{0,1\}//'; exit 2; }
[[ $# -ge 4 ]] || usage
image=$1 model=$2 input=$3 output=$4
shift 4
tools_dir=$(cd "$(dirname "$0")/.." && pwd)
kit_python=$(cd "$tools_dir/../docker/isaac" && pwd)/kit_python.sh
[[ -r $kit_python ]] || { echo "plant_replay: $kit_python not found (run from a checkout)" >&2; exit 3; }
data_dir=$(cd "$(dirname "$input")" && pwd)
[[ $(cd "$(dirname "$output")" && pwd) == "$data_dir" ]] || { echo "plant_replay: IN and OUT must share a directory" >&2; exit 2; }
[[ ${P3A_ACCEPT_NVIDIA_EULA:-0} == 1 ]] || { echo "plant_replay: set P3A_ACCEPT_NVIDIA_EULA=1 to accept the NVIDIA Isaac Sim license (DEC-45)" >&2; exit 3; }
docker image inspect "$image" >/dev/null 2>&1 || { echo "plant_replay: image $image is not present locally (never pulled)" >&2; exit 3; }
network=${P3A_NETWORK:-rby1-p3acc}
prefix=${P3A_CACHE_PREFIX:-rby1-p3acc-cache}
docker network inspect "$network" >/dev/null 2>&1 \
  || docker network create --driver bridge --label com.rainbow-robotics.rby1.acceptance=p3 "$network" >/dev/null

# --pull never: a missing local tag must fail, not fetch another image into the acceptance replay.
run=(docker run --rm --pull never --name "rby1-p3acc-replay-$$" --gpus all --network "$network" --shm-size 2g
     --env ACCEPT_EULA=Y --env PRIVACY_CONSENT=N --env OMNI_TELEMETRY_DISABLE_ANONYMOUS_DATA=1
     --env PYTHONUNBUFFERED=1
     --mount "type=volume,src=${prefix}-cache,dst=/isaac-sim/.cache"
     --mount "type=volume,src=${prefix}-compute-cache,dst=/isaac-sim/.nv/ComputeCache"
     --mount "type=volume,src=${prefix}-kit-cache,dst=/isaac-sim/kit/cache"
     --mount "type=volume,src=${prefix}-ov-data,dst=/isaac-sim/.local/share/ov/data"
     --mount "type=bind,src=${tools_dir},dst=/acceptance,readonly"
     --mount "type=bind,src=${data_dir},dst=/data"
     --mount "type=bind,src=${kit_python},dst=/opt/rby1-tools/kit_python.sh,readonly"
     --entrypoint /opt/rby1-tools/kit_python.sh "$image"
     /acceptance/acceptance/torque_replay_plant.py --model "$model"
     --input "/data/$(basename "$input")" --out "/data/$(basename "$output")" "$@")
if [[ -n ${P3A_GPU_LOCK:-} ]]; then
  # Held by this shell's descriptor (docker run inherits it), not by a flock process around docker run: Ctrl-C
  # reaches the whole foreground group, and flock, which has no handler, would die at once and take this script
  # with it while the container is still writing its states. Opened read-only and created only when missing, as
  # flock(1) does: a shared lock file may be read-only or another user's.
  [[ -e $P3A_GPU_LOCK ]] || { : >>"$P3A_GPU_LOCK"; } 2>/dev/null || true
  if ! { exec 9<"$P3A_GPU_LOCK"; } 2>/dev/null; then
    echo "plant_replay: cannot open the GPU lock file $P3A_GPU_LOCK (P3A_GPU_LOCK)" >&2
    exit 3
  fi
  flock 9
fi
# An output left by an earlier run must not pass for this one's.
rm -f -- "$output"
status=0
"${run[@]}" || status=$?
if [[ $status -eq 0 && ! -s $output ]]; then
  echo "plant_replay: the replay exited 0 but left no output $output (is $data_dir writable by the image's user?)" >&2
  exit 3
fi
exit "$status"
