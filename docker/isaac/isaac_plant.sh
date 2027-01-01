#!/bin/bash
# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
#
# Runs the Isaac Sim plant of the image (`python -m rby1_sim.isaac`) under Isaac Sim's python.sh and exits with the
# plant's own code (DEC-08). Started by entrypoint.sh: as PID 1, or below the supervisor.
#
# python.sh ends with `$python_exe ... || error_exit`, which turns every failure into exit 1. It runs $PYTHONEXE
# instead of Kit's Python when that is set, so the plant runs under kit_python_status.sh, which writes its status
# to a file this script reads after python.sh has returned. That keeps NVIDIA's environment setup in python.sh (no
# copy of it here) and the plant's code: 3 configuration, 4 mismatch, 5 Core lost, 70 internal.
set -u

BIN_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
readonly BIN_DIR
readonly ISAAC_PYTHON_SH="${ISAAC_PATH:-/isaac-sim}/python.sh"
readonly STATUS_SHIM="${BIN_DIR}/kit_python_status.sh"
readonly EXIT_INTERNAL=70

status_file="$(mktemp "${TMPDIR:-/tmp}/rby1-sim-status.XXXXXX")" || {
    echo "[isaac_plant] ERROR: cannot create a status file in ${TMPDIR:-/tmp}" >&2
    exit "${EXIT_INTERNAL}"
}
trap 'rm -f -- "${status_file}"' EXIT

# PID 1 gets no default signal handling, so TERM (docker stop) and INT (Ctrl-C) are forwarded. The plant runs in
# its own process group (setsid) and the signal goes to the whole group, so it reaches the plant whatever python.sh
# does with it. python.sh dies of it; the status shim outlives it (it ignores the signal until the plant has
# exited) and records the plant's code, which this script waits for. docker stop's own timeout still bounds the
# wait.
child=""
signalled=0
# shellcheck disable=SC2329  # run by the INT and TERM traps
forward() {
    signalled=1
    [[ -z "${child}" ]] || kill "-$1" -- "-${child}" 2>/dev/null
}
trap 'forward TERM' TERM
trap 'forward INT' INT

# python.sh splits $PYTHONEXE into words: the interpreter (bash) and the shim.
# A non-interactive bash starts its background jobs with INT and QUIT ignored, and an ignored signal stays ignored
# through every exec down to the plant (bash cannot trap it, Python then installs no KeyboardInterrupt), so the
# forwarded INT would do nothing: --default-signal (coreutils >= 8.31) gives the plant the default handling back.
setsid env --default-signal=INT,QUIT PYTHONEXE="/bin/bash ${STATUS_SHIM}" RBY1_ENTRY_STATUS_FILE="${status_file}" \
    "${ISAAC_PYTHON_SH}" -m rby1_sim.isaac "$@" &
child=$!
# wait returns early (status > 128) when a trapped signal arrives; wait again until python.sh has exited.
while :; do
    wait "${child}"
    status=$?
    kill -0 "${child}" 2>/dev/null || break
done
# After a forwarded signal python.sh is gone at once; the plant and the shim finish in their own time.
if ((signalled)); then
    while kill -0 -- "-${child}" 2>/dev/null; do
        sleep 0.1
    done
fi

recorded="$(head -n 1 -- "${status_file}" 2>/dev/null)"
if [[ "${recorded}" =~ ^[0-9]+$ ]]; then
    status=${recorded}
fi
exit "${status}"
