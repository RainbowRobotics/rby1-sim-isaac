#!/bin/bash
# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
#
# $PYTHONEXE of the image entry point (entrypoint.sh): runs Kit's Python and writes its exit status to
# RBY1_ENTRY_STATUS_FILE, because python.sh, which runs this, reports any failure as 1.

kit_python="${ISAAC_PATH:-/isaac-sim}/kit/python/bin/python3"
status_file="${RBY1_ENTRY_STATUS_FILE:-}"
# A python.sh started from inside the plant must run Kit's Python and must not overwrite the plant's status.
unset PYTHONEXE RBY1_ENTRY_STATUS_FILE

# The entry point sends TERM and INT to the whole process group. Kit's Python gets them with the default handling
# (TERM ends it, INT raises KeyboardInterrupt) unless the plant installs a handler; this shell must live on to
# record the code the plant exits with (a trapped signal waits until the foreground command is done).
trap ':' TERM INT
"${kit_python}" "$@"
status=$?
if [[ -n "${status_file}" ]]; then
    printf '%s\n' "${status}" >"${status_file}" 2>/dev/null || true
fi
exit "${status}"
