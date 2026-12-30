# shellcheck shell=bash
# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
#
# Shared by docker/run.sh and docker/run_sdk.sh. Sourced, never run on its own. Bash 3.2 syntax (macOS /bin/bash).

# The first Python on PATH that can run rby1-sim: 3.10 or newer with a TOML reader (built in from 3.11 on). A
# virtual environment that is active comes first on PATH, so its Python is found first.
_launch_find_python() {
    local candidate
    for candidate in python3 python3.14 python3.13 python3.12 python3.11 python3.10; do
        if "${candidate}" - >/dev/null 2>&1 <<'PYTHON'; then
import sys
sys.path = [entry for entry in sys.path if entry]
if sys.version_info < (3, 10):
    sys.exit(1)
if sys.version_info < (3, 11):
    import tomli
PYTHON
            echo "${candidate}"
            return 0
        fi
    done
    return 1
}

# Not `python -m`: that searches the caller's directory first, so a json.py or another checkout's rby1_sim there would
# run instead. The empty entry is that directory (PYTHONSAFEPATH does the same, but only from Python 3.11 on).
_LAUNCH_MAIN='import sys
sys.path = [entry for entry in sys.path if entry]
from rby1_sim.cli.launch_scripts import main
sys.exit(main())'

# Replaces this shell with rby1-sim, so that Ctrl-C, TERM and the exit code are its own.
launch_exec() {  # SCRIPT_NAME CHECKOUT ARGS...
    local script=$1 checkout=$2 python
    shift 2
    if ! python="$(_launch_find_python)"; then
        echo "[${script}] ERROR: rby1-sim needs Python 3.11 or newer, or Python 3.10 with the package tomli" \
            "(python3 -m pip install tomli)." >&2
        exit 3  # DEC-08: the host's environment
    fi
    PYTHONPATH="${checkout}/src${PYTHONPATH:+:${PYTHONPATH}}" \
        exec "${python}" -c "${_LAUNCH_MAIN}" "${script}" "$@"
}
