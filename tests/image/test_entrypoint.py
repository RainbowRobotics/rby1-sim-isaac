# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The image entry point keeps the plant's exit code and refuses legacy invocations (P3.06) [오프].

A fake Isaac Sim tree stands in for /isaac-sim: its python.sh ends with `$python_exe ... || error_exit` like
NVIDIA's, and its Kit Python is a script that exits with the code it is asked for.
"""
from __future__ import annotations

import os
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]
ENTRYPOINT = REPO / "docker" / "isaac" / "entrypoint.sh"
SHIM = REPO / "docker" / "isaac" / "kit_python_status.sh"
LEGACY = REPO / "docker" / "isaac" / "legacy_entrypoint.sh"

# The tail of Isaac Sim 6.2's python.sh that loses the code.
FAKE_PYTHON_SH = """#!/bin/bash
set -e
error_exit() { echo "There was an error running python"; exit 1; }
SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
python_exe=${PYTHONEXE:-"${SCRIPT_DIR}/kit/python/bin/python3"}
$python_exe "$@" || error_exit
"""
# Kit's Python: records its arguments, exits FAKE_EXIT, waits for TERM with FAKE_WAIT_TERM, or runs a real Python
# that waits for Ctrl-C with FAKE_WAIT_INT.
FAKE_KIT_PYTHON = """#!/bin/bash
printf '%s\\n' "$@" >"${FAKE_ARGS_FILE}"
if [[ -n "${FAKE_WAIT_INT:-}" ]]; then
    exec "${FAKE_PYTHON3}" -c "${FAKE_INT_PLANT}"
fi
if [[ -n "${FAKE_WAIT_TERM:-}" ]]; then
    trap 'echo term >"${FAKE_WAIT_TERM}"; exit 0' TERM
    touch "${FAKE_WAIT_TERM}.ready"
    while :; do sleep 0.05; done
fi
exit "${FAKE_EXIT:-0}"
"""

# The plant under Python's default signal handling: Ctrl-C is a KeyboardInterrupt only if INT was not ignored when
# Python started. It records that disposition and exits 42 on KeyboardInterrupt.
FAKE_INT_PLANT = """
import os, pathlib, signal, time
marker = pathlib.Path(os.environ["FAKE_WAIT_INT"])
pathlib.Path(f"{marker}.ready").write_text(str(signal.getsignal(signal.SIGINT) is signal.SIG_IGN))
try:
    time.sleep(10)
except KeyboardInterrupt:
    marker.write_text("int")
    raise SystemExit(42)
raise SystemExit(9)
"""


def _env_restores_default_signals() -> bool:
    return subprocess.run(["env", "--default-signal=INT", "true"], capture_output=True, check=False).returncode == 0


@pytest.fixture
def isaac(tmp_path: Path) -> dict[str, str]:
    if shutil.which("bash") is None or shutil.which("setsid") is None:
        pytest.skip("bash and setsid are needed")
    if not _env_restores_default_signals():
        pytest.skip("env --default-signal (GNU coreutils >= 8.31, as in the image) is needed")
    root = tmp_path / "isaac-sim"
    (root / "kit" / "python" / "bin").mkdir(parents=True)
    for path, text in ((root / "python.sh", FAKE_PYTHON_SH), (root / "kit/python/bin/python3", FAKE_KIT_PYTHON)):
        path.write_text(text)
        path.chmod(0o755)
    # The entry point runs the shim from its image path; the test copy of the entry point points at the checkout.
    entry = tmp_path / "entrypoint.sh"
    entry.write_text(ENTRYPOINT.read_text().replace("/opt/rby1/sim/bin/kit_python_status.sh", str(SHIM)))
    entry.chmod(0o755)
    env = {
        "PATH": os.environ.get("PATH", "/usr/bin:/bin"),
        "ISAAC_PATH": str(root),
        "TMPDIR": str(tmp_path),
        "RBY1_LEGACY_APP_DIR": str(tmp_path / "no-legacy-mount"),
        "FAKE_ARGS_FILE": str(tmp_path / "args"),
        "RBY1_SIM_VERSION": "1.2.3",
        "ENTRY": str(entry),
        "FAKE_PYTHON3": sys.executable,
        "FAKE_INT_PLANT": FAKE_INT_PLANT,
    }
    return env


def run(env: dict[str, str], *args: str, **extra: str) -> subprocess.CompletedProcess:
    return subprocess.run([env["ENTRY"], *args], env={**env, **extra}, capture_output=True, text=True, timeout=30)


@pytest.mark.parametrize("code", [0, 2, 3, 4, 5, 70])
def test_the_plant_exit_code_survives_python_sh(isaac: dict[str, str], code: int) -> None:
    result = run(isaac, "--udp", "--model", "m_v1.3", FAKE_EXIT=str(code))
    assert result.returncode == code
    assert Path(isaac["FAKE_ARGS_FILE"]).read_text().split() == ["-m", "rby1_sim.isaac", "--udp", "--model", "m_v1.3"]


def test_the_status_file_is_removed(isaac: dict[str, str]) -> None:
    run(isaac, FAKE_EXIT="3")
    assert not list(Path(isaac["TMPDIR"]).glob("rby1-sim-status.*"))


def test_a_mounted_legacy_src_is_refused_without_starting_python(isaac: dict[str, str], tmp_path: Path) -> None:
    (tmp_path / "app").mkdir()
    result = run(isaac, "--udp", RBY1_LEGACY_APP_DIR=str(tmp_path / "app"))
    assert result.returncode == 4
    assert "rby1-sim 1.2.3 or newer" in result.stderr and "v0.12.0-isaac6.2.0" in result.stderr
    assert not Path(isaac["FAKE_ARGS_FILE"]).exists()


def test_the_legacy_entry_point_says_what_replaced_it() -> None:
    result = subprocess.run(["bash", str(LEGACY), "--udp"], capture_output=True, text=True, timeout=30,
                            env={"PATH": os.environ.get("PATH", "/usr/bin:/bin"), "RBY1_SIM_VERSION": "1.2.3"})
    assert result.returncode == 4
    assert "rby1-sim 1.2.3" in result.stderr and "/opt/rby1/core/app/app_main" in result.stderr


def test_a_nested_python_sh_does_not_overwrite_the_plant_status(tmp_path: Path, isaac: dict[str, str]) -> None:
    status = tmp_path / "status"
    env = {**isaac, "PYTHONEXE": "ignored", "RBY1_ENTRY_STATUS_FILE": str(status), "FAKE_EXIT": "5"}
    # The fake Kit Python sees neither variable, so a python.sh it starts would run Kit's Python and report nothing.
    probe = Path(isaac["ISAAC_PATH"]) / "kit/python/bin/python3"
    probe.write_text("#!/bin/bash\nenv >\"${FAKE_ARGS_FILE}\"\nexit 5\n")
    result = subprocess.run(["bash", str(SHIM)], env=env, capture_output=True, text=True, timeout=30)
    assert result.returncode == 5 and status.read_text().strip() == "5"
    seen = Path(isaac["FAKE_ARGS_FILE"]).read_text()
    assert "PYTHONEXE=" not in seen and "RBY1_ENTRY_STATUS_FILE=" not in seen


def _start_and_wait_until_ready(isaac: dict[str, str], marker: Path, mode: str) -> subprocess.Popen:
    process = subprocess.Popen([isaac["ENTRY"]], env={**isaac, mode: str(marker)},
                               stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    deadline = time.monotonic() + 10
    while not Path(f"{marker}.ready").exists():
        assert time.monotonic() < deadline and process.poll() is None
        time.sleep(0.05)
    return process


def test_term_reaches_the_plant(isaac: dict[str, str], tmp_path: Path) -> None:
    marker = tmp_path / "term"
    process = _start_and_wait_until_ready(isaac, marker, "FAKE_WAIT_TERM")
    process.send_signal(signal.SIGTERM)
    assert process.wait(timeout=10) == 0  # the plant handled TERM and exited 0, which the entry point reports
    assert marker.read_text().strip() == "term"


def test_ctrl_c_reaches_the_plant_as_a_keyboard_interrupt(isaac: dict[str, str], tmp_path: Path) -> None:
    marker = tmp_path / "int"
    process = _start_and_wait_until_ready(isaac, marker, "FAKE_WAIT_INT")
    # The plant is a background job of the entry point's non-interactive bash, which would start it with INT ignored.
    assert Path(f"{marker}.ready").read_text() == "False"
    process.send_signal(signal.SIGINT)
    assert process.wait(timeout=10) == 42  # the plant's own code after its KeyboardInterrupt
    assert marker.read_text() == "int"
