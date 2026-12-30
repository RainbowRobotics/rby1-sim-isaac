# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""docker/isaac/kit_python.sh keeps a tool's exit code where Isaac Sim's python.sh reports 1 (wave 9) [오프].

A fake Isaac Sim tree stands in for /isaac-sim: its python.sh has the structure of NVIDIA's 6.2 one (environment
from setup_python_env.sh, its own arguments filtered, `$python_exe ... || error_exit`), and its Kit Python is a
script that reports what it sees and exits with the code it is asked for. The real image was checked as well
([시뮬], see the wave 9 report): the same environment and the code of every DEC-08 exit.
"""
from __future__ import annotations

import os
import shutil
import subprocess
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]
KIT_PYTHON = REPO / "docker" / "isaac" / "kit_python.sh"

FAKE_SETUP_PYTHON_ENV = """#!/bin/bash
SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
export PYTHONPATH=$PYTHONPATH:$SCRIPT_DIR/kit/python/lib
"""
FAKE_PYTHON_SH = """#!/bin/bash
set -e
error_exit() { echo "There was an error running python"; exit 1; }
SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
export CARB_APP_PATH=$SCRIPT_DIR/kit
export ISAAC_PATH=$SCRIPT_DIR
source ${SCRIPT_DIR}/setup_python_env.sh
python_exe=${PYTHONEXE:-"${SCRIPT_DIR}/kit/python/bin/python3"}
filtered_args=()
for arg in "$@"; do
    [[ "$arg" == "--no-ros-env" ]] || filtered_args+=("$arg")
done
export LD_PRELOAD=$SCRIPT_DIR/kit/libcarb.so${LD_PRELOAD:+:$LD_PRELOAD}
$python_exe "${filtered_args[@]}" $args || error_exit
"""
# Kit's Python: writes its pid, arguments and the environment python.sh set up, then exits FAKE_EXIT.
FAKE_KIT_PYTHON = """#!/bin/bash
{
    echo "pid=$$"
    echo "args=$*"
    echo "PYTHONPATH=${PYTHONPATH}"
    echo "CARB_APP_PATH=${CARB_APP_PATH}"
    echo "LD_PRELOAD=${LD_PRELOAD}"
    echo "PYTHONEXE=${PYTHONEXE-unset}"
} >"${FAKE_REPORT}"
exit "${FAKE_EXIT:-0}"
"""


def _seen(report: Path) -> dict[str, str]:
    return dict(line.split("=", 1) for line in report.read_text().splitlines())


@pytest.fixture
def isaac(tmp_path: Path) -> dict[str, str]:
    if shutil.which("bash") is None:
        pytest.skip("bash is needed")
    root = tmp_path / "isaac-sim"
    (root / "kit" / "python" / "bin").mkdir(parents=True)
    files = ((root / "python.sh", FAKE_PYTHON_SH), (root / "setup_python_env.sh", FAKE_SETUP_PYTHON_ENV),
             (root / "kit" / "python" / "bin" / "python3", FAKE_KIT_PYTHON))
    for path, text in files:
        path.write_text(text)
        path.chmod(0o755)
    return {"PATH": os.environ.get("PATH", "/usr/bin:/bin"), "ISAAC_PATH": str(root),
            "FAKE_REPORT": str(tmp_path / "report")}


def _run(env: dict[str, str], *args: str, script: Path = KIT_PYTHON) -> subprocess.Popen:
    process = subprocess.Popen(["bash", str(script), *args], env=env, stdout=subprocess.PIPE,
                               stderr=subprocess.STDOUT, text=True)
    process.communicate(timeout=30)
    return process


@pytest.mark.parametrize("code", [0, 2, 3, 4, 5, 70, 130, 143])
def test_the_tool_s_own_code_is_the_exit_code(isaac, code) -> None:
    assert _run({**isaac, "FAKE_EXIT": str(code)}, "tool.py").returncode == code


def test_python_sh_alone_reports_every_failure_as_1(isaac) -> None:
    """What the wrapper is for: the same tree through python.sh."""
    python_sh = Path(isaac["ISAAC_PATH"]) / "python.sh"
    assert _run({**isaac, "FAKE_EXIT": "4"}, "tool.py", script=python_sh).returncode == 1


def test_kit_python_gets_python_sh_s_environment_and_arguments(isaac) -> None:
    root = isaac["ISAAC_PATH"]
    process = _run(isaac, "tool.py", "--no-ros-env", "--model", "m_v1.3")
    seen = _seen(Path(isaac["FAKE_REPORT"]))
    assert seen["args"] == "tool.py --model m_v1.3"  # python.sh's own flag is still taken out by python.sh
    assert seen["PYTHONPATH"] == f":{root}/kit/python/lib"
    assert seen["CARB_APP_PATH"] == f"{root}/kit" and seen["LD_PRELOAD"] == f"{root}/kit/libcarb.so"
    # exec, no shell in between: signals (docker run's INT, docker stop's TERM) go to Python itself
    assert seen["pid"] == str(process.pid)


def test_an_exported_pythonexe_does_not_reach_python(isaac) -> None:
    """docker/run.sh exports PYTHONEXE for the plant's status shim; a python.sh started by the tool must not find
    the wrapper's function name in it."""
    assert _run({**isaac, "PYTHONEXE": "/bin/false", "FAKE_EXIT": "5"}, "tool.py").returncode == 5
    assert _seen(Path(isaac["FAKE_REPORT"]))["PYTHONEXE"] == "unset"


def test_a_python_sh_that_ignores_pythonexe_still_runs_the_tool_with_its_1(isaac) -> None:
    python_sh = Path(isaac["ISAAC_PATH"]) / "python.sh"
    python_sh.write_text(FAKE_PYTHON_SH.replace('${PYTHONEXE:-"${SCRIPT_DIR}/kit/python/bin/python3"}',
                                                '"${SCRIPT_DIR}/kit/python/bin/python3"'))
    assert _run({**isaac, "FAKE_EXIT": "4"}, "tool.py").returncode == 1
    assert _seen(Path(isaac["FAKE_REPORT"]))["args"] == "tool.py"


def test_a_host_without_isaac_sim_is_told_so(tmp_path) -> None:
    process = subprocess.run(["bash", str(KIT_PYTHON), "tool.py"], env={"PATH": os.environ.get("PATH", ""),
                             "ISAAC_PATH": str(tmp_path / "none")}, capture_output=True, text=True, check=False)
    assert process.returncode == 3 and "not found" in process.stderr


def test_the_image_ships_it_next_to_the_entry_point() -> None:
    dockerfile = (REPO / "docker" / "isaac.Dockerfile").read_text(encoding="utf-8")
    assert "docker/isaac/kit_python.sh" in dockerfile and "/out/opt/rby1/sim/bin/" in dockerfile
    assert os.access(KIT_PYTHON, os.X_OK)


@pytest.mark.parametrize("script", ["tools/golden/harness.sh", "tools/acceptance/plant_replay.sh"])
def test_the_tools_run_their_scripts_under_it(script: str) -> None:
    """The P0 harness and the acceptance replay start Isaac Sim images (0.12.0 ones too) with this checkout's copy."""
    text = (REPO / script).read_text(encoding="utf-8")
    assert "docker/isaac" in text and "kit_python.sh" in text
    assert "/isaac-sim/python.sh /opt" not in text and "--entrypoint /isaac-sim/python.sh" not in text
