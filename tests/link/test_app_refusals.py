# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""What P3.03 removed from the plant is refused by name, before Isaac Sim starts.

Standalone mode (no rby1 core, DEC-22) is a usage error (exit 2) that points to examples/demo_trajectory.py;
``--plant-protocol legacy`` is a mismatch (exit 4, DEC-05): the torque plant has no Python servo to serve it.
"""
from __future__ import annotations

import os
import subprocess
import sys
import textwrap
from pathlib import Path

import pytest

from rby1_sim.common.errors import ExitCode

REPO = Path(__file__).resolve().parents[2]
SRC = REPO / "src"


def run_simulation(*argv: str) -> subprocess.CompletedProcess[str]:
    env = {key: value for key, value in os.environ.items() if not key.startswith(("RBY1_", "ROBOT_MODEL_"))}
    return subprocess.run([sys.executable, str(SRC / "simulation.py"), *argv], capture_output=True, text=True,
                          env={**env, "PYTHONPATH": str(SRC)}, check=False, timeout=60)


@pytest.mark.parametrize("argv", [("--headless",), ("--headless", "--model", "a"), ()])
def test_standalone_mode_is_a_usage_error_naming_the_demo(argv: tuple[str, ...]) -> None:
    result = run_simulation(*argv)
    assert result.returncode == ExitCode.USAGE, result.stderr
    assert "standalone mode" in result.stderr and "examples/demo_trajectory.py" in result.stderr
    assert "Traceback" not in result.stderr


def test_the_demo_named_by_the_error_exists() -> None:
    assert (REPO / "examples" / "demo_trajectory.py").is_file()


def test_legacy_plant_protocol_is_a_mismatch() -> None:
    result = run_simulation("--headless", "--udp", "--plant-protocol", "legacy")
    assert result.returncode == ExitCode.MISMATCH, result.stderr
    assert "--plant-protocol legacy" in result.stderr and "docs/ROLLBACK.md" in result.stderr
    assert "Traceback" not in result.stderr


_SCRIPT = textwrap.dedent(
    """
    import sys

    sys.path[:0] = [sys.argv[1], sys.argv[2]]
    import isaac_stubs
    isaac_stubs.install()
    from rby1_sim.common.errors import MismatchError, UsageError
    from rby1_sim.isaac import app

    for kwargs, expected in (({"use_udp": False}, UsageError), ({"plant_protocol": "legacy"}, MismatchError)):
        try:
            app.Simulation(None, **kwargs)
        except expected as error:
            # int(): str() of an IntEnum member is its name before Python 3.11.
            print(type(error).__name__, int(error.exit_code))
        else:
            raise AssertionError(f"Simulation(**{kwargs}) started")
    """
)


def test_code_that_builds_a_simulation_itself_gets_the_same_refusals() -> None:
    result = subprocess.run([sys.executable, "-c", _SCRIPT, str(SRC), str(REPO / "tests")], capture_output=True,
                            text=True, check=False, timeout=60)
    assert result.returncode == 0, result.stderr[-3000:]
    assert result.stdout.split() == ["UsageError", "2", "MismatchError", "4"]
