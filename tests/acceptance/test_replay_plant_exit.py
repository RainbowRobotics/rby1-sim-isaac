# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""torque_replay_plant.py's exit codes and output (wave 8): a write failure or an error while stepping is never
exit 0, and the code reaches the process through Kit's close(), which ends it."""
from __future__ import annotations

import json
import os
import subprocess
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

import torque_replay_plant as plant

TOOLS = Path(__file__).resolve().parents[2] / "tools" / "acceptance"


def _states(count: int, dof: int = 3) -> list[SimpleNamespace]:
    return [SimpleNamespace(t=float(k), position=[k] * dof, velocity=[0.0] * dof, torque=[1.0] * dof, status=0)
            for k in range(count)]


def test_the_replay_is_written_under_exactly_the_given_name(tmp_path) -> None:
    out = tmp_path / "replay.out"  # np.savez alone would write replay.out.npz
    assert plant.write_replay(out, _states(4), {"rows": 3}) is None
    assert sorted(p.name for p in tmp_path.iterdir()) == ["replay.out"]
    with np.load(out) as loaded:
        assert loaded["q"].shape == (4, 3) and json.loads(str(loaded["meta"])) == {"rows": 3}


@pytest.mark.skipif(os.geteuid() == 0, reason="root writes into a read-only directory")
def test_an_unwritable_output_is_reported_and_leaves_nothing(tmp_path) -> None:
    locked = tmp_path / "locked"
    locked.mkdir()
    locked.chmod(0o500)  # the container user (uid 1234) on a host directory it does not own
    try:
        error = plant.write_replay(locked / "out.npz", _states(2), {})
        assert error is not None and "cannot write" in error
        assert list(locked.iterdir()) == []
    finally:
        locked.chmod(0o700)


@pytest.mark.parametrize("failure, write_error, fault, refused, code", [
    (None, None, False, None, 0),
    (None, None, True, None, 4),
    (None, None, False, "HELLO not accepted (MODEL)", 4),
    (None, "cannot write", False, None, 3),
    (None, "cannot write", True, None, 3),  # no output, nothing to judge: the missing file says more
    (70, None, False, None, 70),
    (70, "cannot write", True, "x", 70),
])
def test_exit_code_precedence(failure, write_error, fault, refused, code) -> None:
    assert plant.replay_exit_code(failure=failure, write_error=write_error, fault=fault, refused=refused) == code


def _raises(error: BaseException):
    def step() -> None:
        raise error
    return step


@pytest.mark.parametrize("error, code", [
    (KeyboardInterrupt(), 130),  # Ctrl-C on a manual replay
    (SystemExit(2), 2),
    (SystemExit(0), 70),  # still broke the sequence off
    (SystemExit("message"), 70),
    (RuntimeError("PhysX"), 70),
])
def test_anything_that_breaks_the_stepping_off_is_caught_and_named(error, code) -> None:
    """The caller writes the output and closes Kit only if the guard returns, Ctrl-C included (the old finally)."""
    broken = plant.guard_stepping(_raises(error))
    assert broken == (code, f"{type(error).__name__} while stepping (traceback above)")


def test_ctrl_c_replaces_kits_handler_and_asks_the_loop_to_stop() -> None:
    """SimulationApp's SIGINT handler ends the process with 0 at once, and Kit swallows a KeyboardInterrupt raised in
    its callbacks (seen in simulation): the tool polls a flag instead. A second Ctrl-C exits at once with 130."""
    import signal

    def kit_handler(number, frame):  # stands in for SimulationApp's handler
        raise AssertionError("Kit's handler must not run")

    exits: list[int] = []
    previous = signal.signal(signal.SIGINT, kit_handler)
    try:
        ctrl_c = plant.CtrlC(hard_exit=exits.append)
        ctrl_c.install()
        signal.raise_signal(signal.SIGINT)
        assert ctrl_c.requested and exits == []
        signal.raise_signal(signal.SIGINT)
        assert exits == [130]
    finally:
        signal.signal(signal.SIGINT, previous)


def test_a_stepping_that_stopped_for_ctrl_c_exits_130() -> None:
    assert plant.guard_stepping(lambda: None, lambda: True) == \
        (130, "SIGINT (Ctrl-C) while stepping; the states before it are kept")
    # an exception says more than the Ctrl-C it may have followed
    assert plant.guard_stepping(_raises(RuntimeError("x")), lambda: True)[0] == 70


def test_a_normal_stepping_is_not_a_failure() -> None:
    ran = []
    assert plant.guard_stepping(lambda: ran.append(1)) is None and ran == [1]


def test_an_interrupted_replay_exits_with_its_code_whatever_else_happened() -> None:
    assert plant.replay_exit_code(failure=130, write_error=None, fault=True, refused=None) == 130


def test_close_hands_the_code_to_kit() -> None:
    seen = []

    class FastShutdownApp:
        def close(self, exit_code: int = 0) -> None:
            seen.append(exit_code)

    class OldApp:
        def close(self) -> None:
            seen.append("closed")

    plant.close_app(FastShutdownApp(), 3)
    plant.close_app(OldApp(), 3)
    assert seen == [3, "closed"]


def _fake_docker(tmp_path: Path, script: str) -> dict[str, str]:
    """A docker on PATH that answers image inspect and runs ``script`` for docker run."""
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir(parents=True)
    docker = bin_dir / "docker"
    docker.write_text("#!/usr/bin/env bash\n"
                      'case "$1" in image|network) exit 0 ;; run) ' + script + " ;; esac\n")
    docker.chmod(0o755)
    return {**os.environ, "PATH": f"{bin_dir}:{os.environ['PATH']}", "P3A_ACCEPT_NVIDIA_EULA": "1"}


def _replay_sh(tmp_path: Path, env: dict[str, str]) -> subprocess.CompletedProcess:
    data = tmp_path / "data"
    data.mkdir(exist_ok=True)
    (data / "in.npz").write_bytes(b"x")
    return subprocess.run(["bash", str(TOOLS / "plant_replay.sh"), "engine:local", "m_v1.3", str(data / "in.npz"),
                           str(data / "out.npz")], capture_output=True, text=True, env=env, check=False)


def test_plant_replay_sh_fails_when_the_tool_left_no_output(tmp_path) -> None:
    result = _replay_sh(tmp_path, _fake_docker(tmp_path, "exit 0"))
    assert result.returncode == 3, result.stderr
    assert "no output" in result.stderr


def test_plant_replay_sh_passes_the_tool_code_and_accepts_its_output(tmp_path) -> None:
    out = tmp_path / "data" / "out.npz"
    ok = _replay_sh(tmp_path, _fake_docker(tmp_path, f"echo replay > {out}; exit 0"))
    assert ok.returncode == 0, ok.stderr
    out.unlink()
    fault = _replay_sh(tmp_path, _fake_docker(tmp_path / "f", f"echo replay > {out}; exit 4"))
    assert fault.returncode == 4


def test_plant_replay_sh_does_not_take_an_old_output_for_this_run(tmp_path) -> None:
    data = tmp_path / "data"
    data.mkdir()
    (data / "out.npz").write_bytes(b"from an earlier run")
    result = _replay_sh(tmp_path, _fake_docker(tmp_path, "exit 0"))
    assert result.returncode == 3, result.stderr


# --- wave 9: the code survives the engine image's python.sh, the GPU lock and a Ctrl-C of the terminal ---

def test_plant_replay_sh_runs_the_tool_under_kit_python_not_python_sh(tmp_path) -> None:
    """Isaac Sim's python.sh reports every failure as 1; the checkout's kit_python.sh is mounted and run instead."""
    args = tmp_path / "args"
    out = tmp_path / "data" / "out.npz"
    result = _replay_sh(tmp_path, _fake_docker(tmp_path, f"printf '%s\\n' \"$@\" > {args}; echo r > {out}; exit 0"))
    assert result.returncode == 0, result.stderr
    argv = args.read_text().splitlines()
    kit_python = TOOLS.parents[1] / "docker" / "isaac" / "kit_python.sh"
    assert f"type=bind,src={kit_python},dst=/opt/rby1-tools/kit_python.sh,readonly" in argv
    assert argv[argv.index("--entrypoint") + 1] == "/opt/rby1-tools/kit_python.sh"
    assert "/isaac-sim/python.sh" not in argv


def test_plant_replay_sh_holds_the_gpu_lock_while_the_container_runs(tmp_path) -> None:
    lock = tmp_path / "gpu.lock"
    seen = tmp_path / "seen"
    out = tmp_path / "data" / "out.npz"
    env = {**_fake_docker(tmp_path, f"flock -n {lock} true && echo free > {seen} || echo held > {seen}; "
                                    f"echo r > {out}; exit 0"), "P3A_GPU_LOCK": str(lock)}
    result = _replay_sh(tmp_path, env)
    assert result.returncode == 0, result.stderr
    assert seen.read_text().strip() == "held"


def test_plant_replay_sh_takes_a_read_only_gpu_lock_as_flock_1_does(tmp_path) -> None:
    """A shared lock file may be read-only or another user's: the script needs read access only (root ignores the
    mode, so there this shows that the lock is still held)."""
    lock = tmp_path / "gpu.lock"
    lock.write_bytes(b"")
    lock.chmod(0o444)
    seen = tmp_path / "seen"
    out = tmp_path / "data" / "out.npz"
    env = {**_fake_docker(tmp_path, f"flock -n {lock} true && echo free > {seen} || echo held > {seen}; "
                                    f"echo r > {out}; exit 0"), "P3A_GPU_LOCK": str(lock)}
    result = _replay_sh(tmp_path, env)
    assert result.returncode == 0, result.stderr
    assert seen.read_text().strip() == "held"


def test_plant_replay_sh_creates_a_missing_gpu_lock(tmp_path) -> None:
    lock = tmp_path / "gpu.lock"
    out = tmp_path / "data" / "out.npz"
    result = _replay_sh(tmp_path, {**_fake_docker(tmp_path, f"echo r > {out}; exit 0"), "P3A_GPU_LOCK": str(lock)})
    assert result.returncode == 0, result.stderr
    assert lock.exists()


def test_a_gpu_lock_that_cannot_be_opened_is_an_environment_error(tmp_path) -> None:
    ran = tmp_path / "ran"
    env = {**_fake_docker(tmp_path, f"touch {ran}; exit 0"), "P3A_GPU_LOCK": str(tmp_path / "missing" / "gpu.lock")}
    result = _replay_sh(tmp_path, env)
    assert result.returncode == 3, result.stderr
    assert "cannot open the GPU lock file" in result.stderr
    assert not ran.exists()


def test_ctrl_c_of_the_terminal_ends_plant_replay_sh_with_the_tool_s_130_after_it_wrote(tmp_path) -> None:
    """A terminal's Ctrl-C reaches the whole foreground group. docker run passes it to the tool, which writes the
    states so far and exits 130; plant_replay.sh must wait for that, with or without the GPU lock (a flock process
    around docker run would die of the INT at once and end the script while the container still writes)."""
    import signal
    import time

    out = tmp_path / "data" / "out.npz"
    ready = tmp_path / "ready"
    script = (f"trap 'echo partial > {out}; exit 130' INT; touch {ready}; "
              "for _ in $(seq 100); do sleep 0.1; done; exit 9")
    env = {**_fake_docker(tmp_path, script), "P3A_GPU_LOCK": str(tmp_path / "gpu.lock")}
    data = tmp_path / "data"
    data.mkdir(exist_ok=True)
    (data / "in.npz").write_bytes(b"x")
    process = subprocess.Popen(["bash", str(TOOLS / "plant_replay.sh"), "engine:local", "m_v1.3",
                                str(data / "in.npz"), str(out)], env=env, start_new_session=True,
                               stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    deadline = time.monotonic() + 10
    while not ready.exists():
        assert time.monotonic() < deadline and process.poll() is None, process.communicate()[0]
        time.sleep(0.02)
    os.killpg(process.pid, signal.SIGINT)
    output = process.communicate(timeout=10)[0]
    assert process.returncode == 130, output
    assert out.read_text().strip() == "partial"
