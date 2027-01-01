# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The entry points of the engine images: the plant's exit code, legacy invocations (P3.06), the license and who
starts Core (DEC-93, DEC-94) [오프].

A fake Isaac Sim tree stands in for /isaac-sim: its python.sh ends with `$python_exe ... || error_exit` like
NVIDIA's, and its Kit Python is a script that exits with the code it is asked for.
"""
from __future__ import annotations

import os
import shutil
import signal
import socket
import subprocess
import sys
import time
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]
ENTRYPOINT = REPO / "docker" / "isaac" / "entrypoint.sh"
PLANT = REPO / "docker" / "isaac" / "isaac_plant.sh"
MUJOCO_ENTRYPOINT = REPO / "docker" / "mujoco" / "entrypoint.sh"
HEALTHCHECK = REPO / "docker" / "common" / "healthcheck.sh"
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
    env = {
        "PATH": os.environ.get("PATH", "/usr/bin:/bin"),
        "ISAAC_PATH": str(root),
        "TMPDIR": str(tmp_path),
        "RBY1_LEGACY_APP_DIR": str(tmp_path / "no-legacy-mount"),
        "FAKE_ARGS_FILE": str(tmp_path / "args"),
        "RBY1_SIM_VERSION": "1.2.3",
        "ENTRY": str(ENTRYPOINT),
        # As rby1-sim run starts it: the plant alone, after the consent.
        "RBY1_SIM_CORE": "external",
        "ACCEPT_EULA": "Y",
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


# --- who starts Core, and the license ------------------------------------------------------------------------------------


def arguments(env: dict[str, str]) -> list[str]:
    return Path(env["FAKE_ARGS_FILE"]).read_text().splitlines()


def alone(env: dict[str, str], **extra: str) -> dict[str, str]:
    """The environment of a plain docker run."""
    return {**{key: value for key, value in env.items() if key != "RBY1_SIM_CORE"}, **extra}


def test_plain_docker_run_starts_the_supervisor_with_the_plant_and_no_window(isaac: dict[str, str]) -> None:
    result = run(alone(isaac), "--gripper", FAKE_EXIT="5")
    assert result.returncode == 5
    assert arguments(isaac) == ["-m", "rby1_sim.container.supervisor", "--", str(PLANT), "--udp", "--headless",
                                "--gripper"]


def test_a_display_in_the_container_opens_the_window(isaac: dict[str, str]) -> None:
    run(alone(isaac, DISPLAY=":1"))
    assert arguments(isaac)[-1] == "--udp"


@pytest.mark.parametrize("value", [None, "", "yes", "y", "N"])
@pytest.mark.parametrize("args", [(), ("renderer", "--headless"), ("--kit-args", "--help")])
def test_without_the_consent_nothing_starts(isaac: dict[str, str], value: str | None, args: tuple[str, ...]) -> None:
    for env in (isaac, alone(isaac)):
        env = {key: text for key, text in env.items() if key != "ACCEPT_EULA"}
        result = run(env if value is None else {**env, "ACCEPT_EULA": value}, *args)
        assert result.returncode == 3
        assert "-e ACCEPT_EULA=Y" in result.stderr and "https://www.nvidia.com/" in result.stderr
        assert not Path(isaac["FAKE_ARGS_FILE"]).exists()


@pytest.mark.parametrize("args", [("--help",), ("-h",), ("--profile", "/p.toml", "--print-config")])
def test_what_starts_no_simulator_needs_no_consent(isaac: dict[str, str], args: tuple[str, ...]) -> None:
    env = {key: text for key, text in alone(isaac).items() if key != "ACCEPT_EULA"}
    assert run(env, *args).returncode == 0
    # With what a whole simulator adds, so that --print-config shows the settings it would run with.
    assert arguments(isaac) == ["-m", "rby1_sim.isaac", "--udp", "--headless", *args]
    run({**env, "RBY1_SIM_CORE": "external"}, *args)
    assert arguments(isaac) == ["-m", "rby1_sim.isaac", *args]


def test_a_renderer_container_never_starts_core(isaac: dict[str, str]) -> None:
    run(alone(isaac), "renderer", "--headless")
    assert arguments(isaac) == ["-m", "rby1_sim.isaac", "renderer", "--headless"]


def test_an_unknown_core_choice_is_a_configuration_error(isaac: dict[str, str]) -> None:
    result = run(isaac, RBY1_SIM_CORE="none")
    assert result.returncode == 3 and "RBY1_SIM_CORE=none" in result.stderr


@pytest.mark.parametrize(("core", "expected"), [
    (None, ["python", "-m", "rby1_sim.container.supervisor", "--", "{python}", "-m", "rby1_sim.mujoco", "--gripper"]),
    ("internal", ["python", "-m", "rby1_sim.container.supervisor", "--", "{python}", "-m", "rby1_sim.mujoco", "--gripper"]),
    ("external", ["tini", "-g", "--", "{python}", "-m", "rby1_sim.mujoco", "--gripper"]),
])
def test_the_mujoco_entry_point(tmp_path: Path, core: str | None, expected: list[str]) -> None:
    for name in ("python", "tini"):
        (tmp_path / name).write_text(f"#!/bin/bash\nprintf '%s\\n' {name} \"$@\"\nexit 4\n")
        (tmp_path / name).chmod(0o755)
    env = {"PATH": os.environ.get("PATH", "/usr/bin:/bin"), "RBY1_PLANT_PYTHON": str(tmp_path / "python"),
           "RBY1_TINI": str(tmp_path / "tini"), **({} if core is None else {"RBY1_SIM_CORE": core})}
    result = subprocess.run([str(MUJOCO_ENTRYPOINT), "--gripper"], env=env, capture_output=True, text=True, timeout=30)
    assert result.returncode == 4
    assert result.stdout.splitlines() == [part.format(python=tmp_path / "python") for part in expected]
    # Help starts no simulator: the plant answers itself, with its own exit code.
    for flag in ("-h", "--help"):
        result = subprocess.run([str(MUJOCO_ENTRYPOINT), flag], env=env, capture_output=True, text=True, timeout=30)
        assert result.stdout.splitlines() == ["python", "-m", "rby1_sim.mujoco", flag]
    refused = subprocess.run([str(MUJOCO_ENTRYPOINT)], env={**env, "RBY1_SIM_CORE": "x"}, capture_output=True, timeout=30)
    assert refused.returncode == 3


@pytest.mark.parametrize("phase", [None, "waiting", "closed", "linked"])
def test_the_health_check_needs_the_link_and_the_sdk_port(tmp_path: Path, phase: str | None) -> None:
    from rby1_sim.common.link_status import LinkPhase, LinkStatus, LinkStatusFile

    path = tmp_path / "link.json"
    if phase is not None:
        LinkStatusFile(path, LinkStatus(LinkPhase.WAITING)).publish(LinkPhase(phase), 1, "")
    script = tmp_path / "healthcheck.sh"
    with socket.create_server(("127.0.0.1", 0)) as sdk:
        for port, listening in ((sdk.getsockname()[1], True), (9, False)):
            script.write_text(HEALTHCHECK.read_text().replace("/127.0.0.1/50051", f"/127.0.0.1/{port}"))
            result = subprocess.run(["bash", str(script)], env={"PATH": os.environ.get("PATH", "/usr/bin:/bin"),
                                                                "RBY1_LINK_STATUS_FILE": str(path)},
                                    capture_output=True, timeout=30)
            assert (result.returncode == 0) == (listening and phase == "linked")


def test_only_the_plant_an_entry_point_starts_writes_the_link_status(isaac: dict[str, str], tmp_path: Path) -> None:
    """A plant started by hand in a running container would overwrite the state its supervisor and health check read."""
    from rby1_sim.common.link_status import IMAGE_STATUS_FILE

    for dockerfile in ("isaac.Dockerfile", "mujoco.Dockerfile"):
        assert "RBY1_LINK_STATUS_FILE" not in (REPO / "docker" / dockerfile).read_text()
    setting = f"RBY1_LINK_STATUS_FILE={IMAGE_STATUS_FILE}"
    probe = Path(isaac["ISAAC_PATH"]) / "kit/python/bin/python3"
    probe.write_text('#!/bin/bash\nenv >"${FAKE_ARGS_FILE}"\n')
    for env in (isaac, alone(isaac)):
        run(env)
        assert setting in arguments(isaac)
    (tmp_path / "python").write_text("#!/bin/bash\nenv\n")
    (tmp_path / "python").chmod(0o755)
    result = subprocess.run([str(MUJOCO_ENTRYPOINT)], env={"PATH": os.environ.get("PATH", "/usr/bin:/bin"),
                                                           "RBY1_PLANT_PYTHON": str(tmp_path / "python")},
                            capture_output=True, text=True, timeout=30)
    assert setting in result.stdout.splitlines()
    assert str(IMAGE_STATUS_FILE) in HEALTHCHECK.read_text()
