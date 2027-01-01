# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The supervisor of an engine image (DEC-93) with a fake plant and a fake Core [오프].

It runs in a process of its own, as in a container: it installs signal handlers and collects every child.
"""
from __future__ import annotations

import json
import os
import signal
import socket
import subprocess
import sys
import time
from pathlib import Path

import pytest

pytestmark = pytest.mark.skipif(sys.platform == "win32", reason="runs in a Linux container")

SRC = Path(__file__).resolve().parents[2] / "src"

DRIVER = """
import json, sys
from pathlib import Path
from rby1_sim.container.supervisor import Supervisor
options = json.loads(sys.argv[1])
sys.exit(Supervisor(options["plant"], Path(options["status"]), core_dir=Path(options["core_dir"]),
                    sdk_port=options["port"], plant_grace_s=options["plant_grace"], core_grace_s=options["core_grace"]).run())
"""
# Publishes its link state like a plant, then does what the test asks for.
PLANT = """
import json, os, signal, sys, time
from pathlib import Path
from rby1_sim.common.link_status import LinkPhase, LinkStatus, status_file_from_environ
do = json.loads(sys.argv[1])
events = Path(do["events"])
def note(text):
    with events.open("a") as stream: stream.write(text + "\\n")
stop = []
for name in ("SIGTERM", "SIGINT"):
    signal.signal(getattr(signal, name), lambda n, f: stop.append(n) if not do.get("deaf") else None)
if "exit_first" in do:
    sys.exit(do["exit_first"])
status = status_file_from_environ(os.environ, LinkStatus(LinkPhase.WAITING, core_args=("isaac", "--headless")))
status.publish(LinkPhase.WAITING, 1, "")
core_up = Path(do["core_up"])
while not core_up.exists() and not stop:
    time.sleep(0.01)
if not do.get("never_link") and not stop:
    status.publish(LinkPhase.LINKED, 1, "9.9")
    note("linked")
if "relink" in do:
    status.publish(LinkPhase.WAITING, 2, "")
    time.sleep(0.5)
    status.publish(LinkPhase.LINKED, 2, "9.9")
deadline = time.monotonic() + do.get("run_s", 60)
while len(stop) < do.get("signals", 1) and time.monotonic() < deadline:
    time.sleep(0.01)
note(f"plant stop {stop}")
if do.get("orphan"):
    os.fork() or (time.sleep(0.2), os._exit(0))
if not do.get("dirty"):
    status.publish(LinkPhase.CLOSED, 1, "")
time.sleep(do.get("close_s", 0))
sys.exit(do.get("code", 0))
"""
CORE = """#!{python}
import json, os, signal, socket, sys, time
from pathlib import Path
here = Path.cwd()
do = json.loads((here / "do.json").read_text())
with (here / "starts").open("a") as stream:
    stream.write(json.dumps([sys.argv[1:], os.environ.get("LD_LIBRARY_PATH")]) + "\\n")
def end(signum, frame):
    (here / "ended_by").write_text(signal.Signals(signum).name)
    os._exit(0)
signal.signal(signal.SIGINT, end)
server = socket.create_server(("127.0.0.1", do["port"]))
(here / "core_up").touch()
time.sleep(do.get("run_s", 60))
os._exit(do.get("code", 0))
"""


def _free_port() -> int:
    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        return probe.getsockname()[1]


class Container:
    """The supervisor with its two fakes in ``tmp_path``."""

    def __init__(self, tmp_path: Path, plant: dict, core: dict | None = None, *, plant_grace: float = 5.0,
                 core_grace: float = 2.0) -> None:
        self.dir = tmp_path
        self.status = tmp_path / "run" / "link.json"
        self.port = _free_port()
        (tmp_path / "plant.py").write_text(PLANT)
        if core is not None:
            app_main = tmp_path / "app_main"
            app_main.write_text(CORE.format(python=sys.executable))
            app_main.chmod(0o755)
            (tmp_path / "do.json").write_text(json.dumps({"port": self.port, **core}))
        plant = {"events": str(tmp_path / "events"), "core_up": str(tmp_path / "core_up"), **plant}
        options = {"plant": [sys.executable, str(tmp_path / "plant.py"), json.dumps(plant)], "status": str(self.status),
                   "core_dir": str(tmp_path), "port": self.port, "plant_grace": plant_grace, "core_grace": core_grace}
        environment = {key: value for key, value in os.environ.items() if key != "LD_LIBRARY_PATH"}
        self.process = subprocess.Popen(
            [sys.executable, "-c", DRIVER, json.dumps(options)], stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            text=True, env={**environment, "PYTHONPATH": str(SRC), "RBY1_LINK_STATUS_FILE": str(self.status)})

    def wait(self, timeout: float = 20.0) -> tuple[int, str]:
        output, _ = self.process.communicate(timeout=timeout)
        return self.process.returncode, output

    def until_ready(self) -> list[str]:
        lines = []
        for line in self.process.stdout:
            lines.append(line)
            if "ready: SDK on port" in line:
                return lines
        raise AssertionError("".join(lines))

    @property
    def core_starts(self) -> list:
        path = self.dir / "starts"
        return [json.loads(line) for line in path.read_text().splitlines()] if path.exists() else []


def test_core_starts_once_with_the_plants_arguments_and_then_it_is_ready(tmp_path) -> None:
    container = Container(tmp_path, {"relink": True}, {})
    lines = container.until_ready()
    assert "rby1 core 9.9" in lines[-1]
    time.sleep(1.0)  # over the relink: a waiting plant must not get a second Core
    container.process.send_signal(signal.SIGTERM)
    container.wait()
    assert container.core_starts == [[["isaac", "--headless"], str(tmp_path)]]


@pytest.mark.parametrize(("signum", "code"), [(signal.SIGTERM, 143), (signal.SIGINT, 130), (signal.SIGHUP, 129)])
def test_a_requested_stop_closes_the_plant_first_and_core_by_int(tmp_path, signum, code) -> None:
    container = Container(tmp_path, {"code": 5}, {})  # 5: a plant that was in FAULT; the stop was asked for anyway
    container.until_ready()
    container.process.send_signal(signum)
    assert container.wait()[0] == code
    assert "plant stop [" in (tmp_path / "events").read_text()
    assert (tmp_path / "ended_by").read_text() == "SIGINT"


@pytest.mark.parametrize(("plant", "code"), [
    ({"run_s": 0.3, "code": 0}, 0),  # --steps, or the window was closed
    ({"run_s": 0.3, "code": 5}, 5),
    ({"run_s": 0.3, "code": 70, "dirty": True}, 70),
    ({"never_link": True, "run_s": 0.3, "code": 0}, 5),  # it ended before anyone could use it
    ({"never_link": True, "run_s": 0.3, "code": 4}, 4),  # Core refused the plant
])
def test_the_plants_end_ends_the_container_with_its_code(tmp_path, plant, code) -> None:
    container = Container(tmp_path, plant, {})
    assert container.wait()[0] == code
    assert (tmp_path / "ended_by").read_text() == "SIGINT"


@pytest.mark.parametrize(("plant_code", "code"), [(0, 5), (2, 2), (3, 3), (70, 70)])
def test_a_plant_that_never_opens_its_link_is_a_failure_and_starts_no_core(tmp_path, plant_code, code) -> None:
    # 0 too: Kit closes with 0 when something else than the plant ends it during the start.
    container = Container(tmp_path, {"exit_first": plant_code}, {})
    returned, output = container.wait()
    assert returned == code and f"the simulator ended with {code}" in output
    assert container.core_starts == []


@pytest.mark.parametrize(("core", "code"), [({"run_s": 0.5, "code": 4}, 4), ({"run_s": 0.5, "code": 0}, 5)])
def test_cores_own_end_ends_the_container(tmp_path, core, code) -> None:
    container = Container(tmp_path, {}, core)
    returned, output = container.wait()
    assert returned == code and "rby1 core ended with" in output
    assert "plant stop [15]" in (tmp_path / "events").read_text().replace("<Signals.SIGTERM: 15>", "15")


def test_a_core_that_gives_up_while_the_plant_closes_is_not_blamed(tmp_path) -> None:
    # Isaac Sim closes for about as long as Core waits for a lost plant: Core's 5 must not hide the plant's 70.
    container = Container(tmp_path, {"run_s": 0.3, "close_s": 1.5, "code": 70}, {"run_s": 1.0, "code": 5})
    assert container.wait()[0] == 70


@pytest.mark.parametrize("victim", ["app_main", "plant.py"])
def test_a_killed_process_ends_the_container_with_137(tmp_path, victim) -> None:
    container = Container(tmp_path, {}, {})
    container.until_ready()
    # Only among the supervisor's own children: the host may run other simulators, with an app_main of their own.
    found = subprocess.run(["pgrep", "-P", str(container.process.pid), "-f", victim], capture_output=True, text=True,
                           check=True).stdout.split()
    assert len(found) == 1
    os.kill(int(found[0]), signal.SIGKILL)
    assert container.wait()[0] == 137


def test_a_plant_that_waits_for_its_dead_core_is_ended_by_a_second_signal(tmp_path) -> None:
    # The Isaac plant looks at the first signal only between physics steps, and without Core there is none.
    container = Container(tmp_path, {"signals": 2}, {"run_s": 0.5, "code": 4}, plant_grace=15.0)
    start = time.monotonic()
    code, output = container.wait()
    assert code == 4 and "did not end in time" not in output and time.monotonic() - start < 8


def test_a_second_ctrl_c_reaches_the_plant(tmp_path) -> None:
    container = Container(tmp_path, {"signals": 2}, {}, plant_grace=15.0)
    container.until_ready()
    start = time.monotonic()
    container.process.send_signal(signal.SIGINT)
    time.sleep(0.5)
    container.process.send_signal(signal.SIGINT)
    assert container.wait()[0] == 130 and time.monotonic() - start < 5


def test_processes_that_ignore_the_stop_are_killed_in_time(tmp_path) -> None:
    container = Container(tmp_path, {"deaf": True}, {}, plant_grace=0.5, core_grace=0.5)
    container.until_ready()
    start = time.monotonic()
    container.process.send_signal(signal.SIGTERM)
    code, output = container.wait()
    assert code == 143 and "the simulator did not end in time" in output and time.monotonic() - start < 5


def test_the_status_of_an_earlier_run_starts_nothing(tmp_path) -> None:
    status = tmp_path / "run" / "link.json"
    status.parent.mkdir()
    status.write_text(json.dumps({"phase": "waiting", "epoch": 7, "core_args": ["old"], "ever_linked": True}))
    container = Container(tmp_path, {"exit_first": 3}, {})
    assert container.wait()[0] == 3
    assert container.core_starts == [] and not status.exists()


def test_an_image_without_core_is_an_internal_error_and_leaves_no_plant(tmp_path) -> None:
    command = [sys.executable, "-m", "rby1_sim.container.supervisor", "--", sys.executable, str(tmp_path / "plant.py"),
               json.dumps({"events": str(tmp_path / "events"), "core_up": str(tmp_path / "core_up")})]
    (tmp_path / "plant.py").write_text(PLANT)
    if Path("/opt/rby1/core/app/app_main").exists():
        pytest.skip("this host has a Core at the image's path")
    result = subprocess.run(command, capture_output=True, text=True, timeout=20, check=False,
                            env={**os.environ, "PYTHONPATH": str(SRC), "RBY1_LINK_STATUS_FILE": str(tmp_path / "l.json")})
    assert result.returncode == 70 and "ERROR" in result.stderr
    assert subprocess.run(["pgrep", "-f", str(tmp_path / "plant.py")], capture_output=True, check=False).returncode == 1


def test_outside_an_image_it_says_so(tmp_path) -> None:
    environment = {key: value for key, value in os.environ.items() if key != "RBY1_LINK_STATUS_FILE"}
    for arguments, code in ((["--", "true"], 3), ([], 2)):
        result = subprocess.run([sys.executable, "-m", "rby1_sim.container.supervisor", *arguments], check=False,
                                capture_output=True, text=True, timeout=20, env={**environment, "PYTHONPATH": str(SRC)})
        assert result.returncode == code
