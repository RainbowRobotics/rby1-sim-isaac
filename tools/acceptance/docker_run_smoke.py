#!/usr/bin/env python3
# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""An engine image used as docs/docker.md says: one ``docker run`` and rby1-sdk, without rby1-sim (DEC-93).

    python tools/acceptance/docker_run_smoke.py --image IMAGE --engine mujoco --model m_v1.3
    python tools/acceptance/docker_run_smoke.py --image IMAGE --engine isaac  --model m_v1.3 --accept-nvidia-eula

Every case starts containers of its own (``rby1-docker-smoke-PID-N``, removed by Docker when they end) with the SDK
published on a free port of 127.0.0.1, and never touches another. It drives the simulator with the rby1_sdk of the
Python that runs it. The result is one line per check and, with ``--output``, a JSON document; exit 1 when one failed.
"""
from __future__ import annotations

import argparse
import contextlib
import json
import os
import re
import socket
import subprocess
import sys
import tempfile
import time
from collections.abc import Iterator
from dataclasses import dataclass, field
from pathlib import Path

ISAAC_CACHES = {"compute-cache": "/isaac-sim/.nv/ComputeCache", "kit-cache": "/isaac-sim/kit/cache"}
# The simulator process of each engine, as /proc shows it: Python itself, not the supervisor and not a script around it.
SIGNAL_SCRIPT = r'''
n=0
for d in /proc/[0-9]*; do
    if [[ "$2" == core ]]; then
        [[ "$(cat "$d/comm" 2>/dev/null)" == app_main ]] || continue
    else
        line="$(tr '\0' ' ' <"$d/cmdline" 2>/dev/null)"
        [[ "${line%% *}" == *python* && "$line" == *"-m rby1_sim.$3 "* && "$line" != *supervisor* ]] || continue
    fi
    kill -s "$1" "${d#/proc/}" && n=$((n + 1))
done
echo "$n"
'''


REFUSAL_TIMEOUT_S = 120.0


def docker(*args: str, check: bool = True) -> subprocess.CompletedProcess:
    return subprocess.run(["docker", *args], capture_output=True, text=True, check=check)


def free_port() -> int:
    """A port the kernel picks: never one of the session ports of DEC-18, whose locks this tool so does not need."""
    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        return probe.getsockname()[1]


@dataclass
class Smoke:
    image: str
    engine: str
    model: str
    eula: bool
    cache_prefix: str | None
    logs: Path
    ready_timeout_s: float
    results: list[dict] = field(default_factory=list)
    _count: int = 0

    def check(self, name: str, ok: bool, detail: object = "") -> bool:
        self.results.append({"check": name, "ok": bool(ok), "detail": str(detail)})
        print(f"{'PASS' if ok else 'FAIL'} {name}{f': {detail}' if detail != '' else ''}", flush=True)
        return bool(ok)

    def run_args(self, *, eula: bool) -> list[str]:
        if self.engine != "isaac":
            return []
        args = ["--gpus", "all", "--shm-size", "2g", "--stop-timeout", "30"]
        if eula:
            args += ["-e", "ACCEPT_EULA=Y"]
        if self.cache_prefix:
            args += [arg for name, target in ISAAC_CACHES.items() for arg in ("-v", f"{self.cache_prefix}{name}:{target}")]
        return args

    def refused(self, name: str, code: int, text: str, *args: str, eula: bool = True) -> None:
        """A start that must end by itself, quickly, with ``code`` and a line that holds ``text``."""
        self._count += 1
        container = f"rby1-docker-smoke-{os.getpid()}-{self._count}"
        command = ["docker", "run", "--rm", "--name", container, *self.run_args(eula=eula), self.image, *args]
        try:
            result = subprocess.run(command, capture_output=True, text=True, check=False, timeout=REFUSAL_TIMEOUT_S)
        except subprocess.TimeoutExpired:
            docker("stop", container, check=False)
            self.check(name, False, f"still running after {REFUSAL_TIMEOUT_S:g} s")
            return
        self.check(name, result.returncode == code and text in result.stdout + result.stderr, f"exit {result.returncode}")

    @contextlib.contextmanager
    def container(self, label: str, *plant_args: str) -> Iterator[Container]:
        self._count += 1
        container = Container(self, f"rby1-docker-smoke-{os.getpid()}-{self._count}", label, plant_args)
        try:
            yield container
        finally:
            container.end()


class Container:
    def __init__(self, smoke: Smoke, name: str, label: str, plant_args: tuple[str, ...]) -> None:
        self.smoke, self.name, self.label = smoke, name, label
        self.port = free_port()
        self.log = smoke.logs / f"{label}.log"
        self.started = time.monotonic()
        self.gripper_port = free_port()
        docker("run", "-d", "--rm", "--name", name, "-p", f"127.0.0.1:{self.port}:50051", "-p",
               f"127.0.0.1:{self.gripper_port}:5007/udp", *smoke.run_args(eula=smoke.eula), smoke.image, *plant_args)
        # Attached for the container's life: it is removed when it ends, its output and exit code with it.
        self._log_stream = self.log.open("w")
        self._follow = subprocess.Popen(["docker", "logs", "--follow", name], stdout=self._log_stream,
                                        stderr=subprocess.STDOUT)
        self._waiter = self._wait()

    def _wait(self) -> subprocess.Popen:
        return subprocess.Popen(["docker", "wait", self.name], stdout=subprocess.PIPE, text=True)

    def restart(self) -> None:
        """``docker restart``; ``docker wait`` returns for the stop in it, so the new life needs another one."""
        self.started = time.monotonic()
        docker("restart", self.name)
        self._waiter.wait(timeout=60)
        self._waiter = self._wait()

    def text(self) -> str:
        return self.log.read_text(errors="replace")

    def health(self) -> str:
        return docker("inspect", "--format", "{{.State.Health.Status}}", self.name, check=False).stdout.strip()

    def until_healthy(self) -> float | None:
        """Seconds from the start of the container's program to ``healthy``, None when it never comes."""
        while time.monotonic() - self.started < self.smoke.ready_timeout_s:
            state = self.health()
            if state == "healthy":
                return time.monotonic() - self.started
            if not state:
                return None
            time.sleep(0.5)
        return None

    def until_ready_line(self) -> float | None:
        while time.monotonic() - self.started < self.smoke.ready_timeout_s:
            if "[rby1-sim] ready: " in self.text():
                return time.monotonic() - self.started
            if self._waiter.poll() is not None:
                return None
            time.sleep(0.1)
        return None

    def signal(self, signal_name: str, who: str) -> bool:
        result = docker("exec", self.name, "bash", "-c", SIGNAL_SCRIPT, "signal", signal_name, who, self.smoke.engine)
        return result.stdout.strip() == "1"

    def exit_code(self, timeout: float = 60.0) -> int | None:
        try:
            output, _ = self._waiter.communicate(timeout=timeout)
            return int(output.strip())
        except (subprocess.TimeoutExpired, ValueError):
            return None

    def end(self) -> None:
        if self._waiter.poll() is None:
            docker("stop", self.name, check=False)
            with contextlib.suppress(subprocess.TimeoutExpired):
                self._waiter.wait(timeout=60)
        self._follow.wait(timeout=30)
        self._log_stream.close()

    def gripper_answers(self, timeout: float = 10.0) -> bool:
        """Both fingers follow a command sent to the published gripper port: torque on, and the state says so."""
        from rby1_sim.devices.sim_dynamixel_bus import SimDynamixelBus

        bus = SimDynamixelBus("sim", cmd_port=self.gripper_port)
        bus.open_port()
        try:
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                bus.group_sync_write_torque_enable([(0, 1), (1, 1)])
                time.sleep(0.2)
                states = bus.get_motor_states([0, 1]) or []
                if len(states) == 2 and all(state.torque_enable for _, state in states):
                    return True
            return False
        finally:
            bus.close_port()

    # --- the client ---------------------------------------------------------------------------------------------------

    def move(self, delta: float = -0.3) -> tuple[float, float]:
        """Power, servo and control manager on, then right_arm_3 by ``delta`` rad; where it began and how far it got."""
        import numpy as np
        import rby1_sdk as rby

        robot = rby.create_robot(f"127.0.0.1:{self.port}", self.smoke.model.partition("_")[0])
        if not robot.connect(max_retries=3, timeout_ms=2000):
            raise RuntimeError("no Core answered")
        try:
            robot.power_on(".*")
            robot.servo_on(".*")
            time.sleep(1.0)
            robot.reset_fault_control_manager()
            if not robot.enable_control_manager():
                raise RuntimeError("the control manager did not enable")
            index = robot.model().right_arm_idx
            start = np.array(robot.get_state().position)[index]
            target = start.copy()
            target[3] += delta
            command = rby.RobotCommandBuilder().set_command(rby.ComponentBasedCommandBuilder().set_body_command(
                rby.BodyComponentBasedCommandBuilder().set_right_arm_command(
                    rby.JointPositionCommandBuilder().set_minimum_time(2.0).set_position(target))))
            code = robot.send_command(command, 10).get().finish_code
            if code != rby.RobotCommandFeedback.FinishCode.Ok:
                raise RuntimeError(f"the command ended with {code}")
            return float(start[3]), float(np.array(robot.get_state().position)[index][3] - start[3])
        finally:
            robot.disconnect()


def moved(smoke: Smoke, name: str, container: Container) -> None:
    try:
        start, distance = container.move()
        # Every move here is the first one of a world: after a start, a restart or a reset.
        smoke.check(name, abs(start) < 0.01 and abs(distance + 0.3) < 0.01,
                    f"right_arm_3 moved {distance:+.3f} rad from {start:+.3f}")
    except RuntimeError as error:
        smoke.check(name, False, error)


def use(smoke: Smoke) -> None:
    """The life of a simulator: start, move, reset, move, restart, move, stop."""
    with smoke.container("use") as container:
        seen_starting = container.health() == "starting"
        ready = container.until_ready_line()
        if not smoke.check("ready line", ready is not None, "never" if ready is None else f"after {ready:.1f} s"):
            return
        healthy = container.until_healthy()
        smoke.check("health goes from starting to healthy", seen_starting and healthy is not None,
                    f"healthy after {healthy:.1f} s" if healthy else container.health())
        moved(smoke, "an SDK client moves a joint", container)
        result = docker("exec", container.name, "rby1-reset", check=False)
        last = (result.stdout + result.stderr).strip().splitlines()[-1:]
        smoke.check("rby1-reset", result.returncode == 0 and "done (epoch 1 -> 2)" in result.stdout, " ".join(last))
        moved(smoke, "the joint is back at zero and moves again", container)
        unused = docker("exec", container.name, "bash", "-c", "ls /tmp/rby1-sim/reset", check=False)
        smoke.check("the reset marker was taken", unused.returncode != 0)
    smoke.check("docker stop", container.exit_code() == 143, f"exit {container.exit_code()}")
    smoke.check("one Core was started", container.text().count("starting ./app_main") == 1)


def restart(smoke: Smoke) -> None:
    with smoke.container("restart") as container:
        if container.until_healthy() is None:
            smoke.check("healthy before the restart", False)
            return
        container.restart()
        healthy = container.until_healthy()
        if smoke.check("docker restart gets healthy again", healthy is not None, healthy and f"after {healthy:.1f} s"):
            moved(smoke, "an SDK client moves a joint after the restart", container)


def ends(smoke: Smoke) -> None:
    for who, name, code in (("core", "KILL", 137), ("core", "INT", 5), ("plant", "KILL", 137)):
        with smoke.container(f"{who}-{name}") as container:
            if container.until_ready_line() is None:
                smoke.check(f"{name} to the {who}", False, "never ready")
                continue
            sent = container.signal(name, who)
            got = container.exit_code()
            smoke.check(f"{name} to the {who} ends the container with {code}", sent and got == code, f"exit {got}")


def options(smoke: Smoke) -> None:
    override = ("--control-override", '{"protection":{"enabled":false}}')
    extra = ("--no-realtime",) if smoke.engine == "mujoco" else ()
    with smoke.container("options", *override, "--gripper", *extra) as container:
        ready = container.until_ready_line()
        time.sleep(3.0)
        text = container.text()
        smoke.check("--control-override reaches the simulator and Core alike",
                    ready is not None and "protection off" in text and "control JSON differs" not in text)
        smoke.check("--gripper answers SimDynamixelBus", container.gripper_answers())
        if extra:
            factors = [float(value) for value in re.findall(r"rtf=([\d.]+)", text)]
            smoke.check("--no-realtime runs faster than real time", bool(factors) and max(factors) > 1.2,
                        f"real-time factor {max(factors, default=0):.1f}")
        moved(smoke, "an SDK client moves a joint with these options", container)


def refusals(smoke: Smoke) -> None:
    smoke.refused("an unknown flag", 2, "unrecognized arguments", "--no-such-flag")
    smoke.refused("a port that misses the image's Core", 3, "RBY1_SIM_CORE=external", "--state-port", "6005")
    if smoke.engine == "isaac":
        smoke.refused("no license consent", 3, "-e ACCEPT_EULA=Y", eula=False)
        smoke.refused("--help without the consent", 0, "--headless", "--help", eula=False)
        smoke.refused("a window without a display", 3, "DISPLAY is not set", "--no-headless")
    else:
        smoke.refused("a window without a display", 3, "DISPLAY is not set", "--viewer")


CASES = {"refusals": refusals, "use": use, "restart": restart, "ends": ends, "options": options}


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--image", required=True)
    parser.add_argument("--engine", choices=("mujoco", "isaac"), required=True)
    parser.add_argument("--model", required=True, help="the image's robot, e.g. m_v1.3")
    parser.add_argument("--accept-nvidia-eula", action="store_true",
                        help="you accept the NVIDIA Isaac Sim license: passed on as -e ACCEPT_EULA=Y")
    parser.add_argument("--cache-prefix", help="named volumes PREFIXcompute-cache and PREFIXkit-cache for Isaac Sim's "
                                               "compiled GPU code; default: none, every start compiles")
    parser.add_argument("--case", action="append", choices=tuple(CASES), help="only these cases; default: all")
    parser.add_argument("--ready-timeout", type=float, default=1500.0, metavar="SECONDS")
    parser.add_argument("--logs", type=Path, help="directory for the containers' logs (default: a new temporary one)")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args(argv)
    if args.engine == "isaac" and not args.accept_nvidia_eula:
        parser.error("--engine isaac needs --accept-nvidia-eula")
    if args.logs is None:
        args.logs = Path(tempfile.mkdtemp(prefix="rby1-docker-smoke-"))
    args.logs.mkdir(parents=True, exist_ok=True)
    print(f"logs: {args.logs}", flush=True)
    smoke = Smoke(args.image, args.engine, args.model, args.accept_nvidia_eula, args.cache_prefix, args.logs,
                  args.ready_timeout)
    for name in args.case or CASES:
        CASES[name](smoke)
    failed = [result for result in smoke.results if not result["ok"]]
    print(f"{len(smoke.results) - len(failed)} of {len(smoke.results)} checks passed")
    if args.output is not None:
        args.output.write_text(json.dumps({"image": args.image, "engine": args.engine, "model": args.model,
                                           "results": smoke.results}, indent=2) + "\n", encoding="utf-8")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
