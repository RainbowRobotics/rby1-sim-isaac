# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Count the board protection trips a simulator session reports while a consumer drives it (P3.18).

    trip_monitor.py --address 127.0.0.1:50681 --model m --out TRIPS.json [--rate 50] [--duration S]

A read-only rby1-sdk client of its own: it never powers, enables or commands anything. Core reports a board trip of a
joint the way the robot does, as the error bits 8..11 of ``motor_state`` (JAM, CUR, BIG, INP) on joints with
``motor_type`` 1; the bits stay latched until a power cycle. The monitor counts every 0 -> 1 change of a bit, per
joint, from the state stream. A latch lasts until the next power cycle, which no consumer does within one sample
period, so the stream's rate (50 Hz by default) misses none. Bits already set in the first sample are trips of
before the monitor started: they are reported as ``latched_at_start``, not counted. ``protected_joints`` is the
number of joints that report ``motor_type`` 1; with none (protection off, a plant that does not report it), a count
of 0 means nothing.

It also polls the control manager's state (2 Hz; a fault there is no board trip, but stops a consumer the same way;
a fault cleared within a poll period is missed, which is why the smoke also counts Core's own fault log lines) and
keeps the last joint positions, which the smoke uses to check where a consumer left the robot.

It stops on SIGINT, SIGTERM or after ``--duration`` and then writes the JSON. ``--ready-file`` is created once the
first state has arrived, so a caller can start the consumer only when the monitor sees the session.

Exit codes (DEC-08): 0 written, 2 usage (including a refused address), 3 rby1-sdk missing or the session cannot be
reached.
"""
from __future__ import annotations

import argparse
import json
import signal
import sys
import threading
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from sdk_smoke import check_address  # noqa: E402  same address rule: loopback session or harness ports only

TRIP_BITS = {"JAM": 8, "CUR": 9, "BIG": 10, "INP": 11}  # RBMotor status word bits, as the robot reports them
PROTECTED_MOTOR_TYPE = 1  # the joints whose boards report the RBMotor status word
CONTROL_MANAGER_POLL_S = 0.5


def trip_bits(motor_type: int, motor_state: int) -> dict[str, bool]:
    """The trip bits of one joint; a joint that does not report the RBMotor status word has none."""
    if motor_type != PROTECTED_MOTOR_TYPE:
        return {name: False for name in TRIP_BITS}
    return {name: bool((motor_state >> bit) & 1) for name, bit in TRIP_BITS.items()}


class TripCounter:
    """Rising edges of every trip bit per joint, from successive samples of (motor_type, motor_state)."""

    def __init__(self, joint_names: list[str]) -> None:
        self.joint_names = joint_names
        self._previous = [dict.fromkeys(TRIP_BITS, False) for _ in joint_names]
        self.events: list[dict] = []
        self.samples = 0
        self.latched_at_start: list[dict] = []
        self.protected_joints = 0

    def update(self, t: float, words: list[tuple[int, int]]) -> None:
        current = [trip_bits(motor_type, motor_state) for motor_type, motor_state in words]
        self.protected_joints = max(self.protected_joints,
                                    sum(1 for motor_type, _ in words if motor_type == PROTECTED_MOTOR_TYPE))
        if self.samples == 0:
            # A bit set before the monitor started is no event of the consumer it watches.
            self.latched_at_start = self._latched(current)
        else:
            for index, bits in enumerate(current):
                for name, on in bits.items():
                    if on and not self._previous[index][name]:
                        self.events.append({"t": round(t, 3), "joint": self.joint_names[index], "trip": name})
        self._previous = current
        self.samples += 1

    def _latched(self, bits_per_joint: list[dict[str, bool]]) -> list[dict]:
        return [{"joint": self.joint_names[i], "trip": name}
                for i, bits in enumerate(bits_per_joint) for name, on in bits.items() if on]

    def latched(self) -> list[dict]:
        return self._latched(self._previous)

    def counts(self) -> dict[str, int]:
        totals = dict.fromkeys(TRIP_BITS, 0)
        for event in self.events:
            totals[event["trip"]] += 1
        return totals


def monitor(address: str, model: str, rate: float, duration: float | None, ready_file: Path | None) -> dict:
    import rby1_sdk as rby

    robot = rby.create_robot(address, model)
    if not robot.connect():
        raise ConnectionError(f"cannot connect to {address}")
    names = list(robot.model().robot_joint_names)
    counter = TripCounter(names)
    lock = threading.Lock()
    last: dict = {}
    t0 = time.monotonic()

    def on_state(state) -> None:
        words = [(int(js.motor_type), int(js.motor_state)) for js in state.joint_states]
        with lock:
            counter.update(time.monotonic() - t0, words)
            last["position"] = [float(v) for v in state.position]
            last["power_on"] = [bool(js.power_on) for js in state.joint_states]

    stop = threading.Event()
    for signum in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, lambda *_: stop.set())
    robot.start_state_update(on_state, rate)
    control_manager: list[dict] = []
    try:
        while not stop.is_set() and (duration is None or time.monotonic() - t0 < duration):
            if ready_file is not None and counter.samples and not ready_file.exists():
                ready_file.write_text("ready\n")
            name = str(robot.get_control_manager_state().state).rsplit(".", 1)[-1]
            if not control_manager or control_manager[-1]["state"] != name:
                control_manager.append({"t": round(time.monotonic() - t0, 3), "state": name})
            stop.wait(CONTROL_MANAGER_POLL_S)
    finally:
        robot.stop_state_update()
    with lock:
        return {
            "address": address,
            "model": model,
            "rate_hz": rate,
            "seconds": round(time.monotonic() - t0, 3),
            "samples": counter.samples,
            "trip_events": counter.events,
            "trip_counts": counter.counts(),
            "trips": len(counter.events),
            "latched_at_start": counter.latched_at_start,
            "latched_at_end": counter.latched(),
            "protected_joints": counter.protected_joints,
            "joints": len(names),
            "control_manager": control_manager,
            "control_manager_faults": sum(1 for c in control_manager if "Fault" in c["state"]),
            "final_position": dict(zip(names, last.get("position", []))),
            "powered_at_end": all(last.get("power_on", [False])),
        }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n", 1)[0])
    parser.add_argument("--address", required=True)
    parser.add_argument("--model", default="m", choices=("a", "m"), help="rby1-sdk model of the session")
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--rate", type=float, default=50.0)
    parser.add_argument("--duration", type=float)
    parser.add_argument("--ready-file", type=Path)
    args = parser.parse_args(argv)
    try:
        check_address(args.address)
    except ValueError as error:
        parser.error(str(error))
    try:
        import rby1_sdk  # noqa: F401
    except ImportError:
        print("trip_monitor: rby1-sdk is not installed", file=sys.stderr)
        return 3
    try:
        result = monitor(args.address, args.model, args.rate, args.duration, args.ready_file)
    except ConnectionError as error:
        print(f"trip_monitor: {error}", file=sys.stderr)
        return 3
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(result, indent=1, sort_keys=True) + "\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
