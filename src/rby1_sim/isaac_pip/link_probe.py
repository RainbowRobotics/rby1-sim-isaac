# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""A plant without an engine, to check a pip session's link before Isaac Sim is installed (``link-check``).

It speaks plant protocol v1 in torque mode exactly as the Isaac plant does (the same :class:`CoreLink`, HELLO
identity and bind rules, from the same control JSON), holds the robot at its zero pose, and paces the lockstep at
the physics period. What it measures is everything but physics: the bridge network, Core's tick and the host's
scheduling, per step:

- the step period (state k to state k + 1) and the steps that missed their deadline;
- the link round trip (state k sent to its command received).

The steps per second are paced, not a throughput: the loop never runs ahead of the physics period and a late step
catches up, so they read 1 / period whenever the mean step fits in it, stalls or not. The verdict on the link is the
period p99/max, the missed deadlines and the round trip p99.
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np

from rby1_sim.common.constants import PHYSICS_DT
from rby1_sim.common.errors import exit_on_sim_error

__all__ = ["LinkProbeReport", "measure", "main"]

REPORT_FORMAT = "rby1.sim.link-probe"
REPORT_FORMAT_VERSION = "0.1"  # draft: experimental with the pip path; fields are only added
# A step is late once its period passes 1.5 physics periods: it is then nearer the next tick than its own.
MISSED_DEADLINE_FACTOR = 1.5
_LOG = "[link-probe]"


@dataclass(frozen=True)
class LinkProbeReport:
    steps: int
    elapsed_s: float
    # Paced (see the module docstring): at most 1 / period, so not a verdict on the link.
    steps_per_s: float
    period_p50_ms: float
    period_p99_ms: float
    period_max_ms: float
    round_trip_p50_ms: float
    round_trip_p99_ms: float
    round_trip_max_ms: float
    # Steps whose period exceeded 50 ms (the physics thread's stall bound, P5.01).
    stalls: int
    # Steps whose period exceeded missed_deadline_ms (MISSED_DEADLINE_FACTOR physics periods).
    missed_deadlines: int
    missed_deadline_ms: float
    load_average: tuple[float, float, float]
    core_version: str

    def document(self) -> dict[str, object]:
        return {"format": REPORT_FORMAT, "format_version": REPORT_FORMAT_VERSION, **asdict(self)}


def measure(link, dof: int, steps: int, dt_s: float = PHYSICS_DT, clock=time.perf_counter_ns,
            sleep=time.sleep) -> tuple[np.ndarray, np.ndarray]:
    """Run ``steps`` lockstep steps on a connected ``link``; returns (send times, round trips) in nanoseconds.

    Pacing as the Isaac plant's real-time loop: one step per ``dt_s`` of wall time, a late step does not wait, so
    the loop catches up instead of losing time. Every buffer is allocated before the loop.
    """
    position, velocity, torque = np.zeros(dof), np.zeros(dof), np.zeros(dof)
    sent = np.empty(steps + 1, dtype=np.int64)
    round_trip = np.empty(steps, dtype=np.int64)
    dt_ns = round(dt_s * 1e9)
    sent[0] = clock()
    deadline = sent[0]
    link.send_state(0.0, position, velocity, torque)
    for k in range(steps):
        command = link.wait_command()
        round_trip[k] = clock() - sent[k]
        np.copyto(torque, command)  # reported as applied; the pose stays: there is no physics
        deadline += dt_ns
        ahead = deadline - clock()
        if ahead > 0:
            sleep(ahead * 1e-9)
        sent[k + 1] = clock()
        link.send_state((k + 1) * dt_s, position, velocity, torque)
    return sent, round_trip


def summarize(sent: np.ndarray, round_trip: np.ndarray, core_version: str,
              load_average: tuple[float, float, float], dt_s: float = PHYSICS_DT) -> LinkProbeReport:
    periods_ms = np.diff(sent) * 1e-6
    missed_deadline_ms = MISSED_DEADLINE_FACTOR * dt_s * 1e3
    round_trip_ms = round_trip * 1e-6
    elapsed = (sent[-1] - sent[0]) * 1e-9
    steps = len(round_trip)
    return LinkProbeReport(
        steps=steps, elapsed_s=elapsed, steps_per_s=steps / elapsed if elapsed > 0 else 0.0,
        period_p50_ms=float(np.percentile(periods_ms, 50)), period_p99_ms=float(np.percentile(periods_ms, 99)),
        period_max_ms=float(periods_ms.max()),
        round_trip_p50_ms=float(np.percentile(round_trip_ms, 50)),
        round_trip_p99_ms=float(np.percentile(round_trip_ms, 99)), round_trip_max_ms=float(round_trip_ms.max()),
        stalls=int(np.count_nonzero(periods_ms >= 50.0)),
        missed_deadlines=int(np.count_nonzero(periods_ms > missed_deadline_ms)), missed_deadline_ms=missed_deadline_ms,
        load_average=load_average, core_version=core_version)


def build_parser() -> argparse.ArgumentParser:
    from rby1_sim.config import flags

    parser = flags.strict_parser("Engine-less plant of a pip session's link check (started by link-check)")
    parser.add_argument("--model", required=True, help="robot model, as m_1.3")
    parser.add_argument("--core-dir", type=Path, required=True, help="host copy of Core's install")
    parser.add_argument("--state-ip", required=True)
    parser.add_argument("--state-port", type=int, required=True)
    parser.add_argument("--cmd-port", type=int, required=True)
    parser.add_argument("--cmd-bind", required=True)
    parser.add_argument("--duration-s", type=float, default=60.0)
    parser.add_argument("--report", type=Path, required=True, help="JSON report file")
    return parser


def main(argv: list[str] | None = None) -> None:
    args = build_parser().parse_args(argv)
    with exit_on_sim_error(_LOG):
        from rby1_sim.isaac.app import build_core_link, load_torque_plant_control

        control = load_torque_plant_control(args.model, core_dir=args.core_dir)
        link = build_core_link(args.model, args.state_ip, args.state_port, args.cmd_port, core_restart_ok=False,
                               control=control, cmd_bind=args.cmd_bind)
        try:
            info = link.connect()
            print(f"{_LOG} linked; {args.duration_s:g} s of lockstep at {1 / PHYSICS_DT:g} Hz", flush=True)
            sent, round_trip = measure(link, link.identity.dof, max(1, round(args.duration_s / PHYSICS_DT)))
        finally:
            link.close()
        report = summarize(sent, round_trip, info.core_version, os.getloadavg())
        args.report.parent.mkdir(parents=True, exist_ok=True)
        args.report.write_text(json.dumps(report.document(), indent=1) + "\n", encoding="utf-8")
        print(f"{_LOG} period p50 {report.period_p50_ms:.3f} / p99 {report.period_p99_ms:.3f} / max "
              f"{report.period_max_ms:.1f} ms; {report.missed_deadlines} of {report.steps} steps over "
              f"{report.missed_deadline_ms:g} ms, {report.stalls} stalls; round trip p50 "
              f"{report.round_trip_p50_ms:.3f} / p99 {report.round_trip_p99_ms:.3f} ms; load "
              f"{report.load_average[0]:.1f} (paced at {report.steps_per_s:.1f} steps/s over {report.elapsed_s:.1f} s)",
              flush=True)


if __name__ == "__main__":
    main(sys.argv[1:])
