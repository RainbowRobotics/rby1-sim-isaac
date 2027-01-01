# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Drive the mobile base at constant speeds with standstill between them, for ``base_motion.py``.

    base_drive.py --address 127.0.0.1:50651 --model m_v1.3 --drive forward:0.2:5,turn:0.5:5,sideways:0.2:5 \\
        --events OUT/scenario.json

Scenario G5 (tools/golden/scenarios) accelerates during all of its 2 s commands and starts each one as the last one
ends. That is ordinary use, but a wheel's ripple then sweeps through frequencies, and the tail of one segment falls
into the next. This driver gives every segment a short ramp, a constant speed and a pause. ``--drive`` lists
``KIND:SPEED:SECONDS``: ``forward`` and ``sideways`` (Model M) in m/s, ``turn`` in rad/s, a negative speed the other
way, SECONDS at that speed. The ramps and the pauses come on top.

It runs under the Python that has rby1-sdk and writes the events in the form of ``run_scenario.py``. Only simulator
sessions on this host are accepted (``sdk_smoke.check_address``).

Exit codes (DEC-08): 0 done, 2 usage, 3 rby1-sdk missing, 5 Core refused a step.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from dataclasses import dataclass
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "golden" / "scenarios"))

import sdk_smoke  # noqa: E402
from sdk_session import ScenarioError, SdkSession  # noqa: E402

KINDS = {"forward": "m/s", "sideways": "m/s", "turn": "rad/s"}
MAX_SPEED = {"m/s": 1.0, "rad/s": 1.0}  # a typing error must not become a command; not a limit of the robot


@dataclass(frozen=True)
class DriveSegment:
    kind: str
    speed: float
    seconds: float

    @property
    def linear(self) -> tuple[float, float]:
        return {"forward": (self.speed, 0.0), "sideways": (0.0, self.speed)}.get(self.kind, (0.0, 0.0))

    @property
    def angular(self) -> float:
        return self.speed if self.kind == "turn" else 0.0


def parse_drive(text: str) -> tuple[DriveSegment, ...]:
    """The segments of ``--drive``; an argparse type."""
    return tuple(_parse_segment(part) for part in text.split(","))


def _parse_segment(text: str) -> DriveSegment:
    try:
        kind, speed, seconds = text.split(":")
        segment = DriveSegment(kind, float(speed), float(seconds))
    except ValueError:
        raise argparse.ArgumentTypeError(f"{text!r} is not KIND:SPEED:SECONDS") from None
    if kind not in KINDS:
        raise argparse.ArgumentTypeError(f"unknown movement {kind!r} (one of {', '.join(KINDS)})")
    limit = MAX_SPEED[KINDS[kind]]
    if not 0.0 < abs(segment.speed) <= limit:
        raise argparse.ArgumentTypeError(f"{text!r}: the speed must be up to {limit:g} {KINDS[kind]} and not 0")
    if not (math.isfinite(segment.seconds) and segment.seconds > 0.0):
        raise argparse.ArgumentTypeError(f"{text!r}: the time must be above 0 s")
    return segment


def check_drive(segments: tuple[DriveSegment, ...], model: str) -> None:
    """ValueError for a movement the robot's base cannot make."""
    if model.startswith("a_") and any(segment.kind == "sideways" for segment in segments):
        raise ValueError(f"{model} has two driven wheels and cannot move sideways")


class DriveSession(SdkSession):
    """The scenarios' SDK session with a constant-speed movement.

    A subclass and not a new argument of ``se2_velocity``: the digest of every recorded golden scenario covers
    ``sdk_session.py``.
    """

    def drive(self, segment: DriveSegment, ramp_s: float) -> None:
        sdk = self._sdk
        # Core accelerates during the minimum time, then keeps the velocity for the control hold time.
        command = sdk.RobotCommandBuilder().set_command(
            sdk.ComponentBasedCommandBuilder().set_mobility_command(
                sdk.SE2VelocityCommandBuilder()
                .set_command_header(sdk.CommandHeaderBuilder().set_control_hold_time(segment.seconds))
                .set_minimum_time(ramp_s)
                .set_velocity(list(segment.linear), segment.angular)
            )
        )
        self.event("se2_velocity", linear=list(segment.linear), angular=segment.angular, seconds=segment.seconds,
                   ramp_seconds=ramp_s)
        feedback = self.robot.send_command(command, 10).get()
        self._check(feedback.finish_code == sdk.RobotCommandFeedback.FinishCode.Ok, "se2_velocity_done")


def run_drive(session: DriveSession, segments: tuple[DriveSegment, ...], ramp_s: float, pause_s: float) -> None:
    session.bring_up()
    session.sleep(pause_s)
    for segment in segments:
        session.drive(segment, ramp_s)
        session.sleep(pause_s)


def duration(text: str) -> float:
    """Seconds, 0 or more; an argparse type."""
    seconds = float(text)
    if not (math.isfinite(seconds) and seconds >= 0.0):
        raise argparse.ArgumentTypeError(f"{text!r} is not a time of 0 s or more")
    return seconds


def add_drive_arguments(parser: argparse.ArgumentParser) -> None:
    """How the segments are driven; also options of ``base_motion.py record``."""
    parser.add_argument("--ramp-s", type=duration, default=1.0,
                        help="seconds of each acceleration (default %(default)s)")
    parser.add_argument("--pause-s", type=duration, default=2.0,
                        help="standstill before, between and after the segments (default %(default)s)")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n", 1)[0])
    parser.add_argument("--address", required=True)
    parser.add_argument("--model", required=True, choices=sorted(sdk_smoke.SDK_MODEL_KEY))
    parser.add_argument("--drive", type=parse_drive, required=True, metavar="KIND:SPEED:SECONDS,...")
    parser.add_argument("--events", type=Path, required=True, help="write the timestamped events here (JSON)")
    add_drive_arguments(parser)
    args = parser.parse_args(argv)
    try:
        sdk_smoke.check_address(args.address)
        check_drive(args.drive, args.model)
    except ValueError as error:
        parser.error(str(error))
    try:
        session = DriveSession(args.address, sdk_smoke.SDK_MODEL_KEY[args.model])
    except ImportError as error:
        print(f"base_drive: rby1-sdk is not importable ({error})", file=sys.stderr)
        return 3
    except ScenarioError as error:
        print(f"base_drive: {error}", file=sys.stderr)
        return 5
    code = 0
    try:
        run_drive(session, args.drive, args.ramp_s, args.pause_s)
        session.event("scenario_end", scenario="drive")
    except ScenarioError as error:
        session.event("scenario_failed", reason=str(error))
        print(f"base_drive: {error}", file=sys.stderr)
        code = 5
    finally:
        args.events.write_text(json.dumps({"scenario": "drive", "model": args.model, "address": args.address,
                                           "events": session.events}, indent=1) + "\n", encoding="utf-8")
    return code


if __name__ == "__main__":
    sys.exit(main())
