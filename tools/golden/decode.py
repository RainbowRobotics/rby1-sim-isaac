# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Decode and validate P0 golden logs (.rbylog -> .npz) (P0.03).

Every datagram is checked with the public codec (``rby1_sim.common.rt_protocol``,
P1.02): start/end markers, ``len``, ``N`` against the model's DoF, size and CRC.
The stream is checked for contiguous state ticks, strictly increasing state time
(except at a simulator reset listed in the header's ``resets``, where it restarts)
and non-decreasing record time. Any failure is an error; the exit code is 4 if
there is at least one.

Timing is reported, not judged: ``late_fraction`` (state intervals above 3 ms),
``mean_interval_ms`` and ``max_interval_ms``. When the plant resent its first
state (strict start), the interval after it is the hold while Core starts; it is
reported as ``start_hold_ms`` and left out of the others; so is the interval
across each simulator reset (``reset_hold_ms``). The P0.06 gate on these
numbers (``timing_gate_failures``) lives here so that the recorder and the
torque-stream extractor judge a master the same way.

Usage::

    python tools/golden/decode.py LOG.rbylog [...] [--out-dir DIR] [--json]

The npz holds, per state: ``state_tick``, ``state_ns``, ``t``, ``is_ready``,
``q``, ``dq``, ``current``, ``tau``; per accepted command: ``cmd_tick``,
``cmd_ns``, ``cmd_mode``, ``cmd_target``, ``cmd_fbg``, ``cmd_ff``,
``cmd_finished``, ``cmd_applied`` (the last command of its tick, the one the
plant applied); per gripper record: ``gripper_tick``, ``gripper_ns``,
``gripper_target`` (NaN where the plant applied none).
"""
from __future__ import annotations

import argparse
import json
import sys
from collections import Counter
from dataclasses import asdict, dataclass, field
from pathlib import Path

import numpy as np

_REPO = Path(__file__).resolve().parents[2]
for _path in (_REPO / "src", Path(__file__).resolve().parent):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import rbylog  # noqa: E402
from rbylog import NO_TICK, Direction  # noqa: E402
from rby1_sim.common import rt_protocol  # noqa: E402
from rby1_sim.common.rt_protocol import PacketCheck, PacketKind  # noqa: E402

# Joint count of the real-time protocol per simulator model key (C++ kRobotDOF).
EXPECTED_DOF = {"a": 24, "m": 26, "m_v1.3": 26}
LATE_INTERVAL_NS = 3_000_000  # P0.06: a state interval above 3 ms is late
LATE_FRACTION_GATE = 0.01  # P0.06: a master needs fewer than 1 % late intervals

_KIND = {
    Direction.STATE: PacketKind.STATE,
    Direction.STATE_RESEND: PacketKind.STATE,
    Direction.COMMAND: PacketKind.COMMAND,
    Direction.COMMAND_REJECTED: PacketKind.COMMAND,
}


@dataclass
class Report:
    path: str
    model: str | None
    expected_dof: int | None
    records: dict[str, int] = field(default_factory=dict)
    states: int = 0
    applied_commands: int = 0
    superseded_commands: int = 0
    unanswered_state_ticks: int = 0
    packet_errors: dict[str, int] = field(default_factory=dict)
    stream_errors: list[str] = field(default_factory=list)
    late_fraction: float | None = None
    mean_interval_ms: float | None = None
    max_interval_ms: float | None = None
    start_hold_ms: float | None = None
    reset_hold_ms: list[float] = field(default_factory=list)

    @property
    def error_count(self) -> int:
        return sum(self.packet_errors.values()) + len(self.stream_errors)

    @property
    def lockstep(self) -> bool:
        """Every state tick was answered by exactly one applied command, and no command answered a missing state."""
        return self.states > 0 and self.states == self.applied_commands and self.unanswered_state_ticks == 0


def timing_gate_failures(errors: int, lockstep: bool, late_fraction: float | None) -> list[str]:
    """Why a recording cannot be a P0.06 master (empty: it can). Plan rule: otherwise discard and re-record."""
    failures = []
    if errors:
        failures.append(f"{errors} decode errors")
    if not lockstep:
        failures.append("not lockstep")
    if late_fraction is None:
        failures.append("no state intervals")
    elif late_fraction >= LATE_FRACTION_GATE:
        failures.append(f"late intervals {late_fraction:.2%} >= {LATE_FRACTION_GATE:.0%}")
    return failures


def check_stream(records: list[rbylog.Record], report: Report) -> None:
    """Ordering checks that do not need the packet contents."""
    previous_ns = None
    for i, record in enumerate(records):
        if rbylog.direction_name(record.direction).startswith("unknown_"):
            report.stream_errors.append(f"record {i}: unknown direction {record.direction}")
        if previous_ns is not None and record.ns < previous_ns:
            report.stream_errors.append(f"record {i}: time goes back ({record.ns} < {previous_ns} ns)")
        previous_ns = record.ns
        if record.direction == Direction.GRIPPER_TARGET and len(record.payload) % 8:
            report.stream_errors.append(f"record {i}: gripper payload of {len(record.payload)} bytes")

    state_ticks = [r.tick for r in records if r.direction == Direction.STATE]
    for i in range(1, len(state_ticks)):
        if state_ticks[i] != state_ticks[i - 1] + 1:
            report.stream_errors.append(f"state ticks jump {state_ticks[i - 1]} -> {state_ticks[i]}")
    command_ticks = [r.tick for r in records if r.direction == Direction.COMMAND]
    for i in range(1, len(command_ticks)):
        if command_ticks[i] < command_ticks[i - 1]:
            report.stream_errors.append(f"command ticks go back {command_ticks[i - 1]} -> {command_ticks[i]}")


def decode(path: Path) -> tuple[Report, dict[str, np.ndarray]]:
    log = rbylog.read(path)
    model = log.header.get("model")
    expected_dof = EXPECTED_DOF.get(model) if model else None
    report = Report(path=str(path), model=model, expected_dof=expected_dof)
    if expected_dof is None:
        report.stream_errors.append(f"unknown model {model!r}: cannot check N")
    records = list(log.records())
    report.records = dict(Counter(rbylog.direction_name(r.direction) for r in records))
    check_stream(records, report)

    packet_errors: Counter[str] = Counter()
    states: list[tuple[int, int, rt_protocol.RobotState]] = []
    commands: list[tuple[int, int, rt_protocol.RobotCommand]] = []
    grippers: list[tuple[int, int, bytes]] = []
    for record in records:
        kind = _KIND.get(record.direction)
        if kind is not None:
            check = rt_protocol.validate(record.payload, kind, expected_dof)
            if check is not PacketCheck.OK:
                packet_errors[f"{rbylog.direction_name(record.direction)}:{check.name}"] += 1
                continue
            if record.direction == Direction.COMMAND_REJECTED:
                # The plant's codec refused a datagram the public codec accepts: the two codecs disagree.
                packet_errors["command_rejected:ACCEPTED_BY_PUBLIC_CODEC"] += 1
        if record.direction == Direction.STATE:
            states.append((record.tick, record.ns, rt_protocol.parse_robot_state_packet(record.payload)))
        elif record.direction == Direction.COMMAND:
            commands.append((record.tick, record.ns, rt_protocol.parse_robot_command_packet(record.payload)))
        elif record.direction == Direction.GRIPPER_TARGET:
            grippers.append((record.tick, record.ns, record.payload))
    report.packet_errors = dict(packet_errors)

    # The plant resends its first state while it waits for Core (strict start): that interval is a start hold.
    resend_ticks = {r.tick for r in records if r.direction == Direction.STATE_RESEND}
    start_held = bool(states) and states[0][0] in resend_ticks
    reset_ticks = {int(reset["tick"]) for reset in log.header.get("resets") or ()}
    arrays = _state_arrays(states, report, start_held, reset_ticks)
    arrays.update(_command_arrays(commands, report, {tick for tick, _, _ in states}))
    arrays.update(_gripper_arrays(grippers))
    return report, arrays


def _state_arrays(states: list, report: Report, start_held: bool,
                  reset_ticks: set[int] = frozenset()) -> dict[str, np.ndarray]:
    report.states = len(states)
    t = np.array([s.t for _, _, s in states], dtype=np.float64)
    ns = np.array([n for _, n, _ in states], dtype=np.uint64)
    ticks = np.array([tick for tick, _, _ in states], dtype=np.int64)
    if len(t) > 1:
        # Interval i ends at state i + 1; one that ends at the first state after a reset is the reset itself.
        after_reset = np.isin(ticks[1:], list(reset_ticks))
        bad = np.flatnonzero((np.diff(t) <= 0.0) & ~after_reset)
        report.stream_errors.extend(f"state t not increasing at state {i + 1}" for i in bad[:10])
        if len(bad) > 10:
            report.stream_errors.append(f"... {len(bad) - 10} more non-increasing state times")
        intervals = np.diff(ns.astype(np.int64))
        report.reset_hold_ms = [float(x) / 1e6 for x in intervals[after_reset]]
        keep = ~after_reset
        if start_held:
            # The first interval lasts until Core's first command (seconds), not a stall of the stepping loop.
            report.start_hold_ms = float(intervals[0]) / 1e6
            keep[0] = False
        intervals = intervals[keep]
        if intervals.size:
            report.late_fraction = float(np.mean(intervals > LATE_INTERVAL_NS))
            report.mean_interval_ms = float(intervals.mean()) / 1e6
            report.max_interval_ms = float(intervals.max()) / 1e6
    dof = report.expected_dof or (len(states[0][2].position) if states else 0)

    def stack(name: str, dtype) -> np.ndarray:
        return np.array([getattr(s, name) for _, _, s in states], dtype=dtype).reshape(len(states), dof)

    return {
        "state_tick": np.array([tick for tick, _, _ in states], dtype=np.uint32),
        "state_ns": ns,
        "t": t,
        "is_ready": stack("is_ready", bool),
        "q": stack("position", np.float64),
        "dq": stack("velocity", np.float64),
        "current": stack("current", np.float64),
        "tau": stack("torque", np.float64),
    }


def _command_arrays(commands: list, report: Report, state_ticks: set[int]) -> dict[str, np.ndarray]:
    ticks = np.array([tick for tick, _, _ in commands], dtype=np.uint32)
    applied = np.zeros(len(commands), dtype=bool)
    last_index: dict[int, int] = {}
    for i, (tick, _, _) in enumerate(commands):
        last_index[tick] = i
    applied[list(last_index.values())] = True
    answered = {tick for tick in last_index if tick != NO_TICK}
    report.applied_commands = len(answered)
    report.superseded_commands = len(commands) - len(last_index)
    report.unanswered_state_ticks = len(state_ticks - answered)
    orphan = answered - state_ticks
    if orphan:
        report.stream_errors.append(f"{len(orphan)} commands answer a tick with no recorded state")
    dof = report.expected_dof or (len(commands[0][2].target) if commands else 0)

    def stack(name: str, dtype) -> np.ndarray:
        return np.array([getattr(c, name) for _, _, c in commands], dtype=dtype).reshape(len(commands), dof)

    return {
        "cmd_tick": ticks,
        "cmd_ns": np.array([n for _, n, _ in commands], dtype=np.uint64),
        "cmd_mode": stack("mode", bool),
        "cmd_target": stack("target", np.float64),
        "cmd_fbg": stack("feedback_gain", np.uint32),
        "cmd_ff": stack("feedforward_torque", np.float64),
        "cmd_finished": np.array([c.finished for _, _, c in commands], dtype=bool),
        "cmd_applied": applied,
    }


def _gripper_arrays(grippers: list) -> dict[str, np.ndarray]:
    width = max((len(p) // 8 for _, _, p in grippers), default=0)
    targets = np.full((len(grippers), width), np.nan)
    for i, (_, _, payload) in enumerate(grippers):
        values = np.frombuffer(payload, dtype="<f8")
        targets[i, : len(values)] = values
    return {
        "gripper_tick": np.array([tick for tick, _, _ in grippers], dtype=np.uint32),
        "gripper_ns": np.array([n for _, n, _ in grippers], dtype=np.uint64),
        "gripper_target": targets,
    }


def summary(report: Report) -> dict:
    return {**asdict(report), "errors": report.error_count, "lockstep": report.lockstep}


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("logs", nargs="+", help=".rbylog files")
    p.add_argument("--out-dir", help="write <stem>.npz here (default: next to each log)")
    p.add_argument("--no-npz", action="store_true", help="validate only")
    p.add_argument("--json", action="store_true", help="print one JSON summary per log")
    args = p.parse_args(argv)

    total_errors = 0
    for name in args.logs:
        path = Path(name)
        try:
            report, arrays = decode(path)
        except (OSError, rbylog.RbylogError) as exc:
            print(f"decode: {path}: {exc}", file=sys.stderr)
            return 3
        total_errors += report.error_count
        if not args.no_npz:
            out_dir = Path(args.out_dir) if args.out_dir else path.parent
            out_dir.mkdir(parents=True, exist_ok=True)
            np.savez_compressed(out_dir / f"{path.name.removesuffix('.rbylog')}.npz", **arrays)
        if args.json:
            print(json.dumps(summary(report), sort_keys=True))
        else:
            print(
                f"{path.name}: model={report.model} states={report.states} applied_commands={report.applied_commands} "
                f"superseded={report.superseded_commands} unanswered={report.unanswered_state_ticks} "
                f"lockstep={report.lockstep} late={report.late_fraction} max_interval_ms={report.max_interval_ms} "
                f"start_hold_ms={report.start_hold_ms} reset_hold_ms={report.reset_hold_ms} "
                f"errors={report.error_count}"
            )
            for key, count in sorted(report.packet_errors.items()):
                print(f"  packet error {key}: {count}")
            for message in report.stream_errors:
                print(f"  stream error: {message}")
    return 4 if total_errors else 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except SystemExit:
        raise
    except Exception as exc:  # DEC-08: an unexpected failure is an internal error
        import traceback

        traceback.print_exc()
        print(f"decode: internal error: {exc!r}", file=sys.stderr)
        sys.exit(70)
