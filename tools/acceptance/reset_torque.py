# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""P3.10 torque acceptance on a Core servo trace: is a reset as gentle as a fresh session? (DEC-74)

    python tools/acceptance/reset_torque.py TRACE.json [--fresh TRACE.json] [--json OUT]

``TRACE`` is a servo trace of a session that was reset at least once (``traced_session.py``, any engine). Its first
epoch, or the first epoch of ``--fresh``, is the fresh session every reset is compared with, in three checks:

- ``commands``: the command table and the driver's working values of the first ``COMMAND_TICKS`` ticks are
  bit-identical, so the reset gives Core the start of a fresh session. Send no SDK command in those ticks (0.4 s).
- ``relink``: no joint's largest ``|tau|`` of the first ``WINDOW_TICKS`` ticks (the brake hold taking the robot) is
  above the fresh session's by more than the margin of the plan row, 5 % (plus ``NOISE_NM``).
- ``enable``: the same for the first ticks after the control manager is enabled, which is the first change of a
  commanded target: the servo takes the robot over from the brake hold. Both windows must be a hold. A motion that
  starts within them (a script that moves right after ``enable_control_manager``) puts its own torque into the peak,
  so the check then has no verdict: wait 0.1 s before the first command.

Not judged: the brake handover when Core powers off for the reset, just before the world reset. Those ticks still
belong to the epoch before, and a fresh session has no such moment to compare with. The largest tick-to-tick step of
that epoch's last ``WINDOW_TICKS`` ticks is reported as ``power_off_before``; a PASS says nothing about it.

The plan row compares with ``hold + 5 %``. A fresh session does not meet that either, because taking the robot over
is a transient, not a steady hold, so the reference is the fresh session and the margin stays. The tool says nothing
about a FAULT after the reset: ``rby1-sim reset`` and ``status`` report that.

Exit codes (DEC-08): 0 every check of every reset passed, 2 usage, 3 a trace cannot be read or holds no reset,
4 a check failed or has no verdict.
"""
from __future__ import annotations

import argparse
import json
import sys
from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path

import numpy as np

GOLDEN_TOOLS = Path(__file__).resolve().parents[1] / "golden"
if str(GOLDEN_TOOLS) not in sys.path:
    sys.path.insert(0, str(GOLDEN_TOOLS))

import golden_format  # noqa: E402

COMMAND_TICKS = 200
COMMAND_COLUMNS = ("cmd_mode", "cmd_target", "cmd_fbg_u32", "cmd_ff", "target_pos", "delayed_target", "fbg_eff",
                   "ff_eff")
WINDOW_TICKS = 16
MARGIN = 0.05     # the plan row's 5 %
NOISE_NM = 0.01   # keeps joints that carry no load out of the verdict
TARGET_CHANGE_RAD = 1e-6  # enabling replaces the zero targets of the idle command table by the robot's position


@dataclass(frozen=True)
class Epoch:
    """The rows of one link epoch, from its reset row to the next one."""

    label: str
    joint_names: tuple[str, ...]
    columns: Mapping[str, np.ndarray]

    def enable_row(self) -> int | None:
        changed = np.abs(np.diff(self.columns["cmd_target"], axis=0)).max(axis=1) > TARGET_CHANGE_RAD
        rows = np.flatnonzero(changed)
        return int(rows[0]) + 1 if rows.size else None


def read_epochs(path: Path) -> list[Epoch]:
    stem = Path(str(path).removesuffix(".json").removesuffix(".f64"))
    header, data = golden_format.read_vector(stem, schema="rby1.servo.golden")
    names = tuple(header["ext"]["joint_names"])
    starts = [int(row) for row in np.flatnonzero(data["reset"][:, 0])]
    if not starts:
        raise ValueError(f"{path}: no reset row, so no epoch starts in it")
    stops = [*starts[1:], len(data["reset"])]
    return [Epoch(f"{stem.name}#{number}", names, {name: values[start:stop] for name, values in data.items()})
            for number, (start, stop) in enumerate(zip(starts, stops), start=1)]


def commands_check(fresh: Epoch, reset: Epoch) -> dict:
    if min(len(fresh.columns["tau_out"]), len(reset.columns["tau_out"])) < COMMAND_TICKS:
        return _no_verdict(f"an epoch is shorter than {COMMAND_TICKS} ticks")
    differing = [name for name in COMMAND_COLUMNS
                 if not np.array_equal(fresh.columns[name][:COMMAND_TICKS], reset.columns[name][:COMMAND_TICKS],
                                       equal_nan=True)]
    return {"passed": not differing, "ticks": COMMAND_TICKS, "differing_columns": differing}


def peak_check(fresh: Epoch, reset: Epoch, fresh_row: int, reset_row: int) -> dict:
    fresh_tau, reset_tau = (epoch.columns["tau_out"][row:row + WINDOW_TICKS]
                            for epoch, row in ((fresh, fresh_row), (reset, reset_row)))
    if min(len(fresh_tau), len(reset_tau)) < WINDOW_TICKS:
        return _no_verdict(f"an epoch ends within {WINDOW_TICKS} ticks of the window's start")
    fresh_peak, reset_peak = np.abs(fresh_tau).max(axis=0), np.abs(reset_tau).max(axis=0)
    limit = (1.0 + MARGIN) * fresh_peak + NOISE_NM
    over = np.flatnonzero(~(reset_peak <= limit))  # a NaN torque is over
    closest = int(np.argmin(limit - reset_peak))
    return {"passed": over.size == 0, "ticks": WINDOW_TICKS,
            "closest_to_limit": _joint_row(fresh, closest, fresh_peak, reset_peak, limit),
            "over": [_joint_row(fresh, int(j), fresh_peak, reset_peak, limit) for j in over]}


def enable_check(fresh: Epoch, reset: Epoch) -> dict:
    rows = fresh.enable_row(), reset.enable_row()
    if None in rows:
        return _no_verdict("the control manager was not enabled in an epoch, or the trace ends before it")
    moving = [epoch.label for epoch, row in zip((fresh, reset), rows)
              if np.ptp(epoch.columns["cmd_target"][row:row + WINDOW_TICKS], axis=0).max() > TARGET_CHANGE_RAD]
    measured = peak_check(fresh, reset, *rows)
    if moving:
        return {**measured, **_no_verdict(f"a commanded motion starts within {WINDOW_TICKS} ticks of the enable in "
                                          f"{', '.join(moving)}: hold the robot there first")}
    return measured


def power_off_step(previous: Epoch) -> dict | None:
    """Largest tick-to-tick torque step at the end of the epoch a reset ended (``None``: a single tick)."""
    tail = previous.columns["tau_out"][-WINDOW_TICKS:]
    if len(tail) < 2:
        return None
    steps = np.abs(np.diff(tail, axis=0))
    row, joint = np.unravel_index(int(np.argmax(steps)), steps.shape)
    return {"judged": False, "ticks": len(tail), "joint": previous.joint_names[joint],
            "step_nm": float(steps[row, joint]), "from_nm": float(tail[row, joint]),
            "to_nm": float(tail[row + 1, joint]), "ticks_before_reset": len(tail) - 1 - int(row)}


def _no_verdict(reason: str) -> dict:
    return {"passed": None, "reason": reason}


def _joint_row(epoch: Epoch, joint: int, fresh: np.ndarray, reset: np.ndarray, limit: np.ndarray) -> dict:
    return {"joint": epoch.joint_names[joint], "fresh_nm": float(fresh[joint]), "reset_nm": float(reset[joint]),
            "limit_nm": float(limit[joint])}


def judge(trace: Path, fresh_trace: Path | None = None) -> dict:
    epochs = read_epochs(trace)
    fresh = epochs[0] if fresh_trace is None else read_epochs(fresh_trace)[0]
    if len(epochs) < 2:
        raise ValueError(f"{trace}: one epoch, so the session was not reset while it was traced")
    if fresh.joint_names != epochs[0].joint_names:
        raise ValueError(f"{fresh_trace}: joints differ from {trace}")
    resets = [{"epoch": epoch.label, "commands": commands_check(fresh, epoch),
               "relink": peak_check(fresh, epoch, 0, 0), "enable": enable_check(fresh, epoch),
               "power_off_before": power_off_step(previous)}
              for previous, epoch in zip(epochs, epochs[1:])]
    return {"schema": "rby1.sim.acceptance.reset_torque", "schema_version": "1.0", "decision": "DEC-74",
            "fresh": fresh.label, "resets": resets,
            "rule": f"|tau| peak of the reset <= {1.0 + MARGIN:g} x the fresh session's + {NOISE_NM:g} N*m per joint",
            "passed": all(reset[check]["passed"] is True
                          for reset in resets for check in ("commands", "relink", "enable"))}


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n", 1)[0])
    parser.add_argument("trace", type=Path, help="servo trace of a session with at least one reset")
    parser.add_argument("--fresh", type=Path, help="servo trace of the fresh session (default: the first epoch)")
    parser.add_argument("--json", type=Path)
    args = parser.parse_args(argv)
    try:
        result = judge(args.trace, args.fresh)
    except (OSError, ValueError, KeyError) as error:
        print(f"reset_torque: {error}", file=sys.stderr)
        return 3
    text = json.dumps(result, indent=1)
    if args.json:
        args.json.write_text(text + "\n", encoding="utf-8")
    print(text)
    return 0 if result["passed"] else 4


if __name__ == "__main__":
    sys.exit(main())
