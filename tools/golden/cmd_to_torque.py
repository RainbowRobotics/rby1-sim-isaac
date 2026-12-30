#!/usr/bin/env python3
# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Extract the command -> torque stream T of a closed-loop master (P0.10, L4 input).

    python tools/golden/cmd_to_torque.py MASTER.rbylog [...] --src SRC --out-dir DIR
    python tools/golden/cmd_to_torque.py MASTER.rbylog [...] --src SRC --check-only

For every strict-start master (P0.06), the recorded state positions q and the
applied Core commands C go through the real 4bb8828 servo (RBY1Task and
PDController behind stubs, servo_harness.py) in the plant's own order::

    pre_step (no command yet) -> [physics] -> state 0 -> post_physics_step(q0) -> pre_step(C0) -> [physics] -> state 1 ...

so row j of T is the torque applied in the physics step that produced state j.
T's ``tau_drive`` must equal the ``torque`` field of every recorded state bit
for bit (the plant reports the drive torque, before friction). ``tau_out`` is
the effort the plant handed to the engine. Where friction acts depends on the
master's friction model (DEC-03, written to the header as resolved by the servo
config):

- ``engine`` (``RBY1_FRICTION_MODEL=physx``, the default, and every P0.06
  master): PhysX joint friction acts inside the engine, ``tau_out`` equals
  ``tau_drive``, and a torque-only plant fed T must keep the PhysX joint
  friction to reproduce the recording.
- ``torque``: ``tau_out`` = ``tau_drive`` + the servo's friction torque, and the
  engine applies no joint friction.

With a gripper, row j also holds the gripper target the plant applied in that
step (NaN where it applied none). A torque-only plant fed T from the same
initial state must reproduce the recording (L4, P3).

The wheel positions in the state are already unwrapped multi-turn sums, and
the raw angles behind them cannot be recovered exactly, so after the first
observation the task takes them as recorded (``feed_recorded_wheel_positions``).
The position check therefore covers body joints only, and rows 0 .. rows-2
(the last state answers no step). It confirms the task's own state path; the
row alignment itself is what the ``tau_drive`` check (and the offline test with
a hand-computed torque) proves.

A master that fails the P0.06 timing gate (``decode.timing_gate_failures``)
still gives a stream, but its header says ``provisional: true`` with the
reasons; P0.07/P0.09 adopt only streams with ``provisional: false``.

Every master runs in a fresh process (``config.py`` reads the servo settings
at import), with exactly the master's ``RBY1_*`` settings from its header.

Output (``--out-dir``): ``<stem>.torque.json`` + ``<stem>.torque.f64``, the
DEC-19 container (JSON header with the DEC-19 keys, column-major little-endian
float64) with schema ``rby1.sim.torque_stream`` 1.0. ``scenario`` is the closed-
loop scenario (G1..G7) and ``variant`` the physics device of the master. T comes
from a private recording, so it stays private too (DEC-28): the tool refuses an
output directory inside the repository. ``--check-only`` writes nothing next to
the masters; worker results pass through a private temporary directory.

Exit codes (DEC-08): 0 every master matches, 2 usage, 3 a master or source
cannot be used, 4 a mismatch, 70 internal error.
"""
from __future__ import annotations

import argparse
import contextlib
import hashlib
import json
import os
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
for _path in (HERE, REPO / "src"):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import golden_provenance as prov  # noqa: E402
import rbylog  # noqa: E402
from golden_format import Column, dumps_json, encode_payload, read_vector  # noqa: E402
from rbylog import NO_TICK  # noqa: E402

SCHEMA = "rby1.sim.torque_stream"
SCHEMA_VERSION = "1.0"
ROBOT_LABELS = {"a": "a_1.2", "m": "m_1.2", "m_v1.3": "m_1.3"}  # harness model key -> servo_harness.ROBOTS
DEFAULT_PARAMS = REPO / "tests/golden/servo/params"
# servo config value -> DEC-03 friction model (the legacy "physx" means the engine applies it)
FRICTION_MODELS = {"physx": "engine", "torque": "torque"}
SERVO_MODEL = "v1"  # DEC-29: the frozen 4bb8828 Python servo


class StreamError(Exception):
    """A master cannot be turned into a torque stream (exit 3)."""


# ---------------------------------------------------------------------------
# Inputs
# ---------------------------------------------------------------------------


def load_master(path: Path) -> tuple[dict, dict[str, np.ndarray], list[str]]:
    """Header, decoded arrays and the P0.06 gate failures (empty for a real master) of a strict-start log."""
    # decode imports the rby1_sim package; a worker imports it only after the servo modules (one load per process)
    import decode

    header, _ = rbylog.read_header_and_raw_body(path)
    if not header.get("strict_start"):
        raise StreamError(f"{path.name}: not a strict-start master (its window does not start at plant tick 0)")
    if not header.get("complete"):
        raise StreamError(f"{path.name}: incomplete window")
    report, arrays = decode.decode(path)
    if report.error_count or not report.lockstep:
        raise StreamError(f"{path.name}: decode errors {report.error_count}, lockstep {report.lockstep}")
    if int(arrays["state_tick"][0]) != 0:
        raise StreamError(f"{path.name}: the first state is tick {arrays['state_tick'][0]}, not 0")
    return header, arrays, decode.timing_gate_failures(report.error_count, report.lockstep, report.late_fraction)


def plant_servo_sources(header: dict) -> dict[str, str]:
    return {key: header.get("sources", {}).get(key) for key in prov.SOURCE_BLOB_SHAS}


def torque_limits(params_dir: Path, label: str) -> dict[str, float]:
    """USD maxForce per joint from the P0.04 dump; every variant must agree (the USD is the same)."""
    limits = None
    for path in sorted(params_dir.glob(f"{label}__*.json")):
        joints = json.loads(path.read_text())["joints"]
        these = {joint["name"]: joint["torque_limit"] for joint in joints}
        if limits is not None and these != limits:
            raise StreamError(f"{path.name}: torque limits differ between servo variants")
        limits = these
    if limits is None:
        raise StreamError(f"no {label}__*.json parameter dump in {params_dir}")
    return limits


def applied_commands(arrays: dict[str, np.ndarray]) -> dict[int, int]:
    """State tick -> index of the command the plant applied after it (the last accepted one of that tick)."""
    applied = np.flatnonzero(arrays["cmd_applied"])
    return {int(arrays["cmd_tick"][i]): int(i) for i in applied if int(arrays["cmd_tick"][i]) != NO_TICK}


def gripper_rows(arrays: dict[str, np.ndarray], rows: int) -> np.ndarray | None:
    """Row j = gripper target applied in the step that produced state j (record tick j-1; NO_TICK -> row 0)."""
    targets = arrays["gripper_target"]
    if targets.shape[0] == 0 or targets.shape[1] == 0:
        return None
    out = np.full((rows, targets.shape[1]), np.nan)
    for tick, target in zip(arrays["gripper_tick"], targets):
        row = 0 if int(tick) == NO_TICK else int(tick) + 1
        if row < rows:
            out[row] = target
    return out


# ---------------------------------------------------------------------------
# Wheel positions
# ---------------------------------------------------------------------------


def feed_recorded_wheel_positions(task) -> None:
    """Make the task take the recorded multi-turn wheel positions as they are.

    The state holds wheel angles already unwrapped into a multi-turn float64 sum; the raw float32 angles behind
    it cannot be recovered exactly (the unwrap rounds every delta through a +/-pi shift), and the unwrap is state
    bookkeeping, not servo. The first observation still runs the task's own code: there the recorded angle is
    the raw one, and the task aligns the wheel targets to it. Instance attribute, so the class stays untouched.
    """
    unwrap = task._update_wheel_multiturn_position
    mobility_dof = task.model_config.mobility_dof

    def recorded(raw_q: np.ndarray) -> np.ndarray:
        if task._wheel_multiturn_position is None:
            if np.any(np.abs(np.asarray(raw_q)[:mobility_dof]) > np.pi):
                raise StreamError("the first wheel position is not a raw angle")
            return unwrap(raw_q)
        q = np.asarray(raw_q, dtype=float).copy()
        task._wheel_multiturn_position[:] = q[:mobility_dof]
        task._wheel_raw_position_prev[:] = q[:mobility_dof]
        return q

    task._update_wheel_multiturn_position = recorded


# ---------------------------------------------------------------------------
# Worker: one master, one process
# ---------------------------------------------------------------------------


def run_servo(modules, header: dict, arrays: dict[str, np.ndarray], params_dir: Path) -> dict[str, np.ndarray]:
    from servo_harness import Command, ServoRig

    label = ROBOT_LABELS[header["model"]]
    rig = ServoRig(modules, label, torque_limits(params_dir, label), reset_rule="python")
    task, robot, bridge = rig.task, rig.robot, rig.bridge
    q = arrays["q"]
    rows, n = q.shape
    if tuple(rig.joint_names) != tuple(task.model_config.cpp_joint_names) or n != len(rig.joint_names):
        raise StreamError(f"the master has {n} joints, the servo {len(rig.joint_names)}")
    feed_recorded_wheel_positions(task)
    commands = applied_commands(arrays)
    tau_drive = np.empty((rows, n))
    tau_out = np.empty((rows, n))
    q_observed = np.empty((rows - 1, n))  # the last state answers no step of the window
    dt = rig.dt

    def capture(row: int) -> None:
        tau_drive[row] = task._drive_torque
        tau_out[row] = robot.last_efforts[task.joint_indices]

    with contextlib.redirect_stdout(sys.stderr):  # the task prints its real-time factor every 500 steps
        task.pre_step(0, 0.0)  # the plant's step before state 0: no command yet
        capture(0)
        for k in range(rows - 1):
            robot.set_positions_sdk_order(task.joint_indices, q[k])
            task.post_physics_step(dt)
            q_observed[k] = task._state_q
            index = commands.get(k)
            if index is not None:
                bridge.push(Command(arrays["cmd_mode"][index], arrays["cmd_target"][index],
                                    arrays["cmd_fbg"][index], arrays["cmd_ff"][index]))
            task.pre_step(k + 1, (k + 1) * dt)
            capture(k + 1)
    friction = FRICTION_MODELS.get(modules.config.FRICTION_MODEL)
    if friction is None:
        raise StreamError(f"unknown servo friction model {modules.config.FRICTION_MODEL!r}")
    return {"tau_drive": tau_drive, "tau_out": tau_out, "q_observed": q_observed,
            "body": slice(task.model_config.mobility_dof, n), "friction_model": friction}


def compare(expected: np.ndarray, actual: np.ndarray) -> dict:
    same = expected.view(np.uint64) == actual.view(np.uint64)
    bad = np.argwhere(~same)
    result = {"bitwise": bool(same.all()), "mismatches": int(bad.shape[0])}
    if bad.size:
        row, col = (int(x) for x in bad[0])
        result.update(first_row=row, first_joint=col, max_abs=float(np.max(np.abs(expected - actual))))
    return result


def worker(master: Path, src: Path, params_dir: Path, out_dir: Path | None, result_path: Path) -> int:
    from servo_harness import load_servo_modules

    modules = load_servo_modules(src)  # before anything imports rby1_sim: the servo code loads once per process
    header, arrays, gate_failures = load_master(master)
    plant_sources = plant_servo_sources(header)
    if plant_sources != prov.SOURCE_BLOB_SHAS:
        raise StreamError(f"{master.name}: the plant did not run the frozen {prov.SOURCE_COMMIT[:7]} servo sources")
    out = run_servo(modules, header, arrays, params_dir)
    body = out["body"]
    checks = {
        # body joints, rows 0 .. rows-2: the wheels are fed as recorded and the last state answers no step
        "body_q_observed_vs_state_q": compare(arrays["q"][:-1, body], out["q_observed"][:, body]),
        "tau_drive_vs_state_torque": compare(arrays["tau"], out["tau_drive"]),
    }
    rows = arrays["q"].shape[0]
    gripper = gripper_rows(arrays, rows)
    result = {"master": master.name, "rows": rows, "checks": checks, "friction_model": out["friction_model"],
              "tau_out_equals_tau_drive": bool(np.array_equal(out["tau_out"], out["tau_drive"])),
              "provisional": bool(gate_failures), "gate_failures": gate_failures,
              "src_frozen": prov.is_frozen_source(src), "gripper_rows": gripper is not None}
    if out_dir is not None:
        result["torque_stream"] = write_stream(out_dir, master, header, out, gripper, checks, src, gate_failures)
    result_path.write_text(json.dumps(result))
    return 0 if all(c["bitwise"] for c in checks.values()) else 4


def write_stream(out_dir: Path, master: Path, header: dict, out: dict, gripper: np.ndarray | None,
                 checks: dict, src: Path, gate_failures: list[str]) -> str:
    rows, n = out["tau_drive"].shape
    columns = [Column("tick", 1, "state tick produced by the step"), Column("tau_drive", n, "N*m"),
               Column("tau_out", n, "N*m")]
    data = {"tick": np.arange(rows, dtype=np.float64), "tau_drive": out["tau_drive"], "tau_out": out["tau_out"]}
    if gripper is not None:
        columns.append(Column("gripper_target", gripper.shape[1], "m (NaN: none applied)"))
        data["gripper_target"] = gripper
    payload = encode_payload(columns, data, rows)
    stem = master.name.removesuffix(".rbylog")
    label = ROBOT_LABELS[header["model"]]
    scenario = header.get("scenario") or {}
    document = {
        "schema": SCHEMA,
        "schema_version": SCHEMA_VERSION,
        "robot": label.split("_")[0],
        "model_version": label.split("_")[1],
        "scenario": scenario.get("name"),
        "variant": header.get("physics_device"),
        "servo_model": SERVO_MODEL,
        "friction_model": out["friction_model"],
        "friction_note": "engine: PhysX joint friction acts inside the engine, so tau_out == tau_drive and a "
                         "torque-only plant must keep PhysX joint friction; torque: tau_out = tau_drive + servo "
                         "friction torque",
        "tau_out_equals_tau_drive": bool(np.array_equal(out["tau_out"], out["tau_drive"])),
        "provisional": bool(gate_failures),
        "provisional_reasons": gate_failures,
        "model": header["model"],
        "rows": "row j = torque applied in the physics step that produced state j (row 0: the step before "
                "state 0, before any command)",
        "dt": header.get("dt"),
        "ticks": rows,
        "columns": [c.as_header() for c in columns],
        "byte_order": "little",
        "dtype": "float64",
        "layout": "column-major",
        "payload_sha256": hashlib.sha256(payload).hexdigest(),
        "generator": prov.golden_generator_block(src),
        "master": {
            "file": master.name,
            "sha256": hashlib.sha256(master.read_bytes()).hexdigest(),
            "scenario": scenario,
            "physics_device": header.get("physics_device"),
            "image_digest": (header.get("image") or {}).get("digest"),
            "source_commit": header.get("source_commit"),
            "env": header.get("env"),
        },
        "servo": {"frozen_source": prov.is_frozen_source(src)},
        "checks": checks,
    }
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / f"{stem}.torque.f64").write_bytes(payload)
    (out_dir / f"{stem}.torque.json").write_text(dumps_json(document), encoding="utf-8")
    return f"{stem}.torque"


def read_stream(stem: Path) -> tuple[dict, dict[str, np.ndarray]]:
    """Read a torque stream (``<stem>.torque``), checking its schema, size and payload hash."""
    return read_vector(stem, schema=SCHEMA)


# ---------------------------------------------------------------------------
# Driver
# ---------------------------------------------------------------------------


def worker_env(header: dict) -> dict[str, str]:
    """This environment without any RBY1_* setting, plus exactly the master's."""
    env = {k: v for k, v in os.environ.items() if not k.startswith("RBY1_")}
    env.update({k: str(v) for k, v in (header.get("env") or {}).items() if k.startswith("RBY1_")})
    return env


def inside_repository(path: Path) -> bool:
    resolved = path.resolve()
    return resolved == REPO or REPO in resolved.parents


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("masters", nargs="+", help="strict-start .rbylog masters")
    p.add_argument("--src", required=True, help="simulator src/ with the servo code (the 4bb8828 snapshot)")
    p.add_argument("--params-dir", default=str(DEFAULT_PARAMS), help="P0.04 parameter dumps (default: %(default)s)")
    target = p.add_mutually_exclusive_group(required=True)
    target.add_argument("--out-dir", help="write <stem>.torque.json/.f64 here (outside the repository)")
    target.add_argument("--check-only", action="store_true", help="compare only, write nothing")
    p.add_argument("--summary", help="write the per-master results here (JSON)")
    p.add_argument("--worker", action="store_true", help=argparse.SUPPRESS)
    p.add_argument("--result", help=argparse.SUPPRESS)
    args = p.parse_args(argv)

    src, params_dir = Path(args.src), Path(args.params_dir)
    out_dir = Path(args.out_dir) if args.out_dir else None
    if args.worker:
        try:
            return worker(Path(args.masters[0]), src, params_dir, out_dir, Path(args.result))
        except StreamError as exc:
            Path(args.result).write_text(json.dumps({"master": Path(args.masters[0]).name, "error": str(exc)}))
            print(f"cmd_to_torque: {exc}", file=sys.stderr)
            return 3

    if out_dir is not None and inside_repository(out_dir):
        print("cmd_to_torque: torque streams of private recordings stay out of the repository (DEC-28)",
              file=sys.stderr)
        return 3
    if not prov.has_servo_sources(src):
        print(f"cmd_to_torque: {src} holds no simulator servo sources (the rby1_sim package has none since P3.03; "
              f"use a {prov.SOURCE_COMMIT[:7]} src/ from git archive)", file=sys.stderr)
        return 3
    if not prov.is_frozen_source(src):
        print(f"cmd_to_torque: {src} is not the frozen {prov.SOURCE_COMMIT[:7]} servo source; regression run",
              file=sys.stderr)

    results, worst = [], 0
    for name in args.masters:
        master = Path(name)
        try:
            header, _ = rbylog.read_header_and_raw_body(master)
        except (OSError, rbylog.RbylogError) as exc:
            print(f"cmd_to_torque: {master}: {exc}", file=sys.stderr)
            return 3
        # A fresh private directory per master: nothing is written next to the masters (they may be read-only),
        # and a result left by a killed run can never be read as this run's.
        with tempfile.TemporaryDirectory(prefix="cmd_to_torque.") as scratch:
            result_path = Path(scratch) / "result.json"
            command = [sys.executable, str(Path(__file__).resolve()), str(master), "--src", str(src),
                       "--params-dir", str(params_dir), "--worker", "--result", str(result_path)]
            command += ["--out-dir", str(out_dir)] if out_dir else ["--check-only"]
            rc = subprocess.run(command, env=worker_env(header), check=False).returncode
            result = json.loads(result_path.read_text()) if result_path.exists() else {"master": master.name}
        result["exit_code"] = rc
        results.append(result)
        worst = max(worst, rc if rc in (3, 4) else 70 if rc else 0)
        checks = result.get("checks", {})
        status = " ".join(f"{k}={'bitwise' if v['bitwise'] else 'MISMATCH ' + str(v)}" for k, v in checks.items())
        if result.get("provisional"):
            status += f" PROVISIONAL ({'; '.join(result['gate_failures'])})"
        print(f"{master.name}: rows={result.get('rows')} {status or result.get('error', f'exit {rc}')}")
    if args.summary:
        Path(args.summary).write_text(json.dumps({
            "src": str(src), "src_frozen": prov.is_frozen_source(src),
            "provisional": any(r.get("provisional", True) for r in results),
            "results": results}, indent=1) + "\n")
    return worst


if __name__ == "__main__":
    try:
        sys.exit(main())
    except SystemExit:
        raise
    except Exception as exc:  # DEC-08: an unexpected failure is an internal error
        import traceback

        traceback.print_exc()
        print(f"cmd_to_torque: internal error: {exc!r}", file=sys.stderr)
        sys.exit(70)
