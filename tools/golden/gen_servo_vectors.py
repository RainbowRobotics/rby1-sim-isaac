#!/usr/bin/env python3
# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""P0.05: generate the servo golden vectors S01-S16 (+S12b, S12c) from the real 4bb8828 servo code.

Each vector is a DEC-19 pair `<robot>_<version>/<scenario>__<variant>.json|.f64`
under tests/golden/servo/. The header holds exactly the DEC-19 keys; everything
this generator adds sits under the single `ext` key. One process per (robot,
variant) sets the RBY1_* switches before the servo modules are imported. Every
scenario runs twice, with the 4bb8828 Reset and with the servo v1 Reset (DEC-06);
both must agree except in S12b and S12c, the only scenarios that reset at a
non-zero body q. The v1 result is stored.

Run dump_servo_params.py first: torque limits come from its params/*.json.

Usage (repository root, venv from tools/golden/requirements.txt):
    python tools/golden/gen_servo_vectors.py                  # all vectors + tests/golden/MANIFEST.json
    python tools/golden/gen_servo_vectors.py --only S02,S12b  # a subset, no MANIFEST
"""
from __future__ import annotations

import argparse
import concurrent.futures
import contextlib
import hashlib
import json
import os
import shutil
import subprocess
import sys
from collections import defaultdict
from pathlib import Path

import golden_provenance as prov
import numpy as np
from golden_format import SCHEMA, SCHEMA_VERSION, Column, dumps_json, encode_payload, write_vector
from servo_harness import EXPECT_COLUMNS, ROBOTS, ServoRig, load_servo_modules
from servo_scenarios import Layout, Variant, VectorSpec, all_vector_specs

TOOL_FILES = [
    "tools/golden/gen_servo_vectors.py",
    "tools/golden/servo_scenarios.py",
    "tools/golden/servo_harness.py",
    "tools/golden/golden_provenance.py",
    "tools/golden/golden_format.py",
]

DEFAULT_OUT = prov.REPO_ROOT / "tests/golden/servo"
DEFAULT_SRC = prov.REPO_ROOT / "src"
MANIFEST_NAME = "MANIFEST.json"  # DEC-44 / register install paths: tests/golden/MANIFEST.json

TOLERANCE_NO_FRICTION = {"gate_abs": 1e-9, "unit": "N*m", "expect_bitwise": "all"}
TOLERANCE_FRICTION = {"gate_abs": 1e-12, "unit": "N*m", "expect_bitwise": "all except tau_out"}


def vector_columns(n: int, sampled: bool) -> list[Column]:
    inputs = [Column("reset", 1, "flag"), Column("q", n, "rad"), Column("cmd_present", 1, "flag"),
              Column("cmd_mode", n, "flag"), Column("cmd_target", n, "rad or rad/s"),
              Column("cmd_fbg_u32", n, "raw"), Column("cmd_ff", n, "N*m")]
    units = {"dq_pd": "rad/s", "target_pos": "rad", "target_vel": "rad/s", "delayed_target": "rad",
             "fbg_eff": "1", "ff_eff": "N*m", "tau_drive": "N*m", "tau_out": "N*m"}
    expects = [Column(name, n, units[name]) for name in EXPECT_COLUMNS]
    return ([Column("tick", 1, "tick")] if sampled else []) + inputs + expects


def run_scenario(modules, spec: VectorSpec, limits: dict[str, float], reset_rule: str):
    """Drive the real task through one scenario; returns (rig, rows) with one dict per stored tick."""
    rig = ServoRig(modules, spec.robot, limits, reset_rule=reset_rule)
    layout = Layout(rig.joint_names, rig.mobility_dof)
    builder_args = (layout, np.array([limits[name] for name in rig.joint_names])) if spec.needs_limits else (layout,)
    rows = []
    n = layout.n
    for k, tick in enumerate(spec.builder(*builder_args)):
        if k == 0 and not tick.reset:
            raise ValueError(f"{spec.stem}: tick 0 must be a Reset")
        out = rig.tick(tick.reset, tick.raw_q, tick.command)
        if (k + 1) % spec.sample_every != 0:
            continue
        command = tick.command
        row = {
            "tick": np.array([float(k)]),
            "reset": np.array([1.0 if tick.reset else 0.0]),
            "q": out["q"],
            "cmd_present": np.array([0.0 if command is None else 1.0]),
            "cmd_mode": np.zeros(n) if command is None else command.mode.astype(np.float64),
            "cmd_target": np.zeros(n) if command is None else np.asarray(command.target, np.float64),
            "cmd_fbg_u32": np.zeros(n) if command is None else command.fbg.astype(np.float64),
            "cmd_ff": np.zeros(n) if command is None else np.asarray(command.ff, np.float64),
        }
        row.update({name: out[name] for name in EXPECT_COLUMNS})
        rows.append(row)
    expected_total = spec.total_ticks
    if expected_total is not None and k + 1 != expected_total:
        raise ValueError(f"{spec.stem}: ran {k + 1} ticks, expected {expected_total}")
    return rig, rows


def stack(rows: list[dict], columns: list[Column]) -> dict[str, np.ndarray]:
    return {column.name: np.stack([row[column.name] for row in rows]) for column in columns}


def check_against_params(rig: ServoRig, params: dict, variant: Variant) -> None:
    """The vectors and the P0.04 dump must describe the same servo."""
    pd, task = rig.controller, rig.task
    for j, joint in enumerate(params["joints"]):
        actual = (float(pd.kp[j]), float(pd.kd[j]), int(pd.delay_ticks[j]), int(pd.ff_delay_ticks[j]),
                  float(task.max_efforts[j]))
        expected = (joint["kp"], joint["kd"], joint["delay_ticks"], joint["ff_delay_ticks"], joint["torque_limit"])
        if joint["name"] != rig.joint_names[j] or actual != expected:
            raise RuntimeError(f"{joint['name']}: controller {actual} != params {expected}")
        if variant.friction_eps is not None:
            friction = (float(task._friction_coulomb[j]), float(task._friction_viscous[j]))
            if friction != (joint["friction_coulomb"], joint["friction_viscous"]):
                raise RuntimeError(f"{joint['name']}: friction {friction} differs from params")
    if len(pd._history) != params["history_depth"]:
        raise RuntimeError(f"history depth {len(pd._history)} != params {params['history_depth']}")


def servo_block(rig: ServoRig, modules, variant: Variant) -> dict:
    pd, task, config = rig.controller, rig.task, modules.config
    friction_on = task._friction_coulomb is not None
    zeros = [0.0] * len(rig.joint_names)
    return {
        "kp": [float(x) for x in pd.kp],
        "kd": [float(x) for x in pd.kd],
        "torque_limit": [float(x) for x in task.max_efforts],
        "delay_ticks": [int(x) for x in pd.delay_ticks],
        "ff_delay_ticks": [int(x) for x in pd.ff_delay_ticks],
        "history_depth": len(pd._history),
        "pd_velocity_window": max(1, int(config.PD_VELOCITY_AVG_WINDOW)),
        "friction_coulomb": [float(x) for x in task._friction_coulomb] if friction_on else zeros,
        "friction_viscous": [float(x) for x in task._friction_viscous] if friction_on else zeros,
        "friction_velocity_eps": float(config.FRICTION_VELOCITY_EPS),
        "servo_profile": str(config.SERVO_PROFILE),
        "ff_delay_mode": "none" if variant.ff_delay == "no_delay" else str(config.FEEDFORWARD_DELAY_MODE),
    }


def generate_vector(modules, spec: VectorSpec, params: dict, out_dir: Path, src_dir: Path) -> None:
    limits = {joint["name"]: joint["torque_limit"] for joint in params["joints"]}
    rig, rows = run_scenario(modules, spec, limits, "v1")
    check_against_params(rig, params, spec.variant)
    sampled = spec.sample_every != 1
    columns = vector_columns(len(rig.joint_names), sampled)
    data = stack(rows, columns)

    _, python_rows = run_scenario(modules, spec, limits, "python")
    same = encode_payload(columns, stack(python_rows, columns), len(rows)) == encode_payload(columns, data, len(rows))
    if "v1_reset" in spec.tags and same:
        raise RuntimeError(f"{spec.stem}: the v1 Reset made no difference; the scenario does not test it")
    if "v1_reset" not in spec.tags and not same:
        raise RuntimeError(f"{spec.stem}: body q is not 0 at a Reset, so 4bb8828 and v1 Reset disagree")

    model, version = ROBOTS[spec.robot][1], ROBOTS[spec.robot][2]
    before = {
        "schema": SCHEMA,
        "schema_version": SCHEMA_VERSION,
        "robot": model,
        "model_version": version,
        "scenario": spec.scenario,
        "variant": spec.variant.label,
        "servo_model": "v1",
        "friction_model": spec.variant.friction_model,
        "dt": rig.dt,
    }
    # One namespace for everything DEC-19 does not define, so the register needs one entry, not twelve.
    ext = {
        "description": spec.description,
        "reset_rule": "v1",
        "joint_names": list(rig.joint_names),
        "mobility_dof": rig.mobility_dof,
        "servo": servo_block(rig, modules, spec.variant),
        **({"sampling": {"every": spec.sample_every, "total_ticks": spec.total_ticks,
                         "stored": "rows with (tick + 1) % every == 0", "inputs": "formula, see README (S15)"}}
           if sampled else {}),
        "tolerance": TOLERANCE_FRICTION if spec.variant.friction_eps is not None else TOLERANCE_NO_FRICTION,
        "params_ref": f"params/{spec.robot}__{spec.variant.params_variant}.json",
        "env": spec.variant.env(),
        "tool_blob_shas": prov.blob_shas(TOOL_FILES),
        "host": prov.host_block(),
    }
    after = {"generator": prov.golden_generator_block(src_dir), "ext": ext}
    write_vector(out_dir / spec.stem, before, columns, data, len(rows), after)


def run_worker(args: argparse.Namespace) -> None:
    out_dir, src_dir = Path(args.out), Path(args.src)
    wanted = set(args.scenarios.split(","))
    specs = [spec for spec in all_vector_specs()
             if spec.robot == args.robot and spec.variant.label == args.variant and spec.scenario in wanted]
    with contextlib.redirect_stdout(sys.stderr):
        modules = load_servo_modules(src_dir)
        for spec in specs:
            params_path = out_dir / f"params/{spec.robot}__{spec.variant.params_variant}.json"
            params = json.loads(params_path.read_text(encoding="utf-8"))
            generate_vector(modules, spec, params, out_dir, src_dir)
            print(f"wrote {spec.stem}", file=sys.__stdout__, flush=True)


def worker_env(variant: Variant) -> dict[str, str]:
    base = {key: value for key, value in os.environ.items() if not key.startswith("RBY1_")}
    return {**base, **variant.env()}


def write_manifest(out_dir: Path, manifest_path: Path) -> None:
    """Size and sha256 of every servo golden file, paths relative to the MANIFEST's directory."""
    root = manifest_path.parent
    files = sorted(path for path in out_dir.rglob("*") if path.is_file() and path.suffix in (".json", ".f64"))
    entries = [{"path": path.relative_to(root).as_posix(), "size": path.stat().st_size,
                "sha256": hashlib.sha256(path.read_bytes()).hexdigest()} for path in files]
    manifest = {"schema": "rby1.golden.manifest", "schema_version": "1.0", "root": "tests/golden",
                "total_bytes": sum(entry["size"] for entry in entries), "files": entries}
    manifest_path.write_text(dumps_json(manifest), encoding="utf-8")


def run_parent(args: argparse.Namespace) -> None:
    src_dir, out_dir = Path(args.src).resolve(), Path(args.out).resolve()
    manifest_path = Path(args.manifest).resolve() if args.manifest else out_dir.parent / MANIFEST_NAME
    prov.check_sources(src_dir, out_dir, DEFAULT_OUT)
    specs = all_vector_specs()
    full_run = args.only is None
    if not full_run:
        wanted = set(args.only.split(","))
        specs = [spec for spec in specs if spec.scenario in wanted]
    if full_run:
        # a full run owns the vector directories: drop stale vectors of renamed scenarios
        for robot in ROBOTS:
            shutil.rmtree(out_dir / robot, ignore_errors=True)

    groups: dict[tuple[str, str], list[VectorSpec]] = defaultdict(list)
    for spec in specs:
        groups[(spec.robot, spec.variant.label)].append(spec)

    def launch(key: tuple[str, str]) -> str:
        robot, label = key
        group = groups[key]
        command = [sys.executable, str(Path(__file__).resolve()), "--worker", "--robot", robot, "--variant", label,
                   "--scenarios", ",".join(spec.scenario for spec in group), "--out", str(out_dir),
                   "--src", str(src_dir)]
        result = subprocess.run(command, env=worker_env(group[0].variant), capture_output=True, text=True,
                                check=False)
        if result.returncode != 0:
            raise RuntimeError(f"worker {robot} {label} failed:\n{result.stderr[-4000:]}")
        return result.stdout

    with concurrent.futures.ThreadPoolExecutor(max_workers=args.jobs) as pool:
        for output in pool.map(launch, sorted(groups)):
            sys.stdout.write(output)
    if full_run:
        write_manifest(out_dir, manifest_path)
        print(f"wrote {manifest_path}")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--out", default=str(DEFAULT_OUT), help="tests/golden/servo directory (params/ inside)")
    parser.add_argument("--src", default=str(DEFAULT_SRC), help="sim src/ directory with the servo code")
    parser.add_argument("--manifest", help="MANIFEST.json to write (default: the parent of --out)")
    parser.add_argument("--only", help="comma-separated scenario IDs (skips the MANIFEST)")
    parser.add_argument("--jobs", type=int, default=min(16, os.cpu_count() or 1), help="parallel worker processes")
    parser.add_argument("--worker", action="store_true", help=argparse.SUPPRESS)
    parser.add_argument("--robot", help=argparse.SUPPRESS)
    parser.add_argument("--variant", help=argparse.SUPPRESS)
    parser.add_argument("--scenarios", help=argparse.SUPPRESS)
    args = parser.parse_args()
    (run_worker if args.worker else run_parent)(args)


if __name__ == "__main__":
    main()
