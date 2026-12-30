#!/usr/bin/env python3
# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""P0.04: dump the effective servo parameters of sim 4bb8828 per robot and variant (golden S00).

The values are read back from the real `RBY1Task.post_reset` (stubbed Isaac), so
they are what the Python PD actually uses: the group after side-strip, wheel
fallback, head -> arm_wrist and the v1.3 arm_6 override; float32 kp/kd; the delays
of each variant and the history depth. Torque limits come from USD maxForce of the 4bb8828
assets, read from git history (read with pxr, float32). These files seed the P2 control JSON.

Usage (repository root, venv from tools/golden/requirements.txt):
    python tools/golden/dump_servo_params.py            # writes tests/golden/servo/params/
"""
from __future__ import annotations

import argparse
import contextlib
import json
import os
import subprocess
import sys
import tempfile
from pathlib import Path

import golden_provenance as prov
import numpy as np
from golden_format import dumps_json
from servo_harness import ROBOTS, ServoRig, load_servo_modules

PARAMS_SCHEMA = "rby1.servo.params"
PARAMS_SCHEMA_VERSION = "1.0"

# label: (RBY1_SERVO_PROFILE, RBY1_FF_DELAY or None)
VARIANTS = {
    "fitted": ("delayed", "fitted"),
    "measured": ("delayed", "measured"),
    "equal": ("delayed", "equal"),
    "no_delay": ("no_delay", None),
}

TOOL_FILES = [
    "tools/golden/dump_servo_params.py",
    "tools/golden/servo_harness.py",
    "tools/golden/golden_provenance.py",
    "tools/golden/golden_format.py",
]

DEFAULT_OUT = prov.REPO_ROOT / "tests/golden/servo/params"
DEFAULT_SRC = prov.REPO_ROOT / "src"

PROVENANCE = {
    "source": "rby1-sim-isaac 4bb8828 (src/rby1_task.py _MOTOR_PD_GAINS, src/config.py delay tables, "
              "src/motor_profiles.py), USD drive:angular:physics:maxForce",
    "identified_on": "RB-Y1 Model A v1.2 with rb_gripper, 2026-10",
    "model_m": "Model M v1.2 and v1.3 reuse the Model A v1.2 values (assumed); M v1.3 arm_6 uses arm_wrist",
    "torque_limit_source": "USD maxForce of the model asset (URDF effort limit), float32",
    "levels": {
        "identified": "value fitted on the identified robot for this joint group",
        "measured": "value measured on a robot (driver delay)",
        "assumed": "value taken from another joint group or robot model, not identified for this joint",
    },
}


def variant_env(variant: str) -> dict[str, str]:
    profile, ff_mode = VARIANTS[variant]
    env = {"RBY1_SERVO_PROFILE": profile, "RBY1_FRICTION_MODEL": "torque"}
    if ff_mode is not None:
        env["RBY1_FF_DELAY"] = ff_mode
    return env


def clean_env(extra: dict[str, str]) -> dict[str, str]:
    """The parent environment without any RBY1_* switch, plus the variant's own switches."""
    base = {key: value for key, value in os.environ.items() if not key.startswith("RBY1_")}
    return {**base, **extra}


def read_usd_max_force(usd_path: Path) -> dict[str, float]:
    """drive:angular:physics:maxForce of every joint prim that has one, as stored (USD float = float32)."""
    from pxr import Usd  # only the parent process needs pxr; workers get pxr stubs

    stage = Usd.Stage.Open(str(usd_path))  # keep a reference: Traverse() needs a live stage
    found: dict[str, float] = {}
    for prim in stage.Traverse():
        attr = prim.GetAttribute("drive:angular:physics:maxForce")
        if not (attr and attr.HasAuthoredValue()):
            continue
        if prim.GetName() in found:
            raise ValueError(f"{usd_path}: joint {prim.GetName()} has more than one maxForce")
        found[prim.GetName()] = float(np.float32(attr.Get()))
    return found


# Groups whose gains, delays and friction were fitted on the identified robot (Model A v1.2).
_IDENTIFIED_GROUPS = frozenset({"lower_torso", "upper_torso", "arm_shoulder", "arm_elbow", "arm_wrist", "arm_wrist2"})


def joint_provenance(robot_label: str, joint_name: str, group: str, overridden: bool, variant: str) -> dict:
    """Provenance level per value (identified / measured / assumed, the DEC-33 vocabulary)."""
    # head_* runs on the arm_wrist values and the wheel gains have no documented source in 4bb8828.
    identified = (robot_label == "a_1.2" and group in _IDENTIFIED_GROUPS and not overridden
                  and not joint_name.startswith("head_"))
    data_level = "identified" if identified else "assumed"
    delay_level = {"fitted": data_level, "equal": data_level,
                   "measured": "measured" if identified else "assumed", "no_delay": "assumed"}[variant]
    return {"gains": data_level, "delays": delay_level, "friction": data_level, "torque_limit": "assumed"}


def extract_params(robot_label: str, variant: str, torque_limits: dict[str, float], src_dir: Path) -> dict:
    """Runs in the worker process: real post_reset, then read back what the controller holds."""
    with contextlib.redirect_stdout(sys.stderr):
        modules = load_servo_modules(src_dir)
        rig = ServoRig(modules, robot_label, torque_limits)
    task, pd, config, profiles = rig.task, rig.controller, modules.config, modules.motor_profiles
    overrides = task.model_config.motor_group_overrides
    names = rig.joint_names
    task_module = modules.task

    joints = []
    groups: dict[str, dict] = {}
    for j, name in enumerate(names):
        group = task_module._joint_motor_group(name, overrides)
        base = profiles.strip_side_prefix(name)
        profile_key = profiles.motor_group_for_joint(name, overrides) or "default"
        physx = profiles.get_profile_for_joint(name, overrides)
        entry = {
            "name": name,
            "group": group,
            "kp": float(pd.kp[j]),
            "kd": float(pd.kd[j]),
            "delay_ticks": int(pd.delay_ticks[j]),
            "ff_delay_ticks": int(pd.ff_delay_ticks[j]),
            "torque_limit": float(task.max_efforts[j]),
            "friction_coulomb": float(task._friction_coulomb[j]),
            "friction_viscous": float(task._friction_viscous[j]),
            "physx_profile": {"key": profile_key, **{key: float(value) for key, value in physx.items()}},
            "provenance": joint_provenance(robot_label, name, group, base in overrides, variant),
        }
        joints.append(entry)
        group_entry = {key: entry[key] for key in ("kp", "kd", "delay_ticks", "ff_delay_ticks")}
        if groups.setdefault(group, group_entry) != group_entry:
            raise RuntimeError(f"group {group} is not uniform: {groups[group]} vs {group_entry} ({name})")

    model, version = ROBOTS[robot_label][1], ROBOTS[robot_label][2]
    profile, ff_mode = VARIANTS[variant]
    return {
        "schema": PARAMS_SCHEMA,
        "schema_version": PARAMS_SCHEMA_VERSION,
        "scenario": "S00",
        "robot": model,
        "model_version": version,
        "variant": variant,
        "servo_model": "v1",
        "env": variant_env(variant),
        "dt": float(config.PD_CONTROL_DT),
        "servo_profile": profile,
        "ff_delay_mode": ff_mode if ff_mode is not None else "none",
        "history_depth": len(pd._history),
        "pd_velocity_window": max(1, int(config.PD_VELOCITY_AVG_WINDOW)),
        "state_velocity_window": int(config.STATE_VELOCITY_AVG_WINDOW),
        "mobility_dof": rig.mobility_dof,
        "friction": {
            "default_model": "engine",
            "velocity_eps": float(config.FRICTION_VELOCITY_EPS),
            "torque_mode": "tau_out = tau_drive - (friction_coulomb * tanh(dq_pd / velocity_eps) "
                           "+ friction_viscous * dq_pd), after the clip; wheels 0; static_effort unused",
        },
        "motor_group_overrides": dict(overrides),
        "joint_names": list(names),
        "joints": joints,
        "groups": dict(sorted(groups.items())),
        "provenance": PROVENANCE,
        "generator": prov.generator_block(TOOL_FILES, src_dir),
    }


def run_worker(args: argparse.Namespace) -> None:
    limits = json.loads(args.limits)
    document = extract_params(args.robot, args.variant, limits, Path(args.src))
    Path(args.output).write_text(dumps_json(document), encoding="utf-8")


def run_parent(args: argparse.Namespace) -> None:
    src_dir = Path(args.src).resolve()
    out_dir = Path(args.out)
    prov.check_sources(src_dir, out_dir, DEFAULT_OUT)
    out_dir.mkdir(parents=True, exist_ok=True)
    for robot_label, (_task_key, _model, _version, usd) in ROBOTS.items():
        with tempfile.TemporaryDirectory() as frozen:
            limits = read_usd_max_force(prov.frozen_asset(usd, Path(frozen)))
        for variant in VARIANTS:
            output = out_dir / f"{robot_label}__{variant}.json"
            command = [sys.executable, str(Path(__file__).resolve()), "--worker", "--robot", robot_label,
                       "--variant", variant, "--limits", json.dumps(limits), "--src", str(src_dir),
                       "--output", str(output)]
            result = subprocess.run(command, env=clean_env(variant_env(variant)), capture_output=True, text=True,
                                    check=False)
            if result.returncode != 0:
                sys.stderr.write(result.stderr)
                raise SystemExit(f"worker failed for {robot_label} {variant}")
            print(f"wrote {output.relative_to(prov.REPO_ROOT) if output.is_relative_to(prov.REPO_ROOT) else output}")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--out", default=str(DEFAULT_OUT), help="output directory")
    parser.add_argument("--src", default=str(DEFAULT_SRC), help="sim src/ directory with the servo code")
    parser.add_argument("--worker", action="store_true", help=argparse.SUPPRESS)
    parser.add_argument("--robot", help=argparse.SUPPRESS)
    parser.add_argument("--variant", help=argparse.SUPPRESS)
    parser.add_argument("--limits", help=argparse.SUPPRESS)
    parser.add_argument("--output", help=argparse.SUPPRESS)
    args = parser.parse_args()
    (run_worker if args.worker else run_parent)(args)


if __name__ == "__main__":
    main()
