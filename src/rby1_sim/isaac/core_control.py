# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The control JSON half of ``rby1-sim core restart --control-override`` (P3.10), run in the session container.

``rby1-sim core restart`` sends this file's source with ``docker exec <container> python.sh -c``, as ``reset``
sends :mod:`rby1_sim.isaac.session_power`: the merge runs against the image's own control JSON and schema, the
documents Core reads, and works with any engine image whose ``rby1_sim`` reads control JSON (P3.05). The host
command reads it as text and never imports it.

It reads the image's control JSON of the session's robot, applies the given merge patches in order, checks the
result as Core's loader does (:func:`rby1_sim.models.control.load_control`) and writes the effective document for
``app_main --control-json``. Nothing is written when a check fails, so Core keeps running what it runs. It prints
one line ``RESULT_PREFIX`` + JSON on stdout: ``{"path", "sha256", "notes"}``, or ``{"error", "exit_code"}`` with the
DEC-08 code of the failure (3 an invalid patch or document, 4 a document of another contract or robot, or one the
running plant cannot follow).

Only Core restarts: the plant keeps the control JSON it started with. It applied armature and, with friction model
``engine``, joint friction to the scene, and it checks Core's torques against a safety bound of ``torque_limit``,
``dynamic_friction`` and ``viscous_friction``, setting the engine's effort limits to that bound (P3.02). So a new
document that changes what the plant applies, or raises a bound term, is refused (exit 4): Core and the plant would
run different physics, or Core could command torques the plant faults on. A lowered bound term is let through
with a note; the plant keeps the looser bound, which still passes every torque the new Core can send.
"""
from __future__ import annotations

import argparse
import json
import sys
from collections.abc import Mapping
from pathlib import Path

RESULT_PREFIX = "rby1-sim-core-control: "
# Per-joint values the plant applies in every friction model, and those it applies only with friction model engine.
_PLANT_PHYSICS = ("armature",)
_ENGINE_FRICTION = ("static_friction", "dynamic_friction", "viscous_friction")
# Terms of the plant's safety bound (bound = torque_limit + dynamic_friction + viscous_friction * 1.5 * v_max).
_BOUND_TERMS = (("servo", "torque_limit"), ("physics", "dynamic_friction"), ("physics", "viscous_friction"))
_LISTED = 5


def plant_conflicts(plant: Mapping, new: Mapping) -> tuple[list[str], list[str]]:
    """What the running plant, which keeps the document ``plant``, cannot follow in ``new`` (refusals), and what it
    follows only loosely (notes). Both are effective control documents of the same robot."""
    refusals: list[str] = []
    notes: list[str] = []
    plant_model, new_model = plant["friction"]["model"], new["friction"]["model"]
    if plant_model != new_model:
        refusals.append(f"friction.model '{new_model}' (the plant applies '{plant_model}')")
    engine = plant_model == "engine"
    applied = _PLANT_PHYSICS + (_ENGINE_FRICTION if engine else ())
    for name in plant["joint_order"]:
        before, after = plant["joints"][name], new["joints"][name]
        for key in applied:
            if float(after["physics"][key]) != float(before["physics"][key]):
                refusals.append(f"{name}.physics.{key} {after['physics'][key]!r} (the plant applies "
                                f"{before['physics'][key]!r})")
        for section, key in _BOUND_TERMS:
            if engine and section == "physics":
                continue  # already refused above when it changed
            old_value, new_value = float(before[section][key]), float(after[section][key])
            if new_value > old_value:
                refusals.append(f"{name}.{section}.{key} {new_value!r} raises the plant's safety bound term "
                                f"{old_value!r}")
            elif new_value < old_value:
                notes.append(f"{name}.{section}.{key} {new_value!r} < {old_value!r}")
    return refusals, notes


def _listed(items: list[str]) -> str:
    more = f"; and {len(items) - _LISTED} more" if len(items) > _LISTED else ""
    return "; ".join(items[:_LISTED]) + more


def plant_document_path(model: str, version: str, work_dir: Path | None = None) -> Path | None:
    """The effective document the plant wrote when it started with overrides (EffectiveControl.core_arguments, in
    the image's control work directory unless a test names another); None when it runs the image's own."""
    from rby1_sim.models import control as control_json
    from rby1_sim.models import registry

    directory = work_dir if work_dir is not None else control_json.IMAGE_CONTROL_WORK_DIR
    name = control_json.effective_file_name(control_json.ControlModel.of(registry.ModelId(model, version)))
    return directory / name if (directory / name).is_file() else None


def write_effective(model: str, version: str, overrides: list[str], out: Path, control_dir: Path | None = None, *,
                    plant_control: Path | None = None, check_plant: bool = True) -> dict:
    """Merge ``overrides`` (JSON texts) over the image's control JSON of the robot and write the result to ``out``.

    ``control_dir`` is the image's (``<exe_dir>/sim/control``) unless a test names another. ``plant_control``
    names the plant's document, None for the image's own; ``check_plant=False`` checks the merge alone (tests).
    """
    from rby1_sim.common.errors import MismatchError, SimError
    from rby1_sim.models import control as control_json
    from rby1_sim.models import registry

    model_id = registry.ModelId(model, version)
    layers = [control_json.ControlOverride(source=f"--control-override #{index}", text=text)
              for index, text in enumerate(overrides, start=1)]
    notes: list[str] = []
    try:
        effective = control_json.load_control(model_id, overrides=layers, control_dir=control_dir)
        if check_plant:
            plant = control_json.load_control(model_id, control_json=plant_control, control_dir=control_dir)
            refusals, notes = plant_conflicts(plant.document, effective.document)
            if refusals:
                raise MismatchError(
                    f"the running plant keeps the control JSON it started with (sha256 {plant.sha256}) and cannot "
                    f"follow {_listed(refusals)}; restart the session with rby1-sim run --control-override instead")
        effective.write_effective(out)
    except SimError as error:
        return {"error": str(error), "exit_code": int(error.exit_code)}
    result: dict = {"path": str(out), "sha256": effective.sha256}
    if notes:
        result["notes"] = [f"the plant keeps its larger safety bound for {_listed(notes)}: it still passes every "
                           "torque the new Core can send"]
    return result


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="rby1-sim-core-control")
    parser.add_argument("--model", required=True)
    parser.add_argument("--version", required=True)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--override", action="append", default=[], metavar="JSON")
    # Tests only: the image's control directory and the plant's work directory are the defaults.
    parser.add_argument("--control-dir", type=Path, default=None, help=argparse.SUPPRESS)
    parser.add_argument("--work-dir", type=Path, default=None, help=argparse.SUPPRESS)
    args = parser.parse_args(argv)
    plant = plant_document_path(args.model, args.version, args.work_dir)
    result = write_effective(args.model, args.version, args.override, args.out, args.control_dir,
                             plant_control=plant)
    print(f"{RESULT_PREFIX}{json.dumps(result)}", flush=True)
    return 0 if "path" in result else int(result["exit_code"])


if __name__ == "__main__":
    sys.exit(main())
