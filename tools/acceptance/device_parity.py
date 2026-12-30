# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""CPU vs GPU PhysX equivalence tables (P5.09, input to DEC-23). Aggregates of simulator runs only (DEC-28).

    device_parity.py l4 --pair REPLAY.npz REFERENCE.rbylog [--pair ...] [--json OUT]
    device_parity.py closed-loop --set cpu=RUN ... --set gpu-dynamics=RUN ... --base cpu [--json OUT]
    device_parity.py steps --set cpu=TRACE ... --set gpu-dynamics=TRACE ... --base cpu --joint right_arm_3 [--json OUT]
    device_parity.py hold --set cpu=TRACE ... --set gpu-dynamics=TRACE ... --base cpu --joint torso_0 [--json OUT]
    device_parity.py table RESULT.json ...

``l4`` compares torque plant replays (``torque_replay_plant.py``, P3.16 a) with a recorded reference, tick by tick
as ``acceptance.py compare-states`` aligns them (replay state ``k + 1`` is reference state ``k``), and reports per
joint how the position difference grows: the largest ``|Δq|``, ``|Δq|`` after 10, 100 and 1000 ticks and the first
tick it passes 1e-9, 1e-6 and 1e-3 rad. A torque replay is open loop, so a gravity-loaded joint drifts away from any
small difference; the growth, not the final value, says how close two engines are. Each row also states the
dynamics the replay's PhysX settings select (``physics_readback`` of the replay, ``gpu_dynamics.readback``: the
scene flags as written, not a runtime measurement), because on Isaac Sim 6.2 the plant's ``physics_device="gpu"``
alone keeps CPU dynamics.

``closed-loop`` takes closed-loop runs grouped in named sets (Core servo traces of ``closed_loop.py record``, or P0
``.rbylog`` masters), aligns every run on its command onset over the horizon common to all runs (the alignment and
metrics of ``closed_loop.py band``) and compares each set with the ``--base`` set per joint and metric: the median of
each set, the difference of the medians, the run-to-run spread of both sets, and whether the difference stays
within twice the base run-to-run spread (the plan's rule, as ``closed_loop.band``; twice the larger of both spreads
is reported as well, labelled) and within the P3.16 floors (DEC-75: 5 % of the base median, and 1e-5 rad for
tracking metrics). It also reports the largest trajectory difference between a run of the
set and a run of the base, against the largest difference between two base runs. With three or more base runs it
adds the baseline those counts need: each base run judged as a set of one against the other base runs
(``leave_one_out``). Nothing is gated: the tables feed a proposal.

``steps`` compares step responses event by event, in simulation time. It is for scenarios whose commands follow the
wall clock (G3: the joint impedance stream at 50 Hz): a plant slower than real time then sees the steps closer
together in simulation time, so whole-run metrics over a common horizon cover different parts of the scenario.
An event is a ramp of Core's feed-forward torque on a clock joint (``--signal ff``: ``cmd_ff`` of the servo trace at
zero feedback gain, how G3's impedance steps reach the plant) or of its position target (``--signal target``:
``cmd_target``, G2's position steps), found where the change per tick exceeds 40 % of its largest value in the run;
ramps closer than 200 ticks are one step and steps under half the largest are dropped. For each event and run: the joint's displacement ``r(t) = q(t) - q(onset)`` over the next
``--window`` ticks, its final value (mean of the last 20 ticks), the 10-90 % rise time, the overshoot and the largest
``|tau_out|``. Sets are compared per joint and event with the median of each set, and the largest difference of the
median responses relative to the base's final displacement.

``hold`` reports the torque (``tau_out``) the joints hold while the whole body rests: the last ``--window`` ticks of
the last span where no joint's position target changes, starting at least ``--settle`` ticks after the last change,
with the median, mean and standard deviation of each joint's torque and its position range in the window. Sets are
compared by the median over their runs of the per-run medians.

Exit codes (DEC-08): 0 written, 2 usage, 3 an input cannot be read.
"""
from __future__ import annotations

import argparse
import json
import re
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
for _path in (REPO / "src", REPO / "tools" / "golden", HERE):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import closed_loop  # noqa: E402
import replay_compare  # noqa: E402
from rby1_sim.models import registry  # noqa: E402

L4_CHECK_TICKS = (10, 100, 1000)
L4_THRESHOLDS_RAD = (1e-9, 1e-6, 1e-3)
TRACKING_METRICS = ("track_rms", "track_max", "final_err")
TORQUE_METRICS = ("tau_rms", "tau_max")
REFERENCE_MODEL = {"a": "a_v1.2", "m": "m_v1.2", "m_v1.3": "m_v1.3"}
LEAVE_ONE_OUT_MIN_RUNS = 3


class InputError(Exception):
    """An input file cannot be used (exit 3)."""


# --- L4: open-loop divergence --------------------------------------------------------------------------------------


def dynamics_of(readback: dict | None) -> str:
    """The dynamics the scene flags select: 'gpu' only with GPU dynamics and the GPU broadphase written."""
    if not readback:
        return "unknown"
    return "gpu" if readback.get("uses_gpu_dynamics") else "cpu"


def divergence(a: np.ndarray, b: np.ndarray) -> dict:
    """Per-joint growth of ``|a - b|`` over ticks (rows): largest, at the check ticks, first tick over thresholds."""
    diff = np.abs(a - b)
    out = {"max_abs": diff.max(axis=0, initial=0.0)}
    for tick in L4_CHECK_TICKS:
        out[f"at_{tick}"] = diff[tick] if tick < len(diff) else np.full(diff.shape[1], np.nan)
    for threshold in L4_THRESHOLDS_RAD:
        over = diff > threshold
        first = np.where(over.any(axis=0), over.argmax(axis=0), -1)
        out[f"first_over_{threshold:g}"] = first
    return out


def l4_pair(replay: Path, reference: Path) -> dict:
    try:
        with np.load(replay) as loaded:
            q = np.array(loaded["q"])
            meta = json.loads(str(loaded["meta"]))
        ref = replay_compare.read_states(reference)
    except (OSError, ValueError, KeyError, replay_compare.NotComparable) as error:
        raise InputError(f"{replay} / {reference}: {error}") from error
    ticks = min(len(ref.payloads), len(q) - 1)
    if ticks < 2:
        raise InputError(f"{replay}: no states to compare")
    model = registry.parse_model(REFERENCE_MODEL.get(ref.header.get("model"), str(ref.header.get("model"))))
    config = registry.model_config(model)
    names = list(config.cpp_joint_names)
    grow = divergence(ref.field("position", ticks), q[1:ticks + 1])
    body = slice(config.mobility_dof, None)
    joints = {name: {key: _scalar(values[i]) for key, values in grow.items()} for i, name in enumerate(names)}
    return {
        "replay": replay.name, "reference": Path(reference).name, "ticks": ticks, "model": str(model),
        "reference_device_label": ref.header.get("physics_device"),
        "reference_kind": "master" if ref.header.get("kind") != "replay-plant" else "S_ref",
        "replay_device_label": meta.get("physics_device"), "replay_dynamics": dynamics_of(meta.get("physics_readback")),
        "physx_profile": meta.get("physx_profile"), "loop": meta.get("loop", "default"), "fault": meta.get("fault"),
        "wall_s": meta.get("wall_s"), "physics_readback": meta.get("physics_readback"),
        "wheel_joints": names[:config.mobility_dof],
        "body": {key: _scalar(np.max(values[body])) if key == "max_abs" or key.startswith("at_")
                 else _first_body(values[body]) for key, values in grow.items()},
        "worst_body_joint": names[config.mobility_dof + int(np.argmax(grow["max_abs"][body]))],
        "joints": joints,
    }


def _scalar(value) -> float | int | None:
    value = value.item() if hasattr(value, "item") else value
    if isinstance(value, float) and np.isnan(value):
        return None
    return value


def _first_body(first: np.ndarray) -> int | None:
    hits = first[first >= 0]
    return int(hits.min()) if hits.size else None


# --- closed loop ---------------------------------------------------------------------------------------------------


def _spread(values: np.ndarray) -> float:
    return float(values.max() - values.min()) if values.size else float("nan")


def closed_loop_sets(sets: dict[str, list[Path]], base: str) -> dict:
    if base not in sets:
        raise InputError(f"--base {base} is not one of the sets {sorted(sets)}")
    try:
        runs = {label: [closed_loop.read_run(path) for path in paths] for label, paths in sets.items()}
    except (OSError, ValueError, KeyError) as error:
        raise InputError(str(error)) from error
    every = [run for group in runs.values() for run in group]
    labels = [run.label for run in every]
    if len(set(labels)) != len(labels):
        raise InputError(f"run labels must be unique, got {labels}")
    names = every[0].joint_names
    if any(run.joint_names != names for run in every):
        raise InputError("the runs do not share one joint list")
    onsets = {run.label: run.onset() for run in every}
    horizon = min(len(run.q) - onsets[run.label] for run in every)
    if horizon <= closed_loop.FINAL_WINDOW_TICKS:
        raise InputError(f"common horizon after the onset is only {horizon} ticks")
    moving = sorted({j for run in every for j in range(len(names))
                     if np.ptp(run.q_cmd[onsets[run.label]:onsets[run.label] + horizon, j])
                     > closed_loop.MOVING_RANGE_RAD})
    metrics = {}
    for run in every:
        start = onsets[run.label]
        metrics[run.label] = closed_loop.tracking_metrics(run, start, horizon, moving)
        for joint, values in closed_loop.torque_metrics(run, start, horizon, moving).items():
            metrics[run.label][joint].update(values)

    def window(run) -> np.ndarray:
        return run.q[onsets[run.label]:onsets[run.label] + horizon]

    def pairwise_max(group_a, group_b) -> np.ndarray:
        out = np.zeros(len(names))
        for a in group_a:
            for b in group_b:
                if a is not b:
                    out = np.maximum(out, np.max(np.abs(window(a) - window(b)), axis=0))
        return out

    def compare(group, reference) -> dict:
        rows = []
        for j in moving:
            joint = names[j]
            for metric in (*TRACKING_METRICS, *TORQUE_METRICS):
                ref = np.array([metrics[r.label][joint][metric] for r in reference])
                val = np.array([metrics[r.label][joint][metric] for r in group])
                ref_median, val_median = float(np.median(ref)), float(np.median(val))
                delta = val_median - ref_median
                # The plan's rule and closed_loop.band judge against the reference (CPU) spread alone; the larger
                # of both spreads is kept only as a looser, labelled figure.
                base_spread, set_spread = _spread(ref), _spread(val)
                floor = max(2.0 * base_spread, closed_loop.RELATIVE_FLOOR * abs(ref_median),
                            closed_loop.ABSOLUTE_FLOOR_RAD if metric in TRACKING_METRICS else 0.0)
                rows.append({"joint": joint, "metric": metric, "base_median": ref_median, "median": val_median,
                             "delta": delta, "relative": delta / abs(ref_median) if ref_median else None,
                             "base_spread": base_spread, "spread": set_spread,
                             "within_2x_spread": abs(delta) <= 2.0 * base_spread,
                             "within_2x_larger_spread": abs(delta) <= 2.0 * max(base_spread, set_spread),
                             # The key keeps its first name, so result files from before DEC-75 still render.
                             "within_proposed_floor": abs(delta) <= floor})
        cross = pairwise_max(group, reference)
        base_traj = pairwise_max(reference, reference)
        trajectory = {names[j]: {"max_abs_vs_base": float(cross[j]), "base_spread": float(base_traj[j])}
                      for j in range(len(names))}
        return {"rows": rows, "trajectory": trajectory,
                "joints_over_2x_base_spread": [names[j] for j in range(len(names)) if cross[j] > 2.0 * base_traj[j]]}

    base_runs = runs[base]
    comparisons = {label: compare(group, base_runs) for label, group in runs.items() if label != base}
    # The baseline the counts need: each base run judged against the other base runs, as a set of one. Two runs
    # must remain so that the reference has a spread.
    leave_one_out = ({run.label: compare([run], [other for other in base_runs if other is not run])
                      for run in base_runs} if len(base_runs) >= LEAVE_ONE_OUT_MIN_RUNS else {})
    return {"schema": "rby1.sim.acceptance.device_parity_closed_loop", "schema_version": "1.1", "base": base,
            "sets": {label: [run.label for run in group] for label, group in runs.items()},
            "onsets": onsets, "horizon_ticks": horizon, "moving_joints": [names[j] for j in moving],
            "comparisons": comparisons, "leave_one_out": leave_one_out,
            "rule": ("reported only: |median(set) - median(base)| against 2 x the base run-to-run spread (plan "
                     "rule, as closed_loop.band; within_2x_larger_spread uses the larger of both spreads) and "
                     "against max(2 x base spread, 5 % of |median(base)|, 1e-5 rad for tracking) (P3.16 floors, "
                     "DEC-75); leave_one_out judges each base run against the other base "
                     "runs the same way")}


# --- step responses (simulation time) ------------------------------------------------------------------------------

STEP_DETECT_FRACTION = 0.4  # of the largest |Δ cmd_ff| per tick: an impedance step's ramp, not the servo's motion
STEP_MERGE_TICKS = 200  # one step's feed-forward ramp arrives in several 50 Hz updates; steps are >= 0.8 s apart
STEP_SIZE_TICKS = 60  # the change of cmd_ff over this span after an onset is the step's size
STEP_SIZE_FRACTION = 0.5  # of the largest step size in the run: drops mode-switch blips
STEP_FINAL_TICKS = 20
TICK_MS = 2.0


def read_trace_arrays(path: Path) -> tuple[list[str], dict[str, np.ndarray]]:
    stem = Path(str(path).removesuffix(".json").removesuffix(".f64"))
    try:
        header, data = closed_loop.golden_format.read_vector(stem, schema="rby1.servo.golden")
    except (OSError, ValueError, KeyError) as error:
        raise InputError(f"{path}: {error}") from error
    return list(header["ext"]["joint_names"]), data


def step_onsets(ff: np.ndarray, feedback_gain: np.ndarray | None = None) -> list[int]:
    """Ticks where an impedance step's feed-forward ramp starts.

    Only ticks with zero feedback gain count (Core sends joint impedance as feed-forward with fbg 0); ramps closer
    than ``STEP_MERGE_TICKS`` are one step, and steps smaller than half the largest one are dropped.
    """
    change = np.abs(np.diff(ff))
    if feedback_gain is not None:
        change = np.where(feedback_gain[:-1] == 0, change, 0.0)
    if change.size == 0 or not np.isfinite(change).any() or np.nanmax(change) == 0.0:
        return []
    candidates: list[int] = []
    for hit in np.flatnonzero(change > STEP_DETECT_FRACTION * np.nanmax(change)):
        if not candidates or hit - candidates[-1] > STEP_MERGE_TICKS:
            candidates.append(int(hit))
    sizes = [abs(ff[min(k + STEP_SIZE_TICKS, len(ff) - 1)] - ff[k]) for k in candidates]
    largest = max(sizes, default=0.0)
    return [k for k, size in zip(candidates, sizes) if size >= STEP_SIZE_FRACTION * largest]


def step_response(q: np.ndarray, tau: np.ndarray, onset: int, window: int) -> dict:
    r = q[onset:onset + window] - q[onset]
    final = float(np.mean(r[-STEP_FINAL_TICKS:]))
    out = {"onset": onset, "final": final, "peak_tau": float(np.max(np.abs(tau[onset:onset + window]))),
           "rise_ms": None, "overshoot_pct": None, "response": r}
    if final != 0.0:
        unit = r / final
        lo, hi = np.flatnonzero(unit >= 0.1), np.flatnonzero(unit >= 0.9)
        if lo.size and hi.size:
            out["rise_ms"] = float((hi[0] - lo[0]) * TICK_MS)
        out["overshoot_pct"] = float(max(0.0, np.max(unit) - 1.0) * 100.0)
    return out


STEP_SIGNALS = {"ff": "cmd_ff", "target": "cmd_target"}  # impedance steps (G3) / position steps (G2)


def _stats(values: np.ndarray) -> tuple[float | None, float]:
    """Median and spread of the finite values (None, 0 when there are none)."""
    finite = values[np.isfinite(values)]
    if not finite.size:
        return None, 0.0
    return float(np.median(finite)), float(finite.max() - finite.min())


def step_sets(sets: dict[str, list[Path]], base: str, joints: list[str], window: int,
              max_steps: int | None = None, clock_joint: str | None = None, signal: str = "ff") -> dict:
    if base not in sets:
        raise InputError(f"--base {base} is not one of the sets {sorted(sets)}")
    clock_joint = clock_joint or joints[0]
    events: dict[str, dict[str, list[list[dict]]]] = {}  # set -> joint -> per run -> per event
    for label, paths in sets.items():
        for path in paths:
            names, data = read_trace_arrays(path)
            # One command steps every joint at once; the clock joint's clean ramps time them all (another joint can
            # show a mode-switch blip of the same size, e.g. when impedance mode starts away from its target).
            c = names.index(clock_joint)
            # Impedance steps reach the plant as feed-forward with zero feedback gain; position steps as targets.
            gain = data["cmd_fbg_u32"][:, c] if signal == "ff" else None
            onsets = [k for k in step_onsets(data[STEP_SIGNALS[signal]][:, c], gain)
                      if k + window <= len(data["q"])][:max_steps]
            for joint in joints:
                j = names.index(joint)
                events.setdefault(label, {}).setdefault(joint, []).append(
                    [step_response(data["q"][:, j], data["tau_out"][:, j], k, window) for k in onsets])
    rows = []
    for joint in joints:
        counts = {len(run) for label in sets for run in events[label][joint]}
        if len(counts) != 1:
            raise InputError(f"{joint}: the runs have different numbers of steps {sorted(counts)}")
        for index in range(counts.pop()):
            def stack(label: str, key: str) -> np.ndarray:
                return np.array([run[index][key] for run in events[label][joint]], dtype=np.float64)

            base_curve = np.median(np.stack([run[index]["response"] for run in events[base][joint]]), axis=0)
            base_final = float(np.median(stack(base, "final")))
            for label in sets:
                if label == base:
                    continue
                curve = np.median(np.stack([run[index]["response"] for run in events[label][joint]]), axis=0)
                row = {"joint": joint, "step": index, "set": label,
                       "curve_max_diff_rel": float(np.max(np.abs(curve - base_curve)) / abs(base_final))
                       if base_final else None}
                for key in ("final", "rise_ms", "overshoot_pct", "peak_tau"):
                    (ref_median, ref_spread), (val_median, val_spread) = _stats(stack(base, key)), _stats(stack(label, key))
                    if ref_median is None or val_median is None:  # e.g. no rise time: the joint did not move
                        row[key] = {"base_median": ref_median, "median": val_median, "delta": None,
                                    "within_2x_spread": None}
                        continue
                    # Same rule as the closed-loop rows: the base (CPU) spread alone.
                    row[key] = {"base_median": ref_median, "median": val_median, "delta": val_median - ref_median,
                                "base_spread": ref_spread, "spread": val_spread,
                                "within_2x_spread": abs(val_median - ref_median) <= 2.0 * ref_spread}
                rows.append(row)
    return {"schema": "rby1.sim.acceptance.device_parity_steps", "schema_version": "1.1", "base": base,
            "window_ticks": window, "joints": joints, "clock_joint": clock_joint, "signal": STEP_SIGNALS[signal],
            "sets": {label: [Path(p).parent.name for p in paths] for label, paths in sets.items()},
            "onsets": {label: {joint: [[e["onset"] for e in run] for run in runs] for joint, runs in per.items()}
                       for label, per in events.items()},
            "rows": rows}


# --- held torque (simulation time) ---------------------------------------------------------------------------------

HOLD_WINDOW_TICKS = 500
HOLD_SETTLE_TICKS = 200  # after the last command change: several rise times of the slowest stepped joint (torso)
HOLD_COMMAND_TOL_RAD = 1e-9  # per tick: the command counts as constant below this change


def hold_window(cmd: np.ndarray, window: int, settle: int, tol: float = HOLD_COMMAND_TOL_RAD) -> tuple[int, int] | None:
    """The last ``window`` ticks of the last span where no joint's command (ticks x joints) changes, if that span
    lasts at least ``settle + window`` ticks."""
    moved = np.any(np.abs(np.diff(cmd.reshape(len(cmd), -1), axis=0)) > tol, axis=1)
    changes = (np.flatnonzero(moved) + 1).tolist()
    for start, end in reversed(list(zip([0, *changes], [*changes, len(cmd)]))):
        if end - start >= settle + window:
            return end - window, end
    return None


def hold_sets(sets: dict[str, list[Path]], base: str, joints: list[str], window: int = HOLD_WINDOW_TICKS,
              settle: int = HOLD_SETTLE_TICKS) -> dict:
    """Torque the joints hold while the whole body rests, per run and per set.

    The window is the same for every joint of a run: the last span where no joint's position target changes. A
    joint whose own target is constant can still be pushed by a neighbour that moves, so a per-joint window would
    not be a hold. The window's position range is reported per joint, so a reader sees whether it was at rest.
    """
    if base not in sets:
        raise InputError(f"--base {base} is not one of the sets {sorted(sets)}")
    per_run: dict[str, dict[str, list[dict]]] = {}
    for label, paths in sets.items():
        for path in paths:
            names, data = read_trace_arrays(path)
            missing = [joint for joint in joints if joint not in names]
            if missing:
                raise InputError(f"{path}: no joint {', '.join(missing)}")
            span = hold_window(data["cmd_target"], window, settle)
            if span is None:
                raise InputError(f"{path}: no span of {settle + window} ticks where every command is constant")
            a, b = span
            for joint in joints:
                j = names.index(joint)
                tau = data["tau_out"][a:b, j]
                per_run.setdefault(label, {}).setdefault(joint, []).append(
                    {"run": Path(path).parent.name, "window": [a, b], "tau_median": float(np.median(tau)),
                     "tau_mean": float(np.mean(tau)), "tau_std": float(np.std(tau)),
                     "q_ptp": float(np.ptp(data["q"][a:b, j]))})
    rows = []
    for joint in joints:
        def stat(label: str, key: str) -> np.ndarray:
            return np.array([run[key] for run in per_run[label][joint]])

        for label in sets:
            medians = stat(label, "tau_median")
            row = {"joint": joint, "set": label, "runs": len(medians), "tau_median": float(np.median(medians)),
                   "tau_median_spread": _spread(medians), "tau_mean": float(np.median(stat(label, "tau_mean"))),
                   "tau_std": float(np.median(stat(label, "tau_std"))), "q_ptp_max": float(stat(label, "q_ptp").max()),
                   "windows": [run["window"] for run in per_run[label][joint]]}
            if label != base:
                base_medians = stat(base, "tau_median")
                row["delta"] = row["tau_median"] - float(np.median(base_medians))
                row["within_2x_base_spread"] = abs(row["delta"]) <= 2.0 * _spread(base_medians)
            rows.append(row)
    return {"schema": "rby1.sim.acceptance.device_parity_hold", "schema_version": "1.0", "base": base,
            "window_ticks": window, "settle_ticks": settle, "command_tol_rad": HOLD_COMMAND_TOL_RAD,
            "joints": joints, "sets": {label: [Path(p).parent.name for p in paths] for label, paths in sets.items()},
            "runs": per_run, "rows": rows}


# --- tables --------------------------------------------------------------------------------------------------------


def _fmt(value, spec: str = ".1e") -> str:
    return "n/a" if value is None else format(value, spec)


def _tick(value) -> str:
    return "never" if value is None or value < 0 else str(value)


def l4_table(result: dict) -> str:
    lines = ["| Replay | Reference | Dynamics run (read back) | PhysX | Loop | Ticks | Body max \\|Δq\\| [rad] | "
             "\\|Δq\\| @10 / @100 / @1000 | First tick > 1e-9 / 1e-6 / 1e-3 rad | Worst body joint | Wall [s] |",
             "|---|---|---|---|---|---:|---:|---|---|---|---:|"]
    for row in result["pairs"]:
        body = row["body"]
        lines.append(
            f"| {row['replay']} | {row['reference_kind']} ({row['reference_device_label']} label) | "
            f"{row['replay_dynamics']} ({row['replay_device_label']} label) | {row['physx_profile']} | {row['loop']} | "
            f"{row['ticks']} | {_fmt(body['max_abs'])} | {_fmt(body['at_10'])} / {_fmt(body['at_100'])} / "
            f"{_fmt(body['at_1000'])} | {_tick(body['first_over_1e-09'])} / {_tick(body['first_over_1e-06'])} / "
            f"{_tick(body['first_over_0.001'])} | {row['worst_body_joint']} | {_fmt(row['wall_s'], '.1f')} |")
    return "\n".join(lines)


def l4_joint_table(row: dict) -> str:
    lines = [f"Per joint, {row['replay']} against {row['reference']}:", "",
             "| Joint | max \\|Δq\\| [rad] | @10 | @100 | @1000 | first > 1e-6 | first > 1e-3 |",
             "|---|---:|---:|---:|---:|---:|---:|"]
    for joint, values in row["joints"].items():
        lines.append(f"| {joint} | {_fmt(values['max_abs'])} | {_fmt(values['at_10'])} | {_fmt(values['at_100'])} | "
                     f"{_fmt(values['at_1000'])} | {_tick(values['first_over_1e-06'])} | "
                     f"{_tick(values['first_over_0.001'])} |")
    return "\n".join(lines)


def comparison_counts(comparison: dict) -> dict:
    """Tracking and torque rows inside 2x the base spread, 2x the larger spread and the P3.16 floors."""
    counts = {}
    for kind, names in (("tracking", TRACKING_METRICS), ("torque", TORQUE_METRICS)):
        rows = [row for row in comparison["rows"] if row["metric"] in names]
        counts[kind] = {"rows": len(rows), "within_2x_spread": sum(row["within_2x_spread"] for row in rows),
                        "within_2x_larger_spread": sum(row.get("within_2x_larger_spread", row["within_2x_spread"])
                                                       for row in rows),
                        "within_proposed_floor": sum(row["within_proposed_floor"] for row in rows)}
    counts["trajectory_joints_over_2x_base_spread"] = len(comparison["joints_over_2x_base_spread"])
    return counts


def closed_loop_summary_table(result: dict, title: str) -> str:
    def cells(counts: dict, kind: str) -> str:
        c = counts[kind]
        return (f"{c['within_2x_spread']}/{c['rows']} ({c['within_2x_larger_spread']}/{c['rows']}) / "
                f"{c['within_proposed_floor']}/{c['rows']}")

    base_runs = len(result["sets"][result["base"]])
    lines = [f"**{title}: summary against {result['base']}** (horizon {result['horizon_ticks']} ticks)", "",
             "| Set | Runs (base) | Tracking: 2x base spread (2x larger) / floors | Torque: 2x base spread (2x larger) / "
             "floors | Trajectory joints over 2x base spread |", "|---|---|---|---|---:|"]
    for label, comparison in result["comparisons"].items():
        counts = comparison_counts(comparison)
        lines.append(f"| {label} | {len(result['sets'][label])} ({base_runs}) | {cells(counts, 'tracking')} | "
                     f"{cells(counts, 'torque')} | {counts['trajectory_joints_over_2x_base_spread']} |")
    for held_out, comparison in result.get("leave_one_out", {}).items():
        counts = comparison_counts(comparison)
        lines.append(f"| {result['base']} leave-one-out: {held_out} | 1 ({base_runs - 1}) | "
                     f"{cells(counts, 'tracking')} | {cells(counts, 'torque')} | "
                     f"{counts['trajectory_joints_over_2x_base_spread']} |")
    return "\n".join(lines)


def closed_loop_table(result: dict, title: str) -> str:
    out = [closed_loop_summary_table(result, title), ""]
    for label, comparison in result["comparisons"].items():
        by_joint: dict[str, dict] = {}
        for row in comparison["rows"]:
            by_joint.setdefault(row["joint"], {})[row["metric"]] = row
        out += [f"**{title}: {label} against {result['base']}** (horizon {result['horizon_ticks']} ticks; runs: "
                f"{len(result['sets'][label])} vs {len(result['sets'][result['base']])})", "",
                "| Joint | track_rms Δ | track_max Δ | final_err Δ [rad] | tau_rms Δ | tau_max Δ | traj. max \\|Δq\\| "
                "vs base [rad] (base spread) | Within 2x base spread / P3.16 floor |",
                "|---|---:|---:|---:|---:|---:|---|---|"]
        for joint, rows in by_joint.items():
            traj = comparison["trajectory"][joint]
            within = sum(r["within_2x_spread"] for r in rows.values())
            floor = sum(r["within_proposed_floor"] for r in rows.values())
            out.append(f"| {joint} | {_pct(rows['track_rms'])} | {_pct(rows['track_max'])} | "
                       f"{rows['final_err']['delta']:+.1e} | {_pct(rows['tau_rms'])} | {_pct(rows['tau_max'])} | "
                       f"{traj['max_abs_vs_base']:.1e} ({traj['base_spread']:.1e}) | {within}/{len(rows)} / "
                       f"{floor}/{len(rows)} |")
        rows = comparison["rows"]
        out += ["", f"Totals: within 2x the base spread {sum(r['within_2x_spread'] for r in rows)}/{len(rows)}, "
                f"within the P3.16 floors {sum(r['within_proposed_floor'] for r in rows)}/{len(rows)}. Joints whose "
                f"trajectory differs by more than 2x the base spread: "
                f"{', '.join(comparison['joints_over_2x_base_spread']) or 'none'}.", ""]
    return "\n".join(out)


def steps_table(result: dict, title: str) -> str:
    lines = [f"**{title}: step responses against {result['base']}** (window {result['window_ticks']} ticks)", "",
             "| Joint | Step | Set | Final displacement [rad] base / set | Rise 10-90 % [ms] base / set | "
             "Overshoot [%] base / set | Peak \\|τ\\| [N·m] base / set | Largest response difference / base final |",
             "|---|---:|---|---|---|---|---|---:|"]
    for row in result["rows"]:
        def pair(key: str, spec: str) -> str:
            v = row[key]
            return f"{_fmt(v['base_median'], spec)} / {_fmt(v['median'], spec)}"
        lines.append(f"| {row['joint']} | {row['step'] + 1} | {row['set']} | {pair('final', '.2e')} | "
                     f"{pair('rise_ms', '.0f')} | {pair('overshoot_pct', '.1f')} | {pair('peak_tau', '.2f')} | "
                     f"{_fmt(None if row['curve_max_diff_rel'] is None else 100 * row['curve_max_diff_rel'], '.1f')} % |")
    return "\n".join(lines)


def hold_table(result: dict, title: str) -> str:
    lines = [f"**{title}: held torque against {result['base']}** (last {result['window_ticks']} ticks of the last span "
             f"where every joint's command is constant, at least {result['settle_ticks']} ticks after its last change)",
             "",
             "| Joint | Set | Runs | Median τ [N·m] (run spread) | Mean τ [N·m] | Std τ [N·m] | Largest q range in "
             "the window [rad] | Δ median vs base [N·m] |", "|---|---|---:|---|---:|---:|---:|---:|"]
    for row in result["rows"]:
        delta = "" if "delta" not in row else (f"{row['delta']:+.2f}"
                                               + ("" if row["within_2x_base_spread"] else " (outside 2x base spread)"))
        lines.append(f"| {row['joint']} | {row['set']} | {row['runs']} | {row['tau_median']:+.1f} "
                     f"({row['tau_median_spread']:.2f}) | {row['tau_mean']:+.1f} | {row['tau_std']:.1f} | "
                     f"{row['q_ptp_max']:.1e} | {delta} |")
    return "\n".join(lines)


def _pct(row: dict) -> str:
    return "n/a" if row["relative"] is None else f"{100.0 * row['relative']:+.2f} %"


# --- command line --------------------------------------------------------------------------------------------------


def _parse_set(text: str) -> tuple[str, Path]:
    label, sep, path = text.partition("=")
    if not sep or not label or not path:
        raise argparse.ArgumentTypeError(f"--set wants LABEL=PATH, got {text!r}")
    return label, Path(path)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n", 1)[0])
    sub = parser.add_subparsers(dest="action", required=True)
    p = sub.add_parser("l4", help="open-loop divergence of torque plant replays against a reference")
    p.add_argument("--pair", nargs=2, action="append", required=True, metavar=("REPLAY", "REFERENCE"), type=Path)
    p.add_argument("--json", type=Path)
    p = sub.add_parser("closed-loop", help="per-joint closed-loop metrics of run sets against a base set")
    p.add_argument("--set", action="append", required=True, type=_parse_set, metavar="LABEL=RUN",
                   help="a run (servo trace .json or P0 .rbylog) of the named set (repeatable)")
    p.add_argument("--base", required=True)
    p.add_argument("--json", type=Path)
    p = sub.add_parser("steps", help="step responses per event, in simulation time, of run sets against a base set")
    p.add_argument("--set", action="append", required=True, type=_parse_set, metavar="LABEL=TRACE")
    p.add_argument("--base", required=True)
    p.add_argument("--joint", action="append", required=True, help="joint whose feed-forward steps are compared")
    p.add_argument("--window", type=int, default=300, help="ticks after each step onset (default 300 = 0.6 s)")
    p.add_argument("--max-steps", type=int, help="compare only the first N steps of every run")
    p.add_argument("--clock-joint", help="joint whose command ramps time the steps (default: the first --joint)")
    p.add_argument("--signal", choices=sorted(STEP_SIGNALS), default="ff",
                   help="ff: impedance steps (cmd_ff at zero feedback gain, G3); target: position steps (cmd_target, G2)")
    p.add_argument("--json", type=Path)
    p = sub.add_parser("hold", help="torque the joints hold while every position target is constant, per set")
    p.add_argument("--set", action="append", required=True, type=_parse_set, metavar="LABEL=TRACE")
    p.add_argument("--base", required=True)
    p.add_argument("--joint", action="append", required=True)
    p.add_argument("--window", type=int, default=HOLD_WINDOW_TICKS, help="ticks averaged (default 500 = 1 s)")
    p.add_argument("--settle", type=int, default=HOLD_SETTLE_TICKS,
                   help="ticks skipped after the command's last change (default 200 = 0.4 s)")
    p.add_argument("--json", type=Path)
    p = sub.add_parser("table", help="markdown tables of l4 / closed-loop / steps / hold JSON results")
    p.add_argument("results", nargs="+", type=Path)
    p.add_argument("--joints", action="store_true", help="also the per-joint table of every L4 pair")
    args = parser.parse_args(argv)
    try:
        if args.action == "table":
            for path in args.results:
                result = json.loads(path.read_text())
                if result.get("schema") == "rby1.sim.acceptance.device_parity_l4":
                    print(l4_table(result))
                    if args.joints:
                        for row in result["pairs"]:
                            print("\n" + l4_joint_table(row))
                elif result.get("schema") == "rby1.sim.acceptance.device_parity_steps":
                    print(steps_table(result, re.sub(r"\.json$", "", path.name)))
                elif result.get("schema") == "rby1.sim.acceptance.device_parity_hold":
                    print(hold_table(result, re.sub(r"\.json$", "", path.name)))
                else:
                    print(closed_loop_table(result, re.sub(r"\.json$", "", path.name)))
                print()
            return 0
        if args.action == "l4":
            result = {"schema": "rby1.sim.acceptance.device_parity_l4", "schema_version": "1.0",
                      "pairs": [l4_pair(replay, reference) for replay, reference in args.pair]}
        else:
            sets: dict[str, list[Path]] = {}
            for label, path in args.set:
                sets.setdefault(label, []).append(path)
            if args.action == "steps":
                result = step_sets(sets, args.base, args.joint, args.window, args.max_steps, args.clock_joint,
                                   args.signal)
            elif args.action == "hold":
                result = hold_sets(sets, args.base, args.joint, args.window, args.settle)
            else:
                result = closed_loop_sets(sets, args.base)
    except (InputError, OSError, ValueError) as error:
        print(f"device_parity: {error}", file=sys.stderr)
        return 3
    text = json.dumps(result, indent=1, sort_keys=True)
    if args.json:
        args.json.parent.mkdir(parents=True, exist_ok=True)
        args.json.write_text(text + "\n")
    else:
        print(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
