#!/usr/bin/env python3
# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Compare a fresh plant replay with the canonical one under the L2 gate (P0.07).

    python tools/golden/replay_compare.py S_REF S_RERUN [--gates tests/golden/udp/l2_gates.json]
        [--allow-plant-change] [--json]

Both arguments are replay plant logs (``harness.sh replay ... --out X`` writes
``X.plant.rbylog``) of the same master. The two runs must be the same
experiment before any number is compared: same master (``replay_of``), model,
dt, gripper, physics device, simulator settings and PhysX profile, and a
non-default profile must have been applied by the engine in both
(``physx_applied``). The plant's provenance (image, sources, assets, codec,
versions) must match too, unless ``--allow-plant-change`` says that a changed
plant is the point of the comparison (P1 package layout, public codec,
handshake); the differences are then listed in the result. The states are
aligned by tick index from tick 0 (strict start; Core timestamps are never
used) and compared over the gate's horizon.

The gate comes from ``l2_gates.json``, keyed by the master's sha256 (P0.07
measured the run-to-run spread of every master over at least 5 runs and wrote
it):

- ``bitwise``: every state datagram of the horizon is byte-identical (CPU, spread 0);
- ``tolerance``: per field ``max |a - b| <= tol`` (CPU with a non-zero spread:
  ``tol = max(10 * spread, 1e-9)``); a NaN or inf in either run fails;
- ``metric_only``: the numbers are reported, nothing is judged (GPU, plan §7).
  A GPU master without a measured gate gets this too.

A gate counts only for the device it was measured on and only when it rests on
at least ``MIN_RUNS`` runs.

Exit codes (DEC-08): 0 pass (or metric only), 2 usage, 3 a log cannot be read,
4 the runs are not comparable, no usable gate exists for the master, or the gate fails.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from dataclasses import asdict, dataclass
from functools import cached_property
from pathlib import Path
from typing import Any

import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
for _path in (REPO / "src", HERE):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import rbylog  # noqa: E402
import replay_config  # noqa: E402
from rbylog import Direction  # noqa: E402
from rby1_sim.common import rt_protocol  # noqa: E402

DEFAULT_GATES = REPO / "tests" / "golden" / "udp" / "l2_gates.json"
GATES_SCHEMA = "rby1.sim.l2_gates"
TOLERANCE_FLOOR = 1e-9  # plan §7: tol = max(10 x spread, 1e-9 rad); the same floor in each field's own unit
TOLERANCE_FACTOR = 10.0
MIN_RUNS = 5  # plan P0.07: at least 5 replays per combination before a spread means anything
# Compared state fields (rt_protocol.RobotState names). t and is_ready are covered by the byte comparison.
FIELDS = ("position", "velocity", "current", "torque")


class NotComparable(Exception):
    """The two logs are not replays of the same master under the same plant configuration."""


@dataclass(frozen=True)
class States:
    """The state datagrams of one replay plant log, in tick order from tick 0."""

    header: dict[str, Any]
    payloads: list[bytes]

    @cached_property
    def _fields(self) -> dict[str, np.ndarray]:
        # Parsed once per log: the spread analysis compares every run with every other one.
        parsed = [rt_protocol.parse_robot_state_packet(p) for p in self.payloads]
        return {name: np.asarray([getattr(s, name) for s in parsed], dtype=np.float64) for name in FIELDS}

    def field(self, name: str, horizon: int) -> np.ndarray:
        return self._fields[name][:horizon]


@dataclass(frozen=True)
class Difference:
    """How far two runs are apart over a horizon (all values absolute, max over ticks and joints)."""

    ticks: int
    identical_ticks: int
    first_difference_tick: int | None
    max_abs: dict[str, float]

    @property
    def bitwise(self) -> bool:
        return self.first_difference_tick is None


def read_states(path: str | Path) -> States:
    log = rbylog.read(path)
    states = {r.tick: r.payload for r in log.records() if r.direction == Direction.STATE}
    ticks = sorted(states)
    if ticks != list(range(len(ticks))):
        raise NotComparable(f"{path}: state ticks are not contiguous from 0 (not a strict-start replay)")
    return States(log.header, [states[t] for t in ticks])


LABELS = ("S_REF", "S_RERUN")


def comparability_problems(a: dict[str, Any], b: dict[str, Any], *, allow_plant_change: bool = False) -> list[str]:
    """Every reason two replay plant headers are not the same experiment; empty when they are comparable.

    With ``allow_plant_change`` the plant provenance may differ (list it with ``plant_changes``).
    """
    problems = [
        f"{name}: kind {header.get('kind')!r} is not a replay plant log"
        for name, header in zip(LABELS, (a, b))
        if header.get("kind") != "replay-plant"
    ]
    keys = ("replay_of", "physics_device", *replay_config.PLANT_SETTING_KEYS)
    if not allow_plant_change:
        keys += replay_config.PLANT_PROVENANCE_KEYS
    problems += replay_config.key_differences(a, b, keys, LABELS)
    env_a, env_b = dict(a.get("env") or {}), dict(b.get("env") or {})
    if env_a != env_b:
        problems.append(f"env: {env_a!r} != {env_b!r}")
    if replay_config.physx_profile(a) != replay_config.physx_profile(b):
        problems.append(f"physx: {replay_config.physx_profile(a)!r} != {replay_config.physx_profile(b)!r}")
    for name, header in zip(LABELS, (a, b)):
        problems += [f"{name} {line}" for line in replay_config.physx_application_problems(header)]
    return problems


def plant_changes(a: dict[str, Any], b: dict[str, Any]) -> list[str]:
    """How the rerun's plant provenance differs from S_ref's (accepted only with --allow-plant-change)."""
    return replay_config.plant_changes(a, b, LABELS)


def difference(a: States, b: States, horizon: int | None = None) -> Difference:
    """Byte and per-field comparison of the first ``horizon`` ticks (all common ticks when None)."""
    common = min(len(a.payloads), len(b.payloads))
    ticks = common if horizon is None else min(horizon, common)
    same = [x == y for x, y in zip(a.payloads[:ticks], b.payloads[:ticks])]
    first = next((i for i, s in enumerate(same) if not s), None)
    max_abs = {
        name: float(np.max(np.abs(a.field(name, ticks) - b.field(name, ticks)), initial=0.0)) for name in FIELDS
    }
    return Difference(ticks=ticks, identical_ticks=sum(same), first_difference_tick=first, max_abs=max_abs)


def tolerance_from_spread(spread: dict[str, float]) -> dict[str, float]:
    bad = {name: value for name, value in spread.items() if not math.isfinite(value)}
    if bad:
        # max(10 * nan, floor) is nan, which no comparison would ever exceed.
        raise ValueError(f"non-finite spread {bad!r}: a run holds NaN or inf states")
    return {name: max(TOLERANCE_FACTOR * value, TOLERANCE_FLOOR) for name, value in spread.items()}


def load_gates(path: Path) -> dict[str, Any]:
    gates = json.loads(path.read_text())
    if gates.get("schema") != GATES_SCHEMA:
        raise ValueError(f"{path} is not a {GATES_SCHEMA} file")
    return gates


def judge(gate: dict[str, Any], diff: Difference, expected_ticks: int) -> tuple[bool, list[str]]:
    """(passes, reasons). A short run never passes: the horizon is part of the gate."""
    reasons: list[str] = []
    if diff.ticks < expected_ticks:
        reasons.append(f"only {diff.ticks} of {expected_ticks} horizon ticks to compare")
    kind = gate["gate"]
    if kind == "bitwise":
        if not diff.bitwise:
            reasons.append(
                f"not bitwise: first difference at tick {diff.first_difference_tick}, "
                f"{diff.ticks - diff.identical_ticks} ticks differ"
            )
    elif kind == "tolerance":
        for name, tol in gate["tolerance"].items():
            # Written as "not <=" so that a NaN difference (a run holding NaN) fails instead of passing.
            if not diff.max_abs[name] <= tol:
                reasons.append(f"{name}: max |delta| {diff.max_abs[name]:.3e} is not <= tol {tol:.3e}")
    elif kind == "metric_only":
        return True, ["metric only (plan §7: GPU replays are not gated)"]
    else:
        reasons.append(f"unknown gate {kind!r}")
    return not reasons, reasons


def gate_device(gate: dict[str, Any]) -> str:
    """The physics device a gate was measured on: the last part of its cell (model/scenario/device)."""
    return gate["cell"].rsplit("/", 1)[-1]


def unmeasured_gpu_gate(ref: States) -> dict[str, Any]:
    """The gate of a GPU master that P0.07 did not replay: GPU replays are reported, never judged (plan §7)."""
    return {"cell": f"{ref.header.get('model')}/-/gpu", "gate": "metric_only", "tolerance": None,
            "horizon_ticks": len(ref.payloads), "runs": 0, "physx": replay_config.physx_profile(ref.header),
            "measured": False}


def select_gate(gates: dict[str, Any], ref: States) -> tuple[dict[str, Any] | None, str | None]:
    """(gate, None) for S_ref's master, or (None, why no gate applies)."""
    master = ref.header.get("replay_of")
    device = ref.header.get("physics_device")
    gate = gates.get("masters", {}).get(master)
    if gate is None:
        if device == "gpu":
            return unmeasured_gpu_gate(ref), None
        return None, f"no L2 gate for master {master}; run P0.07 (replay_determinism.py) on it"
    if gate_device(gate) != device:
        return None, (f"the gate of master {master} was measured on {gate_device(gate)}, the replays ran on {device}; "
                      "a cross-device replay has no L2 gate")
    if gate["gate"] != "metric_only" and gate.get("runs", 0) < MIN_RUNS:
        return None, (f"the gate of master {master} rests on {gate.get('runs', 0)} runs; "
                      f"P0.07 needs at least {MIN_RUNS}")
    if replay_config.physx_profile(ref.header) != gate["physx"]:
        return None, (f"the runs used PhysX {replay_config.physx_profile(ref.header)!r}; the gate was measured with "
                      f"{gate['physx']!r} (harness.sh replay --physx-profile l2)")
    return gate, None


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("s_ref", help="canonical replay plant log (S_ref)")
    p.add_argument("s_rerun", help="fresh replay plant log of the same master")
    p.add_argument("--gates", type=Path, default=DEFAULT_GATES, help="L2 gate table (default: %(default)s)")
    p.add_argument("--allow-plant-change", action="store_true",
                   help="accept another image, sources, assets, codec or versions in S_RERUN and list them (P1/P3)")
    p.add_argument("--json", action="store_true", help="print the result as JSON")
    args = p.parse_args(argv)

    try:
        ref, rerun = read_states(args.s_ref), read_states(args.s_rerun)
        gates = load_gates(args.gates)
    except NotComparable as exc:
        print(f"replay_compare: {exc}", file=sys.stderr)
        return 4
    except (OSError, ValueError, rbylog.RbylogError) as exc:
        print(f"replay_compare: {exc}", file=sys.stderr)
        return 3

    problems = comparability_problems(ref.header, rerun.header, allow_plant_change=args.allow_plant_change)
    if problems:
        for line in problems:
            print(f"replay_compare: not comparable: {line}", file=sys.stderr)
        if not args.allow_plant_change and plant_changes(ref.header, rerun.header):
            print("replay_compare: the plant itself changed; pass --allow-plant-change when that is the point "
                  "of the replay (P1/P3)", file=sys.stderr)
        return 4
    changes = plant_changes(ref.header, rerun.header)
    gate, why = select_gate(gates, ref)
    if gate is None:
        print(f"replay_compare: {why}", file=sys.stderr)
        return 4

    diff = difference(ref, rerun, gate["horizon_ticks"])
    passed, reasons = judge(gate, diff, gate["horizon_ticks"])
    if not gate.get("measured", True):
        reasons.append("no measured gate for this GPU master (P0.07 replayed only some GPU masters)")
    result = {"master": ref.header.get("replay_of"), "cell": gate["cell"], "gate": gate["gate"], "passed": passed,
              "reasons": reasons, "plant_changes": changes, "difference": asdict(diff)}
    if args.json:
        print(json.dumps(result, indent=2, sort_keys=True))
    else:
        verdict = "PASS" if passed else "FAIL"
        print(f"replay_compare: {verdict} {gate['cell']} gate={gate['gate']} ticks={diff.ticks} "
              f"identical={diff.identical_ticks} first_difference_tick={diff.first_difference_tick} "
              + " ".join(f"{k}={v:.3e}" for k, v in diff.max_abs.items()))
        for line in reasons:
            print(f"replay_compare:   {line}")
        for line in changes:
            print(f"replay_compare:   plant change (allowed): {line}")
    return 0 if passed else 4


if __name__ == "__main__":
    try:
        sys.exit(main())
    except SystemExit:
        raise
    except Exception as exc:  # DEC-08: an unexpected failure is an internal error
        import traceback

        traceback.print_exc()
        print(f"replay_compare: internal error: {exc!r}", file=sys.stderr)
        sys.exit(70)
