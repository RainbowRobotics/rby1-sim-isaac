# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Host side of the P3 acceptance runs (P3.16): inputs for the torque plant replays and their comparisons.

    acceptance.py torque-input --torque T_STEM [--trace TRACE_STEM] --out IN.npz
    acceptance.py compare-states REPLAY.npz REFERENCE.rbylog [--gates GATES] [--json OUT]

``torque-input`` turns a P0.10 torque stream T (``cmd_to_torque.py``, schema ``rby1.sim.torque_stream``) into the
sequence ``torque_replay_plant.py`` feeds the plant: row ``k`` is the torque of the step that produces plant state
``k + 1``, so the sequence is T's ``tau_out`` as is (T row 0 is the step before the master's state 0). With
``--trace`` the rows after the first come from a Core servo trace instead (``app_main --replay-table``, P2.18b),
whose tick ``k`` is T row ``k + 1``: the L4 input of P3.16 (b). Row 0 has no Core tick and stays T's.

``compare-states`` aligns the replay with the reference by tick: replay state ``k + 1`` is reference state ``k``
(the replay's state 0 is the reset pose before the step of T row 0, which the master never reported). It compares
position and reported torque, the fields both plants report with the same meaning, under the L2 gate of the
reference's master (``tests/golden/udp/l2_gates.json``, chosen by ``replay_compare.select_gate`` with its device,
PhysX profile and run-count checks; a reference that is the master itself, recorded with the engine's default PhysX
profile, is judged bitwise as its master-profile replays are). The replay must have run on the gate's physics device
with the gate's PhysX profile, confirmed by the engine. A FAULT, a refused HELLO, a short replay, a mismatched device
or profile, or a missing gate fail whatever the gate kind; a ``metric_only`` gate only leaves the field differences
unjudged (plan §7: GPU replays are reported, not gated). Velocity is reported only:
the torque plant sends the raw one-step position difference and Core estimates velocity itself (plant protocol
spec 7.1), the 0.12.0 plant sent the engine's joint velocity.

Wheel positions are multi-turn angles that each plant unwraps from its own first observation (the 0.12.0 plant
after the step of T row 0, the torque plant at the reset pose), so they can differ in the last bits while the
physics is identical. The result therefore states the gate twice: ``strict`` over every joint, and ``body``
(every joint but the wheels under the gate, the wheels under the L2 tolerance floor of 1e-9 rad).

Exit codes (DEC-08): 0 pass, 2 usage, 3 an input cannot be read, 4 the comparison fails.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import sys
from dataclasses import dataclass
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
for _path in (REPO / "src", REPO / "tools" / "golden"):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import golden_format  # noqa: E402
import replay_compare  # noqa: E402
import replay_config  # noqa: E402
from rby1_sim.models import registry  # noqa: E402

TORQUE_SCHEMA = "rby1.sim.torque_stream"
TRACE_SCHEMA = "rby1.servo.golden"
GATED_FIELDS = {"position": "q", "torque": "tau"}  # reference field -> replay key
REPORTED_FIELDS = {"velocity": "dq"}
WHEEL_FLOOR = replay_compare.TOLERANCE_FLOOR  # plan §7 L2 floor, 1e-9 rad
REFERENCE_MODEL = {"a": "a_v1.2", "m": "m_v1.2", "m_v1.3": "m_v1.3"}  # P0 header model -> registry name


class InputError(Exception):
    """An input file cannot be used (exit 3)."""


@dataclass(frozen=True)
class Gate:
    """The L2 gate a replay is judged under, and the plant configuration it was measured with."""

    kind: str | None  # bitwise, tolerance or metric_only; None when no gate applies
    tolerance: dict[str, float] | None
    source: str
    physics_device: str | None
    physx: dict | None


def select_gate(ref: replay_compare.States, gates_path: Path) -> Gate:
    if ref.header.get("kind") != "replay-plant":
        # A master-profile replay of a master is byte-identical to it (tools/golden/harness.md, P0.07).
        return Gate("bitwise", None, "master-profile replay of the master (bitwise)",
                    ref.header.get("physics_device"), replay_config.physx_profile(ref.header))
    try:
        gates = replay_compare.load_gates(gates_path)
    except (OSError, ValueError) as error:
        raise InputError(f"{gates_path}: {error}") from error
    # The same selection as replay_compare.py: the gate must have been measured on S_ref's device and PhysX profile
    # over enough runs, or it says nothing about this replay.
    gate, why = replay_compare.select_gate(gates, ref)
    if gate is None:
        return Gate(None, None, why or "no L2 gate for this master", None, None)
    measured = "" if gate.get("measured", True) else ", not measured"
    return Gate(gate["gate"], gate.get("tolerance"),
                f"l2_gates.json {gate['cell']} ({gate['gate']}, provisional={gate.get('provisional')}{measured})",
                replay_compare.gate_device(gate), dict(gate["physx"]))


def plant_problems(run_meta: dict, gate: Gate) -> list[str]:
    """Why the replay did not run the plant configuration its gate was measured with; empty when it did."""
    if gate.kind is None:
        return []
    problems = []
    if run_meta.get("physics_device") != gate.physics_device:
        problems.append(f"the replay ran on {run_meta.get('physics_device')!r} physics, the gate is for "
                        f"{gate.physics_device!r}")
    if replay_config.physx_profile(run_meta) != gate.physx:
        problems.append(f"the replay used PhysX {replay_config.physx_profile(run_meta)!r}, the gate was measured with "
                        f"{gate.physx!r}")
    problems += [f"replay {line}" for line in replay_config.physx_application_problems(run_meta)]
    problems += engine_confirmation_problems(run_meta)
    return problems


def engine_confirmation_problems(run_meta: dict) -> list[str]:
    """P3.16: the replay's PhysX profile is confirmed by the engine. A pinned profile is checked knob by knob above
    (replay_config); a default-profile replay pins nothing, so it must at least carry what the engine read back, or
    nothing says which settings ran (replays before wave 8 wrote null there)."""
    if replay_config.physx_profile(run_meta) != replay_config.DEFAULT_PHYSX:
        return []
    applied = run_meta.get("physx_applied")
    if not isinstance(applied, dict) or not applied:
        return ["replay physx_applied: the PhysX settings were not read back from the engine (a replay written "
                "before torque_replay_plant.py read them for the default profile; run it again)"]
    unread = sorted(knob for knob in replay_config.DEFAULT_PHYSX if applied.get(knob) is None)
    if unread:
        return [f"replay physx_applied: the engine gave no value for {', '.join(unread)}"]
    return []


def _stem(path: Path) -> Path:
    return Path(str(path).removesuffix(".json").removesuffix(".f64"))


def read_container(path: Path, schema: str) -> tuple[dict, dict[str, np.ndarray]]:
    try:
        return golden_format.read_vector(_stem(path), schema=schema)
    except (OSError, ValueError, KeyError) as error:
        raise InputError(str(error)) from error


def torque_sequence(torque: Path, trace: Path | None) -> tuple[np.ndarray, dict]:
    header, data = read_container(torque, TORQUE_SCHEMA)
    tau = np.array(data["tau_out"], dtype=np.float64)
    meta = {"torque_stream": {"file": _stem(torque).name, "payload_sha256": header["payload_sha256"],
                              "master": header["master"]["file"], "master_sha256": header["master"]["sha256"],
                              "friction_model": header["friction_model"], "provisional": header.get("provisional")},
            "source": "torque_stream"}
    if trace is not None:
        trace_header, trace_data = read_container(trace, TRACE_SCHEMA)
        core_tau = np.array(trace_data["tau_out"], dtype=np.float64)
        if core_tau.shape[1] != tau.shape[1]:
            raise InputError(f"{trace}: {core_tau.shape[1]} joints, the torque stream has {tau.shape[1]}")
        rows = min(len(tau), len(core_tau) + 1)
        tau = np.vstack([tau[:1], core_tau[:rows - 1]])
        meta["source"] = "core_replay_table"
        meta["trace"] = {"file": _stem(trace).name, "payload_sha256": trace_header["payload_sha256"],
                         "variant": trace_header.get("variant"), "ticks": trace_header["ticks"]}
    return tau, meta


def cmd_torque_input(args: argparse.Namespace) -> int:
    tau, meta = torque_sequence(args.torque, args.trace)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    np.savez(args.out, tau=tau, meta=np.array(json.dumps(meta, sort_keys=True)))
    print(json.dumps({"out": str(args.out), "rows": len(tau), "source": meta["source"]}))
    return 0


def _first_difference(a: np.ndarray, b: np.ndarray) -> int | None:
    rows = np.flatnonzero(np.any(a != b, axis=1))
    return int(rows[0]) if rows.size else None


def _read_replay(replay: Path) -> tuple[dict[str, np.ndarray], dict]:
    try:
        with np.load(replay) as loaded:
            run = {key: np.array(loaded[key]) for key in ("q", "dq", "tau")}
            run_meta = json.loads(str(loaded["meta"]))
    except (OSError, ValueError, KeyError) as error:
        raise InputError(f"{replay}: {error}") from error
    shapes = {key: value.shape for key, value in run.items()}
    if run["q"].ndim != 2 or len(run["q"]) < 2 or len(set(shapes.values())) != 1:
        # State 0 is the reset pose and is never compared; an empty replay (a refused HELLO) has nothing to judge.
        raise InputError(f"{replay}: no states to compare (q, dq, tau shapes {shapes})")
    return run, run_meta


# What the replay tools write into their meta (torque_replay_plant.py, split_torque_replay.py). The report names
# each one, null where a replay predates the key, so a reader can tell "not recorded" from a missing report field.
REPLAY_META_KEYS = (
    "schema", "schema_version", "model", "physics_device", "physx_profile", "physx", "physx_applied",
    "gpu_dynamics_requested", "physics_readback", "control_sha256", "control_overrides", "friction_model", "fault",
    "hello_refused", "error", "rows", "states", "duplicates", "wall_s", "input_sha256", "input_meta", "loop", "owner",
    "pose_stream",
)


def replay_meta(run_meta: dict) -> dict:
    """The replay's whole meta for the report: the known keys (null when absent) and any key a newer tool adds."""
    return {**dict.fromkeys(REPLAY_META_KEYS), **run_meta}


def compare_states(replay: Path, reference: Path, gates_path: Path) -> dict:
    run, run_meta = _read_replay(replay)
    try:
        ref = replay_compare.read_states(reference)
    except (OSError, ValueError, replay_compare.NotComparable) as error:
        raise InputError(str(error)) from error
    if ref.payloads and ref.field("position", 1).shape[1] != run["q"].shape[1]:
        raise InputError(f"{replay}: {run['q'].shape[1]} joints, {reference} has {ref.field('position', 1).shape[1]}")
    master_sha = ref.header.get("replay_of") or hashlib.sha256(Path(reference).read_bytes()).hexdigest()
    is_master = ref.header.get("kind") != "replay-plant"
    ticks = min(len(ref.payloads), len(run["q"]) - 1)
    out: dict = {"replay": replay.name, "reference": Path(reference).name, "reference_kind":
                 "master" if is_master else "S_ref", "master_sha256": master_sha, "ticks": ticks,
                 "reference_ticks": len(ref.payloads), "replay_meta": replay_meta(run_meta), "fields": {}}
    model = registry.parse_model(REFERENCE_MODEL.get(ref.header.get("model"), str(ref.header.get("model"))))
    wheels = registry.model_config(model).mobility_dof
    out["wheel_joints"] = wheels
    for field, key in {**GATED_FIELDS, **REPORTED_FIELDS}.items():
        a = ref.field(field, ticks)
        b = run[key][1:ticks + 1]
        per_joint = np.max(np.abs(a - b), axis=0, initial=0.0)
        out["fields"][field] = {"max_abs": float(np.max(per_joint, initial=0.0)),
                                "first_difference_tick": _first_difference(a, b),
                                "body_max_abs": float(np.max(per_joint[wheels:], initial=0.0)),
                                "body_first_difference_tick": _first_difference(a[:, wheels:], b[:, wheels:]),
                                "wheel_max_abs": float(np.max(per_joint[:wheels], initial=0.0)),
                                "worst_joint_index": int(np.argmax(per_joint)) if ticks else None,
                                "gated": field in GATED_FIELDS}
    out["initial_state_equal"] = bool(np.array_equal(ref.field("position", 1)[0], run["q"][1])) if ticks else False
    gate = select_gate(ref, gates_path)
    out["gate_source"] = gate.source
    # Reasons that fail the comparison whatever the gate kind: the replay is not the experiment the gate measured.
    common = []
    if run_meta.get("fault"):
        common.append("the plant went to FAULT")
    if run_meta.get("hello_refused"):
        common.append(f"the scripted Core refused the plant's HELLO: {run_meta['hello_refused']}")
    if ticks < len(ref.payloads):
        common.append(f"only {ticks} of {len(ref.payloads)} reference ticks to compare")
    if gate.kind is None:
        common.append(gate.source)
    elif gate.kind not in ("bitwise", "tolerance", "metric_only"):
        common.append(f"unknown gate {gate.kind!r}")
    common += plant_problems(run_meta, gate)
    strict, body = list(common), list(common)
    for field in GATED_FIELDS:
        value = out["fields"][field]
        if gate.kind == "bitwise":
            if value["first_difference_tick"] is not None:
                strict.append(f"{field}: not bitwise from tick {value['first_difference_tick']}, "
                              f"max |delta| {value['max_abs']:.3e}")
            if value["body_first_difference_tick"] is not None:
                body.append(f"{field}: body joints not bitwise from tick {value['body_first_difference_tick']}, "
                            f"max |delta| {value['body_max_abs']:.3e}")
        elif gate.kind == "tolerance":
            # Written as "not <=" so that a NaN difference fails instead of passing.
            if not value["max_abs"] <= gate.tolerance[field]:
                strict.append(f"{field}: max |delta| {value['max_abs']:.3e} > {gate.tolerance[field]:.3e}")
            if not value["body_max_abs"] <= gate.tolerance[field]:
                body.append(f"{field}: body max |delta| {value['body_max_abs']:.3e} > {gate.tolerance[field]:.3e}")
        if gate.kind in ("bitwise", "tolerance") and not value["wheel_max_abs"] <= WHEEL_FLOOR:
            body.append(f"{field}: wheel max |delta| {value['wheel_max_abs']:.3e} > {WHEEL_FLOOR:.0e}")
    out["gate"] = gate.kind
    out["metric_only"] = gate.kind == "metric_only"
    out["strict"] = {"passed": not strict, "reasons": strict}
    out["body"] = {"passed": not body, "reasons": body}
    out["passed"] = out["body"]["passed"]
    return out


def cmd_compare_states(args: argparse.Namespace) -> int:
    result = compare_states(args.replay, args.reference, args.gates)
    text = json.dumps(result, indent=1, sort_keys=True)
    if args.json:
        args.json.parent.mkdir(parents=True, exist_ok=True)
        args.json.write_text(text + "\n")
    print(text)
    return 0 if result["passed"] else 4


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n", 1)[0])
    sub = parser.add_subparsers(dest="command", required=True)
    p = sub.add_parser("torque-input", help="torque sequence for torque_replay_plant.py")
    p.add_argument("--torque", required=True, type=Path, help="P0.10 torque stream (<stem>.torque.json)")
    p.add_argument("--trace", type=Path, help="Core --replay-table servo trace for rows 1..")
    p.add_argument("--out", required=True, type=Path)
    p.set_defaults(func=cmd_torque_input)
    p = sub.add_parser("compare-states", help="L4: a torque plant replay against the master or S_ref")
    p.add_argument("replay", type=Path)
    p.add_argument("reference", type=Path, help="master .rbylog or S_ref (run1.plant.rbylog)")
    p.add_argument("--gates", type=Path, default=replay_compare.DEFAULT_GATES)
    p.add_argument("--json", type=Path)
    p.set_defaults(func=cmd_compare_states)
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        return args.func(args)
    except InputError as error:
        print(f"acceptance: {error}", file=sys.stderr)
        return 3


if __name__ == "__main__":
    sys.exit(main())
