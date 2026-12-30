# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Judge the SIL records of two or three plants against the gravity gate and the tolerance table (P4.07).

Pure: reads the records ``drive.py`` saved (or synthetic ones in the tests), the tolerance table and the control
JSON the plants ran with, and returns one :class:`Check` per compared quantity. Nothing here starts a plant, so a
comparison can be repeated on saved records (``three_plant.py compare``).

Gates:

- gravity (run ``gravity``, holds only; DEC-76), the 0.05 N*m gate of the plan row on every body and head joint's mean
  drive torque over the hold window:
  - each plant against the URDF gravity term at its mean position, after the base tilt is taken out: the URDF term
    assumes a level base, and the simulated mobile base rests on its wheel contacts with a tilt of about a tenth of
    a milliradian, which alone moves the torso_1 term by up to about 0.06 N*m (tools/sil/README.md). The tilt is the
    least-squares fit of the term's roll and pitch derivatives to the residual of all gated joints; it is gated
    too (``max_base_tilt_rad``), so a mass error cannot hide in a large fitted tilt;
  - between every plant pair.
  A plant that kept its friction (the Isaac plant) only gets advisory checks, with the rest band added.
- trajectories (run ``trajectory``): per plant pair, the metrics of ``tolerances.toml`` on a common time grid that
  starts when each plant's command left the client.
"""
from __future__ import annotations

import itertools
import math
import sys
from collections.abc import Iterable, Mapping, Sequence
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np

if sys.version_info >= (3, 11):
    import tomllib
else:  # Python 3.10, the lowest of rby1_sim
    import tomli as tomllib

from rby1_sim.common.errors import ExitCode, SimError
from sil.drive import RunRecord, Segment

TOLERANCE_SCHEMA = "rby1.sim.sil.tolerances"
GRID_DT_S = 0.002
# A gap in a record's state stream longer than this leaves the window without the samples a metric needs.
MAX_SAMPLE_GAP_S = 0.05
_GATED_PREFIXES = ("torso_", "right_arm_", "left_arm_", "head_")
_TILT_AXES = ("roll", "pitch")  # the keys of a record's gravity_tilt_sensitivity


class SilRecordError(SimError):
    """A record cannot be compared (a window without samples, a gap in the state stream, a missing scenario): the
    comparison has no result. Exit 5, as for a plant lost: a stalled plant or Core is what leaves such a record."""

    exit_code = ExitCode.PEER_LOST


@dataclass(frozen=True)
class Limit:
    floor: float
    friction_factor: float = 0.0

    def value(self, friction_term: float) -> float:
        return self.floor + self.friction_factor * friction_term


@dataclass(frozen=True)
class Tolerances:
    gravity_max_abs_nm: float
    gravity_max_base_tilt_rad: float
    pair_classes: Mapping[str, str]
    classes: Mapping[str, Mapping[str, Limit]]

    def limit(self, pair: str, metric: str) -> Limit:
        try:
            return self.classes[self.pair_classes[pair]][metric]
        except KeyError:
            raise SilRecordError(f"tolerances.toml has no {metric!r} for plant pair {pair!r}") from None

    @classmethod
    def load(cls, path: Path) -> Tolerances:
        document = tomllib.loads(path.read_text(encoding="utf-8"))
        if document.get("schema") != TOLERANCE_SCHEMA or str(document.get("schema_version", "")).split(".")[0] != "1":
            raise SilRecordError(f"{path} is not a {TOLERANCE_SCHEMA} 1.x document")
        classes = {name: {metric: Limit(float(entry["floor"]), float(entry.get("friction_factor", 0.0)))
                          for metric, entry in metrics.items()}
                   for name, metrics in document["classes"].items()}
        gravity = document["gravity"]
        if "max_base_tilt_rad" not in gravity:
            raise SilRecordError(f"{path}: [gravity] has no max_base_tilt_rad (schema 1.1)")
        return cls(float(gravity["max_abs_nm"]), float(gravity["max_base_tilt_rad"]), dict(document["pairs"]),
                   classes)


@dataclass(frozen=True)
class JointFriction:
    """What the control JSON gives one joint: servo stiffness and the friction coefficients (DEC-03)."""

    kp: float
    static: float
    dynamic: float
    viscous: float

    @property
    def at_rest(self) -> float:
        """The most torque friction holds a resting joint with (no viscous term at rest)."""
        return max(self.static, self.dynamic)

    def moving(self, v_peak: float) -> float:
        """The most friction torque along a motion that peaks at ``v_peak``."""
        return self.at_rest + self.viscous * abs(v_peak)


def joint_friction_from_control(document: Mapping) -> dict[str, JointFriction]:
    """Per joint, from a control JSON (rby1.sim.control 1.x). Friction model ``none`` or ``torque`` changes where
    friction acts, not how large it is, so the coefficients count for every model."""
    joints = {}
    for name, joint in document["joints"].items():
        physics = joint["physics"]
        joints[name] = JointFriction(float(joint["servo"]["kp"]), float(physics["static_friction"]),
                                     float(physics["dynamic_friction"]), float(physics["viscous_friction"]))
    return joints


@dataclass(frozen=True)
class Check:
    check: str  # gravity_vs_urdf, base_tilt, gravity_pair or a metric name of tolerances.toml
    scenario: str
    subject: str  # a plant ("a") or a plant pair ("a-b")
    joint: str  # a joint, or "base" for base_tilt
    value: float
    limit: float
    detail: str = ""
    advisory: bool = False  # reported, does not fail the comparison

    @property
    def passed(self) -> bool:
        return math.isfinite(self.value) and abs(self.value) <= self.limit

    def document(self) -> dict:
        return {**asdict(self), "pass": self.passed}


# --------------------------------------------------------------------------------------------------- record access


def _segment(record: RunRecord, name: str) -> Segment:
    for segment in record.segments:
        if segment.name == name:
            return segment
    raise SilRecordError(f"plant {record.plant} run {record.run} has no scenario {name!r}")


def _window(record: RunRecord, segment: Segment, start_s: float, end_s: float) -> np.ndarray:
    """Indices of the samples in [start, end] s after the segment's command, checked for gaps."""
    t = record.arrays["t"] - segment.t_start
    indices = np.flatnonzero((t >= start_s) & (t <= end_s))
    if indices.size < 2:
        raise SilRecordError(f"plant {record.plant}: {segment.name} has no samples in {start_s:.3f}-{end_s:.3f} s")
    edges = np.concatenate(([start_s], t[indices], [end_s]))
    gap = float(np.max(np.diff(edges)))
    if gap > MAX_SAMPLE_GAP_S:
        raise SilRecordError(f"plant {record.plant}: {segment.name} has a {gap * 1000:.0f} ms gap in its state "
                             f"stream between {start_s:.3f} and {end_s:.3f} s")
    return indices


def _resampled(record: RunRecord, segment: Segment, field: str, joint: int, grid: np.ndarray) -> np.ndarray:
    indices = _window(record, segment, float(grid[0]), float(grid[-1]))
    t = record.arrays["t"][indices] - segment.t_start
    return np.interp(grid, t, record.arrays[field][indices, joint])


def _final_mean(record: RunRecord, segment: Segment, field: str, joint: int, window_s: float) -> float:
    indices = _window(record, segment, segment.duration_s - window_s, segment.duration_s)
    return float(record.arrays[field][indices, joint].mean())


def _peak_speed(records: Sequence[RunRecord], name: str, joint: int) -> float:
    peaks = []
    for record in records:
        segment = _segment(record, name)
        indices = _window(record, segment, 0.0, segment.duration_s)
        peaks.append(float(np.max(np.abs(record.arrays["dq"][indices, joint]))))
    return max(peaks)


# ------------------------------------------------------------------------------------------------------ the gates


def gravity_checks(records: Mapping[str, RunRecord], max_abs_nm: float, max_base_tilt_rad: float,
                   friction: Mapping[str, JointFriction] | None = None) -> list[Check]:
    """The 0.05 N*m gate of every plant against the URDF term (base tilt taken out) and between every plant pair.

    A plant whose gravity run kept its friction (``info["friction_removed"]`` false: the Isaac plant cannot take
    the physics override) holds a joint anywhere within +-F0 of its gravity term; its checks allow for that
    (limit + F0 of the joint), skip the tilt fit, which friction would bias, and are advisory, because they no
    longer measure 0.05 N*m.
    """
    checks: list[Check] = []
    friction = friction or {}
    first = next(iter(records.values()))
    names = first.joint_names
    gated = [index for index, name in enumerate(names) if name.startswith(_GATED_PREFIXES)]
    if len(gated) <= len(_TILT_AXES):
        raise SilRecordError(f"{len(gated)} gated joints cannot separate a two-angle base tilt from a mass error")
    holds = [segment.name for segment in first.segments if segment.kind == "hold"]
    kept_friction = {plant: _kept_friction(record) for plant, record in records.items()}

    def allowance(plants_of_check: Sequence[str], joint: str) -> tuple[float, bool]:
        if not any(kept_friction[plant] for plant in plants_of_check):
            return max_abs_nm, False
        if joint not in friction:
            raise SilRecordError(f"no friction coefficients for {joint} in the control JSON")
        return max_abs_nm + friction[joint].at_rest, True

    means: dict[str, dict[str, np.ndarray]] = {}
    for plant, record in records.items():
        if record.joint_names != names:
            raise SilRecordError(f"plant {plant} reports other joints than plant {first.plant}")
        means[plant] = {}
        for hold in holds:
            segment = _segment(record, hold)
            window = segment.extra["window_s"]
            indices = _window(record, segment, segment.duration_s - window, segment.duration_s)
            tau = record.arrays["tau"][indices].mean(axis=0)
            means[plant][hold] = tau
            urdf, sensitivity = _urdf_reference(record, hold, len(names))
            if kept_friction[plant]:
                for j in gated:
                    limit, _ = allowance((plant,), names[j])
                    checks.append(Check("gravity_vs_urdf", hold, plant, names[j], float(tau[j] - urdf[j]), limit,
                                        f"drive {tau[j]:+.4f} N*m, URDF {urdf[j]:+.4f} N*m, friction kept",
                                        advisory=True))
                continue
            tilt, tilt_part = _fit_base_tilt(tau[gated] - urdf[gated], sensitivity[:, gated])
            checks.append(Check("base_tilt", hold, plant, "base", float(np.hypot(*tilt)), max_base_tilt_rad,
                                f"roll {tilt[0] * 1e3:+.4f} mrad, pitch {tilt[1] * 1e3:+.4f} mrad"))
            for position, j in enumerate(gated):
                residual = float(tau[j] - urdf[j] - tilt_part[position])
                checks.append(Check("gravity_vs_urdf", hold, plant, names[j], residual, max_abs_nm,
                                    f"drive {tau[j]:+.4f} N*m, URDF {urdf[j]:+.4f} N*m, "
                                    f"base tilt {tilt_part[position]:+.4f} N*m"))
    for (plant_p, plant_q) in itertools.combinations(records, 2):
        for hold in holds:
            difference = means[plant_p][hold] - means[plant_q][hold]
            for j in gated:
                limit, advisory = allowance((plant_p, plant_q), names[j])
                checks.append(Check("gravity_pair", hold, f"{plant_p}-{plant_q}", names[j], float(difference[j]),
                                    limit, "friction kept in the gravity run" if advisory else "", advisory=advisory))
    return checks



def _kept_friction(record: RunRecord) -> bool:
    # A record without the key cannot say what its holds measured; reading it as frictionless would gate it.
    if "friction_removed" not in record.info:
        raise SilRecordError(f"plant {record.plant} {record.run} record does not say whether friction was removed "
                             "(written by an older three_plant.py: run it again)")
    return not record.info["friction_removed"]


def _urdf_reference(record: RunRecord, hold: str, dof: int) -> tuple[np.ndarray, np.ndarray]:
    """The URDF gravity term of a hold and its roll and pitch derivatives (rows) [N*m, N*m/rad]."""
    try:
        urdf = np.asarray(record.info["gravity_term"][hold], dtype=float)
        sensitivity = np.asarray([record.info["gravity_tilt_sensitivity"][hold][axis] for axis in _TILT_AXES],
                                 dtype=float)
    except KeyError:
        raise SilRecordError(f"plant {record.plant}: no URDF gravity term or tilt sensitivity for {hold} "
                             "(written by an older three_plant.py: run it again)") from None
    if urdf.shape != (dof,) or sensitivity.shape != (len(_TILT_AXES), dof):
        raise SilRecordError(f"plant {record.plant}: the URDF reference of {hold} does not match its joints")
    return urdf, sensitivity


def _fit_base_tilt(residual: np.ndarray, sensitivity: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """The roll and pitch [rad] whose gravity-term change best explains ``residual`` (least squares over the gated
    joints), and that change per joint [N*m]."""
    tilt, *_ = np.linalg.lstsq(sensitivity.T, residual, rcond=None)
    return tilt, sensitivity.T @ tilt


def trajectory_checks(records: Mapping[str, RunRecord], tolerances: Tolerances,
                      friction: Mapping[str, JointFriction]) -> list[Check]:
    checks: list[Check] = []
    for (plant_p, plant_q) in itertools.combinations(records, 2):
        pair = f"{plant_p}-{plant_q}"
        p, q = records[plant_p], records[plant_q]
        if p.joint_names != q.joint_names:
            raise SilRecordError(f"plants {plant_p} and {plant_q} report other joints")
        for segment in p.segments:
            checks += _pair_checks(pair, p, q, segment.name, tolerances, friction)
    return checks


def _pair_checks(pair: str, p: RunRecord, q: RunRecord, name: str, tolerances: Tolerances,
                 friction: Mapping[str, JointFriction]) -> list[Check]:
    segment_p, segment_q = _segment(p, name), _segment(q, name)
    joint = segment_p.joint
    index = p.joint_names.index(joint)
    coefficients = friction[joint]
    v_peak = _peak_speed((p, q), name, index)
    moving, at_rest = coefficients.moving(v_peak), coefficients.at_rest
    duration = min(segment_p.duration_s, segment_q.duration_s)
    grid = np.arange(0.0, duration, GRID_DT_S)

    def rms(metric: str, stiffness: float) -> Check:
        difference = (_resampled(p, segment_p, "q", index, grid) - _resampled(q, segment_q, "q", index, grid))
        limit = tolerances.limit(pair, metric).value(moving / stiffness)
        return Check(metric, name, pair, joint, float(np.sqrt(np.mean(difference ** 2))), limit,
                     f"max {np.max(np.abs(difference)):.5f} rad, v_peak {v_peak:.3f} rad/s")

    def final(metric: str, field: str, window_s: float, friction_term: float) -> Check:
        value_p = _final_mean(p, segment_p, field, index, window_s)
        value_q = _final_mean(q, segment_q, field, index, window_s)
        limit = tolerances.limit(pair, metric).value(friction_term)
        return Check(metric, name, pair, joint, value_p - value_q, limit, f"{value_p:+.5f} vs {value_q:+.5f}")

    kind = segment_p.kind
    if kind == "step":
        window = segment_p.extra["final_window_s"]
        return [rms("step_rms_rad", coefficients.kp),
                final("step_final_rad", "q", window, at_rest / coefficients.kp),
                final("step_final_torque_nm", "tau", window, at_rest)]
    if kind == "chirp":
        return [rms("chirp_rms_rad", coefficients.kp)]
    if kind == "impedance":
        window = segment_p.extra["final_window_s"]
        stiffness = segment_p.extra.get("stiffness", {}).get(joint) or coefficients.kp
        return [final("impedance_final_rad", "q", window, at_rest / stiffness),
                final("impedance_final_torque_nm", "tau", window, at_rest)]
    raise SilRecordError(f"scenario {name!r} has an unknown kind {kind!r}")


# ---------------------------------------------------------------------------------------------------------- report


def summarize(checks: Iterable[Check]) -> dict:
    checks = list(checks)
    failed = [check for check in checks if not check.passed and not check.advisory]
    advisory = [check for check in checks if not check.passed and check.advisory]
    worst: dict[str, Check] = {}
    for check in checks:
        key = f"{check.check} {check.subject}"
        ratio = abs(check.value) / check.limit if check.limit > 0 else math.inf
        if key not in worst or ratio > abs(worst[key].value) / worst[key].limit:
            worst[key] = check
    gated = sum(not check.advisory for check in checks)
    # Advisory checks alone (one plant's friction-kept holds, a single plant's trajectory run) gate nothing.
    return {"pass": not failed and gated > 0, "checks": len(checks), "gated": gated, "failed": len(failed),
            "advisory_failed": len(advisory),
            "worst": {key: check.document() for key, check in sorted(worst.items())},
            "failures": [check.document() for check in failed],
            "advisory_failures": [check.document() for check in advisory]}


def format_table(summary: Mapping) -> str:
    lines = [f"{'check':28s} {'subject':7s} {'scenario':26s} {'joint':12s} {'value':>11s} {'limit':>10s}  result"]
    for key, check in summary["worst"].items():
        result = "pass" if check["pass"] else ("advisory" if check["advisory"] else "FAIL")
        lines.append(f"{check['check']:28s} {check['subject']:7s} {check['scenario']:26s} {check['joint']:12s} "
                     f"{check['value']:+11.5f} {check['limit']:10.5f}  {result}")
    verdict = "PASS" if summary["pass"] else ("FAIL" if summary["gated"] else "FAIL (no gated check ran)")
    lines.append(f"{summary['checks']} checks ({summary['gated']} gated), {summary['failed']} failed, "
                 f"{summary['advisory_failed']} advisory over the limit: {verdict}")
    return "\n".join(lines)
