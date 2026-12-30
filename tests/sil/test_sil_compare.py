# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The SIL comparison (P4.07) on synthetic records: the gravity gates, the tolerance table and its friction terms."""
from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import pytest
from sil import compare
from sil.drive import RunRecord, Segment

JOINTS = ["wheel_r", "torso_1", "right_arm_3"]
TOLERANCES = Path(__file__).resolve().parents[2] / "tools" / "sil" / "tolerances.toml"
# Made-up coefficients: the public repository holds no robot values (DEC-28).
FRICTION = {"wheel_r": compare.JointFriction(100.0, 1.0, 1.0, 1.0),
            "torso_1": compare.JointFriction(1000.0, 2.0, 1.0, 10.0),
            "right_arm_3": compare.JointFriction(500.0, 0.5, 0.5, 1.0)}
RATE_HZ = 500.0

# The gravity run's records carry more gated joints than the two tilt angles fitted to them.
HOLD_JOINTS = ["wheel_r", "torso_1", "torso_2", "right_arm_1", "right_arm_3", "left_arm_1", "head_0", "head_1"]
HOLD_FRICTION = {name: compare.JointFriction(500.0, 1.0, 1.0, 1.0) for name in HOLD_JOINTS} | FRICTION
URDF = np.array([0.0, -60.0, -40.0, 3.0, -10.0, -3.0, -0.5, 0.0])
# Made-up roll and pitch derivatives of the gravity term [N*m/rad]: pitch loads the torso pitch joints, roll the
# shoulder roll joints; head_1 has none, so an error there does not leak into the fitted tilt.
TILT_SENSITIVITY = {"roll": [0.0, 0.0, 0.0, 40.0, 2.0, 40.0, 0.5, 0.0],
                    "pitch": [0.0, 500.0, 300.0, 5.0, 30.0, 5.0, 2.0, 0.0]}
MAX_TILT_RAD = 0.00025


def _tilt_torque(roll: float, pitch: float) -> np.ndarray:
    return roll * np.asarray(TILT_SENSITIVITY["roll"]) + pitch * np.asarray(TILT_SENSITIVITY["pitch"])


def _hold_record(plant: str, tau, urdf=URDF, *, friction_removed: bool | None = True,
                 sensitivity: dict | None = TILT_SENSITIVITY) -> RunRecord:
    t = np.arange(0.0, 3.0, 1.0 / RATE_HZ)
    dof = len(HOLD_JOINTS)
    arrays = {"t": t, "q": np.zeros((t.size, dof)), "dq": np.zeros((t.size, dof)),
              "tau": np.tile(np.asarray(tau, dtype=float), (t.size, 1))}
    segment = Segment("hold/ready", "hold", 0.0, 3.0, extra={"window_s": 1.0})
    info = {"gravity_term": {"hold/ready": list(urdf)}}
    if sensitivity is not None:
        info["gravity_tilt_sensitivity"] = {"hold/ready": sensitivity}
    if friction_removed is not None:
        info["friction_removed"] = friction_removed
    return RunRecord(plant, "gravity", HOLD_JOINTS, [segment], arrays, 0.0, info=info)


def _gravity(records):
    return compare.gravity_checks(records, 0.05, MAX_TILT_RAD, HOLD_FRICTION)


def _trajectory_record(plant: str, shift_rad: float = 0.0, *, delay_s: float = 0.0, gap: tuple | None = None,
                       final_tau: float = 1.0) -> RunRecord:
    t = np.arange(0.0, 2.0, 1.0 / RATE_HZ)
    response = 0.2 * (1.0 - np.exp(-np.clip(t - delay_s, 0.0, None) / 0.1))
    q = np.zeros((t.size, 3))
    q[:, 2] = response + shift_rad
    dq = np.gradient(q, t, axis=0)
    tau = np.full((t.size, 3), final_tau)
    keep = np.ones(t.size, bool) if gap is None else ~((t > gap[0]) & (t < gap[1]))
    arrays = {"t": t[keep], "q": q[keep], "dq": dq[keep], "tau": tau[keep]}
    segment = Segment("step/right_arm_3", "step", 0.0, 2.0, joint="right_arm_3",
                      extra={"delta_rad": 0.2, "final_window_s": 0.3})
    return RunRecord(plant, "trajectory", JOINTS, [segment], arrays, 0.0)


@pytest.fixture(scope="module")
def tolerances() -> compare.Tolerances:
    return compare.Tolerances.load(TOLERANCES)


def _by_check(checks, name):
    return [check for check in checks if check.check == name]


def test_the_shipped_table_declares_every_metric_for_every_pair(tolerances):
    assert tolerances.gravity_max_abs_nm == 0.05
    assert tolerances.gravity_max_base_tilt_rad == MAX_TILT_RAD
    metrics = {"step_rms_rad", "step_final_rad", "step_final_torque_nm", "chirp_rms_rad", "impedance_final_rad",
               "impedance_final_torque_nm"}
    for pair in ("a-b", "a-c", "b-c"):
        for metric in metrics:
            assert tolerances.limit(pair, metric).floor > 0
    # a and b run the same MuJoCo model and reach the same rest point: no friction term at all
    assert all(tolerances.limit("a-b", metric).friction_factor == 0.0 for metric in metrics)
    assert tolerances.limit("a-c", "step_rms_rad").friction_factor > 0.0
    assert tolerances.limit("a-c", "step_final_torque_nm").friction_factor == 2.0


def test_a_table_of_another_schema_is_refused(tmp_path):
    other = tmp_path / "t.toml"
    other.write_text('schema = "other"\nschema_version = "1.0"\n', encoding="utf-8")
    with pytest.raises(compare.SilRecordError, match="not a rby1.sim.sil.tolerances"):
        compare.Tolerances.load(other)


def test_a_table_without_the_tilt_bound_is_refused(tmp_path):
    old = tmp_path / "t.toml"
    old.write_text(TOLERANCES.read_text(encoding="utf-8").replace("max_base_tilt_rad", "unused"), encoding="utf-8")
    with pytest.raises(compare.SilRecordError, match="max_base_tilt_rad"):
        compare.Tolerances.load(old)


def test_gravity_pair_passes_within_and_fails_beyond_005_nm():
    offset = np.zeros(len(HOLD_JOINTS))
    offset[HOLD_JOINTS.index("head_1")] = 0.04
    records = {"a": _hold_record("a", URDF), "b": _hold_record("b", URDF + offset)}
    assert all(check.passed for check in _gravity(records))
    records["b"] = _hold_record("b", URDF + 1.5 * offset)
    failed = [check for check in _gravity(records) if not check.passed]
    assert [(check.check, check.subject, check.joint) for check in failed] == [
        ("gravity_vs_urdf", "b", "head_1"), ("gravity_pair", "a-b", "head_1")]
    summary = compare.summarize(_gravity(records))
    assert not summary["pass"] and summary["failed"] == 2 and summary["advisory_failed"] == 0


def test_the_base_tilt_is_taken_out_before_the_urdf_gate():
    # 0.1 mrad of pitch moves torso_1 by 0.05 N*m and torso_2 by 0.03 N*m; plus a 0.01 N*m model rounding
    rounding = np.zeros(len(HOLD_JOINTS))
    rounding[HOLD_JOINTS.index("right_arm_3")] = 0.01
    tau = URDF + _tilt_torque(0.00002, 0.0001) + rounding
    checks = _gravity({"a": _hold_record("a", tau)})
    assert all(check.passed and not check.advisory for check in checks)
    tilt = next(check for check in checks if check.check == "base_tilt")
    assert tilt.value == pytest.approx(np.hypot(0.00002, 0.0001), rel=0.05) and tilt.joint == "base"
    torso = next(check for check in checks if check.check == "gravity_vs_urdf" and check.joint == "torso_1")
    assert abs(torso.value) < 0.005
    assert compare.summarize(checks)["pass"]


def test_a_torso_mass_error_fails_even_when_every_plant_shares_it():
    # The 6.6 N*m torso_1 class: the same model error in a and b passes their pair, the URDF gate catches it.
    error = np.zeros(len(HOLD_JOINTS))
    error[HOLD_JOINTS.index("torso_1")] = 6.6
    tau = URDF + _tilt_torque(0.0, 0.0001) + error
    records = {"a": _hold_record("a", tau), "b": _hold_record("b", tau)}
    checks = _gravity(records)
    failed = {(check.check, check.subject, check.joint) for check in checks if not check.passed}
    assert ("base_tilt", "a", "base") in failed and ("gravity_vs_urdf", "a", "torso_1") in failed
    assert not any(check.check == "gravity_pair" for check in checks if not check.passed)
    assert not compare.summarize(checks)["pass"]


def test_wheels_are_not_gated():
    wheel = np.zeros(len(HOLD_JOINTS))
    wheel[0] = 5.0
    checks = _gravity({"a": _hold_record("a", URDF + wheel)})
    assert {check.joint for check in checks} == {"base", *HOLD_JOINTS[1:]}
    assert compare.summarize(checks)["pass"]


def test_a_plant_that_kept_its_friction_gets_the_rest_band_and_only_advisory_checks():
    records = {"a": _hold_record("a", URDF),
               "c": _hold_record("c", URDF + np.eye(len(HOLD_JOINTS))[1] * -1.5, friction_removed=False)}
    checks = _gravity(records)
    with_c = [check for check in checks if "c" in check.subject]
    assert all(check.advisory for check in with_c) and not any(check.check == "base_tilt" for check in with_c)
    torso = [check for check in with_c if check.joint == "torso_1"]
    assert all(check.limit == pytest.approx(0.05 + 2.0) and check.passed for check in torso)
    a_only = [check for check in checks if check.subject == "a"]
    assert all(not check.advisory for check in a_only)
    assert all(check.limit == 0.05 for check in a_only if check.check == "gravity_vs_urdf")


def test_advisory_checks_alone_do_not_pass():
    checks = _gravity({"c": _hold_record("c", URDF, friction_removed=False)})
    summary = compare.summarize(checks)
    assert checks and summary["gated"] == 0 and summary["failed"] == 0
    assert not summary["pass"]
    assert compare.format_table(summary).endswith("FAIL (no gated check ran)")
    assert not compare.summarize([])["pass"]


@pytest.mark.parametrize("missing", ["friction_removed", "gravity_tilt_sensitivity"])
def test_a_record_of_an_older_harness_has_no_result(missing):
    record = (_hold_record("a", URDF, friction_removed=None) if missing == "friction_removed"
              else _hold_record("a", URDF, sensitivity=None))
    with pytest.raises(compare.SilRecordError, match="older three_plant.py"):
        _gravity({"a": record})


def test_too_few_gated_joints_cannot_separate_a_tilt():
    record = _hold_record("a", URDF)
    record.joint_names = ["wheel_r", "torso_1", "wheel_l", "wheel_m", "right_arm_3", "wheel_n", "wheel_o", "wheel_p"]
    with pytest.raises(compare.SilRecordError, match="cannot separate"):
        _gravity({"a": record})


def test_identical_trajectories_pass(tolerances):
    records = {"a": _trajectory_record("a"), "b": _trajectory_record("b")}
    checks = compare.trajectory_checks(records, tolerances, FRICTION)
    assert {check.check for check in checks} == {"step_rms_rad", "step_final_rad", "step_final_torque_nm"}
    assert all(check.passed and check.value == 0.0 for check in checks)


def test_a_shifted_trajectory_fails_the_same_engine_floor(tolerances):
    records = {"a": _trajectory_record("a"), "b": _trajectory_record("b", shift_rad=0.003)}
    checks = {check.check: check for check in compare.trajectory_checks(records, tolerances, FRICTION)}
    assert checks["step_rms_rad"].value == pytest.approx(0.003, rel=1e-6)
    assert not checks["step_rms_rad"].passed
    # a and b reach the same rest point: the final window has the floor only, no friction band
    assert checks["step_final_rad"].limit == pytest.approx(0.0005)
    assert checks["step_final_torque_nm"].limit == pytest.approx(0.2)


def test_the_cross_engine_limit_adds_the_friction_terms(tolerances):
    records = {"a": _trajectory_record("a"), "c": _trajectory_record("c", final_tau=1.4)}
    checks = {check.check: check for check in compare.trajectory_checks(records, tolerances, FRICTION)}
    v_peak = 0.2 / 0.1  # the peak speed of the synthetic first-order step (np.gradient: 1 % lower)
    moving = 0.5 + 1.0 * v_peak
    assert checks["step_rms_rad"].limit == pytest.approx(0.01 + moving / 500.0, rel=1e-2)
    assert checks["step_final_torque_nm"].limit == pytest.approx(1.0 + 2.0 * 0.5)
    assert checks["step_final_torque_nm"].value == pytest.approx(-0.4)


def test_a_delayed_plant_shows_in_the_rms_not_in_the_final_value(tolerances):
    records = {"a": _trajectory_record("a"), "b": _trajectory_record("b", delay_s=0.01)}
    checks = {check.check: check for check in compare.trajectory_checks(records, tolerances, FRICTION)}
    assert checks["step_rms_rad"].value > 0.002
    assert checks["step_final_rad"].passed


def test_a_gap_in_the_state_stream_has_no_result(tolerances):
    records = {"a": _trajectory_record("a"), "b": _trajectory_record("b", gap=(0.5, 0.6))}
    with pytest.raises(compare.SilRecordError, match="ms gap"):
        compare.trajectory_checks(records, tolerances, FRICTION)


def test_a_missing_scenario_has_no_result(tolerances):
    other = _trajectory_record("b")
    other.segments[0].name = "step/other"
    with pytest.raises(compare.SilRecordError, match="no scenario"):
        compare.trajectory_checks({"a": _trajectory_record("a"), "b": other}, tolerances, FRICTION)


def test_a_non_finite_value_fails():
    assert not compare.Check("x", "s", "a-b", "torso_1", math.nan, 1.0).passed


def test_records_round_trip_through_their_files(tmp_path):
    record = _trajectory_record("a")
    stem = record.save(tmp_path)
    loaded = RunRecord.load(stem)
    assert loaded.segments == record.segments and loaded.joint_names == JOINTS
    np.testing.assert_array_equal(loaded.arrays["q"], record.arrays["q"])


def test_the_friction_coefficients_come_from_a_control_json():
    document = {"joints": {"torso_1": {"servo": {"kp": 10.0},
                                       "physics": {"static_friction": 3.0, "dynamic_friction": 2.0,
                                                   "viscous_friction": 1.0}}}}
    joint = compare.joint_friction_from_control(document)["torso_1"]
    assert joint.at_rest == 3.0 and joint.moving(-2.0) == 5.0 and joint.kp == 10.0


def test_the_report_names_the_worst_check_of_each_kind(tolerances):
    records = {"a": _trajectory_record("a"), "b": _trajectory_record("b", shift_rad=0.0003)}
    summary = compare.summarize(compare.trajectory_checks(records, tolerances, FRICTION))
    table = compare.format_table(summary)
    assert "step_rms_rad" in table and table.splitlines()[-1].endswith("PASS")
