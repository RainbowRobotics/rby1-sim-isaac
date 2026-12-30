# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""rby1_sim.models.torque_plant (P3.02): the safety bound of plant protocol spec 11, the engine effort limits that
let every torque within it through, the URDF velocity limits the bound takes, and the joint physics the engine
applies (DEC-03)."""
from __future__ import annotations

import tracemalloc
from pathlib import Path

import numpy as np
import pytest

from rby1_sim.common.errors import MismatchError
from rby1_sim.models import control, registry
from rby1_sim.models.torque_plant import (
    SafetyBound,
    core_default_urdf,
    core_urdf_velocity_limits,
    engine_joint_physics,
    float32_at_least,
    safety_velocity_limits,
    urdf_velocity_limits,
)

FULL_M13 = Path(__file__).resolve().parent / "fixtures" / "valid" / "full_m_1.3.json"


def load(friction_model: str | None = None) -> control.EffectiveControl:
    overrides = [] if friction_model is None else [
        control.ControlOverride("test", patch={"friction": {"model": friction_model}})]
    return control.load_control(registry.M_1_3, control_json=FULL_M13, overrides=overrides)


def velocity_limits(effective: control.EffectiveControl) -> dict[str, float]:
    # Distinct limits per joint, so a joint mix-up shows in the bounds.
    return {name: 1.0 + 0.25 * index for index, name in enumerate(effective.joint_names)}


@pytest.fixture
def effective() -> control.EffectiveControl:
    return load()


@pytest.fixture
def bound(effective) -> SafetyBound:
    return SafetyBound.from_control(effective, velocity_limits(effective))


def test_bounds_follow_spec_11_in_core_joint_order(effective, bound):
    limits = velocity_limits(effective)
    assert bound.joint_names == effective.joint_names
    for name, value in zip(bound.joint_names, bound.bounds):
        joint = effective.joint(name)
        assert value == joint.torque_limit + joint.dynamic_friction + joint.viscous_friction * 1.5 * limits[name]
        assert value > joint.torque_limit


def test_a_torque_at_the_bound_passes_and_one_ulp_above_faults_bound(bound):
    right_arm_5 = bound.joint_names.index("right_arm_5")
    torque = np.zeros(len(bound.joint_names))
    torque[right_arm_5] = -bound.bounds[right_arm_5]
    assert bound.check(torque)
    torque[right_arm_5] = np.nextafter(bound.bounds[right_arm_5], np.inf)
    assert not bound.check(torque)
    assert np.flatnonzero(bound.over_bound).tolist() == [right_arm_5]
    assert not bound.non_finite.any()
    assert bound.describe(torque).startswith("right_arm_5 ")


@pytest.mark.parametrize("value", [np.nan, np.inf, -np.inf])
def test_non_finite_torques_fault_nonfinite_not_bound(bound, value):
    torso_1 = bound.joint_names.index("torso_1")
    torque = np.zeros(len(bound.joint_names))
    torque[torso_1] = value
    assert not bound.check(torque)
    assert np.flatnonzero(bound.non_finite).tolist() == [torso_1]
    assert not bound.over_bound.any()
    assert "torso_1" in bound.describe(torque)


def test_both_kinds_of_fault_are_reported_per_joint(bound):
    torque = np.zeros(len(bound.joint_names))
    torque[0] = 2 * bound.bounds[0]
    torque[5] = np.nan
    assert not bound.check(torque)
    assert np.flatnonzero(bound.over_bound).tolist() == [0]
    assert np.flatnonzero(bound.non_finite).tolist() == [5]
    torque[:] = 0.0
    assert bound.check(torque) and not bound.over_bound.any() and not bound.non_finite.any()


def test_check_allocates_no_array_per_step():
    # Many joints, so that one temporary joint array (32 KiB here) stands far above the interpreter's own small
    # objects (the 0-d results of all()/any(), a few hundred bytes).
    count = 4096
    bound = SafetyBound([f"joint_{i}" for i in range(count)], np.full(count, 10.0))
    torque = np.linspace(-1.0, 1.0, count)
    bound.check(torque)  # warm up
    tracemalloc.start()
    try:
        base = tracemalloc.get_traced_memory()[0]
        tracemalloc.reset_peak()
        for _ in range(100):
            bound.check(torque)
        peak = tracemalloc.get_traced_memory()[1] - base
    finally:
        tracemalloc.stop()
    assert peak < 4096


def test_engine_effort_limits_are_float32_and_never_below_the_bound(bound):
    limits = bound.engine_effort_limits()
    assert limits.dtype == np.float32
    assert np.all(limits.astype(np.float64) >= bound.bounds)
    # The smallest such float32: one step down is below the bound wherever the bound is not a float32 itself.
    below = np.nextafter(limits, np.float32(-np.inf)).astype(np.float64)
    assert np.all(below < bound.bounds)


def test_float32_at_least_rounds_up_only_where_nearest_rounding_goes_down():
    values = np.array([0.1, 1.0, 104.24751, 1e-30, 3.4e38])
    rounded = float32_at_least(values)
    assert np.all(rounded.astype(np.float64) >= values)
    assert rounded[1] == np.float32(1.0)  # exact values stay


def test_missing_velocity_limit_is_named(effective):
    limits = velocity_limits(effective)
    del limits["right_arm_5"]
    with pytest.raises(ValueError, match="right_arm_5"):
        SafetyBound.from_control(effective, limits)


@pytest.mark.parametrize("bounds", [[0.0, 1.0], [np.inf, 1.0], [np.nan, 1.0], [-1.0, 1.0]])
def test_bounds_must_be_positive_and_finite(bounds):
    with pytest.raises(ValueError):
        SafetyBound(("a", "b"), np.array(bounds))


@pytest.mark.parametrize("model", ["engine", "torque", "none"])
def test_engine_physics_has_armature_always_and_friction_only_with_engine(model):
    effective = load(model)
    physics = engine_joint_physics(effective)
    assert tuple(physics) == effective.joint_names
    for name, joint in ((name, effective.joint(name)) for name in effective.joint_names):
        assert physics[name].armature == joint.armature
        expected = (joint.static_friction, joint.dynamic_friction, joint.viscous_friction) \
            if model == "engine" else (0.0, 0.0, 0.0)
        assert (physics[name].static_friction, physics[name].dynamic_friction,
                physics[name].viscous_friction) == expected


def write_urdf(exe_dir: Path, effective: control.EffectiveControl, limits: dict[str, float | None]) -> Path:
    """A URDF where Core installs its default model: a revolute joint per float entry, a continuous joint without
    ``<limit>`` per None entry, and a fixed joint."""
    joints = "".join(
        f'<joint name="{name}" type="continuous"/>' if value is None else
        f'<joint name="{name}" type="revolute"><limit effort="1" lower="-1" upper="1" velocity="{value!r}"/></joint>'
        for name, value in limits.items())
    path = core_default_urdf(effective, exe_dir)
    path.parent.mkdir(parents=True)
    path.write_text(f'<?xml version="1.0"?><robot name="test">{joints}<joint name="fixed" type="fixed"/></robot>')
    return path


def test_core_default_urdf_is_where_core_installs_its_model(effective):
    assert core_default_urdf(effective, Path("/exe")) == Path("/exe/models/rby1m/urdf/model_v1.3.urdf")
    ub = control.EffectiveControl(effective.source, (), {"robot": "ub", "model_version": "1.0"}, "", "")
    assert core_default_urdf(ub, Path("/exe")) == Path("/exe/models/rby1ub/urdf/model.urdf")


def test_bound_takes_the_urdf_limits_of_the_installed_model(tmp_path, effective):
    urdf = velocity_limits(effective) | {"wheel_fr": None, "not_in_control_json": 9.0}
    write_urdf(tmp_path, effective, urdf)
    limits = core_urdf_velocity_limits(effective, tmp_path)
    assert list(limits) == list(effective.joint_names)  # Core's order, joints outside the control JSON dropped
    assert limits == velocity_limits(effective) | {"wheel_fr": None}  # binary64 as written; None: no limit
    asset = {name: 2.0 * value for name, value in velocity_limits(effective).items()}  # all differ from the URDF
    chosen = safety_velocity_limits(effective.joint_names, limits, asset)
    assert chosen.limits == velocity_limits(effective) | {"wheel_fr": asset["wheel_fr"]}
    assert chosen.from_asset == ("wheel_fr",)
    assert [m.name for m in chosen.mismatches] == [n for n in effective.joint_names if n != "wheel_fr"]
    expected = SafetyBound.from_control(effective, velocity_limits(effective) | {"wheel_fr": asset["wheel_fr"]})
    assert np.array_equal(SafetyBound.from_control(effective, chosen.limits).bounds, expected.bounds)


def test_missing_urdf_or_joint_is_a_mismatch(tmp_path, effective):
    with pytest.raises(MismatchError, match="no URDF at .*model_v1.3.urdf"):
        core_urdf_velocity_limits(effective, tmp_path)
    write_urdf(tmp_path, effective, {name: 1.0 for name in effective.joint_names if name != "right_arm_6"})
    with pytest.raises(MismatchError, match="has no joint right_arm_6"):
        core_urdf_velocity_limits(effective, tmp_path)


@pytest.mark.parametrize(("text", "message"), [
    ("<robot", "not valid XML"),
    ("<sdf/>", "not a URDF"),
    ('<robot><joint name="right_arm_5"><limit velocity="0"/></joint></robot>', "right_arm_5 has velocity limit 0.0"),
    ('<robot><joint name="right_arm_5"><limit velocity="nan"/></joint></robot>', "right_arm_5 has velocity limit"),
])
def test_invalid_urdf_is_refused(tmp_path, text, message):
    path = tmp_path / "model.urdf"
    path.write_text(text)
    with pytest.raises(ValueError, match=message):
        urdf_velocity_limits(path)


def test_asset_limits_that_differ_from_the_urdf_are_named_and_not_used():
    names = ("right_arm_6", "head_1", "right_wheel")
    urdf = {"right_arm_6": np.radians(120.0), "head_1": np.radians(179.9087), "right_wheel": np.radians(900.0)}
    asset = {"right_arm_6": np.radians(360.0), "head_1": np.radians(180.0)}  # head_1: rounded, within tolerance
    chosen = safety_velocity_limits(names, urdf, asset)
    assert chosen.limits == urdf and chosen.from_asset == ()
    assert [str(m) for m in chosen.mismatches] == ["right_arm_6 URDF 120 deg/s, asset 360 deg/s"]
    with pytest.raises(ValueError, match="no velocity limit for right_wheel in the URDF or the asset"):
        safety_velocity_limits(names, urdf | {"right_wheel": None}, asset)
