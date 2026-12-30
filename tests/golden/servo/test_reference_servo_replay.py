# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""P1.13: replay every servo golden vector through the frozen v1 reference servo (``tools/golden/reference_servo.py``).

``test_vectors_regenerate`` runs the whole 4bb8828 ``RBY1Task`` behind Isaac stubs in a subprocess; this file
needs no stub and no subprocess. It builds the reference ``PDController`` from the servo configuration in each
header and feeds it the stored inputs, so a change to the reference fails here directly, with the column and tick.
The rby1_sim package has had no Python servo since P3.03; the reference stays outside it, test-only.

The few lines of ``RBY1Task`` around the controller are restated below with the same numpy calls (velocity
difference and window mean in ``_update_joint_velocity``, command in ``_apply_udp_command``, clip and
friction in ``_compute_reordered_efforts``, Reset in ``post_reset`` / ``_initialize_pd_controller``, and the
servo v1 Reset rule of DEC-06). Gate (DEC-19): every column bit for bit, except ``tau_out`` of torque-friction
vectors, which goes through numpy's SIMD ``tanh`` and must be within 1e-12 N*m.
"""
from __future__ import annotations

from pathlib import Path

import check_reference
import numpy as np
import pytest
from golden_format import read_vector

from reference_servo import PD_CONTROL_DT, PDController

HERE = Path(__file__).resolve().parent
VECTORS = check_reference.vector_paths(HERE)
INPUTS = ("reset", "q", "cmd_present", "cmd_mode", "cmd_target", "cmd_fbg_u32", "cmd_ff")
EXPECT = check_reference.EXPECT


class ReferenceServo:
    """The reference controller plus the 4bb8828 RBY1Task glue, in Core tick order: Observe -> ApplyCommand -> Step."""

    def __init__(self, servo: dict, friction: bool):
        # RBY1Task hands float32 gains and maxForce to numpy; the header decimals are float32-exact.
        self.kp = np.asarray(servo["kp"], dtype=np.float32)
        self.kd = np.asarray(servo["kd"], dtype=np.float32)
        self.max_efforts = np.asarray(servo["torque_limit"], dtype=np.float32)
        self.delay_ticks = np.asarray(servo["delay_ticks"], dtype=int)
        self.ff_delay_ticks = np.asarray(servo["ff_delay_ticks"], dtype=int)
        self.window = max(1, int(servo["pd_velocity_window"]))
        self.friction = friction
        self.friction_coulomb = np.asarray(servo["friction_coulomb"], dtype=float)
        self.friction_viscous = np.asarray(servo["friction_viscous"], dtype=float)
        self.friction_eps = float(servo["friction_velocity_eps"])
        self.history_depth = int(servo["history_depth"])
        self.n = len(self.kp)
        self.reset()

    def reset(self) -> None:
        pd = PDController(kp=self.kp, kd=self.kd, num_joints=self.n, delay_ticks=self.delay_ticks,
                          ff_delay_ticks=self.ff_delay_ticks)
        pd.target_pos.fill(0.0)
        pd.target_vel.fill(0.0)
        pd.feedback_gain.fill(1.0)
        pd.feedforward_term.fill(0.0)
        pd.reset_delay()
        self.pd = pd
        self.prev_q: np.ndarray | None = None
        self.dq_pd = np.zeros(self.n)
        self.samples: np.ndarray | None = None
        self.sample_index = 0
        self.fill_on_observe = True

    def observe(self, q: np.ndarray) -> None:
        if self.fill_on_observe:  # servo v1 Reset rule (DEC-06): target and delay line start at the observed q
            self.pd.target_pos[:] = q
            self.pd.reset_delay()
            self.fill_on_observe = False
        if self.prev_q is None:
            self.prev_q = q.copy()
            return
        dq = q - self.prev_q
        dq /= PD_CONTROL_DT
        self.prev_q = q.copy()
        if self.samples is None:
            self.samples = np.zeros((self.window, self.n))
            self.sample_index = 0
        self.samples[self.sample_index] = dq
        self.sample_index = (self.sample_index + 1) % self.window
        np.mean(self.samples, axis=0, out=self.dq_pd)

    def apply_command(self, mode: np.ndarray, target: np.ndarray, fbg: np.ndarray, ff: np.ndarray) -> None:
        self.pd.update_target(np.asarray(target, dtype=float), np.asarray(mode, dtype=bool))
        self.pd.feedback_gain = np.clip(fbg.astype(float) / 10.0, 0.0, 1.0)
        self.pd.feedforward_term = ff

    def step(self, q: np.ndarray) -> dict[str, np.ndarray]:
        dq_pd = self.dq_pd.copy()
        tau_drive = np.clip(self.pd.compute_torque(q, self.dq_pd), -self.max_efforts, self.max_efforts)
        tau_out = tau_drive
        if self.friction:
            v = self.dq_pd
            tau_out = tau_drive - (self.friction_coulomb * np.tanh(v / self.friction_eps)
                                   + self.friction_viscous * v)
        pd = self.pd
        if len(pd._history) == 1:  # compute_torque reads the current values when the line has depth 1
            fbg_eff, ff_eff = pd.feedback_gain, pd.feedforward_term
        else:
            fbg_eff = pd._delayed(pd._fbg_history, pd.ff_delay_ticks)
            ff_eff = pd._delayed(pd._ff_history, pd.ff_delay_ticks)
        return {"dq_pd": dq_pd, "target_pos": pd.target_pos.copy(), "target_vel": pd.target_vel.copy(),
                "delayed_target": np.array(pd.delayed_target(), dtype=float), "fbg_eff": np.array(fbg_eff, dtype=float),
                "ff_eff": np.array(ff_eff, dtype=float), "tau_drive": np.array(tau_drive, dtype=float),
                "tau_out": np.array(tau_out, dtype=float)}


def replay(header: dict, data: dict[str, np.ndarray]) -> dict[str, np.ndarray]:
    ext = header["ext"]
    servo = ReferenceServo(ext["servo"], friction=header["friction_model"] == "torque")
    n, sampling = len(ext["joint_names"]), ext.get("sampling")
    total, every = (sampling["total_ticks"], sampling["every"]) if sampling else (header["ticks"], 1)
    rows: dict[str, list[np.ndarray]] = {}
    for k in range(total):
        # S15 stores every 1000th row only; its inputs are the documented formula (README "S15 inputs")
        tick = check_reference.s15_inputs(k, n, ext["mobility_dof"]) if sampling else {
            name: data[name][k] for name in INPUTS}
        q = np.array(tick["q"], dtype=float)
        if tick["reset"][0] != 0.0 and k > 0:
            servo.reset()
        servo.observe(q)
        if tick["cmd_present"][0] != 0.0:
            # the codec delivers the feedback gain as uint32; binary64 holds every uint32 exactly
            servo.apply_command(tick["cmd_mode"] != 0.0, tick["cmd_target"],
                                np.asarray(tick["cmd_fbg_u32"]).astype(np.uint32), np.array(tick["cmd_ff"], dtype=float))
        result = servo.step(q)
        if (k + 1) % every == 0:
            for name, value in {**tick, **result}.items():
                rows.setdefault(name, []).append(np.asarray(value, dtype=np.float64))
    assert len(servo.pd._history) == servo.history_depth, "PDController ring depth differs from the header"
    return {name: np.stack(values) for name, values in rows.items()}


def first_difference(stored: np.ndarray, fresh: np.ndarray) -> str:
    tick, joint = np.argwhere(stored.view(np.int64) != fresh.view(np.int64))[0]
    return f"row {tick}, joint {joint}: stored {stored[tick, joint]!r}, reference {fresh[tick, joint]!r}"


def test_every_vector_is_replayed() -> None:
    assert len(VECTORS) >= 59, "the P0.05 matrix has 59 vectors"


@pytest.mark.parametrize("path", VECTORS, ids=lambda p: f"{p.parent.name}/{p.stem}")
def test_reference_servo_reproduces_vector(path: Path) -> None:
    header, data = read_vector(path.parent / path.stem)
    assert header["dt"] == PD_CONTROL_DT
    fresh = replay(header, data)
    friction = header["friction_model"] == "torque"
    if header["ext"].get("sampling"):
        for name in ("q", "cmd_target", "cmd_mode", "reset"):
            assert fresh[name].tobytes() == data[name].tobytes(), f"S15 input formula differs in {name}"
    for name in EXPECT:
        stored = data[name]
        if friction and name == "tau_out":
            worst = float(np.max(np.abs(fresh[name] - stored)))
            assert worst <= check_reference.FRICTION_TOLERANCE, f"tau_out max |diff| {worst:.3e} N*m"
        else:
            assert fresh[name].tobytes() == stored.tobytes(), f"{name} not bit-identical, {first_difference(stored, fresh[name])}"
