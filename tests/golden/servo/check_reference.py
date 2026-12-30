#!/usr/bin/env python3
# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Independent reference of servo model v1 that re-checks every servo golden vector.

Written from the semantics in README.md ("Servo v1 operations"), not from the
simulator: it imports nothing from src/ or tools/. It replays the stored inputs,
recomputes every expect column and compares them:
- all columns bit for bit, except tau_out of torque-friction vectors (|diff| <= 1e-12 N*m,
  since numpy's SIMD tanh may differ from libm by a few ulp);
- each vector at several ring depths (the minimum and larger ones), which must agree.

Usage: python tests/golden/servo/check_reference.py [vector.json ...]   (default: every vector)
"""
from __future__ import annotations

import hashlib
import json
import math
import sys
from dataclasses import dataclass
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
EXPECT = ("dq_pd", "target_pos", "target_vel", "delayed_target", "fbg_eff", "ff_eff", "tau_drive", "tau_out")
FRICTION_TOLERANCE = 1e-12
# S15 inputs are a formula (README "S15"), so only sampled rows are stored.
S15_SPEEDS = (0.0123, -0.0456, 0.0789, -0.0321, 0.0, 0.0654, -0.0789)


def load_vector(json_path: Path) -> tuple[dict, dict[str, np.ndarray]]:
    header = json.loads(json_path.read_text(encoding="utf-8"))
    payload = json_path.with_suffix(".f64").read_bytes()
    assert header["schema"] == "rby1.servo.golden" and header["byte_order"] == "little"
    assert hashlib.sha256(payload).hexdigest() == header["payload_sha256"], "payload sha256"
    values, offset, data = np.frombuffer(payload, dtype="<f8"), 0, {}
    for column in header["columns"]:
        count = header["ticks"] * column["width"]
        data[column["name"]] = values[offset:offset + count].reshape(header["ticks"], column["width"])
        offset += count
    assert offset == values.size, "payload size"
    return header, data


class ServoV1:
    """Reset / Observe / ApplyCommand / Step with the float order of README §"Servo v1 operations"."""

    def __init__(self, servo: dict, mobility_dof: int, dt: float, depth: int, friction: bool):
        self.kp, self.kd = np.array(servo["kp"]), np.array(servo["kd"])   # float32-exact decimals
        self.lim = np.array(servo["torque_limit"])
        self.delay, self.ff_delay = np.array(servo["delay_ticks"]), np.array(servo["ff_delay_ticks"])
        self.fc, self.fv = servo["friction_coulomb"], servo["friction_viscous"]
        self.eps, self.window, self.friction = servo["friction_velocity_eps"], servo["pd_velocity_window"], friction
        self.n, self.m, self.dt, self.depth = len(self.kp), mobility_dof, dt, depth
        assert depth > max(self.delay.max(), self.ff_delay.max())
        self.idx = 0
        self.cols = np.arange(self.n)
        self.reset()

    def reset(self) -> None:
        n, d = self.n, self.depth
        self.tp, self.tv, self.g, self.f = np.zeros(n), np.zeros(n), np.ones(n), np.zeros(n)
        self.ring_t, self.ring_g, self.ring_f = np.zeros((d, n)), np.ones((d, n)), np.zeros((d, n))
        self.have_prev, self.prev, self.dq = False, np.zeros(n), np.zeros(n)
        self.win, self.win_idx, self.fill_on_observe = np.zeros((self.window, n)), 0, True

    def observe(self, q: np.ndarray) -> None:
        if self.fill_on_observe:  # v1 Reset (DEC-06): ring and target start at the first observed q
            self.tp = q.copy()
            self.ring_t[:], self.ring_g[:], self.ring_f[:] = q, self.g, self.f
            self.fill_on_observe = False
        if not self.have_prev:
            self.prev, self.have_prev = q.copy(), True
            return
        self.win[self.win_idx] = (q - self.prev) / self.dt
        self.win_idx = (self.win_idx + 1) % self.window
        total = self.win[0].copy()
        for row in self.win[1:]:
            total = total + row
        self.dq = total / self.window
        self.prev = q.copy()

    def apply(self, mode: np.ndarray, target: np.ndarray, fbg_raw: np.ndarray, ff: np.ndarray) -> None:
        velocity = mode != 0.0
        self.tp = np.where(velocity, self.tp + target * self.dt, target)
        self.tv = np.where(velocity, target, 0.0)
        g = fbg_raw / 10.0
        self.g = np.where(g < 0.0, 0.0, np.where(g > 1.0, 1.0, g))
        self.f = ff.copy()

    def step(self, q: np.ndarray) -> dict[str, np.ndarray]:
        d = self.depth
        self.idx = (self.idx + 1) % d
        self.ring_t[self.idx], self.ring_g[self.idx], self.ring_f[self.idx] = self.tp, self.g, self.f
        tg = self.ring_t[(self.idx - self.delay) % d, self.cols]
        g = self.ring_g[(self.idx - self.ff_delay) % d, self.cols]
        f = self.ring_f[(self.idx - self.ff_delay) % d, self.cols]
        s = self.kp * (tg - q) + self.kd * (self.tv - self.dq)
        t = g * s + f
        tau = np.where(t < -self.lim, -self.lim, np.where(t > self.lim, self.lim, t))
        out = tau
        if self.friction:
            fric = np.array([self.fc[j] * math.tanh(self.dq[j] / self.eps) + self.fv[j] * self.dq[j]
                             for j in range(self.n)])
            out = tau - fric
        return {"dq_pd": self.dq.copy(), "target_pos": self.tp.copy(), "target_vel": self.tv.copy(),
                "delayed_target": tg, "fbg_eff": g, "ff_eff": f, "tau_drive": tau, "tau_out": out}


def s15_inputs(k: int, n: int, m: int) -> dict[str, np.ndarray]:
    q, target = np.zeros(n), np.zeros(n)
    for wheel in range(m):
        q[wheel] = float(abs((k + 1000 * wheel) % 4000 - 2000) - 1000) * 2.0**-16
        target[wheel] = S15_SPEEDS[(k // 1000 + wheel) % len(S15_SPEEDS)]
    mode = np.where(np.arange(n) < m, 1.0, 0.0)
    return {"reset": np.array([1.0 if k == 0 else 0.0]), "q": q, "cmd_present": np.array([1.0]),
            "cmd_mode": mode, "cmd_target": target, "cmd_fbg_u32": np.full(n, 10.0), "cmd_ff": np.zeros(n)}


def replay(header: dict, data: dict[str, np.ndarray], depth: int) -> dict[str, np.ndarray]:
    """Recompute the stored rows; also returns the inputs used (checked against the file for S15)."""
    ext = header["ext"]
    friction = header["friction_model"] == "torque"
    servo = ServoV1(ext["servo"], ext["mobility_dof"], header["dt"], depth, friction)
    n = len(ext["joint_names"])
    sampling = ext.get("sampling")
    total = sampling["total_ticks"] if sampling else header["ticks"]
    every = sampling["every"] if sampling else 1
    rows: dict[str, list] = {}
    for k in range(total):
        tick = s15_inputs(k, n, ext["mobility_dof"]) if sampling else {
            name: data[name][k] for name in ("reset", "q", "cmd_present", "cmd_mode", "cmd_target",
                                             "cmd_fbg_u32", "cmd_ff")}
        if tick["reset"][0] != 0.0 and k > 0:
            servo.reset()
        servo.observe(tick["q"])
        if tick["cmd_present"][0] != 0.0:
            servo.apply(tick["cmd_mode"], tick["cmd_target"], tick["cmd_fbg_u32"], tick["cmd_ff"])
        result = servo.step(tick["q"])
        if (k + 1) % every == 0:
            for name, value in {**tick, **result}.items():
                rows.setdefault(name, []).append(np.asarray(value, dtype=np.float64))
    return {name: np.stack(values) for name, values in rows.items()}


@dataclass
class Report:
    name: str
    ok: bool
    detail: str


def max_ulp(a: np.ndarray, b: np.ndarray) -> int:
    ia, ib = a.view(np.int64), b.view(np.int64)
    ia = np.where(ia < 0, np.int64(-(2**63)) - ia, ia)
    ib = np.where(ib < 0, np.int64(-(2**63)) - ib, ib)
    return int(np.max(np.abs(ia - ib))) if a.size else 0


def check_vector(json_path: Path) -> Report:
    header, data = load_vector(json_path)
    ext = header["ext"]
    max_delay = max(max(ext["servo"]["delay_ticks"]), max(ext["servo"]["ff_delay_ticks"]))
    depths = sorted({max_delay + 1, 16} | ({max_delay + 3, 3, 10} if not ext.get("sampling") else set()))
    depths = [d for d in depths if d > max_delay]
    friction = header["friction_model"] == "torque"
    replays = [replay(header, data, depth) for depth in depths]
    problems, worst = [], 0.0
    for depth, recomputed in zip(depths[1:], replays[1:]):
        for name, values in recomputed.items():
            if values.tobytes() != replays[0][name].tobytes():
                problems.append(f"depth {depth} differs from depth {depths[0]} in {name}")
    names = list(EXPECT) + (["q", "cmd_target", "cmd_mode", "reset"] if ext.get("sampling") else [])
    for name in names:
        stored, recomputed = data[name], replays[0][name]
        if friction and name == "tau_out":
            diff = float(np.max(np.abs(stored - recomputed)))
            worst = max(worst, diff)
            if not diff <= FRICTION_TOLERANCE:
                problems.append(f"{name}: max |diff| {diff:.3e} > {FRICTION_TOLERANCE:g}")
        elif stored.tobytes() != recomputed.tobytes():
            problems.append(f"{name}: not bit-identical (max {max_ulp(stored, recomputed)} ulp)")
    detail = f"depths {depths}" + (f", tau_out max |diff| {worst:.1e}" if friction else ", bit-identical")
    return Report(json_path.relative_to(HERE).as_posix() if json_path.is_relative_to(HERE) else str(json_path),
                  not problems, "; ".join(problems) or detail)


def vector_paths(root: Path = HERE) -> list[Path]:
    return sorted(path for path in root.glob("*_*/*.json") if path.with_suffix(".f64").exists())


def main(argv: list[str]) -> int:
    paths = [Path(arg).resolve() for arg in argv] or vector_paths()
    failures = 0
    for path in paths:
        report = check_vector(path)
        failures += not report.ok
        print(f"{'PASS' if report.ok else 'FAIL'} {report.name}: {report.detail}")
    print(f"{len(paths) - failures}/{len(paths)} vectors pass")
    return 1 if failures or not paths else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
