# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Measure whether PhysX clamps a joint effort at the drive's maxForce, on the torque plant itself (P3.02).

Runs inside an Isaac Sim image with this checkout's ``src`` mounted, against a scripted Core in the same process
(plant protocol v1 over loopback inside the container). Isaac Sim fetches the default ground plane from its asset
server, so ``--network none`` does not work: start the container on a private docker bridge network with no
published ports. Every trial starts from a world reset (the same reset pose) and applies a constant torque on one
joint (default ``right_arm_5``) and zero on every other joint for a few steps, through the real
``Simulation``/``RBY1Task`` torque path: control JSON physics, safety bound (URDF velocity limits of the mounted
Core), engine effort limit. The joint's position change against the
zero-torque trial measures the acceleration the torque produced.

Trials:

- ``production``: the engine effort limit the plant sets (at least the safety bound); torques 0, limit/2, limit,
  just below the bound. Unclamped means the position change grows linearly with the torque.
- ``clamp_probe``: the joint's engine effort limit lowered to its torque limit (what the 4bb8828 plant left in
  place); torques limit and just below the bound. If PhysX clamps at maxForce, both move the joint the same.
- ``bypass``: safety bound and engine effort limit raised tenfold; torque 1.5 x limit.
- ``fault``: the production plant given 1.5 x limit, which is beyond the safety bound of right_arm_5: FAULT, no step.
- ``determinism``: the zero-torque trial again, last, to show that resets reproduce the start.

P3.02 acceptance (DEC-70), judged in the report's ``acceptance`` with ``--friction none`` (engine friction bends the
response): a torque is unclamped when the joint moves per N*m as much as at the torque limit, within
``LINEARITY_TOLERANCE``. A trial of (a) or (b) that ends in FAULT or without a response fails its part.

(a) ``production``: every torque up to just below the safety bound reaches the joint unclamped.
(b) ``bypass``: with the bound raised for the test, 1.5 x limit reaches the joint unclamped.
(c) ``fault``: in production 1.5 x limit gives FAULT ``BOUND`` and no step. A joint whose bound is above 1.5 x limit
    must take the torque without a FAULT instead.

Usage (inside the image; ``kit_python.sh`` is ``docker/isaac/kit_python.sh``, which an image built since wave 9 has
at ``/opt/rby1/sim/bin/kit_python.sh``; Isaac Sim's own ``python.sh`` reports every failure as exit 1)::

    kit_python.sh tools/torque_plant/measure_effort_clamp.py --app-dir /opt/rby1-sim-isaac/app \\
        --model m_v1.3 --out /out/effort_clamp.json
    python tools/torque_plant/measure_effort_clamp.py --judge effort_clamp.json   # a saved report again, no Kit

The control JSON is the image's (``/opt/rby1/core/app/sim/control``); ``--friction none`` (default) removes the
engine friction so that the response is linear in the torque.

Exit codes (DEC-08): 0 every trial ran and the acceptance passed or does not apply (engine friction), 3 an invalid
control JSON (or report to judge), 4 a model or control JSON that does not match or a failed acceptance (with
``--judge`` also a report without all the trials), 70 another error during the setup or the trials, 130 Ctrl-C.
The report holds the trials run so far in every case (``error`` says what cut them short; none after a setup that
broke off), and Kit still closes; a second Ctrl-C ends at once.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import socket
import sys
import threading
import time
from collections.abc import Callable
from pathlib import Path

# Relative. A clamp at the torque limit would lose a third of the response just below the bound of right_arm_5; the
# float32 rounding of PhysX and of the position read-back stays near 2e-7.
LINEARITY_TOLERANCE = 1e-5
EXIT_ACCEPTANCE_FAILED = 4
FRICTION_MODELS = ("none", "engine")
BOUND_BIT = 0x02  # plant protocol v1, R byte (spec 6.2): this joint's command broke the safety bound
GOLDEN_TOOLS = Path(__file__).resolve().parents[1] / "golden"  # kit_signals: Ctrl-C and exit codes under Kit


def parse_args(argv=None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n", 1)[0])
    parser.add_argument("--app-dir", type=Path, help="the checkout's src directory in the container")
    parser.add_argument("--model", default="m_v1.3")
    parser.add_argument("--joint", default="right_arm_5")
    parser.add_argument("--steps", type=int, default=3, help="steps per trial")
    parser.add_argument("--friction", default="none", choices=FRICTION_MODELS,
                        help="friction model override of the control JSON for the trials")
    parser.add_argument("--physics-device", default="cpu", choices=("cpu", "gpu"))
    parser.add_argument("--out", type=Path)
    parser.add_argument("--judge", type=Path, metavar="REPORT", help="judge a saved report again and exit (no Kit)")
    args = parser.parse_args(argv)
    if args.judge is None and (args.app_dir is None or args.out is None):
        parser.error("--app-dir and --out are required (or --judge REPORT)")
    return args


class ScriptedCore:
    """Core's side of plant protocol v1 (spec 5.4, 9.2, 10.3) with a fixed command: ``feedforward`` for every state.

    Records every state it receives. Not Core: no servo, no liveness check; only for this measurement.
    """

    def __init__(self, pp, joint_names, friction_model):
        self._pp = pp
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", 0))
        self.sock.settimeout(0.02)
        self.address = self.sock.getsockname()
        self.plant = None
        self.identity = pp.CoreIdentity(
            robot="?", dof=len(joint_names), model_version=(0, 0), dt_ns=2_000_000,
            joint_names_sha256=hashlib.sha256("\n".join(joint_names).encode("ascii")).digest(),
            core_version="measure")
        self.friction_model = friction_model
        self.feedforward = [0.0] * len(joint_names)
        self.states = []  # (epoch, RtState) of every state received
        self._link = None
        self._last_t = None
        self._k = 0
        self._cached = b""
        self._ack = b""
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)

    def start(self, robot: str, model_version: tuple[int, int]) -> None:
        self.identity = self._pp.CoreIdentity(robot=robot, dof=self.identity.dof, model_version=model_version,
                                              dt_ns=self.identity.dt_ns,
                                              joint_names_sha256=self.identity.joint_names_sha256,
                                              core_version=self.identity.core_version)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread.ident is not None:  # not started when the plant failed to build
            self._thread.join(timeout=2.0)
        self.sock.close()

    def set_feedforward(self, values) -> None:
        with self._lock:
            self.feedforward = [float(v) for v in values]

    def _run(self) -> None:
        pp = self._pp
        while not self._stop.is_set():
            try:
                data = self.sock.recv(65535)
            except (TimeoutError, socket.timeout):
                continue
            except OSError:
                return
            kind = pp.classify_datagram(data)
            if kind is pp.DatagramKind.CONTROL:
                decoded = pp.decode_control(data)
                if decoded.is_answerable_hello():
                    self._on_hello(decoded)
            elif kind is pp.DatagramKind.RT_PACKET:
                self._on_state(data)

    def _on_hello(self, decoded) -> None:
        pp = self._pp
        verdict = pp.evaluate_hello(decoded, self.identity, self.friction_model)
        if verdict.action is not pp.HelloAction.ACCEPT:
            raise SystemExit(f"scripted core: HELLO not accepted ({verdict.failed})")
        link = (decoded.plant_instance_id, decoded.epoch)
        if link != self._link:
            self._link, self._last_t, self._k, self._cached = link, None, 0, b""
            self._ack = pp.encode(pp.Ack(link[0], link[1], 0x5EED, friction_model=self.friction_model,
                                         core_version=self.identity.core_version))
        self.sock.sendto(self._ack, self.plant)

    def _on_state(self, data: bytes) -> None:
        pp = self._pp
        _, state = pp.decode_rt_state(data, self.identity.dof)
        if state is None or self._link is None:
            return
        self.states.append((self._link[1], state))
        if self._last_t is not None and state.t == self._last_t:
            if self._cached:
                self.sock.sendto(self._cached, self.plant)
            return
        with self._lock:
            feedforward = list(self.feedforward)
        n = self.identity.dof
        self._cached = pp.encode_rt_command(pp.RtCommand(mode=[0] * n, target=[0.0] * n, feedback_gain=[0] * n,
                                                         feedforward=feedforward, finished=pp.tick_echo(self._k)))
        self._last_t = state.t
        self._k += 1
        self.sock.sendto(self._cached, self.plant)


class EffortClampRig:
    """The plant (``Simulation``) and the scripted Core of one measurement, and the trial on them.

    Built after Kit starts (the Isaac modules need it); ``stop_requested`` is the Ctrl-C flag a trial polls.
    """

    def __init__(self, args: argparse.Namespace, simulation_app, stop_requested: Callable[[], bool]) -> None:
        import numpy as np

        from rby1_sim.isaac import app
        from rby1_sim.models import control as control_json
        from rby1_sim.models import registry
        from rby1_sim.vendor.plant_protocol import plant_protocol as pp

        self._np = np
        self._steps = args.steps
        self._stop_requested = stop_requested
        model = registry.parse_model(args.model)
        self.joint_names = registry.model_config(model).cpp_joint_names
        self.joint = self.joint_names.index(args.joint)
        friction = {"friction": {"model": args.friction}}
        overrides = (control_json.ControlOverride("measure_effort_clamp", patch=friction),)
        self.control = app.load_torque_plant_control(args.model, overrides)
        self.torque_limit = self.control.joint(args.joint).torque_limit
        self.core = ScriptedCore(pp, self.joint_names, pp.FrictionModel[args.friction.upper()])
        self.sim = None
        try:
            self.sim = app.Simulation(simulation_app, use_udp=True, udp_state_send_ip="127.0.0.1",
                                      udp_state_send_port=self.core.address[1], udp_cmd_recv_port=0,
                                      robot_model=args.model, headless=True, physics_device=args.physics_device,
                                      realtime=False, plant_protocol="torque", control=self.control)
            self.core.plant = self.sim.core_link.command_recv_address
            major, minor = (int(part) for part in model.version.split("."))
            self.core.start(model.robot.upper(), (major, minor))
            self.sim.initial_reset()
        except BaseException:
            self.close()  # the core's socket (and thread) and the plant's link are open already
            raise
        self.task = self.sim.task
        self.view = self.task.robot._articulation_view

    def run_trial(self, name: str, torque: float, *, max_force: float | None = None, bound_scale: float = 1.0) -> dict:
        from rby1_sim.models.torque_plant import SafetyBound

        np, sim, task, view, core, joint = self._np, self.sim, self.task, self.view, self.core, self.joint
        sim.reset_world()  # post_reset: link reset, safety bound, engine effort limit at least the bound
        if bound_scale != 1.0:
            task._safety_bound = SafetyBound(task._safety_bound.joint_names, task._safety_bound.bounds * bound_scale)
            view.set_max_efforts(task._safety_bound.engine_effort_limits().reshape(1, -1),
                                 joint_indices=task._joint_indices_np)
        if max_force is not None:
            view.set_max_efforts(np.array([[max_force]], dtype=np.float32),
                                 joint_indices=np.array([task.joint_indices[joint]]))
        engine_limit = float(view.get_max_efforts()[0, task.joint_indices[joint]])
        feedforward = np.zeros(len(self.joint_names))
        feedforward[joint] = torque
        core.set_feedforward(feedforward)
        epoch_states_before = len(core.states)
        readback = None
        for _ in range(self._steps):
            if self._stop_requested():
                break
            sim.simulation_step()
            if task.core_link.in_fault:
                for _ in range(5):
                    sim.simulation_step()  # holds FAULT: no step, state resent with the fault bits
                break
            if readback is None:
                readback = float(np.asarray(task.robot.get_applied_joint_efforts())[task.joint_indices[joint]])
        time.sleep(0.05)
        epoch = sim.core_link.epoch
        states = [state for e, state in core.states[epoch_states_before:] if e == epoch]
        distinct = list({state.t: state for state in states}.values())
        return {
            "trial": name, "torque": torque, "engine_limit": engine_limit,
            "bound": float(task._safety_bound.bounds[joint]),
            "q": [state.position[joint] for state in distinct],
            "v_raw": [state.velocity[joint] for state in distinct],
            "reported_torque": [state.torque[joint] for state in distinct],
            "status": sorted({state.status[joint] for state in states}),
            "fault": task.core_link.in_fault,
            "applied_readback": readback,
            "readback_is_float32_of_input": None if readback is None else readback == float(np.float32(torque)),
        }

    def close(self) -> None:
        self.core.stop()
        if self.sim is not None:
            self.sim.core_link.close()


def trial_plan(torque_limit: float, bound: float) -> list[tuple[str, float, dict]]:
    """The trials after the first one (production at zero torque, which reports the safety bound), in order."""
    just_below = math.nextafter(math.floor(bound * 1000.0) / 1000.0, 0.0)
    return [("production", 0.5 * torque_limit, {}), ("production", torque_limit, {}), ("production", just_below, {}),
            ("clamp_probe", torque_limit, {"max_force": torque_limit}),
            ("clamp_probe", just_below, {"max_force": torque_limit}),
            ("clamp_probe", 0.0, {"max_force": torque_limit}),
            ("bypass", 1.5 * torque_limit, {"bound_scale": 10.0}), ("bypass", 0.0, {"bound_scale": 10.0}),
            ("fault", 1.5 * torque_limit, {}), ("determinism", 0.0, {})]


def run_kept_trials(run_trial: Callable[..., dict], torque_limit: float, stop_requested: Callable[[], bool],
                    trials: list[dict]) -> None:
    """Run every trial and append each whole one to ``trials`` (the caller's list, so an error keeps those before
    it); stop once ``stop_requested()``. A trial cut short by Ctrl-C is not kept: its smaller position change would
    read as a clamp."""
    def run_kept(name: str, torque: float, options: dict) -> bool:
        if stop_requested():
            return False
        trial = run_trial(name, torque, **options)
        if stop_requested():
            return False
        trials.append(trial)
        return True

    if not run_kept("production", 0.0, {}):
        return
    for name, torque, options in trial_plan(torque_limit, trials[0]["bound"]):
        if not run_kept(name, torque, options):
            return


def main(argv=None) -> int:
    args = parse_args(argv)
    if args.judge is not None:
        return judge_report(args.judge)
    sys.path.insert(0, str(args.app_dir))
    sys.path.insert(0, str(GOLDEN_TOOLS))
    from kit_signals import EXIT_OK, CtrlC, close_app, guard_stepping

    from isaacsim import SimulationApp

    simulation_app = SimulationApp({"headless": True})
    ctrl_c = CtrlC(prefix="[effort_clamp]", keeps="the trials so far are written")
    ctrl_c.install()

    def stop_requested() -> bool:
        return ctrl_c.requested

    from rby1_sim.common.errors import exit_on_sim_error

    rig: EffortClampRig | None = None

    def set_up() -> None:
        nonlocal rig
        with exit_on_sim_error("[effort_clamp]"):  # a bad control JSON or model keeps its DEC-08 code (3, 4)
            rig = EffortClampRig(args, simulation_app, stop_requested)

    # Ctrl-C or an error, in the setup too, still writes the report and closes Kit with the DEC-08 code
    # (kit_signals); an exception there would otherwise end with Python's 1 and skip both.
    broken = guard_stepping(set_up, stop_requested, during="setting up",
                            interrupted_text="SIGINT (Ctrl-C) during the setup; no trial ran")
    trials: list[dict] = []
    if broken is None and rig is not None:
        built = rig

        def run_trials() -> None:
            run_kept_trials(built.run_trial, built.torque_limit, stop_requested, trials)

        broken = guard_stepping(
            run_trials, stop_requested, during="running the trials",
            interrupted_text="SIGINT (Ctrl-C) during the trials; the whole trials before it are kept")
    code, error_text = broken if broken is not None else (EXIT_OK, None)
    torque_limit = None if rig is None else rig.torque_limit
    acceptance = judge_acceptance(trials, torque_limit, args.friction)
    if broken is None and acceptance["passed"] is False:
        code = EXIT_ACCEPTANCE_FAILED
    report = {"model": args.model, "joint": args.joint, "torque_limit": torque_limit,
              "bound": trials[0]["bound"] if trials else None,
              "friction_model": args.friction, "physics_device": args.physics_device, "steps": args.steps,
              "control_sha256": None if rig is None else rig.control.sha256, "trials": trials,
              "analysis": analyse(trials, torque_limit), "acceptance": acceptance, "error": error_text}
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, indent=1) + "\n")
    print(json.dumps({key: report[key] for key in ("analysis", "acceptance")}, indent=1))
    if rig is not None:
        rig.close()
    close_app(simulation_app, code)
    return code


def analyse(trials: list[dict], torque_limit: float | None) -> dict:
    """Position change per trial against the zero-torque trial of the same configuration, after 1 and n steps.

    One step from rest moves the joint by dt^2 * a, so the ratio of two changes is the ratio of the accelerations.
    """
    def baseline(name):
        return next((t for t in trials if t["trial"] == name and t["torque"] == 0.0), None)

    out = {"rows": []}
    for trial in trials:
        base = baseline(trial["trial"]) or baseline("production")
        if base is None or trial["torque"] == 0.0 or not (_stepped(trial) and _stepped(base)):
            continue
        steps = min(len(trial["q"]), len(base["q"])) - 1
        change = [trial["q"][k] - base["q"][k] for k in (1, steps)]
        out["rows"].append({"trial": trial["trial"], "torque": trial["torque"], "engine_limit": trial["engine_limit"],
                            "change_1": change[0], "change_n": change[1],
                            "per_nm_1": change[0] / trial["torque"], "per_nm_n": change[1] / trial["torque"]})
    rows = out["rows"]

    def per_nm(name, torque):
        return next((r["per_nm_1"] for r in rows if r["trial"] == name and r["torque"] == torque), None)

    reference = per_nm("production", torque_limit)
    if reference:
        for row in rows:
            row["per_nm_1_vs_limit"] = row["per_nm_1"] / reference
    fault = next((t for t in trials if t["trial"] == "fault"), None)
    out["fault"] = None if fault is None else {"fault": fault["fault"], "status": fault["status"],
                                               "states": len(fault["q"])}
    first = baseline("production")
    last = next((t for t in trials if t["trial"] == "determinism"), None)
    out["determinism_identical"] = None if first is None or last is None else first["q"] == last["q"]
    return out


def _stepped(trial: dict) -> bool:
    return not trial["fault"] and len(trial["q"]) >= 2


def judge_acceptance(trials: list[dict], torque_limit: float | None, friction: str) -> dict:
    """The P3.02 acceptance of DEC-70 on the trials. ``passed`` is None when it cannot be judged (``reason``);
    ``applies`` is False when no run with this friction model can be."""
    if friction != "none":
        return {"applies": False, "passed": None,
                "reason": "engine friction bends the response: judge a run with --friction none"}
    ran = [(trial["trial"], trial["torque"]) for trial in trials]
    expected = [] if not trials else [("production", 0.0), *((name, torque) for name, torque, _ in
                                                             trial_plan(torque_limit, trials[0]["bound"]))]
    if not trials or ran != expected:
        return {"applies": True, "passed": None,
                "reason": f"incomplete: {len(ran)} of {len(expected) or 'the'} planned trials"}
    responses = {(row["trial"], row["torque"]): row.get("per_nm_1_vs_limit")
                 for row in analyse(trials, torque_limit)["rows"]}

    def unclamped(name: str) -> dict:
        # Over the trials, not the analysed rows: a trial that faulted has no row and would drop out of the verdict.
        ran_as = [trial for trial in trials if trial["trial"] == name]
        response = {trial["torque"]: responses.get((name, trial["torque"]))
                    for trial in ran_as if trial["torque"] != 0.0}
        faulted = [trial["torque"] for trial in ran_as if trial["fault"]]
        return {"passed": not faulted and all(value is not None and abs(value - 1.0) <= LINEARITY_TOLERANCE
                                              for value in response.values()),
                "response_vs_limit": {f"{torque:g}": value for torque, value in response.items()},
                "faulted_nm": faulted}

    fault = next(trial for trial in trials if trial["trial"] == "fault")
    over_bound = fault["torque"] > trials[0]["bound"]
    faulted_unstepped = (fault["fault"] and any(status & BOUND_BIT for status in fault["status"])
                         and len(fault["q"]) == 1)
    parts = {"a_production_unclamped_below_the_bound": unclamped("production"),
             "b_1.5x_limit_unclamped_with_the_bound_raised": unclamped("bypass"),
             "c_1.5x_limit_in_production": {"passed": faulted_unstepped if over_bound else not fault["fault"],
                                            "expected": "FAULT BOUND, no step" if over_bound else "applied"}}
    return {"applies": True, "passed": all(part["passed"] for part in parts.values()), "decision": "DEC-70",
            "linearity_tolerance": LINEARITY_TOLERANCE, **parts}


def judge_report(path: Path) -> int:
    try:
        report = json.loads(path.read_text(encoding="utf-8"))
        if report["friction_model"] not in FRICTION_MODELS:
            raise ValueError(f"unknown friction_model {report['friction_model']!r}")
        acceptance = judge_acceptance(report["trials"], report["torque_limit"], report["friction_model"])
    except (OSError, ValueError, KeyError, TypeError) as error:
        print(f"[effort_clamp] cannot judge {path}: {error!r}", file=sys.stderr)
        return 3
    print(json.dumps(acceptance, indent=1))
    return EXIT_ACCEPTANCE_FAILED if acceptance["applies"] and not acceptance["passed"] else 0


if __name__ == "__main__":
    sys.exit(main())
