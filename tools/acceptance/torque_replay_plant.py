# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Feed a fixed torque sequence to the torque-only Isaac plant and record its states (P3.16 a/b, L4).

Runs inside an engine image (under ``kit_python.sh``) against a scripted Core in the same process, over plant
protocol v1 on the container's loopback, like ``tools/torque_plant/measure_effort_clamp.py``. The plant is the
image's own ``Simulation``/``RBY1Task`` torque path (control JSON physics, safety bound, engine effort limit); only
Core is replaced: the command answering state ``k`` carries row ``k`` of the sequence as its feedforward torque.

The sequence is an ``.npz`` the host prepares (``acceptance.py torque-input``) with ``tau`` (rows x DoF, the
plant's joint order = Core's ``RobotModel`` order) and ``meta`` (JSON). Row ``k`` is applied in the step that
produces state ``k + 1``; state 0 is the reset pose before any step.

Output ``--out`` (``.npz``): per distinct state ``t``, ``q``, ``dq``, ``tau`` (reported torque) and ``status``, and
``meta`` (JSON: model, device, PhysX profile asked and read back from the engine for every profile, the PhysX
settings and scene flags as written, read after the reset (``physics_readback``, ``gpu_dynamics.readback``),
control JSON sha256, fault, a refused HELLO, an error while stepping, sequence meta).
``--gpu-dynamics`` (experimental, P5.09) switches the scene to PhysX GPU dynamics before the reset.

Exit codes (DEC-08): 0 ok, 3 the output could not be written (no replay is left behind), 4 the plant went to FAULT
or the scripted Core refused the plant's HELLO, 70 an unexpected error while stepping, 130 Ctrl-C (in both the
output written so far is still written, and Kit still closes).
Kit's ``SimulationApp.close()`` ends the process itself with the code it is given, so the code goes through
:func:`close_app`, never through a ``return`` alone; Ctrl-C goes through :class:`CtrlC`, not Kit's handler, which
exits 0 (both in ``tools/golden/kit_signals.py``).

Usage (inside the image; ``/acceptance`` is this checkout's ``tools`` mounted read-only, ``kit_python.sh`` its
``docker/isaac/kit_python.sh``, which keeps the code where Isaac Sim's ``python.sh`` reports 1; ``plant_replay.sh``
does both)::

    kit_python.sh /acceptance/acceptance/torque_replay_plant.py --app-dir /opt/rby1/sim/src \\
        --model m_v1.3 --input /data/in.npz --out /data/out.npz --physics-device cpu --physx-profile master
"""
from __future__ import annotations

import argparse
import contextlib
import hashlib
import json
import socket
import sys
import threading
import time
from pathlib import Path

GOLDEN_TOOLS = Path(__file__).resolve().parents[1] / "golden"
if str(GOLDEN_TOOLS) not in sys.path:
    sys.path.insert(0, str(GOLDEN_TOOLS))  # kit_signals below; record_entry and its PhysX hooks in main()

# Ctrl-C and DEC-08 codes of every tool that starts Kit itself; re-exported for split_torque_replay.py and tests.
from kit_signals import (  # noqa: E402
    EXIT_CONFIG,
    EXIT_INTERNAL,
    EXIT_INTERRUPTED,
    EXIT_MISMATCH,
    EXIT_OK,
    CtrlC,
    close_app,
    guard_stepping,
)

__all__ = ["EXIT_CONFIG", "EXIT_INTERNAL", "EXIT_INTERRUPTED", "EXIT_MISMATCH", "EXIT_OK", "CtrlC", "close_app",
           "guard_stepping", "main", "replay_exit_code", "write_replay"]

# P0.07 profiles (tools/golden/harness.sh --physx-profile): ``master`` keeps the engine defaults every P0.06 master
# ran with, ``l2`` is the determinism profile of S_ref.
PHYSX_PROFILES = {"master": (None, None), "l2": (True, 4)}
NUM_THREADS_SETTING = "/persistent/physics/numThreads"  # record_entry.NUM_THREADS_SETTING (golden tools)


def parse_args(argv=None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n", 1)[0])
    parser.add_argument("--app-dir", default="/opt/rby1/sim/src", type=Path,
                        help="directory holding the rby1_sim package (the image's own by default)")
    parser.add_argument("--model", required=True, help="m_v1.2, m_v1.3 or a_v1.2")
    parser.add_argument("--input", required=True, type=Path, help="torque sequence .npz (tau, meta)")
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--physics-device", default="cpu", choices=("cpu", "gpu"))
    parser.add_argument("--physx-profile", default="master", choices=sorted(PHYSX_PROFILES))
    parser.add_argument("--control-override", action="append", default=[], metavar="JSON",
                        help="RFC 7386 merge patch on the image's control JSON (repeatable)")
    parser.add_argument("--settle-s", type=float, default=0.2, help="wait for the last state to arrive")
    parser.add_argument("--gpu-dynamics", action="store_true",
                        help="experimental (P5.09): PhysX GPU dynamics on the plant's scene (gpu_dynamics.py)")
    return parser.parse_args(argv)


def write_replay(out: Path, states, meta: dict) -> str | None:
    """Write the replay ``.npz`` to exactly ``out`` (np.savez would append ``.npz`` to another name), whole or not
    at all: a partial file would pass for a short replay. Returns what went wrong, None when it was written."""
    import numpy as np

    temporary = out.with_name(f".{out.name}.partial")
    try:
        out.parent.mkdir(parents=True, exist_ok=True)
        with temporary.open("wb") as stream:
            np.savez(stream, t=np.array([s.t for s in states], dtype=np.float64),
                     q=np.array([s.position for s in states], dtype=np.float64),
                     dq=np.array([s.velocity for s in states], dtype=np.float64),
                     tau=np.array([s.torque for s in states], dtype=np.float64),
                     status=np.array([s.status for s in states], dtype=np.uint8),
                     meta=np.array(json.dumps(meta, sort_keys=True)))
        temporary.replace(out)
    except OSError as error:
        with contextlib.suppress(OSError):
            temporary.unlink(missing_ok=True)
        return f"cannot write {out}: {error}"
    return None


def replay_exit_code(*, failure: int | None, write_error: str | None, fault: bool, refused: str | None) -> int:
    """DEC-08 code of a replay run, most telling first: what broke the run, a missing output (nothing to judge),
    then a FAULT or a refused HELLO, which the output records."""
    if failure is not None:
        return failure
    if write_error is not None:
        return EXIT_CONFIG
    return EXIT_MISMATCH if fault or refused else EXIT_OK


def read_engine_physx(world) -> dict:
    """The PhysX knobs of P0.07 as the engine holds them once the scene exists, read without authoring anything
    (applying a schema here would change the default-profile run it describes). ``physx_applied`` of a
    default-profile replay, which no profiled World confirms (P3.16: the profile is confirmed by the engine)."""
    import carb.settings
    from pxr import PhysxSchema

    scene_prim = world.get_physics_context().get_current_physics_scene_prim()
    enhanced = None
    if scene_prim is not None and scene_prim.IsValid() and scene_prim.HasAPI(PhysxSchema.PhysxSceneAPI):
        enhanced = bool(PhysxSchema.PhysxSceneAPI(scene_prim).GetEnableEnhancedDeterminismAttr().Get())
    threads = carb.settings.get_settings().get_as_int(NUM_THREADS_SETTING)
    return {"enhanced_determinism": enhanced, "num_threads": int(threads)}


class SequenceCore:
    """Core's side of plant protocol v1 (spec 5.4, 9.2, 10.3) answering state ``k`` with row ``k`` of a sequence.

    Not Core: no servo, no liveness check. Keeps every new state of the current link in arrival order.
    """

    def __init__(self, pp, joint_names, friction_model, tau_rows):
        self._pp = pp
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", 0))
        self.sock.settimeout(0.02)
        self.address = self.sock.getsockname()
        self.plant = None
        self.identity = None
        self._joint_sha = hashlib.sha256("\n".join(joint_names).encode("ascii")).digest()
        self._dof = len(joint_names)
        self.friction_model = friction_model
        self._rows = tau_rows
        self.states = []
        self.duplicates = 0
        self.exhausted = False
        self.refused: str | None = None  # set by the link thread; main() reads it after each step
        self._link = None
        self._last_t = None
        self._k = 0
        self._cached = b""
        self._ack = b""
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)

    def start(self, robot: str, model_version: tuple[int, int]) -> None:
        self.identity = self._pp.CoreIdentity(robot=robot, dof=self._dof, model_version=model_version,
                                              dt_ns=2_000_000, joint_names_sha256=self._joint_sha,
                                              core_version="p3-acceptance")
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        self._thread.join(timeout=2.0)
        self.sock.close()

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
                if decoded.is_answerable_hello() and not self._on_hello(decoded):
                    return
            elif kind is pp.DatagramKind.RT_PACKET:
                self._on_state(data)

    def _on_hello(self, decoded) -> bool:
        """Answer a HELLO; False when it is refused, which ends the link thread."""
        pp = self._pp
        verdict = pp.evaluate_hello(decoded, self.identity, self.friction_model)
        if verdict.action is not pp.HelloAction.ACCEPT:
            # Raising here would end only this daemon thread and leave main() writing an empty replay with exit 0.
            self.refused = f"HELLO not accepted ({verdict.failed})"
            return False
        link = (decoded.plant_instance_id, decoded.epoch)
        if link != self._link:
            self._link, self._last_t, self._k, self._cached = link, None, 0, b""
            self._ack = pp.encode(pp.Ack(link[0], link[1], 0x5EED, friction_model=self.friction_model,
                                         core_version=self.identity.core_version))
        self.sock.sendto(self._ack, self.plant)
        return True

    def _on_state(self, data: bytes) -> None:
        pp = self._pp
        _, state = pp.decode_rt_state(data, self._dof)
        if state is None or self._link is None:
            return
        if self._last_t is not None and state.t == self._last_t:
            self.duplicates += 1
            if self._cached:
                self.sock.sendto(self._cached, self.plant)
            return
        self.states.append(state)
        self._last_t = state.t
        if self._k >= len(self._rows):
            self.exhausted = True  # the last state answers no step
            return
        n = self._dof
        self._cached = pp.encode_rt_command(pp.RtCommand(
            mode=[0] * n, target=[0.0] * n, feedback_gain=[0] * n,
            feedforward=[float(v) for v in self._rows[self._k]], finished=pp.tick_echo(self._k)))
        self._k += 1
        self.sock.sendto(self._cached, self.plant)


def main(argv=None) -> int:
    args = parse_args(argv)
    sys.path.insert(0, str(args.app_dir))
    sys.path.insert(0, str(GOLDEN_TOOLS))
    import numpy as np
    import gpu_dynamics
    import record_entry  # P0 recorder: the same PhysX profile hooks as the S_ref replays

    enhanced, threads = PHYSX_PROFILES[args.physx_profile]
    profile = record_entry.PhysxProfile(enhanced_determinism=enhanced, num_threads=threads)
    applied: dict = {}
    record_entry.install_physx_profile(profile, applied)
    import isaacsim

    simulation_app = isaacsim.SimulationApp({"headless": True})
    ctrl_c = CtrlC()
    ctrl_c.install()

    from rby1_sim.isaac import app
    from rby1_sim.models import control as control_json
    from rby1_sim.models import registry
    from rby1_sim.vendor.plant_protocol import plant_protocol as pp

    with np.load(args.input) as sequence:
        tau_rows = np.array(sequence["tau"], dtype=np.float64)
        sequence_meta = json.loads(str(sequence["meta"]))
    model = registry.parse_model(args.model)
    joint_names = registry.model_config(model).cpp_joint_names
    if tau_rows.ndim != 2 or tau_rows.shape[1] != len(joint_names):
        raise SystemExit(f"input: tau is {tau_rows.shape}, model {args.model} has {len(joint_names)} joints")
    overrides = tuple(control_json.ControlOverride(f"--control-override #{i + 1}", patch=json.loads(text))
                      for i, text in enumerate(args.control_override))
    control = app.load_torque_plant_control(args.model, overrides)
    core = SequenceCore(pp, joint_names, pp.FrictionModel[control.friction_model.upper()], tau_rows)
    sim = app.Simulation(simulation_app, use_udp=True, udp_state_send_ip="127.0.0.1",
                         udp_state_send_port=core.address[1], udp_cmd_recv_port=0, robot_model=args.model,
                         headless=True, physics_device=args.physics_device, realtime=False,
                         plant_protocol="torque", control=control)
    if args.gpu_dynamics:
        gpu_dynamics.enable()  # before initial_reset: PhysX reads the scene flags when the simulation starts
    core.plant = sim.core_link.command_recv_address
    major, minor = (int(part) for part in model.version.split("."))
    core.start(model.robot.upper(), (major, minor))
    fault = False
    physics_readback = None

    def replay() -> None:
        nonlocal fault, physics_readback
        sim.initial_reset()
        if not applied:
            # A pinned profile was read back when its World was built; the default one is read here.
            applied.update(read_engine_physx(sim.world))
        sim.world.play()
        # The settings and scene flags as written, not the label: on Isaac Sim 6.2 the plant's "gpu" alone keeps
        # CPU dynamics (P5.09).
        physics_readback = gpu_dynamics.readback()
        for _ in range(len(tau_rows)):
            if ctrl_c.requested:
                return
            sim.simulation_step()
            if sim.task.core_link.in_fault:
                fault = True
                break
            if core.refused:
                break
        deadline = time.monotonic() + args.settle_s
        while time.monotonic() < deadline and len(core.states) < len(tau_rows) + 1 and not ctrl_c.requested:
            time.sleep(0.01)

    started = time.monotonic()
    broken = guard_stepping(replay, lambda: ctrl_c.requested)
    failure, error_text = broken if broken is not None else (None, None)
    wall_s = time.monotonic() - started
    states = list(core.states)
    meta = {
        "schema": "rby1.sim.acceptance.torque_replay", "schema_version": "1.0",
        "model": args.model, "physics_device": args.physics_device, "physx_profile": args.physx_profile,
        "physx": profile.as_header(), "physx_applied": applied or None,
        "gpu_dynamics_requested": args.gpu_dynamics, "physics_readback": physics_readback,
        "control_sha256": control.sha256, "control_overrides": [json.loads(t) for t in args.control_override],
        "friction_model": control.friction_model, "rows": int(len(tau_rows)), "states": len(states),
        "duplicates": core.duplicates, "fault": fault, "hello_refused": core.refused, "wall_s": round(wall_s, 3),
        "input_sha256": hashlib.sha256(args.input.read_bytes()).hexdigest(), "input_meta": sequence_meta,
        "error": error_text,
    }
    write_error = write_replay(args.out, states, meta)
    if write_error is not None:
        print(f"[torque_replay] ERROR: {write_error}", file=sys.stderr, flush=True)
    code = replay_exit_code(failure=failure, write_error=write_error, fault=fault, refused=core.refused)
    print("[torque_replay] " + json.dumps({**{k: meta[k] for k in ("model", "rows", "states", "fault",
                                                                    "hello_refused", "wall_s")}, "exit": code}),
          flush=True)
    core.stop()
    sim.core_link.close()
    close_app(simulation_app, code)
    return code


if __name__ == "__main__":
    sys.exit(main())
