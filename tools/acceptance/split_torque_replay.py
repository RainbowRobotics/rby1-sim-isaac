# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""L4 on the split physics (P5.11): a fixed torque sequence into the torque plant stepped by the physics thread.

The same experiment as ``torque_replay_plant.py`` (P3.16 a), whose scripted Core (``SequenceCore``), PhysX profiles
and output format this tool reuses, with one difference: the plant is stepped the way ``--physics-thread`` steps it
(P5.01). The owner thread (``PhysicsOwner`` over ``IsaacOwnerPlant``) waits for Core's command, applies it, steps
PhysX through the private-interface adapter and publishes the body poses (pose stream on the loopback), while the
main thread runs ``ThreadedPhysicsLoop`` (young garbage collections, status file). ``--loop default`` runs the
default single-thread loop instead, as a control in the same image.

Output: the ``.npz`` of ``torque_replay_plant.py`` (``acceptance.py compare-states`` reads it), with ``meta.loop``,
``meta.pose_stream`` (frames received on the loopback, sequence gaps, rejected frames) and ``meta.owner`` (the
owner thread's step statistics) added.

Exit codes: those of ``torque_replay_plant.py`` (0 ok, 3 the output could not be written, 4 FAULT or a refused
HELLO, 70 an unexpected error while stepping, 130 Ctrl-C), and 5 when the owner thread did not take every step (it stopped early
or ran into an error).

Dependency: ``torque_replay_plant.py`` and ``acceptance.py`` come with the P3.16 acceptance tools and must sit next
to this file. Until those tools are in the branch, this one does not run on its own: assemble a ``tools`` directory
with both, as the recorded P5.11 runs did (``docs/acceptance/p5.md``).

Usage (inside the image; ``/acceptance`` holds this directory and ``torque_replay_plant.py``, ``kit_python.sh`` is
``docker/isaac/kit_python.sh``, which keeps the exit code where Isaac Sim's ``python.sh`` reports 1)::

    kit_python.sh /acceptance/acceptance/split_torque_replay.py --loop split --app-dir /opt/rby1/sim/src \\
        --model m_v1.3 --input /data/in.npz --out /data/out.npz --physics-device cpu --physx-profile l2
"""
from __future__ import annotations

import argparse
import hashlib
import json
import socket
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import torque_replay_plant as base  # noqa: E402  (P3.16 a: SequenceCore, PHYSX_PROFILES, the argument set)

POSE_PORT = 5010  # the plant's default pose stream target port (rby1_sim.common.session_files.POSE_STREAM_PORT)


def parse_args(argv=None) -> tuple[argparse.Namespace, argparse.Namespace]:
    own = argparse.ArgumentParser(add_help=False)
    own.add_argument("--loop", choices=("split", "default"), default="split")
    own.add_argument("--pose-port", type=int, default=POSE_PORT, help="loopback port of the pose stream receiver")
    mine, rest = own.parse_known_args(argv)
    return mine, base.parse_args(rest)


class PoseStreamTally:
    """Counts the pose stream frames of the replay on the loopback: every step must publish one valid frame."""

    def __init__(self, port: int):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 24)
        self.sock.bind(("127.0.0.1", port))
        self.sock.settimeout(0.05)
        self.frames = self.rejected = self.gaps = 0
        self.epochs: set[int] = set()
        self.first_sequence = self.last_sequence = None
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)

    def start(self) -> None:
        self._thread.start()

    def _run(self) -> None:
        from rby1_sim.common.pose_stream import PoseStreamError, decode

        while not self._stop.is_set():
            try:
                datagram = self.sock.recv(65535)
            except (TimeoutError, socket.timeout):
                continue
            except OSError:
                return
            try:
                frame = decode(datagram)
            except PoseStreamError:
                self.rejected += 1
                continue
            if self.last_sequence is not None and frame.sequence != self.last_sequence + 1:
                self.gaps += 1
            self.first_sequence = frame.sequence if self.first_sequence is None else self.first_sequence
            self.last_sequence = frame.sequence
            self.epochs.add(frame.epoch)
            self.frames += 1

    def stop(self) -> dict:
        time.sleep(0.2)  # the last datagrams of the loopback
        self._stop.set()
        self._thread.join(timeout=2.0)
        self.sock.close()
        return {"frames": self.frames, "rejected": self.rejected, "sequence_gaps": self.gaps,
                "first_sequence": self.first_sequence, "last_sequence": self.last_sequence,
                "epochs": sorted(self.epochs)}


class SequenceEnd:
    """Decorator pattern over the owner plant: after the last row it cancels its owner from inside the owner thread,
    so the thread takes exactly one step per row, as the default loop's ``for`` does."""

    def __init__(self, plant, rows: int):
        self._plant = plant
        self._rows = rows
        self.steps = 0
        self.owner = None
        self.done = threading.Event()

    def playing(self) -> bool:
        return self._plant.playing()

    def hold(self) -> None:
        self._plant.hold()

    def prepare(self) -> bool:
        return self._plant.prepare()

    def hold_fault(self) -> None:
        self._plant.hold_fault()
        self.done.set()  # FAULT: no further step will come; the main thread reads the fault from the link

    def step(self) -> None:
        self._plant.step()
        self.steps += 1

    def publish(self, sequence: int, completed_ns: int) -> None:
        self._plant.publish(sequence, completed_ns)
        if self.steps >= self._rows:
            self.owner.stop(0.0)  # from its own thread: only sets the cancel flag
            self.done.set()


def run_split(sim, rows: int, core, options, interrupted=lambda: False) -> dict:
    """Step ``rows`` times through ThreadedPhysicsLoop; returns the owner thread's statistics."""
    from rby1_sim.common.physics_owner import PhysicsOwner
    from rby1_sim.isaac.physics_process import ThreadedPhysicsLoop

    ends: list[SequenceEnd] = []

    def owner_factory(plant, settings, **kwargs):
        end = SequenceEnd(plant, rows)
        end.owner = PhysicsOwner(end, settings, **kwargs)
        ends.append(end)
        return end.owner

    loop = ThreadedPhysicsLoop(sim, options, owner_factory=owner_factory)
    failure = None
    try:
        loop.run(until=lambda: ends[-1].done.is_set() or core.refused is not None or interrupted())
    except Exception as error:  # noqa: BLE001 - reported in the output's meta, exit 5
        failure = repr(error)
    late = loop.close()
    owner = ends[-1].owner
    return {"steps": ends[-1].steps, "epochs": len(ends), "error": failure or (None if late is None else repr(late)),
            "scheduling": owner.scheduling, "stats": owner.stats.document()}


def main(argv=None) -> int:
    mine, args = parse_args(argv)
    sys.path.insert(0, str(args.app_dir))
    sys.path.insert(0, str(base.GOLDEN_TOOLS))
    import gpu_dynamics  # next to this file, like torque_replay_plant.py
    import numpy as np
    import record_entry  # P0 recorder: the same PhysX profile hooks as the S_ref replays

    enhanced, threads = base.PHYSX_PROFILES[args.physx_profile]
    profile = record_entry.PhysxProfile(enhanced_determinism=enhanced, num_threads=threads)
    applied: dict = {}
    record_entry.install_physx_profile(profile, applied)
    import isaacsim

    simulation_app = isaacsim.SimulationApp({"headless": True})
    ctrl_c = base.CtrlC()
    ctrl_c.install()

    from rby1_sim.isaac import app
    from rby1_sim.isaac.physics_process import PhysicsThreadOptions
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
    core = base.SequenceCore(pp, joint_names, pp.FrictionModel[control.friction_model.upper()], tau_rows)
    options = PhysicsThreadOptions(pose_target=("127.0.0.1", mine.pose_port),
                                   pose_layout=args.out.with_suffix(".layout.json"),
                                   status_file=args.out.with_suffix(".physics.json"))
    sim = app.Simulation(simulation_app, use_udp=True, udp_state_send_ip="127.0.0.1",
                         udp_state_send_port=core.address[1], udp_cmd_recv_port=0, robot_model=args.model,
                         headless=True, physics_device=args.physics_device, realtime=False,
                         plant_protocol="torque", control=control,
                         **({"physics_thread": options} if mine.loop == "split" else {}))
    if args.gpu_dynamics:
        gpu_dynamics.enable()  # before initial_reset: PhysX reads the scene flags when the simulation starts
    core.plant = sim.core_link.command_recv_address
    major, minor = (int(part) for part in model.version.split("."))
    tally = PoseStreamTally(mine.pose_port) if mine.loop == "split" else None
    core.start(model.robot.upper(), (major, minor))
    owner: dict | None = None
    fault = False
    physics_readback = None

    def replay() -> None:
        nonlocal owner, fault, physics_readback
        sim.initial_reset()
        if not applied:
            applied.update(base.read_engine_physx(sim.world))
        sim.world.play()
        physics_readback = gpu_dynamics.readback()
        if tally is not None:
            tally.start()
            owner = run_split(sim, len(tau_rows), core, options, lambda: ctrl_c.requested)
            fault = sim.task.core_link.in_fault
        else:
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
    # Ctrl-C too: the states so far are still written and Kit closed (base.CtrlC, base.guard_stepping).
    broken = base.guard_stepping(replay, lambda: ctrl_c.requested)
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
        "loop": mine.loop, "owner": owner, "pose_stream": None if tally is None else tally.stop(),
        "error": error_text,
    }
    write_error = base.write_replay(args.out, states, meta)
    if write_error is not None:
        print(f"[split_replay] ERROR: {write_error}", file=sys.stderr, flush=True)
    code = base.replay_exit_code(failure=failure, write_error=write_error, fault=fault, refused=core.refused)
    if code == base.EXIT_OK and owner is not None and (owner["error"] is not None or owner["steps"] != len(tau_rows)):
        code = 5  # the owner thread broke off the sequence (DEC-08: peer lost or fault)
    summary = {k: meta[k] for k in ("model", "loop", "rows", "states", "fault", "hello_refused", "wall_s")}
    if owner is not None:
        summary.update(owner_steps=owner["steps"], owner_error=owner["error"], pose_stream=meta["pose_stream"])
    print("[split_replay] " + json.dumps({**summary, "exit": code}), flush=True)
    core.stop()
    sim.core_link.close()
    base.close_app(simulation_app, code)
    return code


if __name__ == "__main__":
    sys.exit(main())
