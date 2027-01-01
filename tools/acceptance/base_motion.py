# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""How smoothly and how accurately the mobile base drives, and a comparison of asset versions by it.

    base_motion.py record --model m_v1.3 --image IMG --session S --sdk-port 50651 --out-dir DIR --sdk-python PY \\
        [--scenario G5 | --drive forward:0.2:5,turn:0.5:5,sideways:0.2:5] [--assets CHECKOUT/assets] [--tag r1]
    base_motion.py report DIR/RUN [DIR/RUN ...]
    base_motion.py compare --set before=DIR/RUN ... --set after=DIR/RUN ... --base before [--json OUT]

``record`` is ``closed_loop.py record`` (the same session, servo trace, logs and summary) with ``--physics-thread``,
which publishes every body's pose after each physics step (docs/contracts/pose-stream.md). While the base drives,
``pose_recorder.py`` runs inside the session container and writes the poses of ``base`` and ``link_torso_5`` to
``poses.npz`` in the run's directory. ``--standstill-s`` seconds are recorded before and after the driver. The driver
is scenario G5 or, with ``--drive``, ``base_drive.py``: constant speeds with pauses, better for ripple and distance.
A drive that is too short or too abrupt for ``report`` is refused before the session starts. Recording again under the
same name replaces the earlier run, its report included.

``report`` reads the run's directory and writes ``base_motion.json`` into it. The run is cut into segments by the
driver's events: ``standstill_before`` (to the first command; from the moment the control manager is enabled when
that leaves enough of it, otherwise with the servos still off), one segment per command (``forward``, ``turn``,
``sideways``) and ``standstill_after``. Without 0.3 s at both ends, each segment has:

- ``bodies``: per body the mean height, the peak-to-peak height as is and above 1 Hz, and the peak-to-peak roll and
  pitch. Above 1 Hz a slow settling does not hide the ripple of the wheels;
- ``torque``: of ``--joint`` (default ``torso_0``) the mean, the largest ``|tau|``, and above 1 Hz the peak-to-peak
  torque and its dominant frequency. The torque is the one that Core sent for the step which produced the pose;
- ``position_error``: the largest ``|q - q_cmd|`` of a body joint and which joint it is;
- ``steps_per_s``: physics steps per second of wall time;
- ``travel``, ``command`` and ``error`` forward, to the left and in yaw, seen from the heading at the start, and
  ``relative_error_pct`` along the commanded direction. The error in a direction that was not commanded is the drift.
  These use the whole segment and up to 0.5 s after it, because the base still follows its command when Core reports
  the end. ``command`` integrates the wheel velocities that Core really commanded, so it includes the ramps.

Trace and poses are aligned by physics step, not by time: frame ``sequence`` k of a session's first epoch is state k
of Core's link. The report refuses a run where that cannot hold (a reset, a relink, a trace that lost ticks or ends
too early) or where the wheels' command does not follow the event that asked for it.

``compare`` gives mean, minimum and maximum of every metric per set, and the difference of the means from ``--base``.
With more than one run in both sets, a difference is marked when the two ranges do not overlap. The runs of a set must
have used the same image and files. Nothing is gated: the limits belong to the change that is being judged.

Exit codes (DEC-08): 0 written, 2 usage, 3 an input cannot be read or the run cannot be evaluated, 5 the session did
not come up or the driver failed.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import shlex
import subprocess
import sys
import time
from collections.abc import Iterator, Sequence
from contextlib import contextmanager
from dataclasses import dataclass
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
for _path in (HERE, HERE.parent / "golden", HERE.parent / "golden" / "scenarios"):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import base_drive  # noqa: E402
import closed_loop  # noqa: E402
import golden_format  # noqa: E402
import motion_metrics as metrics  # noqa: E402
import pose_recorder  # noqa: E402
import run_scenario  # noqa: E402
import sdk_smoke  # noqa: E402
import traced_session  # noqa: E402

SCHEMA = "rby1.sim.acceptance.base_motion"
COMPARISON_SCHEMA = "rby1.sim.acceptance.base_motion_comparison"
SCHEMA_VERSION = "1.0"
REPORT_FILE = "base_motion.json"
POSES_FILE, READY_FILE, RECORDER_LOG = "poses.npz", "poses.ready", "pose_recorder.log"
BODIES = ("base", "link_torso_5")
# In every engine image: Kit's Python, where NumPy and rby1_sim are, with Python's own exit code.
IMAGE_PYTHON = "/opt/rby1/sim/bin/kit_python.sh"
RECORDER_START_S = 60.0
RECORDER_STOP_S = 60.0

STEP_S = 0.002  # one tick of the plant protocol, one pose frame
EDGE_S = 0.3
TAIL_S = 0.5  # a wheel servo follows its command within tens of milliseconds
MIN_SEGMENT_S = 2 * EDGE_S + 0.3  # something has to be left without the edges
# Between the event that asks for a movement and the wheels' first command; more means a wrong alignment.
MAX_COMMAND_DELAY_S = 0.5
MAX_COMMAND_BEFORE = 0.02  # of the target velocity, at the event itself
# Core may take its first step up the ramp before the state that follows the event: that step alone must stay well
# below MAX_COMMAND_BEFORE, here at half of it.
MIN_RAMP_S = 2 * STEP_S / MAX_COMMAND_BEFORE


# --- the recording --------------------------------------------------------------------------------------------------


@contextmanager
def recorded_poses(session: str, out: Path, standstill_s: float) -> Iterator[dict]:
    """Record the bodies' poses while the block runs, and ``standstill_s`` before and after it."""
    mounted = traced_session.CONTAINER_TRACE_DIR  # the run's directory inside the session container
    command = ["docker", "exec", "--interactive", f"rby1-sim-{session}", IMAGE_PYTHON, "-c",
               Path(pose_recorder.__file__).read_text(encoding="utf-8"),
               "--out", f"{mounted}/{POSES_FILE}", "--ready", f"{mounted}/{READY_FILE}",
               *(argument for body in BODIES for argument in ("--body", body))]
    with (out / RECORDER_LOG).open("w") as log:
        recorder = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=log, stderr=subprocess.STDOUT)
        try:
            if not closed_loop._wait_for(out / READY_FILE, RECORDER_START_S, recorder):
                raise OSError(f"the pose recorder did not start, see {out / RECORDER_LOG}")
            time.sleep(standstill_s)
            yield {"poses": POSES_FILE, "standstill_s": standstill_s}
            time.sleep(standstill_s)
        finally:
            recorder.stdin.close()  # ends the recorder, which then writes its file
            try:
                code = recorder.wait(RECORDER_STOP_S)
            except subprocess.TimeoutExpired:
                recorder.kill()
                code = recorder.wait()
    if code != 0 or not (out / POSES_FILE).exists():
        raise OSError(f"the pose recorder failed ({code}), see {out / RECORDER_LOG}")


def check_evaluable(segments: Sequence[base_drive.DriveSegment], args: argparse.Namespace) -> None:
    """ValueError for a drive whose recording :func:`report` would refuse, which is known before the simulation."""
    if args.ramp_s < MIN_RAMP_S:
        raise ValueError(f"--ramp-s {args.ramp_s:g} is below {MIN_RAMP_S:g} s: the first step of so short a ramp "
                         "cannot be told from a trace that is not aligned with the poses")
    for segment in segments:
        if args.ramp_s + segment.seconds < MIN_SEGMENT_S:
            raise ValueError(f"{segment.kind}:{segment.speed:g}:{segment.seconds:g} takes less than "
                             f"{MIN_SEGMENT_S:g} s with its ramp, too short to evaluate")
    if args.pause_s + args.standstill_s < MIN_SEGMENT_S:
        raise ValueError(f"--pause-s and --standstill-s leave less than {MIN_SEGMENT_S:g} s of standstill after the "
                         "drive, too short to evaluate")


def record(args: argparse.Namespace) -> int:
    address = f"127.0.0.1:{args.sdk_port}"
    if args.drive is None:
        args.scenario, args.command = args.scenario or "G5", None
        run_scenario.check_address(address)
    else:
        sdk_smoke.check_address(address)
        segments = base_drive.parse_drive(args.drive)
        base_drive.check_drive(segments, args.model)
        check_evaluable(segments, args)
        # closed_loop.record gives the command its session's address and the run's directory in the environment.
        args.command = (f"{shlex.quote(args.sdk_python)} {shlex.quote(str(HERE / 'base_drive.py'))} "
                        f'--address "$RBY1_SIM_ADDRESS" --events "$RBY1_SIM_OUT/scenario.json" --model {args.model} '
                        f"--drive={shlex.quote(args.drive)} --ramp-s {args.ramp_s:g} --pause-s {args.pause_s:g}")
    args.no_trace, args.physics_thread = False, True
    return closed_loop.record(args, lambda session, out: recorded_poses(session, out, args.standstill_s),
                              observer_files=(POSES_FILE, READY_FILE, RECORDER_LOG, REPORT_FILE))


# --- one run --------------------------------------------------------------------------------------------------------


@dataclass(frozen=True)
class PoseTrack:
    """The recorded bodies on every physics step from ``first``; lost frames are interpolated."""

    first: int
    monotonic_ns: np.ndarray    # (steps,)
    poses: dict[str, np.ndarray]  # body -> (steps, 7): px py pz qx qy qz qw
    missing: int

    def __len__(self) -> int:
        return len(self.monotonic_ns)

    def row_at(self, t_ns: int) -> int:
        """The first row at or after a time of CLOCK_MONOTONIC, which the containers share with this host."""
        return int(np.searchsorted(self.monotonic_ns, t_ns))


@dataclass(frozen=True)
class ServoTrack:
    """Core's servo trace on the steps of a :class:`PoseTrack`."""

    joint_names: tuple[str, ...]
    tau: np.ndarray        # (steps, joints) torque of the step that ended in the pose
    error: np.ndarray      # (steps, joints) q - q_cmd; NaN before the first command and for the wheels
    wheel_cmd: np.ndarray  # (steps, wheels) commanded velocity


@dataclass(frozen=True)
class Segment:
    """Rows ``start`` to ``end`` (not included) of the tracks; a movement has a ``target`` and comes to rest at
    row ``rest``, which is later than ``end`` when a standstill follows."""

    name: str
    start: int
    end: int
    target: metrics.Twist | None = None
    rest: int = 0

    def inner(self) -> slice:
        edge = round(EDGE_S / STEP_S)
        if self.end - self.start < round(MIN_SEGMENT_S / STEP_S):
            raise ValueError(f"segment {self.name} has only {(self.end - self.start) * STEP_S:.2f} s")
        return slice(self.start + edge, self.end - edge)


def read_poses(path: Path) -> PoseTrack:
    with np.load(path) as data:
        meta = json.loads(str(data["meta"]))
        epoch, sequence = data["epoch"], data["sequence"].astype(np.int64)
        stamps, poses = data["monotonic_ns"].astype(np.int64), data["poses"].astype(np.float64)
    if meta.get("format") != pose_recorder.FORMAT:
        raise ValueError(f"{path} is not a {pose_recorder.FORMAT} file")
    if len(np.unique(epoch)) != 1:
        raise ValueError(f"{path}: the simulator was reset or linked to Core again during the recording")
    # Relative stamps: float64 interpolation of the absolute ones would round them to hundreds of nanoseconds.
    filled = metrics.fill_gaps(sequence, stamps - stamps[0]) + stamps[0]
    poses = metrics.fill_gaps(sequence, poses)
    return PoseTrack(int(sequence[0]), filled, {name: poses[:, row] for row, name in enumerate(meta["bodies"])},
                     len(filled) - len(sequence))


def read_servo(path: Path, poses: PoseTrack) -> ServoTrack:
    stem = closed_loop.trace_stem(path)
    header, data = golden_format.read_vector(stem)
    run = closed_loop.trace_run(stem, header, data)
    dropped = header["ext"]["trace"].get("dropped_ticks")
    if dropped:
        raise ValueError(f"{path}: Core dropped {dropped} ticks, so its rows are not steps")
    resets = np.flatnonzero(data["reset"][:, 0])
    if resets.size > 1 or (resets.size and resets[0] != 0):
        raise ValueError(f"{path}: Core linked to the plant again at tick {resets[-1]}, so ticks are not steps")
    rows = slice(poses.first, poses.first + len(poses))
    if rows.stop > len(run.q):
        raise ValueError(f"{path} ends at tick {len(run.q) - 1}, the poses at step {rows.stop - 1}")
    wheels = np.array(["wheel" in name for name in run.joint_names])
    error = run.q - run.q_cmd
    error[:, wheels] = np.nan
    commanded = np.flatnonzero(data["cmd_present"][:, 0])
    error[:commanded[0] if commanded.size else len(error)] = np.nan
    return ServoTrack(run.joint_names, run.tau[rows], error[rows], run.q_cmd[rows][:, wheels])


def segments_of(events: Sequence[dict], poses: PoseTrack) -> list[Segment]:
    """The segments between the driver's events; a second ``forward`` is ``forward_2``."""
    drives = [event for event in events if event["event"] == "se2_velocity"]
    ends = [event for event in events if event["event"] == "se2_velocity_done" and event["ok"]]
    if not drives or len(drives) != len(ends):
        raise ValueError(f"{len(ends)} of {len(drives)} movements ended: the driver did not finish")
    first, last = poses.row_at(drives[0]["t_ns"]), poses.row_at(ends[-1]["t_ns"])
    enabled = max((poses.row_at(event["t_ns"]) for event in events if event["event"] == "enable_control_manager"),
                  default=0)
    enough = round(MIN_SEGMENT_S / STEP_S)
    segments = [Segment("standstill_before", enabled if first - enabled >= enough else 0, first)]
    next_starts = [*(poses.row_at(drive["t_ns"]) for drive in drives[1:]), len(poses) - 1]
    for drive, done, next_start in zip(drives, ends, next_starts):
        target = metrics.Twist(*drive["linear"], drive["angular"])
        kind = _kind(target)
        repeated = sum(segment.name.split("_")[0] == kind for segment in segments)
        end = poses.row_at(done["t_ns"])
        segments.append(Segment(kind if not repeated else f"{kind}_{repeated + 1}", poses.row_at(drive["t_ns"]), end,
                                target, rest=min(end + round(TAIL_S / STEP_S), next_start)))
    return [*segments, Segment("standstill_after", last, len(poses))]


def _kind(target: metrics.Twist) -> str:
    moving = [name for name, speed in zip(("forward", "sideways", "turn"), target) if speed]
    return moving[0] if len(moving) == 1 else "curve"


def _fast(signal: np.ndarray, segment: Segment) -> np.ndarray:
    """What of ``signal`` is above 1 Hz inside the segment. Filtered with the segment's ends, which are then cut,
    because the filter is least exact there."""
    inner = segment.inner()
    fast = metrics.high_pass(signal[segment.start:segment.end], STEP_S)
    return fast[inner.start - segment.start:inner.stop - segment.start]


def body_metrics(track: np.ndarray, segment: Segment) -> dict[str, float]:
    rows = segment.inner()
    height = 1e3 * track[:, 2]
    roll, pitch, _ = 1e3 * metrics.roll_pitch_yaw(track[rows, 3:]).T
    return {"height_mean_mm": float(height[rows].mean()), "height_p2p_mm": float(np.ptp(height[rows])),
            "height_p2p_above_1hz_mm": float(np.ptp(_fast(height, segment))),
            "roll_p2p_mrad": float(np.ptp(roll)), "pitch_p2p_mrad": float(np.ptp(pitch))}


def torque_metrics(tau: np.ndarray, segment: Segment) -> dict[str, float | None]:
    inner = tau[segment.inner()]
    return {"mean_nm": float(inner.mean()), "max_abs_nm": float(np.max(np.abs(inner))),
            "p2p_above_1hz_nm": float(np.ptp(_fast(tau, segment))),
            "dominant_hz": metrics.dominant_frequency(inner, STEP_S)}


def position_error(servo: ServoTrack, rows: slice) -> dict[str, object] | None:
    """The largest error of a body joint; None before Core's first command."""
    error = np.nan_to_num(np.abs(servo.error[rows]), nan=-1.0)
    step, joint = np.unravel_index(np.argmax(error), error.shape)
    if error[step, joint] < 0.0:
        return None
    return {"max_abs_rad": float(error[step, joint]), "joint": servo.joint_names[joint]}


def travel_metrics(segment: Segment, poses: PoseTrack, servo: ServoTrack) -> dict[str, object]:
    """Travel of a movement against the integral of its command, both from its event until the base rests."""
    base = poses.poses["base"][segment.start:segment.rest + 1]
    travel = metrics.planar_travel(base, metrics.roll_pitch_yaw(base[:, 3:])[:, 2])
    try:
        profile = metrics.command_profile(servo.wheel_cmd[segment.start:segment.rest])
    except ValueError as error:
        raise ValueError(f"segment {segment.name}: {error}") from None
    begin = segment.start + int(np.flatnonzero(profile)[0])
    delay_s = (poses.monotonic_ns[begin] - poses.monotonic_ns[segment.start]) * 1e-9
    if delay_s > MAX_COMMAND_DELAY_S or profile[0] > MAX_COMMAND_BEFORE:
        raise ValueError(f"segment {segment.name}: the wheels' command does not start with its event ({delay_s:.2f} s "
                         f"later, {profile[0]:.0%} of the target at the event): trace and poses are not aligned")
    command = metrics.commanded_travel(profile, segment.target, STEP_S)
    error = metrics.Travel(*(t - c for t, c in zip(travel, command)))
    # Along the commanded direction, so that a movement to the left or backwards counts like one forwards.
    length = float(np.hypot(command.forward, command.lateral))
    relative = ((error.forward * command.forward + error.lateral * command.lateral) / length ** 2 if length
                else error.yaw / command.yaw)
    return {"travel": _millis(travel), "command": _millis(command), "error": _millis(error),
            "relative_error_pct": 100.0 * relative, "command_delay_ms": 1e3 * delay_s}


def _millis(travel: metrics.Travel) -> dict[str, float]:
    return {"forward_mm": 1e3 * travel.forward, "lateral_mm": 1e3 * travel.lateral, "yaw_mrad": 1e3 * travel.yaw}


def segment_report(segment: Segment, poses: PoseTrack, servo: ServoTrack, joints: Sequence[str]) -> dict:
    rows = segment.inner()
    result = {
        "seconds": (segment.end - segment.start) * STEP_S,
        "steps_per_s": metrics.step_rate(np.array([rows.start, rows.stop - 1]),
                                         poses.monotonic_ns[[rows.start, rows.stop - 1]]),
        "bodies": {name: body_metrics(track, segment) for name, track in poses.poses.items()},
        "torque": {joint: torque_metrics(servo.tau[:, servo.joint_names.index(joint)], segment) for joint in joints},
        "position_error": position_error(servo, rows),
    }
    if segment.target is not None:
        return result | travel_metrics(segment, poses, servo)
    base = poses.poses["base"][rows]
    creep = metrics.planar_travel(base, metrics.roll_pitch_yaw(base[:, 3:])[:, 2])
    return result | {"travel": _millis(creep)}


def report(run: Path, joints: Sequence[str] = ("torso_0",)) -> dict:
    """The report document of a directory that :func:`record` filled."""
    summary = json.loads((run / "summary.json").read_text(encoding="utf-8"))
    events = json.loads((run / "scenario.json").read_text(encoding="utf-8"))["events"]
    poses = read_poses(run / POSES_FILE)
    servo = read_servo(run / "trace.json", poses)
    unknown = [joint for joint in joints if joint not in servo.joint_names]
    if unknown:
        raise ValueError(f"no joint {', '.join(unknown)} in {run} (joints: {', '.join(servo.joint_names)})")
    segments = segments_of(events, poses)
    drives = [segment for segment in segments if segment.target is not None]
    driving = [drives[0].start, drives[-1].end]
    return {
        "schema": SCHEMA, "schema_version": SCHEMA_VERSION, "run": summary["name"], "model": summary["model"],
        "scenario": summary["scenario"] or "drive",
        "commands": [{key: value for key, value in event.items() if key not in ("t_ns", "event")}
                     for event in events if event["event"] == "se2_velocity"],
        "image": summary["image"], "mounts": summary["mounts"],
        "assets_sha256": mounts_digest(summary["mounts"]), "plant_rtf": summary.get("plant_rtf"),
        "recording": {"steps": len(poses), "missing_frames": poses.missing},
        "steps_per_s": metrics.step_rate(np.array(driving), poses.monotonic_ns[driving]),
        "segments": {segment.name: segment_report(segment, poses, servo, joints) for segment in segments},
    }


def mounts_digest(mounts: Sequence[dict]) -> str | None:
    """One name for what a run mounted, by content and not by the host's paths; None for the image's own files."""
    if not mounts:
        return None
    content = sorted((mount["target"], sorted(mount["files"].items())) for mount in mounts)
    return hashlib.sha256(json.dumps(content).encode()).hexdigest()


# --- comparison -----------------------------------------------------------------------------------------------------


def flat_metrics(document: dict) -> dict[tuple[str, str], float]:
    """``(segment, metric) -> value`` of every number in a report that a run was judged by."""
    values = {("drive", "steps_per_s"): document["steps_per_s"]}

    def visit(segment: str, prefix: str, node: dict) -> None:
        for key, value in node.items():
            name = f"{prefix}{key}"
            if isinstance(value, dict):
                visit(segment, f"{name}.", value)
            elif isinstance(value, (int, float)) and not isinstance(value, bool):
                values[segment, name] = float(value)

    for segment, node in document["segments"].items():
        visit(segment, "", node)
    return values


def compare(sets: dict[str, list[dict]], base: str) -> dict:
    """Mean and range of every metric per set, and each set's difference from ``base``."""
    if base not in sets or len(sets) < 2:
        raise ValueError(f"need --base and at least one other set, got --base {base} and sets {sorted(sets)}")
    every = [document for documents in sets.values() for document in documents]
    model, commands = every[0]["model"], every[0]["commands"]
    if any((document["model"], document["commands"]) != (model, commands) for document in every):
        raise ValueError("the runs are not of one model and one drive")
    for label, documents in sets.items():
        if len({(document["image"], document["assets_sha256"]) for document in documents}) != 1:
            raise ValueError(f"set {label} mixes images or assets")
    flat = {label: [flat_metrics(document) for document in documents] for label, documents in sets.items()}
    rows = []
    for segment, metric in flat[base][0]:
        stats = {label: _stats([values.get((segment, metric)) for values in group]) for label, group in flat.items()}
        if any(stat is None for stat in stats.values()):
            continue  # a run without it, such as a constant torque's dominant frequency
        rows.append({"segment": segment, "metric": metric, "sets": stats, "difference": {
            label: {"mean": stat["mean"] - stats[base]["mean"],
                    "ranges_overlap": stat["min"] <= stats[base]["max"] and stat["max"] >= stats[base]["min"]}
            for label, stat in stats.items() if label != base}})
    return {"schema": COMPARISON_SCHEMA, "schema_version": SCHEMA_VERSION, "model": model,
            "scenario": every[0]["scenario"], "base": base, "rows": rows,
            "sets": {label: {"runs": [document["run"] for document in documents], "image": documents[0]["image"],
                             "assets_sha256": documents[0]["assets_sha256"]} for label, documents in sets.items()}}


def _stats(values: list[float | None]) -> dict[str, float] | None:
    if any(value is None for value in values):
        return None
    return {"mean": float(np.mean(values)), "min": min(values), "max": max(values)}


# --- tables and command line ----------------------------------------------------------------------------------------


def report_table(document: dict) -> str:
    recording = document["recording"]
    assets = document["assets_sha256"]
    lines = [f"{document['run']}: {document['model']}, {document['scenario']}, image {document['image']}, assets "
             f"{assets[:12] if assets else 'of the image'}, {document['steps_per_s']:.1f} steps/s while driving, "
             f"{recording['missing_frames']} of {recording['steps']} pose frames missing", "",
             "| Segment | Height mean [mm] | Height p-p [mm] | above 1 Hz [mm] | Roll / pitch p-p [mrad] "
             "| Distance error | Error forward, left, yaw [mm, mm, mrad] "
             "| Torque mean / max / p-p above 1 Hz [N·m] at [Hz] | Position error [rad] | Steps/s |",
             "|---|---:|---:|---:|---:|---:|---|---|---|---:|"]
    for name, segment in document["segments"].items():
        base, error = segment["bodies"]["base"], segment["position_error"]
        off = segment.get("error", segment["travel"])  # a standstill has no command: all it travels is creep
        relative = segment.get("relative_error_pct")
        torque = "; ".join(f"`{joint}` {t['mean_nm']:.1f} / {t['max_abs_nm']:.1f} / {t['p2p_above_1hz_nm']:.1f} at "
                           f"{_number(t['dominant_hz'], '.1f')}" for joint, t in segment["torque"].items())
        lines.append(
            f"| {name} | {base['height_mean_mm']:.3f} | {base['height_p2p_mm']:.3f} "
            f"| {base['height_p2p_above_1hz_mm']:.3f} | {base['roll_p2p_mrad']:.2f} / {base['pitch_p2p_mrad']:.2f} "
            f"| {_number(relative, '+.2f', ' %')} "
            f"| {off['forward_mm']:+.2f}, {off['lateral_mm']:+.2f}, {off['yaw_mrad']:+.2f} | {torque} "
            f"| {'-' if error is None else '{max_abs_rad:.2e} `{joint}`'.format(**error)} "
            f"| {segment['steps_per_s']:.1f} |")
    return "\n".join(lines)


def _number(value: float | None, spec: str, unit: str = "") -> str:
    return "-" if value is None else f"{value:{spec}}{unit}"


def comparison_table(result: dict) -> str:
    base = result["base"]
    others = [label for label in result["sets"] if label != base]
    lines = [f"{label}: {len(used['runs'])} runs, image {used['image']}, assets "
             f"{used['assets_sha256'][:12] if used['assets_sha256'] else 'of the image'}"
             for label, used in result["sets"].items()]
    lines += ["", "| Segment | Metric | " + " | ".join(f"{label}: mean [min, max]" for label in (base, *others))
              + " | " + " | ".join(f"{label} - {base}" for label in others) + " |",
              "|---|---|" + "---:|" * (1 + 2 * len(others))]
    repeated = {label for label, used in result["sets"].items() if len(used["runs"]) > 1}

    def change(row: dict, label: str) -> str:
        difference = row["difference"][label]
        apart = {base, label} <= repeated and not difference["ranges_overlap"]
        return f"{difference['mean']:+.3g}{' *' if apart else ''}"

    for row in result["rows"]:
        cells = [f"{s['mean']:.5g} [{s['min']:.5g}, {s['max']:.5g}]"
                 for s in (row["sets"][label] for label in (base, *others))]
        lines.append("| " + " | ".join([row["segment"], row["metric"], *cells,
                                        *(change(row, label) for label in others)]) + " |")
    return "\n".join([*lines, "", "*: the ranges of the two sets do not overlap"])


def _write_json(path: Path, document: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(document, indent=1) + "\n", encoding="utf-8")


def _report_command(args: argparse.Namespace) -> int:
    for run in args.runs:
        document = report(run, args.joint or ("torso_0",))
        _write_json(run / REPORT_FILE, document)
        print(report_table(document), end="\n\n")
    return 0


def _compare_command(args: argparse.Namespace) -> int:
    # By directory and not by the run's name, which repeats when two --out-dir were recorded with the same --tag.
    directories = [str(run.resolve()) for _, run in args.set]
    if len(set(directories)) != len(directories):
        raise ValueError(f"a run is given twice: {sorted(directories)}")
    sets: dict[str, list[dict]] = {}
    for label, run in args.set:
        document = json.loads((run / REPORT_FILE).read_text(encoding="utf-8"))
        if document.get("schema") != SCHEMA:
            raise ValueError(f"{run / REPORT_FILE} is not a {SCHEMA} file")
        sets.setdefault(label, []).append(document)
    result = compare(sets, args.base)
    if args.json:
        _write_json(args.json, result)
    print(comparison_table(result))
    return 0


def _parse_set(text: str) -> tuple[str, Path]:
    label, separator, run = text.partition("=")
    if not separator or not label or not run:
        raise argparse.ArgumentTypeError(f"--set wants LABEL=RUN, got {text!r}")
    return label, Path(run)


def _drive_text(text: str) -> str:
    base_drive.parse_drive(text)  # a typing error fails here, not once the session is up
    return text


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n", 1)[0])
    sub = parser.add_subparsers(dest="action", required=True)
    p = sub.add_parser("record", help="drive the base in one traced session and record its poses")
    driver = p.add_mutually_exclusive_group()
    driver.add_argument("--scenario", choices=("G5",), help="the wheel scenario of tools/golden/scenarios (default)")
    driver.add_argument("--drive", type=_drive_text, metavar="KIND:SPEED:SECONDS,...",
                        help="constant speeds instead: forward and sideways in m/s, turn in rad/s (base_drive.py)")
    base_drive.add_drive_arguments(p)
    p.add_argument("--standstill-s", type=base_drive.duration, default=2.0,
                   help="seconds recorded before and after the driver (default %(default)s)")
    closed_loop.add_session_arguments(p)
    p.set_defaults(func=record)
    p = sub.add_parser("report", help="the metrics of recorded runs")
    p.add_argument("runs", type=Path, nargs="+", metavar="RUN", help="a run's directory")
    p.add_argument("--joint", action="append", help="joint whose torque is reported (repeatable, default torso_0)")
    p.set_defaults(func=_report_command)
    p = sub.add_parser("compare", help="sets of reported runs against a base set")
    p.add_argument("--set", type=_parse_set, action="append", required=True, metavar="LABEL=RUN",
                   help="the directory of a reported run of the named set (repeatable)")
    p.add_argument("--base", required=True)
    p.add_argument("--json", type=Path)
    p.set_defaults(func=_compare_command)
    args = parser.parse_args(argv)
    try:
        return args.func(args)
    except (OSError, ValueError, KeyError) as error:
        print(f"base_motion: {error}", file=sys.stderr)
        return 3


if __name__ == "__main__":
    sys.exit(main())
