# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Closed-loop P3 runs and their metrics against the P0 band (P3.16 c).

    closed_loop.py record --model m_v1.3 --scenario G2 --image IMG --session S --sdk-port 50651 \\
        --out-dir DIR --sdk-python PY [--comparison] [--assets DIR] [--lock FILE] [--accept-nvidia-eula]
    closed_loop.py band --p0 P0_A.rbylog P0_B.rbylog ... --p3 RUN1.trace.json ... [--json OUT]

``record`` starts one session through ``traced_session.py`` (the unchanged ``rby1-sim run`` plus Core's servo
trace), drives it with a P0 scenario (``tools/golden/scenarios/run_scenario.py``, the same catalog and SDK calls as
the P0.06 masters), then stops Core with Ctrl-C so that the trace is complete, and keeps the trace, the scenario
events and the session's logs in ``DIR/<name>/``. ``--comparison`` gives Core the v1 meaning of the P0 masters
(plan P3.16): ``observation.current = ideal`` and the board protection off; without it the session runs the
defaults. ``record`` takes the GPU lock (``--lock``) itself before the session starts and holds it until the
session has ended, so the wait for the lock never counts against ``--ready-timeout`` and no lock waiter outlives
the run. ``--physics-thread`` starts the session with that option, as an acceptance run has to (DEC-91). The run's
directory also gets the plant's log with time stamps (``plant.timestamped.log``) and the summary the plant's
real-time factor while the scenario or command ran (``plant_rtf``), from the plant's own steps: the input
``timing_rule.py`` needs before a rise time or an impedance delay of the run may be judged. ``--assets`` and
``--mount`` go to ``traced_session.py``: the same image then runs the USD files of another checkout, and the summary
names every mounted file with its sha256 (``mounts``; empty when the run used the image's own files). Recording again
under the same name (model, scenario and ``--tag``) first removes the files that the earlier run wrote.

``band`` aligns every run on its command onset (the first tick where ``right_arm_3``'s commanded position leaves
zero by more than 0.01 rad: every G2-G4 scenario starts with the same ready move) and compares over the common
horizon:

- tracking metrics of every joint the P0 runs move (commanded range above 1e-3 rad): RMS and largest
  ``|q - q_cmd|`` and the mean ``|q - q_cmd|`` of the last 0.2 s. They do not depend on when the SDK commands
  arrived, which host load moves from run to run. Gate per metric: ``|P3 - median(P0)| <= max(2 x (max(P0) -
  min(P0)), 5 % of |median(P0)|, 1e-5 rad)``. Twice the P0 run-to-run spread is the draft's rule (P3.16); the
  floors exist because a metric the scenario fixes (the peak error of a step) is nearly identical in every P0 run,
  so its spread alone is narrower than the CPU/GPU difference of P0 itself: leaving one P0 run out and judging it
  against the others fails the spread-only rule in 11 of 16 cases. The project owner adopted both floors (DEC-75);
  1e-5 rad keeps errors that are numerical noise (a joint that tracks to 1e-8 rad) out of the verdict. The
  spread-only verdict (``strict``, the draft's rule) and the plain ``min <= P3 <= max`` are reported as well.
- reported torque of the same joints: RMS and largest ``|tau|`` after the onset. P0 holds the torque the 0.12.0
  plant reported (its drive torque under ``observation.current = ideal``), P3 the torque Core sent to the plant
  (``tau_out``) one tick earlier, for the step that produced the state. Reported rows with the spread-only rule and
  ``min <= P3 <= max``; they do not change the verdict: torque is reported and not gated (DEC-75).
- the trajectory itself: per joint the largest ``|q_P3 - q_P0|`` over the P0 runs against twice the largest
  pairwise P0 difference (reported; the SDK timing of each run dominates it).

P0 runs are ``.rbylog`` recordings of the 0.12.0 images (decoded with the public codec); P3 runs are Core servo
traces (DEC-19). Both hold, per Core tick, the observed position, the torque and the commanded position target.

Exit codes (DEC-08): 0 pass, 2 usage, 3 an input cannot be read or the environment is missing, 4 the band check
fails, 5 the session did not come up or the scenario failed.
"""
from __future__ import annotations

import argparse
import fcntl
import json
import os
import subprocess
import sys
import time
from collections.abc import Callable, Iterator, Sequence
from contextlib import AbstractContextManager, contextmanager
from dataclasses import dataclass
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
for _path in (REPO / "src", REPO / "tools" / "golden"):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import decode as p0_decode  # noqa: E402
import gpu_dynamics  # noqa: E402
import golden_format  # noqa: E402
import timing_rule  # noqa: E402
import traced_session  # noqa: E402
from rby1_sim.common import session_files  # noqa: E402
from rby1_sim.common.compile_wait import launcher_hang_limit_s  # noqa: E402
from rby1_sim.models import registry  # noqa: E402

ONSET_JOINT = "right_arm_3"
ONSET_RAD = 0.01
MOVING_RANGE_RAD = 1e-3
FINAL_WINDOW_TICKS = 100  # 0.2 s at 500 Hz
SPREAD_FACTOR = 2.0
RELATIVE_FLOOR = 0.05  # DEC-75 (not the plan §7 L3 chirp amplitude tolerance)
ABSOLUTE_FLOOR_RAD = 1e-5  # DEC-75: below this a tracking error is numerical noise of the engine
P0_MODEL_KEY = {"a_v1.2": "a", "m_v1.2": "m", "m_v1.3": "m_v1.3"}  # registry name -> P0 harness key
SESSION_LOGS = ("plant.log", "core.log")  # in the session's state directory
STAMPED_PLANT_LOG = "plant.timestamped.log"
# What a run leaves in its directory, besides session.log, which every run truncates. Removed before a session starts:
# a run that writes no trace or never gets ready must not look complete with the files of an earlier one.
RUN_FILES = ("trace.json", "trace.f64", "scenario.json", "summary.json", STAMPED_PLANT_LOG, *SESSION_LOGS)
# The plant prints its step rate once per 500 steps, so the last seconds of a run may have no line yet.
RATE_LINE_MARGIN_S = 2.0
# Plan P3.16 comparison runs: the v1 meaning of the P0 masters (DEC-31: --no-protection is protection.enabled false).
COMPARISON_OVERRIDE = '{"observation":{"current":"ideal"},"protection":{"enabled":false}}'


@dataclass(frozen=True)
class Run:
    label: str
    q: np.ndarray        # (ticks, dof) observed position, Core order
    q_cmd: np.ndarray    # (ticks, dof) commanded position target, forward-filled
    joint_names: tuple[str, ...]
    tau: np.ndarray      # (ticks, dof) reported torque: P0 as the plant sent it, P3 Core's tau_out one tick later

    def onset(self) -> int:
        column = self.q_cmd[:, self.joint_names.index(ONSET_JOINT)]
        hits = np.flatnonzero(np.abs(column) > ONSET_RAD)
        if hits.size == 0:
            raise ValueError(f"{self.label}: {ONSET_JOINT} never leaves zero: no command onset")
        return int(hits[0])


def _forward_fill(values: np.ndarray, present: np.ndarray) -> np.ndarray:
    out = np.array(values, dtype=np.float64)
    last = None
    for k in range(len(out)):
        if present[k]:
            last = out[k].copy()
        elif last is not None:
            out[k] = last
    return out


def read_p0(path: Path) -> Run:
    report, arrays = p0_decode.decode(path)
    if report.packet_errors or report.stream_errors:
        raise ValueError(f"{path}: decode errors {report.packet_errors or report.stream_errors}")
    model = registry.parse_model({"a": "a_v1.2", "m": "m_v1.2"}.get(report.model, report.model))
    names = tuple(registry.model_config(model).cpp_joint_names)
    ticks = arrays["state_tick"]
    index = {int(t): i for i, t in enumerate(ticks)}
    target = np.zeros_like(arrays["q"])
    present = np.zeros(len(ticks), dtype=bool)
    for tick, applied, row in zip(arrays["cmd_tick"], arrays["cmd_applied"], arrays["cmd_target"]):
        i = index.get(int(tick))
        if applied and i is not None:
            target[i], present[i] = row, True
    return Run(Path(path).name, np.array(arrays["q"]), _forward_fill(target, present), names, np.array(arrays["tau"]))


def trace_stem(path: Path) -> Path:
    return Path(str(path).removesuffix(".json").removesuffix(".f64"))


def read_trace(path: Path) -> Run:
    stem = trace_stem(path)
    return trace_run(stem, *golden_format.read_vector(stem, schema="rby1.servo.golden"))


def trace_run(stem: Path, header: dict, data: dict[str, np.ndarray]) -> Run:
    """The run in a decoded servo trace, for tools that read more columns of the trace than a Run has."""
    names = tuple(header["ext"]["joint_names"])
    present = data["cmd_present"][:, 0] != 0
    # closed_loop.py record names every trace "trace" in its run's directory, so the directory tells runs apart.
    # A plant reports with state k the torque of the step to state k, which Core computed at tick k - 1 (the
    # alignment of acceptance.py torque-input): shifted by one tick, tau_out means what P0's reported torque means.
    tau_out = np.array(data["tau_out"], dtype=np.float64)
    reported = np.vstack([np.full((1, tau_out.shape[1]), np.nan), tau_out[:-1]])
    return Run(f"{stem.parent.name}/{stem.name}", np.array(data["q"]), _forward_fill(data["cmd_target"], present),
               names, reported)


def read_run(path: Path) -> Run:
    return read_p0(path) if str(path).endswith(".rbylog") else read_trace(path)


def tracking_metrics(run: Run, start: int, horizon: int, joints: list[int]) -> dict[str, dict[str, float]]:
    err = run.q[start:start + horizon, joints] - run.q_cmd[start:start + horizon, joints]
    final = np.mean(np.abs(err[-FINAL_WINDOW_TICKS:]), axis=0)
    rms = np.sqrt(np.mean(err ** 2, axis=0))
    peak = np.max(np.abs(err), axis=0)
    return {run.joint_names[j]: {"track_rms": float(rms[i]), "track_max": float(peak[i]),
                                 "final_err": float(final[i])} for i, j in enumerate(joints)}


def torque_metrics(run: Run, start: int, horizon: int, joints: list[int]) -> dict[str, dict[str, float]]:
    tau = run.tau[start:start + horizon, joints]
    rms = np.sqrt(np.mean(tau ** 2, axis=0))
    peak = np.max(np.abs(tau), axis=0)
    return {run.joint_names[j]: {"tau_rms": float(rms[i]), "tau_max": float(peak[i])} for i, j in enumerate(joints)}


def band(p0_paths: list[Path], p3_paths: list[Path]) -> dict:
    p0 = [read_run(p) for p in p0_paths]
    p3 = [read_run(p) for p in p3_paths]
    labels = [run.label for run in p0 + p3]
    if len(set(labels)) != len(labels):
        # Onsets and metrics are keyed by label; a repeated label would silently score one run for another.
        raise ValueError(f"run labels must be unique, got {labels}")
    names = p0[0].joint_names
    for run in p0 + p3:
        if run.joint_names != names:
            raise ValueError(f"{run.label}: joints differ from {p0[0].label}")
    onsets = {run.label: run.onset() for run in p0 + p3}
    horizon = min(len(run.q) - onsets[run.label] for run in p0 + p3)
    if horizon <= FINAL_WINDOW_TICKS:
        raise ValueError(f"common horizon after the onset is only {horizon} ticks")
    moving = sorted({j for run in p0 for j in range(len(names))
                     if np.ptp(run.q_cmd[onsets[run.label]:onsets[run.label] + horizon, j]) > MOVING_RANGE_RAD})
    metrics = {run.label: tracking_metrics(run, onsets[run.label], horizon, moving) for run in p0 + p3}
    torques = {run.label: torque_metrics(run, onsets[run.label], horizon, moving) for run in p0 + p3}

    rows, failures, strict_failures = [], [], []
    for j in moving:
        joint = names[j]
        for metric in ("track_rms", "track_max", "final_err"):
            ref = np.array([metrics[r.label][joint][metric] for r in p0])
            lo, hi, median = float(ref.min()), float(ref.max()), float(np.median(ref))
            spread = hi - lo
            for run in p3:
                value = metrics[run.label][joint][metric]
                half_width = max(SPREAD_FACTOR * spread, RELATIVE_FLOOR * abs(median), ABSOLUTE_FLOOR_RAD)
                ok = abs(value - median) <= half_width
                strict_ok = abs(value - median) <= SPREAD_FACTOR * spread
                rows.append({"run": run.label, "joint": joint, "metric": metric, "value": value, "p0_min": lo,
                             "p0_max": hi, "p0_median": median, "gate_half_width": half_width,
                             "spread_half_width": SPREAD_FACTOR * spread, "passed": ok, "strict_passed": strict_ok,
                             "inside_min_max": lo <= value <= hi})
                message = f"{run.label} {joint} {metric} {value:.3e} vs median {median:.3e}"
                if not ok:
                    failures.append(f"{message}: outside +-{half_width:.3e}")
                if not strict_ok:
                    strict_failures.append(f"{message}: outside +-{SPREAD_FACTOR * spread:.3e}")

    torque_rows, torque_failures = [], []
    for j in moving:
        joint = names[j]
        for metric in ("tau_rms", "tau_max"):
            ref = np.array([torques[r.label][joint][metric] for r in p0])
            lo, hi, median = float(ref.min()), float(ref.max()), float(np.median(ref))
            for run in p3:
                value = torques[run.label][joint][metric]
                strict_ok = abs(value - median) <= SPREAD_FACTOR * (hi - lo)
                torque_rows.append({"run": run.label, "joint": joint, "metric": metric, "value": value, "p0_min": lo,
                                    "p0_max": hi, "p0_median": median, "spread_half_width": SPREAD_FACTOR * (hi - lo),
                                    "strict_passed": strict_ok, "inside_min_max": lo <= value <= hi})
                if not strict_ok:
                    torque_failures.append(f"{run.label} {joint} {metric} {value:.3e} vs median {median:.3e}: "
                                           f"outside +-{SPREAD_FACTOR * (hi - lo):.3e}")

    def window(run: Run) -> np.ndarray:
        return run.q[onsets[run.label]:onsets[run.label] + horizon]

    p0_spread = np.zeros(len(names))
    for i, a in enumerate(p0):
        for b in p0[i + 1:]:
            p0_spread = np.maximum(p0_spread, np.max(np.abs(window(a) - window(b)), axis=0))
    trajectory = []
    for run in p3:
        deviation = np.max([np.max(np.abs(window(run) - window(ref)), axis=0) for ref in p0], axis=0)
        over = [j for j in range(len(names)) if deviation[j] > SPREAD_FACTOR * p0_spread[j]]
        shown = sorted(set(moving) | set(over))
        trajectory.append({"run": run.label, "joints_over_2x_spread": [names[j] for j in over],
                           "max_deviation": {names[j]: float(deviation[j]) for j in shown},
                           "p0_spread": {names[j]: float(p0_spread[j]) for j in shown}})
    return {"schema": "rby1.sim.acceptance.closed_loop_band", "schema_version": "1.0",
            "p0_runs": [r.label for r in p0], "p3_runs": [r.label for r in p3], "onsets": onsets,
            "horizon_ticks": horizon, "moving_joints": [names[j] for j in moving], "rows": rows,
            "trajectory": trajectory, "passed": not failures, "failures": failures,
            "strict": {"passed": not strict_failures, "failures": strict_failures},
            "torque": {"gated": False, "rows": torque_rows,
                       "strict": {"passed": not torque_failures, "failures": torque_failures},
                       "rule": f"reported only (DEC-75): |P3 - median(P0)| <= {SPREAD_FACTOR:g} x (max(P0) - min(P0))"},
            "rule": (f"|P3 - median(P0)| <= max({SPREAD_FACTOR:g} x (max(P0) - min(P0)), "
                     f"{RELATIVE_FLOOR:g} x |median(P0)|, {ABSOLUTE_FLOOR_RAD:g} rad) per tracking metric, the two "
                     "floors adopted by DEC-75; strict: the spread term alone (the draft's rule)")}


# --- record ---------------------------------------------------------------------------------------------------------


def _wait_for(path: Path, timeout: float, process: subprocess.Popen | None = None) -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if path.exists():
            return True
        if process is not None and process.poll() is not None:
            return False
        time.sleep(0.5)
    return False


@contextmanager
def _held(lock: Path | None) -> Iterator[None]:
    # In this process, not as a flock(1) child: a child left waiting after a timeout would later start a session
    # that nobody stops, and keep the GPU.
    if lock is None:
        yield
        return
    with lock.open("a") as handle:
        fcntl.flock(handle, fcntl.LOCK_EX)
        yield


def _plant_rtf(session: str, since_s: float, until_s: float, out: Path) -> dict:
    """The summary's ``plant_rtf`` for a window of a running session; its log with time stamps stays in ``out``."""
    path = out / STAMPED_PLANT_LOG
    with path.open("w") as log:
        subprocess.run(["docker", "logs", "--timestamps", "--since", f"{since_s - RATE_LINE_MARGIN_S:.3f}",
                        f"rby1-sim-{session}"], stdout=log, stderr=subprocess.STDOUT, check=False)
    try:
        with path.open(errors="replace") as lines:
            return {"plant_rtf": timing_rule.plant_rtf_from_log(lines, since_s,
                                                                until_s - RATE_LINE_MARGIN_S).document()}
    except ValueError as error:  # the run stays usable for what does not need the factor
        return {"plant_rtf": None, "plant_rtf_error": str(error)}


# What watches a session while it is driven: entered with the session's name and the run's directory once the
# session is ready, left when the driver has ended. What it yields goes into the run's summary.
Observer = Callable[[str, Path], AbstractContextManager[dict]]


@contextmanager
def _unobserved(_session: str, _out: Path) -> Iterator[dict]:
    yield {}


def record(args: argparse.Namespace, observe: Observer = _unobserved, observer_files: Sequence[str] = ()) -> int:
    """One driven session in its own directory. ``observer_files`` are the names of what belongs to ``observe`` there;
    an earlier run's are removed with :data:`RUN_FILES`."""
    # Resolved before anything starts: a wrong directory must not cost the wait for the lock and a session start.
    from_assets = (() if args.assets is None else
                   traced_session.asset_mounts(args.assets, registry.parse_model(args.model)))
    mounts = (*from_assets, *args.mount)
    what = args.scenario or "command"
    name = f"{args.model}_{what}_{'cmp' if args.comparison else 'default'}_{args.tag}"
    out = (args.out_dir / name).resolve()
    out.mkdir(parents=True, exist_ok=True)
    os.chmod(out, 0o777)  # the session container's user (uid 1234) writes the trace here
    state = session_files.state_dir(os.environ, args.session)
    ready = state / "ready.json"
    run_args = ["run", "--session", args.session, "--sdk-port", str(args.sdk_port), "--model", args.model,
                "--headless", "--image", args.image, "--ready-timeout", f"{args.ready_timeout:g}"]
    if args.physics_device:
        run_args += ["--physics-device", args.physics_device]
    if args.physics_thread:
        run_args.append("--physics-thread")
    if args.accept_nvidia_eula:
        run_args.append("--accept-nvidia-eula")
    overrides = ["--core-override", COMPARISON_OVERRIDE] if args.comparison else []
    trace = [] if args.no_trace else ["--trace-dir", str(out), "--trace-name", "trace"]
    dynamics_flag = ["--gpu-dynamics"] if args.gpu_dynamics else []
    mount_flags = [flag for mount in mounts for flag in ("--mount", f"{mount.source}:{mount.target}")]
    command = [sys.executable, str(HERE / "traced_session.py"), *trace, *overrides, *dynamics_flag, *mount_flags, "--",
               *run_args]
    with _held(args.lock), (out / "session.log").open("w") as log:
        for stale in (*RUN_FILES, *observer_files):
            (out / stale).unlink(missing_ok=True)
        summary: dict = {"name": name, "model": args.model, "scenario": args.scenario, "command": args.command,
                         "traced": not args.no_trace, "comparison": args.comparison,
                         "physics_device": args.physics_device, "gpu_dynamics": args.gpu_dynamics,
                         "physics_thread": args.physics_thread,
                         "image": args.image, "session": args.session, "sdk_port": args.sdk_port,
                         "mounts": [mount.document() for mount in mounts], "load_before": os.getloadavg()}
        # A session's logs in its state directory keep growing across runs; keep only what this run appended.
        log_offsets = {log_name: _size(state / log_name) for log_name in SESSION_LOGS}
        session = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
        try:
            if not _wait_for(ready, launcher_hang_limit_s(args.ready_timeout), session):
                summary["error"] = "the session did not get ready"
                return _end(session, args.session, out, state, log_offsets, summary, 5)
            summary["ready"] = json.loads(ready.read_text())
            address = f"127.0.0.1:{args.sdk_port}"
            if args.scenario:
                driver = [args.sdk_python, str(REPO / "tools" / "golden" / "scenarios" / "run_scenario.py"),
                          args.scenario, "--address", address, "--model", P0_MODEL_KEY[args.model],
                          "--events", str(out / "scenario.json")]
            else:
                driver = ["bash", "-c", args.command]
            with observe(args.session, out) as observation:
                started = time.time()
                scenario = subprocess.run(driver, stdout=log, stderr=subprocess.STDOUT, timeout=args.scenario_timeout,
                                          check=False, env={**os.environ, "RBY1_SIM_ADDRESS": address,
                                                            "RBY1_SIM_OUT": str(out)})
                ended = time.time()
                summary["scenario_rc"] = scenario.returncode
            summary |= observation
            summary |= _plant_rtf(args.session, started, ended, out)
            return _end(session, args.session, out, state, log_offsets, summary, 0 if scenario.returncode == 0 else 5)
        except BaseException:
            _end(session, args.session, out, state, log_offsets, summary, 70)
            raise


def _gpu_dynamics_readback(plant_log: Path) -> dict | None:
    """The PhysX settings the --gpu-dynamics plant printed after construction, as written (wrap_simulation), or None."""
    if not plant_log.exists():
        return None
    for line in reversed(plant_log.read_text(errors="replace").splitlines()):
        _, marker, payload = line.partition(gpu_dynamics.LOG_PREFIX)
        if marker:
            try:
                return json.loads(payload)
            except ValueError:
                return None
    return None


def _size(path: Path) -> int:
    return path.stat().st_size if path.exists() else 0


def _end(session: subprocess.Popen, name: str, out: Path, state: Path, log_offsets: dict[str, int], summary: dict,
         code: int) -> int:
    subprocess.run([sys.executable, str(HERE / "traced_session.py"), "--finish", name], check=False,
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    summary["trace_complete"] = _wait_for(out / "trace.json", 60) if summary.get("traced", True) else None
    try:
        summary["session_rc"] = session.wait(timeout=120)
    except subprocess.TimeoutExpired:
        subprocess.run([sys.executable, "-m", "rby1_sim.cli", "stop", "--session", name], check=False,
                       env={**os.environ, "PYTHONPATH": str(REPO / "src")})
        try:
            summary["session_rc"] = session.wait(timeout=120)
        except subprocess.TimeoutExpired:
            session.kill()
            summary["session_rc"] = session.wait()
    for log, offset in log_offsets.items():
        if (state / log).exists():
            with (state / log).open("rb") as source:
                source.seek(offset if _size(state / log) >= offset else 0)
                (out / log).write_bytes(source.read())
    readback = _gpu_dynamics_readback(out / "plant.log")
    if readback is not None:
        summary["physics_readback"] = readback
    if summary.get("trace_complete"):
        header = json.loads((out / "trace.json").read_text())
        summary["trace"] = {"ticks": header["ticks"], "dropped_ticks": header["ext"]["trace"].get("dropped_ticks"),
                            "pid_gain_changes": header["ext"]["trace"].get("pid_gain_changes")}
    summary["load_after"] = os.getloadavg()
    summary["rc"] = code if summary.get("trace_complete") is not False or code else 3
    (out / "summary.json").write_text(json.dumps(summary, indent=1, sort_keys=True) + "\n")
    print(json.dumps({k: summary.get(k) for k in ("name", "scenario_rc", "session_rc", "trace_complete", "rc")}))
    return summary["rc"]


def add_session_arguments(p: argparse.ArgumentParser) -> None:
    """The options of :func:`record` that say which session runs, whatever drives and watches it."""
    p.add_argument("--model", required=True, choices=sorted(P0_MODEL_KEY))
    p.add_argument("--image", required=True)
    p.add_argument("--session", required=True)
    p.add_argument("--sdk-port", type=int, required=True, help="harness port 50651-50659 (the scenarios refuse others)")
    p.add_argument("--out-dir", type=Path, required=True)
    p.add_argument("--sdk-python", required=True, help="Python with rby1-sdk")
    p.add_argument("--tag", default="r1", help="run label in the output name")
    p.add_argument("--physics-device", choices=("cpu", "gpu"))
    p.add_argument("--gpu-dynamics", action="store_true",
                   help="experimental (P5.09): PhysX GPU dynamics in the plant (Isaac 6.2 'gpu' alone keeps CPU dynamics)")
    p.add_argument("--comparison", action="store_true", help="observation.current=ideal, protection off (v1)")
    traced_session.add_mount_arguments(p)
    p.add_argument("--lock", type=Path, help="lock file (flock) taken before the session starts and held until it has ended")
    p.add_argument("--ready-timeout", type=float, default=900.0,
                   help="as rby1-sim run, which waits longer while Isaac Sim compiles GPU code")
    p.add_argument("--scenario-timeout", type=float, default=300.0)
    p.add_argument("--accept-nvidia-eula", action="store_true")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n", 1)[0])
    # dest "action", not "command": record has its own --command option.
    sub = parser.add_subparsers(dest="action", required=True)
    p = sub.add_parser("record", help="one traced P3 session driven by a P0 scenario")
    driver = p.add_mutually_exclusive_group(required=True)
    driver.add_argument("--scenario", help="G1 ... G7 (tools/golden/scenarios)")
    driver.add_argument("--command", help="shell command run instead of a scenario, with RBY1_SIM_ADDRESS "
                                          "(127.0.0.1:<sdk port>) and RBY1_SIM_OUT (the run's directory) set")
    p.add_argument("--no-trace", action="store_true", help="no Core servo trace (long runs)")
    p.add_argument("--physics-thread", action="store_true",
                   help="run the plant with --physics-thread, as an acceptance run has to (DEC-91)")
    add_session_arguments(p)
    p.set_defaults(func=record)
    p = sub.add_parser("band", help="P3 tracking metrics against the P0 band")
    p.add_argument("--p0", type=Path, nargs="+", required=True)
    p.add_argument("--p3", type=Path, nargs="+", required=True)
    p.add_argument("--json", type=Path)
    p.set_defaults(func=lambda a: _band_command(a))
    args = parser.parse_args(argv)
    try:
        return args.func(args)
    except (OSError, ValueError, KeyError) as error:
        print(f"closed_loop: {error}", file=sys.stderr)
        return 3


def _band_command(args: argparse.Namespace) -> int:
    result = band(args.p0, args.p3)
    text = json.dumps(result, indent=1, sort_keys=True)
    if args.json:
        args.json.parent.mkdir(parents=True, exist_ok=True)
        args.json.write_text(text + "\n")
    print(json.dumps({k: result[k] for k in ("p0_runs", "p3_runs", "horizon_ticks", "moving_joints", "passed",
                                             "failures", "strict")}, indent=1))
    return 0 if result["passed"] else 4


if __name__ == "__main__":
    sys.exit(main())
