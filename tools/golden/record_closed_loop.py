#!/usr/bin/env python3
# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Record the closed-loop golden matrix G1-G8 and write its MANIFEST (P0.06, G8: P1.08).

    python tools/golden/record_closed_loop.py record --out-dir DIR --accept-nvidia-eula \\
        [--models a,m,m_v1.3] [--devices cpu,gpu] [--modes strict,normal] [--scenarios G1,...] \\
        [--lock FILE] [--max-attempts N] [--sdk-python PATH]
    python tools/golden/record_closed_loop.py manifest --out-dir DIR    # rebuild MANIFEST.json from the files
    python tools/golden/record_closed_loop.py verify --out-dir DIR      # check every listed sha256

Each cell runs ``harness.sh record MODEL --scenario G# --device D [--strict-start]``
and decodes the log (P0.03). G8 resets the simulator, which the 4bb8828 snapshot cannot do headless: it is
recorded only when named in ``--scenarios`` and ``P0_SRC_DIR`` points at a P1.08 checkout. A recording passes the timing gate when it decodes
without errors, is lockstep and fewer than 1 % of its state intervals are above
3 ms (``decode.timing_gate_failures``). A failing cell is recorded again up to
``--max-attempts`` times; a passing attempt always wins over a failing one, and
among equals the one with the fewest late intervals is kept. Every attempt's
timing, the host load average and the CPU time split during the attempt
(busy and steal, sampled from /proc/stat) are listed, so a failed gate stays
visible instead of being retried away.

A recording that fails the gate is not a master: the MANIFEST marks it
``provisional`` with the reasons, and so does the whole MANIFEST while any
recording is. P0.07 and P0.09 adopt only recordings with ``provisional: false``.

The recordings are closed-loop logs of the private plant and stay out of this
repository (DEC-28, DEC-44): give ``--out-dir`` outside the checkout.

Exit codes (DEC-08): 0 every cell recorded and passing, 2 usage, 3 environment
(out-dir inside the repository, no consent), 4 a cell missing or failing the
gate (record) or a listed file not matching its sha256 (verify), 70 internal
error.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import subprocess
import sys
import threading
import time
from dataclasses import asdict, dataclass, field
from datetime import datetime, timezone
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
for _path in (HERE, HERE / "scenarios"):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import catalog  # noqa: E402
import decode  # noqa: E402
import rbylog  # noqa: E402

MANIFEST_NAME = "MANIFEST.json"
MANIFEST_SCHEMA = "rby1.sim.closed_loop_manifest"
MANIFEST_VERSION = "1.1"  # 1.1: provisional marks, mean interval, CPU split per attempt, catalog match
LATE_GATE = decode.LATE_FRACTION_GATE
SIDE_SUFFIXES = (".core.log", ".scenario.json", ".helper.log", ".plant.log")
PROVISIONAL_RULE = ("P0.06: a recording with 1 % or more late state intervals (> 3 ms), decode errors or "
                    "no lockstep is not a master; discard and re-record it. P0.07/P0.09 adopt only "
                    "recordings with provisional false.")
MODES = ("strict", "normal")
DEVICES = ("cpu", "gpu")


@dataclass(frozen=True)
class Cell:
    model: str
    device: str
    mode: str
    scenario: str

    @property
    def stem(self) -> str:
        return f"{self.model}_{self.device}_{self.mode}_{self.scenario}"


@dataclass
class Attempt:
    started_utc: str
    seconds: float
    exit_code: int
    loadavg_before: list[float]
    loadavg_after: list[float]
    cpu: dict | None = None
    timing: dict | None = None
    kept: bool = False


@dataclass
class Entry:
    cell: Cell
    attempts: list[Attempt] = field(default_factory=list)


def loadavg() -> list[float]:
    try:
        return [float(x) for x in Path("/proc/loadavg").read_text().split()[:3]]
    except OSError:
        return []


def cpu_times() -> tuple[int, int, int] | None:
    """(total, busy, steal) jiffies of all CPUs from the aggregate /proc/stat line."""
    try:
        fields = [int(x) for x in Path("/proc/stat").read_text().splitlines()[0].split()[1:9]]
    except (OSError, ValueError, IndexError):
        return None
    user, nice, system, _idle, _iowait, irq, softirq, steal = fields
    return sum(fields), user + nice + system + irq + softirq, steal


class CpuSampler:
    """Busy and steal share of the host CPUs, sampled once a second in a background thread during an attempt.

    The mean says how loaded the host was; the per-second maximum shows short steal bursts that a 1-minute load
    average hides.
    """

    def __init__(self, period_s: float = 1.0) -> None:
        self._period_s = period_s
        self._stop = threading.Event()
        self._samples: list[tuple[float, float]] = []
        self._thread = threading.Thread(target=self._run, daemon=True)

    def __enter__(self) -> CpuSampler:
        self._first = cpu_times()
        self._thread.start()
        return self

    def __exit__(self, *_exc) -> None:
        self._stop.set()
        self._thread.join()
        self._last = cpu_times()

    def _run(self) -> None:
        previous = cpu_times()
        while not self._stop.wait(self._period_s):
            current = cpu_times()
            if previous and current and current[0] > previous[0]:
                total = current[0] - previous[0]
                self._samples.append(((current[1] - previous[1]) / total, (current[2] - previous[2]) / total))
            previous = current

    def summary(self) -> dict | None:
        if not (self._first and self._last) or self._last[0] <= self._first[0]:
            return None
        total = self._last[0] - self._first[0]
        return {
            "busy_mean": round((self._last[1] - self._first[1]) / total, 4),
            "steal_mean": round((self._last[2] - self._first[2]) / total, 4),
            "steal_max_1s": round(max((s for _, s in self._samples), default=0.0), 4),
            "busy_max_1s": round(max((b for b, _ in self._samples), default=0.0), 4),
            "samples": len(self._samples),
            "cpus": os.cpu_count(),
        }


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


# The default matrix is what the 4bb8828 snapshot can run; a resetting scenario is named on purpose.
DEFAULT_SCENARIOS = tuple(name for name, s in catalog.SCENARIOS.items() if not s.needs_reset_trigger)


def cells(models, devices, modes, scenarios) -> list[Cell]:
    out = []
    for name in scenarios:
        scenario = catalog.get(name)
        for model in models:
            if model not in scenario.models:
                continue
            for device in devices:
                for mode in modes:
                    out.append(Cell(model, device, mode, scenario.name))
    return out


def timing_of(log: Path) -> dict:
    report, _ = decode.decode(log)
    return {
        "states": report.states,
        "lockstep": report.lockstep,
        "errors": report.error_count,
        "late_fraction": report.late_fraction,
        "mean_interval_ms": report.mean_interval_ms,
        "max_interval_ms": report.max_interval_ms,
        "start_hold_ms": report.start_hold_ms,
        "reset_hold_ms": report.reset_hold_ms,
    }


# What timing_of returns; a cached MANIFEST entry without one of these is decoded again.
TIMING_KEYS = frozenset(
    {"states", "lockstep", "errors", "late_fraction", "mean_interval_ms", "max_interval_ms", "start_hold_ms",
     "reset_hold_ms"})


def gate_failures(timing: dict | None) -> list[str]:
    if not timing:
        return ["no decodable recording"]
    return decode.timing_gate_failures(timing["errors"], timing["lockstep"], timing["late_fraction"])


def passes(timing: dict | None) -> bool:
    return not gate_failures(timing)


def attempt_rank(timing: dict) -> tuple[bool, float]:
    """Lower is better: any passing attempt beats any failing one, then the fewest late intervals."""
    late = timing["late_fraction"]
    return (not passes(timing), late if late is not None else float("inf"))


def side_files(log: Path) -> list[Path]:
    stem = log.name.removesuffix(".rbylog")
    return [log.parent / f"{stem}{suffix}" for suffix in SIDE_SUFFIXES if (log.parent / f"{stem}{suffix}").exists()]


def remove_with_side_files(log: Path) -> None:
    for path in (log, *side_files(log)):
        path.unlink(missing_ok=True)


def record_cell(cell: Cell, out_dir: Path, args) -> Entry:
    entry = Entry(cell)
    final = out_dir / f"{cell.stem}.rbylog"
    best: tuple[tuple[bool, float], Path] | None = None
    for attempt_index in range(1, args.max_attempts + 1):
        log = out_dir / f"{cell.stem}.attempt{attempt_index}.rbylog"
        command = [str(HERE / "harness.sh"), "record", cell.model, "--scenario", cell.scenario,
                   "--device", cell.device, "--out", str(log), "--accept-nvidia-eula"]
        if cell.mode == "strict":
            command.append("--strict-start")
        if args.lock:
            command = ["flock", args.lock, *command]
        env = {**os.environ, "P0_SDK_PYTHON": args.sdk_python}
        before, start = loadavg(), time.monotonic()
        started = datetime.now(timezone.utc).isoformat(timespec="seconds")
        print(f"[closed-loop] {cell.stem} attempt {attempt_index}", flush=True)
        with CpuSampler() as cpu:
            rc = subprocess.run(command, env=env, check=False).returncode
        attempt = Attempt(started, round(time.monotonic() - start, 1), rc, before, loadavg(), cpu.summary())
        entry.attempts.append(attempt)
        if rc != 0 or not log.exists():
            remove_with_side_files(log)
            continue
        attempt.timing = timing_of(log)
        late = attempt.timing["late_fraction"]
        print(f"[closed-loop] {cell.stem} late={late} max_ms={attempt.timing['max_interval_ms']}", flush=True)
        score = attempt_rank(attempt.timing)
        if best is None or score < best[0]:
            if best is not None:
                remove_with_side_files(best[1])
            best = (score, log)
        else:
            remove_with_side_files(log)
        if passes(attempt.timing):
            break
    if best is not None:
        kept_log = best[1]
        index = int(kept_log.name.rsplit(".attempt", 1)[1].split(".")[0])
        entry.attempts[index - 1].kept = True
        for path in (kept_log, *side_files(kept_log)):
            path.rename(out_dir / path.name.replace(f".attempt{index}", ""))
    elif final.exists():
        remove_with_side_files(final)  # an older recording of this cell would no longer match this run
    return entry


def file_record(path: Path, out_dir: Path) -> dict:
    return {"file": path.relative_to(out_dir).as_posix(), "size": path.stat().st_size, "sha256": sha256_file(path)}


def build_manifest(out_dir: Path, attempts: dict[str, list[dict]] | None = None) -> dict:
    """List every recording in out_dir with its hashes, header facts and decoded timing."""
    previous = {}
    manifest_path = out_dir / MANIFEST_NAME
    if manifest_path.exists():
        previous = {e["file"]: e for e in json.loads(manifest_path.read_text()).get("recordings", [])}
    recordings = []
    current_digest: dict[str, str | None] = {}
    for log in sorted(out_dir.glob("*.rbylog")):
        if ".attempt" in log.name:
            continue
        header, _ = rbylog.read_header_and_raw_body(log)
        name = log.name
        stem = name.removesuffix(".rbylog")
        hashed = file_record(log, out_dir)
        cached = previous.get(name)
        # Decoding is the slow part; a file whose hash is unchanged keeps its decoded timing if it has every key.
        reuse = cached and cached["sha256"] == hashed["sha256"] and TIMING_KEYS <= set(cached["timing"] or {})
        timing = cached["timing"] if reuse else timing_of(log)
        failures = gate_failures(timing)
        scenario = (header.get("scenario") or {}).get("name")
        if scenario not in current_digest:
            current_digest[scenario] = catalog.get(scenario).sha256() if scenario in catalog.SCENARIOS else None
        record = {
            **hashed,
            "model": header.get("model"),
            "device": header.get("physics_device"),
            "mode": "strict" if header.get("strict_start") else "normal",
            "scenario": scenario,
            "scenario_sha256": (header.get("scenario") or {}).get("sha256"),
            # False once the catalog files changed after the recording (re-record before adopting it)
            "scenario_matches_catalog": (header.get("scenario") or {}).get("sha256") == current_digest[scenario],
            "gripper": (header.get("gripper") or {}).get("enabled"),
            "image_digest": (header.get("image") or {}).get("digest"),
            "source_commit": header.get("source_commit"),
            "window_end": header.get("window_end"),
            "timing": timing,
            "late_gate": LATE_GATE,
            "gate_pass": not failures,
            "provisional": bool(failures),
            "gate_failures": failures,
            "side_files": [file_record(p, out_dir) for p in side_files(log)],
            "attempts": (attempts or {}).get(stem, previous.get(name, {}).get("attempts", [])),
        }
        recordings.append(record)
    provisional = [r["file"] for r in recordings if r["provisional"]]
    return {
        "schema": MANIFEST_SCHEMA,
        "schema_version": MANIFEST_VERSION,
        "created_utc": datetime.now(timezone.utc).isoformat(timespec="seconds"),
        "tool_commit": git_head(),
        "note": "private closed-loop recordings (DEC-28/DEC-44); not for a public repository",
        # Not a master set while any recording fails the gate; the reasons are listed per recording.
        "provisional": bool(provisional),
        "provisional_count": len(provisional),
        "provisional_rule": PROVISIONAL_RULE,
        "recordings": recordings,
    }


def git_head() -> str | None:
    try:
        return subprocess.run(["git", "-C", str(REPO), "rev-parse", "HEAD"], capture_output=True, text=True,
                              check=True).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return None


def write_manifest(out_dir: Path, manifest: dict) -> None:
    tmp = out_dir / f".{MANIFEST_NAME}.tmp"
    tmp.write_text(json.dumps(manifest, indent=1) + "\n")
    tmp.replace(out_dir / MANIFEST_NAME)


def verify(out_dir: Path) -> int:
    manifest = json.loads((out_dir / MANIFEST_NAME).read_text())
    bad = 0
    for record in manifest["recordings"]:
        for item in (record, *record["side_files"]):
            path = out_dir / item["file"]
            if not path.exists() or sha256_file(path) != item["sha256"]:
                print(f"verify: {item['file']} does not match", file=sys.stderr)
                bad += 1
    print(f"verify: {len(manifest['recordings'])} recordings, {bad} mismatches")
    return 4 if bad else 0


def inside_repository(path: Path) -> bool:
    resolved = path.resolve()
    return resolved == REPO or REPO in resolved.parents


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = p.add_subparsers(dest="command", required=True)
    rec = sub.add_parser("record", help="record the matrix, then write the MANIFEST")
    rec.add_argument("--out-dir", required=True)
    rec.add_argument("--models", default=",".join(catalog.MODELS))
    rec.add_argument("--devices", default=",".join(DEVICES))
    rec.add_argument("--modes", default=",".join(MODES))
    rec.add_argument("--scenarios", default=",".join(DEFAULT_SCENARIOS))
    rec.add_argument("--lock", help="flock this file around every harness run (shared GPU host)")
    rec.add_argument("--max-attempts", type=int, default=1)
    rec.add_argument("--sdk-python", default=sys.executable, help="Python with rby1-sdk (default: this one)")
    rec.add_argument("--skip-existing", action="store_true", help="keep cells that already have a recording")
    rec.add_argument("--accept-nvidia-eula", action="store_true", help="required: NVIDIA Isaac Sim EULA (DEC-45)")
    for name in ("manifest", "verify"):
        sub.add_parser(name).add_argument("--out-dir", required=True)
    args = p.parse_args(argv)

    out_dir = Path(args.out_dir)
    if inside_repository(out_dir):
        print("record_closed_loop: closed-loop logs stay out of the repository (DEC-28); choose another --out-dir",
              file=sys.stderr)
        return 3
    if args.command == "verify":
        return verify(out_dir)
    if args.command == "manifest":
        write_manifest(out_dir, build_manifest(out_dir))
        return 0

    if not args.accept_nvidia_eula:
        print("record_closed_loop: pass --accept-nvidia-eula (DEC-45)", file=sys.stderr)
        return 3
    if args.max_attempts < 1:
        p.error("--max-attempts must be >= 1")
    split = lambda text: [x for x in text.split(",") if x]  # noqa: E731
    for value, allowed, what in ((split(args.devices), DEVICES, "device"), (split(args.modes), MODES, "mode"),
                                 (split(args.models), catalog.MODELS, "model")):
        unknown = set(value) - set(allowed)
        if unknown:
            p.error(f"unknown {what} {sorted(unknown)}")
    try:
        matrix = cells(split(args.models), split(args.devices), split(args.modes), split(args.scenarios))
    except KeyError as exc:
        p.error(str(exc))
    resetting = sorted({c.scenario for c in matrix if catalog.get(c.scenario).needs_reset_trigger})
    if resetting and not os.environ.get("P0_SRC_DIR"):
        p.error(f"{', '.join(resetting)} reset the simulator: set P0_SRC_DIR to a P1.08 checkout's snapshot")
    out_dir.mkdir(parents=True, exist_ok=True)
    attempts: dict[str, list[dict]] = {}
    for cell in matrix:
        if args.skip_existing and (out_dir / f"{cell.stem}.rbylog").exists():
            continue
        entry = record_cell(cell, out_dir, args)
        attempts[cell.stem] = [asdict(a) for a in entry.attempts]
        write_manifest(out_dir, build_manifest(out_dir, attempts))  # after every cell: a crash keeps the rest
    manifest = build_manifest(out_dir, attempts)
    write_manifest(out_dir, manifest)
    listed = {r["file"].removesuffix(".rbylog") for r in manifest["recordings"]}
    missing = [c.stem for c in matrix if c.stem not in listed]
    failing = [r["file"] for r in manifest["recordings"] if not r["gate_pass"]]
    print(f"[closed-loop] {len(manifest['recordings'])} recordings, {len(missing)} missing, "
          f"{len(failing)} failing the late-interval gate")
    return 4 if missing or failing else 0  # DEC-08 has no 1; a matrix that misses its gate is a mismatch


if __name__ == "__main__":
    try:
        sys.exit(main())
    except SystemExit:
        raise
    except Exception as exc:  # DEC-08
        import traceback

        traceback.print_exc()
        print(f"record_closed_loop: internal error: {exc!r}", file=sys.stderr)
        sys.exit(70)
