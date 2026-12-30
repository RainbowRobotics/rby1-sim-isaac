#!/usr/bin/env python3
# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Measure the run-to-run spread of plant replays and derive the L2 gates (P0.07).

    python tools/golden/replay_determinism.py run MASTER... --out-dir DIR --accept-nvidia-eula \\
        [--runs 5] [--first-run 1] [--physx-profile l2] [--physx-threads N] [--parallel 3] [--lock FILE]
    python tools/golden/replay_determinism.py analyze --out-dir DIR [--gates FILE] [--table FILE] [--min-runs 5]

``run`` replays every strict-start master ``--runs`` times with
``harness.sh replay``: a new container, so a new plant process, per replay
(plan P0.07). Up to ``--parallel`` replays run at once while this tool holds the
shared GPU lock (``--lock``, flock(2), the same lock ``flock(1)`` takes), so no
timing-sensitive recording of another stream overlaps them. A replay steps only
when its mock Core answers (``RBY1_REALTIME=0``), so wall time and host load
cannot change what it computes; running several at once only varies the thread
scheduling, which a deterministic plant must not see either. Each run writes
``DIR/<master stem>/run<k>.rbylog``, its ``.plant.rbylog`` and the harness
output ``.harness.log``; ``--skip-existing`` resumes.

``analyze`` reads every run, takes run 1 as the canonical output ``S_ref`` of
its master, refuses a master with fewer than ``--min-runs`` runs (default 5,
the plan's minimum; one run would yield a spread of 0 that was never
measured) or with a non-finite state, and measures the spread: the largest ``max |delta|`` of position,
velocity, current and torque over every pair of runs (max-based, plan §7),
plus the first tick where any two runs differ. It writes the private result
``DIR/determinism.json`` (with the ``S_ref`` paths and sha256), and, when asked,
the public gate table (``--gates``, read by replay_compare.py) and the spread
table in Markdown (``--table``). Both public files hold aggregate numbers only:
no state values and no paths (DEC-28).

Gate per master (plan §7, P0.07): CPU with spread 0 -> ``bitwise``; CPU with a
non-zero spread -> ``tolerance`` = max(10 x spread, 1e-9) per field; GPU ->
``metric_only``. A master marked provisional (P0.06 gate) keeps the mark in
the gate table.

The replays are private like their masters: ``--out-dir`` must lie outside the
repository.

Exit codes (DEC-08): 0 done, 2 usage, 3 environment (out-dir inside the
repository, no consent), 4 a replay failed or two runs are not comparable,
70 internal error.
"""
from __future__ import annotations

import argparse
import fcntl
import hashlib
import itertools
import json
import math
import subprocess
import sys
import time
from collections.abc import Iterator
from contextlib import contextmanager
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
for _path in (REPO / "src", HERE):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import rbylog  # noqa: E402
import replay_compare  # noqa: E402
import replay_config  # noqa: E402

HARNESS = HERE / "harness.sh"
RESULT_NAME = "determinism.json"
RESULT_SCHEMA = "rby1.sim.replay_determinism"
RESULT_VERSION = "1.0"
GATES_VERSION = "1.0"


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def inside_repository(path: Path) -> bool:
    return path.resolve().is_relative_to(REPO)


def run_paths(out_dir: Path, master: Path, k: int) -> tuple[Path, Path, Path]:
    """(mock Core log, plant log, harness log) of run k of a master."""
    base = out_dir / master.name.removesuffix(".rbylog") / f"run{k}"
    return base.with_suffix(".rbylog"), Path(f"{base}.plant.rbylog"), Path(f"{base}.harness.log")


@contextmanager
def gpu_lock(path: Path | None) -> Iterator[None]:
    """Hold the shared GPU lock (flock(2), as flock(1) takes it) for one batch of replays."""
    if path is None:
        yield
        return
    with path.open("a") as handle:
        fcntl.flock(handle, fcntl.LOCK_EX)
        try:
            yield
        finally:
            fcntl.flock(handle, fcntl.LOCK_UN)


def replay_command(master: Path, out: Path, args: argparse.Namespace) -> list[str]:
    command = [str(HARNESS), "replay", str(master), "--out", str(out), "--physx-profile", args.physx_profile,
               "--accept-nvidia-eula"]
    if args.physx_threads is not None:
        command += ["--physx-threads", str(args.physx_threads)]
    return command


def run_batch(jobs: list[tuple[Path, int]], args: argparse.Namespace) -> list[dict[str, Any]]:
    """Start every job of the batch at once and wait for all; one harness container each."""
    started: list[tuple[Path, int, subprocess.Popen, Any, float]] = []
    for master, k in jobs:
        out, _, log_path = run_paths(args.out_dir, master, k)
        out.parent.mkdir(parents=True, exist_ok=True)
        handle = log_path.open("w")
        proc = subprocess.Popen(replay_command(master, out, args), stdout=handle, stderr=subprocess.STDOUT)
        started.append((master, k, proc, handle, time.monotonic()))
    results = []
    for master, k, proc, handle, t0 in started:
        rc = proc.wait()
        handle.close()
        results.append({"master": master.name, "run": k, "exit_code": rc, "seconds": round(time.monotonic() - t0, 1)})
        print(f"replay_determinism: {master.name} run{k} exit {rc} ({results[-1]['seconds']} s)", flush=True)
    return results


def cmd_run(args: argparse.Namespace) -> int:
    if inside_repository(args.out_dir):
        print("replay_determinism: --out-dir must lie outside the repository (DEC-28)", file=sys.stderr)
        return 3
    if not args.accept_nvidia_eula:
        print("replay_determinism: pass --accept-nvidia-eula (DEC-45); it is handed to every harness run",
              file=sys.stderr)
        return 3
    jobs = [
        (master, k)
        for master in args.masters
        for k in range(args.first_run, args.first_run + args.runs)
        if not (args.skip_existing and run_paths(args.out_dir, master, k)[1].is_file())
    ]
    failures = 0
    for start in range(0, len(jobs), args.parallel):
        batch = jobs[start : start + args.parallel]
        with gpu_lock(args.lock):
            results = run_batch(batch, args)
        failures += sum(r["exit_code"] != 0 for r in results)
        with (args.out_dir / "runs.jsonl").open("a") as f:
            for r in results:
                f.write(json.dumps({**r, "finished_utc": datetime.now(timezone.utc).isoformat(timespec="seconds"),
                                    "physx_profile": args.physx_profile, "physx_threads": args.physx_threads}) + "\n")
    return 4 if failures else 0


# ---------------------------------------------------------------------------
# Analysis
# ---------------------------------------------------------------------------


def cell_of(header: dict[str, Any]) -> str:
    """model/scenario/device of a master, the row key of the spread table."""
    scenario = (header.get("scenario") or {}).get("name") or "-"
    return f"{header.get('model')}/{scenario}/{header.get('physics_device')}"


# P1.08 writes *_strict_G8 masters from newer sources into the same directory; harness replay refuses those.
DEFAULT_MASTER_GLOB = "*_strict_G[1-7].rbylog"


def analyze_master(
    master_dir: Path, masters_by_sha: dict[str, Path], min_runs: int = replay_compare.MIN_RUNS
) -> dict[str, Any]:
    plants = sorted(master_dir.glob("run*.plant.rbylog"), key=lambda p: int(p.name[3:].split(".")[0]))
    if len(plants) < min_runs:
        raise replay_compare.NotComparable(
            f"{master_dir}: {len(plants)} runs; a spread needs at least {min_runs} (plan P0.07: >= 5 per combination)"
        )
    runs = [replay_compare.read_states(p) for p in plants]
    ref = runs[0]
    for path, other in zip(plants[1:], runs[1:]):
        problems = replay_compare.comparability_problems(ref.header, other.header)
        if problems:
            raise replay_compare.NotComparable(f"{path}: " + "; ".join(problems))
    master_sha = ref.header.get("replay_of")
    master_path = masters_by_sha.get(master_sha)
    if master_path is None:
        raise replay_compare.NotComparable(f"{master_dir}: master {master_sha} not among the given masters")
    master_header = rbylog.read(master_path).header
    ticks = master_header.get("record_counts", {}).get("state")
    pairs = [replay_compare.difference(a, b) for a, b in itertools.combinations(runs, 2)]
    short = [p.name for p, r in zip(plants, runs) if len(r.payloads) != ticks]
    if short:
        raise replay_compare.NotComparable(f"{master_dir}: runs {short} do not hold the master's {ticks} ticks")
    # NaN never wins a max(); look for it first so a run that diverged to NaN cannot hide behind a finite pair.
    spread = {
        name: math.nan if any(math.isnan(d.max_abs[name]) for d in pairs)
        else max((d.max_abs[name] for d in pairs), default=0.0)
        for name in replay_compare.FIELDS
    }
    if not all(math.isfinite(v) for v in spread.values()):
        raise replay_compare.NotComparable(f"{master_dir}: non-finite spread {spread!r}: a run holds NaN or inf states")
    firsts = [d.first_difference_tick for d in pairs if d.first_difference_tick is not None]
    master_states = replay_compare.States(master_header, _master_states(master_path))
    vs_master = replay_compare.difference(ref, master_states)
    return {
        "cell": cell_of(master_header),
        "master": master_path.name,
        "master_sha256": master_sha,
        "provisional": bool(master_header.get("provisional", False)),
        "ticks": ticks,
        "runs": len(runs),
        "identical_runs": 1 + sum(r.payloads == ref.payloads for r in runs[1:]),
        "spread": spread,
        "first_difference_tick": min(firsts, default=None),
        "physx": replay_config.physx_profile(ref.header),
        "physx_applied": ref.header.get("physx_applied"),
        "s_ref": {"file": str(plants[0]), "sha256": sha256_file(plants[0])},
        # How far the canonical replay is from the master itself (the master ran without the PhysX profile).
        "vs_master": {"bitwise": vs_master.bitwise, "first_difference_tick": vs_master.first_difference_tick,
                      "max_abs": vs_master.max_abs},
    }


def _master_states(path: Path) -> list[bytes]:
    log = rbylog.read(path)
    states = {r.tick: r.payload for r in log.records() if r.direction == rbylog.Direction.STATE}
    return [states[t] for t in sorted(states)]


def gate_for(entry: dict[str, Any]) -> dict[str, Any]:
    device = entry["cell"].rsplit("/", 1)[-1]
    if device != "cpu":
        kind, tolerance = "metric_only", None
    elif all(v == 0.0 for v in entry["spread"].values()) and entry["identical_runs"] == entry["runs"]:
        kind, tolerance = "bitwise", None
    else:
        kind, tolerance = "tolerance", replay_compare.tolerance_from_spread(entry["spread"])
    return {"cell": entry["cell"], "gate": kind, "tolerance": tolerance, "horizon_ticks": entry["ticks"],
            "runs": entry["runs"], "physx": entry["physx"], "provisional": entry["provisional"]}


def provisional_masters(masters_dir: Path) -> dict[str, bool]:
    """sha256 -> provisional, from the P0.06 MANIFEST next to the masters (empty when there is none)."""
    manifest = masters_dir / "MANIFEST.json"
    if not manifest.is_file():
        return {}
    return {r["sha256"]: bool(r.get("provisional")) for r in json.loads(manifest.read_text()).get("recordings", [])}


def markdown_table(entries: list[dict[str, Any]], gates: dict[str, dict[str, Any]]) -> str:
    lines = [
        "| Cell (model/scenario/device) | Ticks | Runs | Identical runs | Spread q [rad] | Spread dq [rad/s] "
        "| Spread current [A] | Spread tau [N·m] | First difference tick | S_ref = master "
        "| S_ref vs master: max \\|Δq\\| [rad] | Gate |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|---|---:|---|",
    ]
    for e in sorted(entries, key=lambda e: _cell_order(e["cell"])):
        s = e["spread"]
        gate = gates[e["master_sha256"]]["gate"]
        lines.append(
            f"| {e['cell']} | {e['ticks']} | {e['runs']} | {e['identical_runs']} | {s['position']:.3g} "
            f"| {s['velocity']:.3g} | {s['current']:.3g} | {s['torque']:.3g} "
            f"| {'-' if e['first_difference_tick'] is None else e['first_difference_tick']} "
            f"| {'yes' if e['vs_master']['bitwise'] else 'no, from tick ' + str(e['vs_master']['first_difference_tick'])} "
            f"| {e['vs_master']['max_abs']['position']:.3g} | {gate} |"
        )
    return "\n".join(lines) + "\n"


def _cell_order(cell: str) -> tuple:
    model, scenario, device = cell.split("/")
    return (device, ["a", "m", "m_v1.3"].index(model) if model in ("a", "m", "m_v1.3") else 9, model, scenario)


def cmd_analyze(args: argparse.Namespace) -> int:
    masters = (sorted(Path(m) for m in args.masters) if args.masters
               else sorted(args.masters_dir.glob(DEFAULT_MASTER_GLOB)))
    masters_by_sha = {sha256_file(m): m for m in masters}
    provisional = provisional_masters(args.masters_dir) if args.masters_dir else {}
    entries = []
    for master_dir in sorted(p for p in args.out_dir.iterdir() if p.is_dir()):
        try:
            entry = analyze_master(master_dir, masters_by_sha, args.min_runs)
        except replay_compare.NotComparable as exc:
            print(f"replay_determinism: {exc}", file=sys.stderr)
            return 4
        entry["provisional"] = entry["provisional"] or provisional.get(entry["master_sha256"], False)
        entries.append(entry)
        s = entry["spread"]
        print(f"replay_determinism: {entry['cell']:22s} runs={entry['runs']} identical={entry['identical_runs']} "
              f"spread q={s['position']:.3g} dq={s['velocity']:.3g} tau={s['torque']:.3g} "
              f"vs_master_bitwise={entry['vs_master']['bitwise']}", flush=True)
    gates = {e["master_sha256"]: gate_for(e) for e in entries}
    result = {"schema": RESULT_SCHEMA, "schema_version": RESULT_VERSION,
              "created_utc": datetime.now(timezone.utc).isoformat(timespec="seconds"), "masters": entries}
    (args.out_dir / RESULT_NAME).write_text(json.dumps(result, indent=2, sort_keys=True) + "\n")
    if args.gates:
        args.gates.write_text(json.dumps({
            "schema": replay_compare.GATES_SCHEMA, "schema_version": GATES_VERSION,
            "rule": "cpu: bitwise if the spread over all run pairs is 0, else tol = max(10 x spread, 1e-9) per field; "
                    "gpu: metric_only (plan §7)",
            "provisional": any(g["provisional"] for g in gates.values()),
            "masters": gates,
        }, indent=2, sort_keys=True) + "\n")
    if args.table:
        args.table.write_text(markdown_table(entries, gates))
    return 0


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = p.add_subparsers(dest="command", required=True)
    run = sub.add_parser("run", help="replay each master several times, one new plant process per replay")
    run.add_argument("masters", nargs="+", type=Path, help="strict-start master logs")
    run.add_argument("--out-dir", type=Path, required=True, help="private output directory (outside the repo)")
    run.add_argument("--runs", type=int, default=5, help="replays per master (default: %(default)s, plan: >= 5)")
    run.add_argument("--first-run", type=int, default=1, help="index of the first run (default: %(default)s)")
    run.add_argument("--physx-profile", choices=("l2", "master"), default="l2", help="harness PhysX profile")
    run.add_argument("--physx-threads", type=int, help="override the profile's PhysX worker count")
    run.add_argument("--parallel", type=int, default=1, help="replays at once inside one lock hold")
    run.add_argument("--lock", type=Path, help="shared GPU lock file, held per batch")
    run.add_argument("--skip-existing", action="store_true", help="skip runs whose plant log exists")
    run.add_argument("--accept-nvidia-eula", action="store_true", help="NVIDIA EULA consent for the harness (DEC-45)")
    run.set_defaults(func=cmd_run)
    analyze = sub.add_parser("analyze", help="measure the spread and write the gates")
    analyze.add_argument("--out-dir", type=Path, required=True, help="directory written by run")
    analyze.add_argument("--masters-dir", type=Path, help="directory of the masters and their MANIFEST.json")
    analyze.add_argument("--masters", nargs="*",
                         help=f"master logs (default: {DEFAULT_MASTER_GLOB} in --masters-dir)")
    analyze.add_argument("--min-runs", type=int, default=replay_compare.MIN_RUNS,
                         help="refuse a master with fewer runs (default: %(default)s; replay_compare needs 5)")
    analyze.add_argument("--gates", type=Path, help="write the public L2 gate table here (JSON)")
    analyze.add_argument("--table", type=Path, help="write the public spread table here (Markdown rows)")
    analyze.set_defaults(func=cmd_analyze)
    args = p.parse_args(argv)
    if args.command == "run" and (args.runs < 1 or args.parallel < 1 or args.first_run < 1):
        p.error("--runs, --first-run and --parallel must be >= 1")
    if args.command == "analyze" and not (args.masters or args.masters_dir):
        p.error("analyze needs --masters-dir or --masters")
    if args.command == "analyze" and args.min_runs < 2:
        p.error("--min-runs must be >= 2: one run has no pair to measure a spread from")
    try:
        return args.func(args)
    except (OSError, rbylog.RbylogError) as exc:
        print(f"replay_determinism: {exc}", file=sys.stderr)
        return 3


if __name__ == "__main__":
    try:
        sys.exit(main())
    except SystemExit:
        raise
    except Exception as exc:  # DEC-08: an unexpected failure is an internal error
        import traceback

        traceback.print_exc()
        print(f"replay_determinism: internal error: {exc!r}", file=sys.stderr)
        sys.exit(70)
