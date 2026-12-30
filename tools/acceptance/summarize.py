# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Markdown tables of P3.16 results for docs/acceptance (aggregates of simulator runs only, DEC-28).

    summarize.py l4 RESULT.json ...       # acceptance.py compare-states --json outputs
    summarize.py band BAND.json ...       # closed_loop.py band --json outputs
    summarize.py replay-table CHECK.json ...   # Core's replay-table checker: NAME.check.json (+ NAME.checkv1.json)

The tables hold pass/fail verdicts and differences between simulator runs; no state values and no robot data.
"""
from __future__ import annotations

import argparse
import json
import re
import sys
from pathlib import Path


def _cell(name: str) -> str:
    # "<model>_cpu_strict_<G>.<kind>.out.npz" -> "<model>/<G>"
    match = re.match(r"(.+)_(cpu|gpu)_strict_(G\d+)", name)
    return f"{match.group(1)}/{match.group(3)}" if match else name


def _source(result: dict) -> str:
    meta = (result.get("replay_meta") or {}).get("input_meta") or {}
    if meta.get("source") == "core_replay_table":
        return "Core --replay-table"
    # Against S_ref the stream is the one cmd_to_torque derived from S_ref itself, not the master's P0.10 T.
    return "S_ref T" if result.get("reference_kind") == "S_ref" else "P0.10 T"


def l4_table(results: list[dict]) -> str:
    lines = ["| Cell | Input | Reference | PhysX | Ticks | Body q (all joints but the wheels) | Wheel q max \\|Δ\\| [rad] "
             "| Torque | Verdict (body) | Strict (all joints) |",
             "|---|---|---|---|---:|---|---:|---|---|---|"]
    for r in sorted(results, key=lambda r: (r["reference_kind"], _source(r), _cell(r["replay"]))):
        q, tau = r["fields"]["position"], r["fields"]["torque"]
        body = ("bitwise" if q["body_first_difference_tick"] is None
                else f"from tick {q['body_first_difference_tick']}, max {q['body_max_abs']:.2e}")
        torque = "bitwise" if tau["first_difference_tick"] is None else f"max {tau['max_abs']:.2e}"
        lines.append(f"| {_cell(r['replay'])} | {_source(r)} | {r['reference_kind']} | "
                     f"{r['replay_meta']['physx_profile']} | {r['ticks']} | {body} | {q['wheel_max_abs']:.1e} | "
                     f"{torque} | {'PASS' if r['body']['passed'] else 'FAIL'} | "
                     f"{'PASS' if r['strict']['passed'] else 'FAIL'} |")
    return "\n".join(lines)


def band_table(results: list[tuple[str, dict]]) -> str:
    lines = ["| Run set | P0 runs | P3 runs | Horizon [ticks] | Moving joints | Metrics in gate (DEC-75 floors) | "
             "Spread-only (reported) | Inside P0 min-max | Torque, reported: spread-only / inside min-max | "
             "Trajectory: joints over 2x P0 spread |",
             "|---|---:|---:|---:|---:|---|---|---|---|---|"]
    for name, r in results:
        rows = r["rows"]
        total = len(rows)
        passed = sum(row["passed"] for row in rows)
        strict = sum(row["strict_passed"] for row in rows)
        inside = sum(row["inside_min_max"] for row in rows)
        over = sorted({j for t in r["trajectory"] for j in t["joints_over_2x_spread"]})
        lines.append(f"| {name} | {len(r['p0_runs'])} | {len(r['p3_runs'])} | {r['horizon_ticks']} | "
                     f"{len(r['moving_joints'])} | {passed}/{total} | {strict}/{total} | {inside}/{total} | "
                     f"{_torque_cell(r)} | {', '.join(over) if over else 'none'} |")
    return "\n".join(lines)


def _torque_cell(result: dict) -> str:
    # Band results written before the torque rows existed have none.
    rows = (result.get("torque") or {}).get("rows")
    if not rows:
        return "n/a"
    return (f"{sum(row['strict_passed'] for row in rows)}/{len(rows)} / "
            f"{sum(row['inside_min_max'] for row in rows)}/{len(rows)}")


def replay_table_table(results: list[tuple[str, dict, dict | None]]) -> str:
    lines = ["| Cell | Rows | Driver tau entries | Bitwise | Reset-rule entries (differing) | "
             "Mismatches outside reset rows | 4bb8828 reset rule v1 |",
             "|---|---:|---:|---:|---|---:|---|"]
    for name, check, v1 in sorted(results, key=lambda item: _cell(item[0])):
        v1_cell = "n/a" if v1 is None else ("bitwise" if v1["all_rows_bitwise"] else f"{v1['mismatches']} mismatches")
        lines.append(f"| {_cell(name)} | {check['rows_compared']} | {check['entries']} | {check['bitwise_entries']} | "
                     f"{check['reset_rule_entries']} ({check['reset_rule_entries_differing']}) | "
                     f"{check['mismatches_outside_reset_rows']} | {v1_cell} |")
    return "\n".join(lines)


def _replay_table_inputs(paths: list[Path]) -> list[tuple[str, dict, dict | None]]:
    out = []
    for path in paths:
        # The v1 check of the same cell sits next to it (NAME.checkv1.json); it is optional.
        v1_path = path.with_name(path.name.replace(".check.json", ".checkv1.json"))
        v1 = json.loads(v1_path.read_text()) if v1_path != path and v1_path.exists() else None
        out.append((path.name, json.loads(path.read_text()), v1))
    return out


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n", 1)[0])
    parser.add_argument("kind", choices=("l4", "band", "replay-table"))
    parser.add_argument("files", nargs="+", type=Path)
    args = parser.parse_args(argv)
    if args.kind == "replay-table":
        print(replay_table_table(_replay_table_inputs(args.files)))
        return 0
    documents = [(path.stem, json.loads(path.read_text())) for path in args.files]
    if args.kind == "l4":
        print(l4_table([document for _, document in documents]))
    else:
        print(band_table(documents))
    return 0


if __name__ == "__main__":
    sys.exit(main())
