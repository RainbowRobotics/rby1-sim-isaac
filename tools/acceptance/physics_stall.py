# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""P5.01 stall gate on the status files of a --physics-thread session: no step gap of 50 ms or more (DEC-77).

    docker exec rby1-sim-NAME cat /tmp/rby1-sim/physics.json > START.json     # ... the run ... > END.json
    python tools/acceptance/physics_stall.py START.json END.json [--json OUT]

The gate counts the gaps between two physics steps of one epoch, over the whole session up to ``END`` (its start-up
included). The gap across a reset is not a stall: Core settles and the world is reset in it, so physics stands still
on purpose. Those gaps are reported next to the verdict, never inside it. The step rate between the two files is
reported too; it is not judged here, and in a run with resets it includes the time the resets took.

Exit codes (DEC-08): 0 pass, 2 usage, 3 a file cannot be read or the two do not belong together, 4 a stall.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

STATUS_FORMAT = "rby1.sim.physics-status"  # rby1_sim.isaac.physics_process.STATUS_FORMAT
STALL_SCOPE = "within-epoch"
STALL_MS = 50.0


def read_status(path: Path) -> dict:
    status = json.loads(path.read_text(encoding="utf-8"))
    if status.get("format") != STATUS_FORMAT:
        raise ValueError(f"{path} is not a {STATUS_FORMAT} file")
    if status.get("stall_scope") != STALL_SCOPE:
        raise ValueError(f"{path}: stall_scope is {status.get('stall_scope')!r}, not {STALL_SCOPE!r}: its stalls "
                         "cannot be told apart from reset gaps")
    if status["total_stats"]["stall_ms"] != STALL_MS:
        raise ValueError(f"{path} counts stalls from {status['total_stats']['stall_ms']} ms, not {STALL_MS:g} ms")
    return status


def judge(start: dict, end: dict) -> dict:
    window_s = (end["monotonic_ns"] - start["monotonic_ns"]) / 1e9
    if start["pid"] != end["pid"] or window_s <= 0:
        raise ValueError("the two files are not a start and a later end of one plant process")
    total = end["total_stats"]
    steps = total["steps"] - start["total_stats"]["steps"]
    return {"schema": "rby1.sim.acceptance.physics_stall", "schema_version": "1.0", "decision": "DEC-77",
            "passed": total["stalls"] == 0 and total["period"]["count"] > 0,
            "stalls": total["stalls"], "stall_ms": STALL_MS, "period_max_ms": total["period"]["max_ms"],
            "reported": {"window_s": window_s, "steps": steps, "steps_per_s": steps / window_s,
                         "resets": end["epochs"] - start["epochs"], "reset_gaps": end["reset_gaps"],
                         "scheduler": end["scheduler"], "load_average": end["load_average"]}}


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n", 1)[0])
    parser.add_argument("start", type=Path)
    parser.add_argument("end", type=Path)
    parser.add_argument("--json", type=Path)
    args = parser.parse_args(argv)
    try:
        result = judge(read_status(args.start), read_status(args.end))
    except (OSError, ValueError, KeyError, TypeError) as error:
        print(f"physics_stall: {error}", file=sys.stderr)
        return 3
    text = json.dumps(result, indent=1)
    if args.json:
        args.json.write_text(text + "\n", encoding="utf-8")
    print(text)
    return 0 if result["passed"] else 4


if __name__ == "__main__":
    sys.exit(main())
