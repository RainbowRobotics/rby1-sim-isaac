#!/usr/bin/env python3
# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Run one closed-loop golden scenario (G1-G8) against a harness Core (P0.06, P1.08).

    python tools/golden/scenarios/run_scenario.py G2 --address 127.0.0.1:50651 --model a --events g2.events.json
    python tools/golden/scenarios/run_scenario.py G8 --address 127.0.0.1:50651 --model a --container <name>
    python tools/golden/scenarios/run_scenario.py --list
    python tools/golden/scenarios/run_scenario.py G2 --sha256     # digest recorded in the log header

``harness.sh record --scenario G2`` calls this on the host while it records. It
needs rby1-sdk (tested with 0.10.2). The address must be a harness port on the
loopback interface (127.0.0.1:50651-50669): a scenario moves the robot, so it
refuses anything that could be a real one. G8 resets the simulator by creating its
reset marker file inside the harness container (``--container``, ``docker exec``).

Exit codes (DEC-08): 0 done, 2 usage (including a refused address), 3 rby1-sdk
missing, 5 Core refused or failed a step, 70 internal error.
"""
from __future__ import annotations

import argparse
import json
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import catalog  # noqa: E402

LOOPBACK_HOSTS = ("127.0.0.1", "localhost")
HARNESS_PORTS = range(50651, 50670)  # DEC-18 harness range, never Core's own 50051
# rby1_sim.common.reset_marker.DEFAULT_RESET_MARKER inside the image; the plant creates the directory as user 1234.
PLANT_RESET_MARKER = "/tmp/rby1-sim/reset"
PLANT_USER = "1234:1234"


def container_reset_trigger(container: str):
    """Reset the simulator in ``container`` the way a headless user does: create its reset marker file."""
    def trigger() -> None:
        subprocess.run(["docker", "exec", "-u", PLANT_USER, container, "touch", PLANT_RESET_MARKER],
                       check=True, timeout=30)

    return trigger


def check_address(address: str) -> None:
    host, _, port = address.rpartition(":")
    if host not in LOOPBACK_HOSTS or not port.isdigit() or int(port) not in HARNESS_PORTS:
        raise ValueError(
            f"refusing address {address!r}: scenarios only run against a harness Core on "
            f"127.0.0.1:{HARNESS_PORTS.start}-{HARNESS_PORTS.stop - 1}"
        )


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("scenario", nargs="?", help="G1 ... G8")
    p.add_argument("--address", help="harness gRPC address, 127.0.0.1:5065x")
    p.add_argument("--model", choices=catalog.MODELS)
    p.add_argument("--events", help="write the timestamped scenario events here (JSON)")
    p.add_argument("--container", help="harness container of the plant (G8 resets the simulator inside it)")
    p.add_argument("--list", action="store_true", help="list the scenarios and exit")
    p.add_argument("--sha256", action="store_true", help="print the scenario digest and exit")
    p.add_argument("--describe", action="store_true", help="print the scenario properties as JSON and exit")
    p.add_argument("--field", choices=("helper", "gripper", "cap_seconds", "models", "needs_reset_trigger"),
                   help="print one scenario property and exit (for harness.sh)")
    args = p.parse_args(argv)

    if args.list:
        for s in catalog.SCENARIOS.values():
            print(f"{s.name}  {s.title}  models={','.join(s.models)}{'  gripper' if s.gripper else ''}")
        return 0
    if not args.scenario:
        p.error("name a scenario")
    try:
        scenario = catalog.get(args.scenario)
    except KeyError as exc:
        print(f"run_scenario: {exc}", file=sys.stderr)
        return 2
    if args.sha256:
        print(scenario.sha256())
        return 0
    if args.field:
        value = getattr(scenario, args.field)
        print(" ".join(value) if isinstance(value, tuple) else int(value) if isinstance(value, bool) else value or "")
        return 0
    if args.describe:
        print(json.dumps({"name": scenario.name, "title": scenario.title, "models": list(scenario.models),
                          "gripper": scenario.gripper, "helper": scenario.helper,
                          "needs_reset_trigger": scenario.needs_reset_trigger,
                          "cap_seconds": scenario.cap_seconds, "sha256": scenario.sha256()}))
        return 0
    if not args.address or not args.model:
        p.error("--address and --model are required to run a scenario")
    try:
        check_address(args.address)
    except ValueError as exc:
        print(f"run_scenario: {exc}", file=sys.stderr)
        return 2
    if scenario.needs_reset_trigger and not args.container:
        print(f"run_scenario: {scenario.name} resets the simulator; give its harness container with --container",
              file=sys.stderr)
        return 2
    if args.model not in scenario.models:
        print(f"run_scenario: {scenario.name} is not defined for model {args.model}", file=sys.stderr)
        return 2
    try:
        import rby1_sdk  # noqa: F401
        from sdk_session import ScenarioError, SdkSession
    except ImportError as exc:
        print(f"run_scenario: rby1-sdk is not importable ({exc}); install rby1-sdk==0.10.2", file=sys.stderr)
        return 3

    try:
        trigger = container_reset_trigger(args.container) if args.container else None
        session = SdkSession(args.address, args.model, plant_reset_trigger=trigger)
    except ScenarioError as exc:
        print(f"run_scenario: {exc}", file=sys.stderr)
        return 5
    rc = 0
    try:
        session.event("scenario_start", scenario=scenario.name)
        scenario.run(session)
        session.event("scenario_end", scenario=scenario.name)
    except ScenarioError as exc:
        session.event("scenario_failed", reason=str(exc))
        print(f"run_scenario: {scenario.name}: {exc}", file=sys.stderr)
        rc = 5
    finally:
        if args.events:
            Path(args.events).write_text(
                json.dumps({"scenario": scenario.name, "sha256": scenario.sha256(), "model": args.model,
                            "address": args.address, "events": session.events}, indent=1) + "\n")
    return rc


if __name__ == "__main__":
    try:
        sys.exit(main())
    except SystemExit:
        raise
    except Exception as exc:  # DEC-08: an unexpected failure is an internal error
        import traceback

        traceback.print_exc()
        print(f"run_scenario: internal error: {exc!r}", file=sys.stderr)
        sys.exit(70)
