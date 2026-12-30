# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Reproduce a master's plant configuration for a replay, and check it afterwards (P0.02).

A replay is only comparable with its master when the plant runs the same image,
sources, assets, codec and simulator settings. ``harness.sh replay`` uses this
tool twice::

    replay_config.py env MASTER          # the -e NAME=value settings the replay plant needs, one per line
    replay_config.py physx MASTER        # the master's PhysX profile as JSON (record_entry --replay-master-physx)
    replay_config.py check MASTER PLANT [--allow-plant-change]  # compare the replay plant's header with the master's

A physics device that differs from the master's is accepted only when the
replay plant recorded it as intended (``cross_device_replay`` in its header).
The same holds for a PhysX profile that differs from the master's
(``physx_override``), which is how determinism replays (P0.07, L2) pin
enhanced determinism and the worker count on masters recorded without them.
A master header without ``physx`` (every P0.06 master) ran the engine defaults.
A non-default profile counts only when the engine read it back
(``physx_applied``): a plant whose World the recorder could not wrap has not
run the profile its header asks for.

``--allow-plant-change`` is for replays whose point is a changed plant (P1
package layout, public codec, handshake; ``P0_SRC_DIR``): the plant's
provenance (image, sources, assets, codec, versions) may then differ from the
master's and is listed, but every setting that makes it the same experiment
still has to match.

Exit codes (DEC-08): 0 same, 2 usage, 3 cannot read a log, 4 the configuration
differs or a master setting cannot be reproduced.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import sys
from pathlib import Path
from typing import Any

sys.path.insert(0, str(Path(__file__).resolve().parent))
import rbylog  # noqa: E402

# The replay plant runs headless and steps only on commands, whatever the master did; both are not plant physics.
NOT_REPRODUCED_ENV = frozenset({"RBY1_HEADLESS", "RBY1_REALTIME"})

# What makes two plant runs the same experiment; no replay may change these.
PLANT_SETTING_KEYS = ("model", "dt", "headless", "gripper")
# Which plant ran. A P0 replay must match the master here; a replay of a changed plant (P1, P3) differs by design
# and says so with --allow-plant-change. Assets count as provenance: a regenerated USD is a changed plant too.
PLANT_PROVENANCE_KEYS = ("image.digest", "source_commit", "sources", "assets", "codec.sha256", "versions")
# Header keys that must be identical between a master and its replay plant (without --allow-plant-change).
COMPARED_KEYS = PLANT_SETTING_KEYS + PLANT_PROVENANCE_KEYS

_MISSING = object()

# What a header without "physx" means: neither knob was touched (record_entry.PhysxProfile defaults).
DEFAULT_PHYSX = {"enhanced_determinism": None, "num_threads": None}


class ConfigError(Exception):
    """A master setting cannot be passed to the replay plant."""


def lookup(header: dict[str, Any], dotted: str) -> Any:
    value: Any = header
    for key in dotted.split("."):
        if not isinstance(value, dict) or key not in value:
            return _MISSING
        value = value[key]
    return value


def replay_env(master_header: dict[str, Any]) -> dict[str, str]:
    """Simulator settings of the master that the replay plant must run with."""
    env = master_header.get("env") or {}
    settings = {
        name: str(value)
        for name, value in sorted(env.items())
        if name.startswith("RBY1_") and name not in NOT_REPRODUCED_ENV
    }
    for name, value in settings.items():
        if "\n" in value or "\0" in value:
            raise ConfigError(f"{name} holds a line break or NUL and cannot be passed to docker -e")
    return settings


def physx_profile(header: dict[str, Any]) -> dict[str, Any]:
    """The PhysX profile a log was recorded with; the engine defaults when the header predates the key."""
    return dict(header.get("physx") or DEFAULT_PHYSX)


def physx_application_problems(header: dict[str, Any]) -> list[str]:
    """Why a log's requested PhysX profile cannot be trusted to have run; empty when the engine confirmed it.

    The recorder wraps World to apply the profile; a plant that never builds that World leaves ``physx_applied``
    empty, and its header would otherwise claim a profile the engine never saw.
    """
    requested = physx_profile(header)
    if requested == DEFAULT_PHYSX:
        return []
    applied = header.get("physx_applied") or {}
    if not applied:
        return [f"physx_applied: the requested PhysX profile {requested!r} was not applied (no profiled World ran)"]
    return [
        f"physx_applied.{knob}: requested {value!r}, the engine reports {_describe(applied.get(knob, _MISSING))}"
        for knob, value in requested.items()
        if value is not None and applied.get(knob, _MISSING) != value
    ]


def _describe(value: Any) -> str:
    return "<missing>" if value is _MISSING else repr(value)


def _dict_differences(key: str, master: Any, plant: Any, labels: tuple[str, str] = ("master", "replay")) -> list[str]:
    first, second = labels
    if not (isinstance(master, dict) and isinstance(plant, dict)):
        return [f"{key}: {first} {_describe(master)} != {second} {_describe(plant)}"]
    names = sorted(set(master) | set(plant))
    return [
        f"{key}.{name}: {first} {_describe(master.get(name, _MISSING))} != "
        f"{second} {_describe(plant.get(name, _MISSING))}"
        for name in names
        if master.get(name, _MISSING) != plant.get(name, _MISSING)
    ]


def key_differences(
    a: dict[str, Any], b: dict[str, Any], keys: tuple[str, ...], labels: tuple[str, str] = ("master", "replay")
) -> list[str]:
    """Every difference of the dotted header ``keys`` between two headers, dicts broken down per entry."""
    differences: list[str] = []
    for key in keys:
        va, vb = lookup(a, key), lookup(b, key)
        if va != vb:
            differences.extend(_dict_differences(key, va, vb, labels))
    return differences


def plant_changes(a: dict[str, Any], b: dict[str, Any], labels: tuple[str, str] = ("master", "replay")) -> list[str]:
    """How the second plant's provenance differs from the first's (what --allow-plant-change accepts)."""
    return key_differences(a, b, PLANT_PROVENANCE_KEYS, labels)


def config_differences(
    master_header: dict[str, Any], master_sha256: str, plant_header: dict[str, Any], *, allow_plant_change: bool = False
) -> list[str]:
    """Every way the replay plant's configuration differs from the master's; empty when they match.

    With ``allow_plant_change`` the provenance keys are left out (list them with ``plant_changes``).
    """
    differences: list[str] = []
    if plant_header.get("kind") != "replay-plant":
        differences.append(f"kind: {plant_header.get('kind')!r} is not a replay plant log")
    if plant_header.get("replay_of") != master_sha256:
        differences.append(f"replay_of: {plant_header.get('replay_of')!r} is not this master ({master_sha256})")
    keys = PLANT_SETTING_KEYS if allow_plant_change else COMPARED_KEYS
    differences.extend(key_differences(master_header, plant_header, keys))

    def plant_env(header: dict[str, Any]) -> dict[str, Any]:
        return {name: value for name, value in (header.get("env") or {}).items() if name != "RBY1_REALTIME"}

    if plant_env(master_header) != plant_env(plant_header):
        differences.extend(_dict_differences("env", plant_env(master_header), plant_env(plant_header)))

    master_device, plant_device = master_header.get("physics_device"), plant_header.get("physics_device")
    intended = {"master": master_device, "replay": plant_device}
    if master_device != plant_device and plant_header.get("cross_device_replay") != intended:
        differences.append(
            f"physics_device: master {master_device!r} != replay {plant_device!r} "
            "and the replay did not declare a cross-device replay"
        )

    master_physx, plant_physx = physx_profile(master_header), physx_profile(plant_header)
    declared = {"master": master_physx, "replay": plant_physx}
    if master_physx != plant_physx and plant_header.get("physx_override") != declared:
        differences.append(
            f"physx: master {master_physx!r} != replay {plant_physx!r} and the replay did not declare a PhysX override"
        )
    differences.extend(physx_application_problems(plant_header))
    return differences


def _cmd_env(args: argparse.Namespace) -> int:
    header, _ = rbylog.read_header_and_raw_body(args.master)
    try:
        settings = replay_env(header)
    except ConfigError as exc:
        print(f"replay_config: {exc}", file=sys.stderr)
        return 4
    for name, value in settings.items():
        print(f"{name}={value}")
    return 0


def _cmd_physx(args: argparse.Namespace) -> int:
    header, _ = rbylog.read_header_and_raw_body(args.master)
    print(json.dumps(physx_profile(header), sort_keys=True))
    return 0


def _cmd_check(args: argparse.Namespace) -> int:
    master_header, _ = rbylog.read_header_and_raw_body(args.master)
    plant_header, _ = rbylog.read_header_and_raw_body(args.plant)
    master_sha256 = hashlib.sha256(Path(args.master).read_bytes()).hexdigest()
    differences = config_differences(
        master_header, master_sha256, plant_header, allow_plant_change=args.allow_plant_change
    )
    for line in differences:
        print(f"replay_config: {line}", file=sys.stderr)
    if differences:
        return 4
    changes = plant_changes(master_header, plant_header) if args.allow_plant_change else []
    for line in changes:
        print(f"replay_config: plant change (allowed): {line}", file=sys.stderr)
    print("replay_config: the replay plant ran with the master's configuration"
          + (f" and {len(changes)} allowed plant changes" if changes else ""))
    return 0


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = p.add_subparsers(dest="command", required=True)
    env = sub.add_parser("env", help="print the master's simulator settings as NAME=value lines")
    env.add_argument("master")
    env.set_defaults(func=_cmd_env)
    physx = sub.add_parser("physx", help="print the master's PhysX profile as JSON")
    physx.add_argument("master")
    physx.set_defaults(func=_cmd_physx)
    check = sub.add_parser("check", help="compare a replay plant log's configuration with its master")
    check.add_argument("master")
    check.add_argument("plant")
    check.add_argument("--allow-plant-change", action="store_true",
                       help="accept another image, sources, assets, codec or versions and list them (P1/P3 replays)")
    check.set_defaults(func=_cmd_check)
    args = p.parse_args(argv)
    try:
        return args.func(args)
    except (OSError, rbylog.RbylogError) as exc:
        print(f"replay_config: {exc}", file=sys.stderr)
        return 3


if __name__ == "__main__":
    sys.exit(main())
