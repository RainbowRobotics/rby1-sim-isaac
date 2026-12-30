#!/usr/bin/env python3
# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Three-plant SIL comparison (P4.07): the same scenarios on Core sim mode, the MuJoCo plant and Isaac Sim.

    three_plant.py run --model m_v1.3 --mujoco-image IMAGE [--isaac-image IMAGE --accept-nvidia-eula] \\
        [--plants a,b[,c]] [--ports 50656,50657,50658] --out DIR
    three_plant.py compare --out DIR          # judge the records of an earlier run again

Plants (tools/sil/README.md): a = ``app_main sim`` from the MuJoCo engine image, b = ``rby1-sim run --engine
mujoco``, c = ``rby1-sim run --engine isaac`` (GPU; a manual run, the formal Isaac reference is P3.16). Each plant
runs twice, one at a time: the gravity run (holds, body and head friction 0) and the trajectory run (steps, chirp,
impedance hold, the image's control JSON). The client is this process, through ``127.0.0.1:<port>`` only.

Writes ``DIR/records/<plant>-<run>.{npz,json}``, ``DIR/logs/``, ``DIR/summary.json`` and ``DIR/report.txt``.
``run`` refuses an output directory that already holds records. Exit codes (DEC-08): 0 every gate passed, 4 a gate
failed or no gated check ran, 3 environment (Docker, port, image, used output directory), 5 a plant was lost or
refused a scenario, 70 internal.
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import time
import traceback
from collections.abc import Sequence
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # tools/: the sil package

from rby1_sim.common.errors import ConfigError, ExitCode, PeerLostError, exit_on_sim_error  # noqa: E402
from rby1_sim.models import registry  # noqa: E402
from sil import compare, plants, scenarios  # noqa: E402
from sil.drive import RunRecord, SilDriveError, SilDriver  # noqa: E402

_LOG = "[sil]"
DEFAULT_PORTS = (50656, 50657, 50658)  # this harness's DEC-18 block
TOLERANCES = Path(__file__).resolve().parent / "tolerances.toml"
CONTROL_LABEL = "com.rainbow-robotics.rby1.control.sha256"
DESCRIPTIONS = {
    "a": "Core sim mode (built-in MuJoCo, internal lockstep)",
    "b": "Python MuJoCo plant + Core isaac torque mode",
    "c": "Isaac Sim plant + Core isaac torque mode",
}


def log(message: str) -> None:
    print(f"{_LOG} {message}", flush=True)


def image_file(docker: plants.Docker, image: str, path: str) -> str:
    """A file of an image, read without network (the control JSON the plants run with)."""
    return docker("run", "--rm", "--network", "none", "--entrypoint", "cat", image, path).stdout


def image_label(docker: plants.Docker, image: str, label: str) -> str:
    result = docker("image", "inspect", "--format", f'{{{{ index .Config.Labels "{label}" }}}}', image, check=False)
    if result.returncode != 0:
        raise ConfigError(f"image {image} is not on this host (docker image inspect failed)")
    return result.stdout.strip()


def make_plant(key: str, run: str, args: argparse.Namespace, port: int,
               joint_names: Sequence[str]) -> tuple[plants.Plant, bool]:
    """The plant and whether its gravity run is frictionless (the Isaac plant cannot take the physics override)."""
    log_dir = args.out / "logs" / f"{key}-{run}"
    description = DESCRIPTIONS[key]
    if key == "a":
        spec = plants.PlantSpec(key, description, args.mujoco_image, port,
                                control_overrides=(scenarios.control_override(run, joint_names),))
        return plants.CoreSimPlant(spec, log_dir, docker=args.docker), True
    if key == "b":
        spec = plants.PlantSpec(key, description, args.mujoco_image, port,
                                control_overrides=(scenarios.control_override(run, joint_names),))
        engine, frictionless = "mujoco", True
    else:
        spec = plants.PlantSpec(key, description, args.isaac_image, port,
                                core_overrides=(scenarios.control_override(run, joint_names, plant_side=False),))
        engine, frictionless = "isaac", False
    plant = plants.SessionPlant(spec, log_dir, engine=engine, model=args.model, ready_timeout_s=args.ready_timeout,
                                accept_nvidia_eula=args.accept_nvidia_eula, session=f"sil-{key}")
    return plant, frictionless


def run_plant(key: str, run: str, args: argparse.Namespace, port: int, joint_names: Sequence[str]) -> RunRecord:
    import rby1_sdk as sdk

    plant, frictionless = make_plant(key, run, args, port, joint_names)
    started = time.monotonic()
    log(f"plant {key} ({DESCRIPTIONS[key]}), {run} run, 127.0.0.1:{port}")
    driver = None
    try:
        endpoint = plant.start()
        driver = SilDriver(sdk, endpoint, registry.model_config(args.model_id).base_model,
                           connect_timeout_s=args.ready_timeout)
        driver.bring_up()
        record = driver.run(key, run, scenarios.DEFAULT_CATALOG,
                            info={"plant": DESCRIPTIONS[key], "image": plant.spec.image, "port": port,
                                  "control_overrides": list(plant.spec.control_overrides),
                                  "core_overrides": list(plant.spec.core_overrides),
                                  "friction_removed": run == scenarios.GRAVITY_RUN and frictionless,
                                  "load_average": os.getloadavg()})
        if not plant.alive():
            raise PeerLostError(f"plant {key} stopped during its {run} run")
    except SilDriveError as error:
        raise PeerLostError(f"plant {key}, {run} run: {error}") from None
    finally:
        if driver is not None:
            driver.close()
        stopped = plant.stop()
        log(f"plant {key} {run} run done in {time.monotonic() - started:.0f} s; stop: {json.dumps(stopped)}")
    record.info["stop"] = stopped
    record.save(args.out / "records")
    return record


def judge(out: Path, tolerances_path: Path, friction_source: dict) -> dict:
    tolerances = compare.Tolerances.load(tolerances_path)
    friction = compare.joint_friction_from_control(friction_source)
    records: dict[str, dict[str, RunRecord]] = {run: {} for run in scenarios.RUNS}
    for meta in sorted((out / "records").glob("*.json")):
        record = RunRecord.load(meta.with_suffix(""))
        records[record.run][record.plant] = record
    checks = []
    if len(records[scenarios.GRAVITY_RUN]) >= 1:
        checks += compare.gravity_checks(records[scenarios.GRAVITY_RUN], tolerances.gravity_max_abs_nm,
                                         tolerances.gravity_max_base_tilt_rad, friction)
    if len(records[scenarios.TRAJECTORY_RUN]) >= 2:
        checks += compare.trajectory_checks(records[scenarios.TRAJECTORY_RUN], tolerances, friction)
    summary = compare.summarize(checks)
    summary["plants"] = {run: sorted(plants_of_run) for run, plants_of_run in records.items()}
    summary["load_average"] = {f"{record.plant}-{record.run}": record.info.get("load_average")
                               for run in records.values() for record in run.values()}
    summary["all_checks"] = [check.document() for check in checks]
    (out / "summary.json").write_text(json.dumps(summary, indent=1) + "\n", encoding="utf-8")
    table = compare.format_table(summary)
    (out / "report.txt").write_text(table + "\n", encoding="utf-8")
    print(table, flush=True)
    return summary


def command_run(args: argparse.Namespace) -> int:
    keys = args.plants
    if "c" in keys and not args.isaac_image:
        raise ConfigError("plant c needs --isaac-image (an Isaac engine image with plant protocol v1)")
    records_dir = args.out / "records"
    # judge() reads every record of the directory: records of an earlier run (other code, image or plants) would be
    # judged with this one's as if they belonged together.
    if records_dir.is_dir() and any(records_dir.iterdir()):
        raise ConfigError(f"{records_dir} already holds records of an earlier run; give run a new --out directory "
                          "(compare judges an existing one again)")
    ports = dict(zip("abc", args.ports))
    control_path = f"{plants.CORE_APP_DIR}/sim/control/{args.model_id.robot}_{args.model_id.version}.json"
    control_text = image_file(args.docker, args.mujoco_image, control_path)
    control = json.loads(control_text)
    if "c" in keys:
        digests = {image: image_label(args.docker, image, CONTROL_LABEL)
                   for image in (args.mujoco_image, args.isaac_image)}
        if len(set(digests.values())) != 1:
            log(f"WARNING: the images carry different control JSON digests {digests}; friction terms use the "
                "MuJoCo image's")
    args.out.mkdir(parents=True, exist_ok=True)
    (args.out / "control.json").write_text(control_text, encoding="utf-8")
    for key in keys:
        for run in args.runs:
            run_plant(key, run, args, ports[key], control["joint_order"])
    summary = judge(args.out, args.tolerances, control)
    return ExitCode.OK if summary["pass"] else ExitCode.MISMATCH


def command_compare(args: argparse.Namespace) -> int:
    control = json.loads((args.out / "control.json").read_text(encoding="utf-8"))
    summary = judge(args.out, args.tolerances, control)
    return ExitCode.OK if summary["pass"] else ExitCode.MISMATCH


def _plants(text: str) -> list[str]:
    keys = [key.strip() for key in text.split(",") if key.strip()]
    if not keys or any(key not in DESCRIPTIONS for key in keys) or len(set(keys)) != len(keys):
        raise argparse.ArgumentTypeError(f"plants are a comma list of {', '.join(DESCRIPTIONS)}, not {text!r}")
    return keys


def _runs(text: str) -> list[str]:
    runs = [run.strip() for run in text.split(",") if run.strip()]
    if not runs or any(run not in scenarios.RUNS for run in runs):
        raise argparse.ArgumentTypeError(f"runs are a comma list of {', '.join(scenarios.RUNS)}, not {text!r}")
    return runs


def _ports(text: str) -> tuple[int, ...]:
    ports = tuple(int(part) for part in text.split(","))
    if len(ports) != 3 or any(not 1024 < port < 65536 for port in ports) or len(set(ports)) != 3:
        raise argparse.ArgumentTypeError("--ports takes three different TCP ports for a, b and c")
    return ports


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = parser.add_subparsers(dest="command", required=True)
    run = commands.add_parser("run", help="run the plants and judge them")
    run.add_argument("--model", default="m_v1.3", help="robot model (default m_v1.3, DEC-58)")
    run.add_argument("--mujoco-image", required=True, help="MuJoCo engine image (P4.05) with a real Core")
    run.add_argument("--isaac-image", help="Isaac engine image (plant c)")
    run.add_argument("--plants", type=_plants, default=["a", "b"], help="comma list of a, b, c (default a,b)")
    run.add_argument("--runs", type=_runs, default=list(scenarios.RUNS), help="default gravity,trajectory")
    run.add_argument("--ports", type=_ports, default=DEFAULT_PORTS,
                     help="host gRPC ports of a, b and c (default %(default)s)")
    run.add_argument("--accept-nvidia-eula", action="store_true", help="plant c: the NVIDIA license (DEC-45)")
    run.add_argument("--ready-timeout", type=float, default=900.0,
                     help="seconds a plant may take until Core answers (default 900; b and c: as rby1-sim run, which "
                          "waits longer while Isaac Sim compiles GPU code)")
    for sub in (run, commands.add_parser("compare", help="judge the records of an earlier run again")):
        sub.add_argument("--out", type=Path, required=True, help="output directory")
        sub.add_argument("--tolerances", type=Path, default=TOLERANCES, help="tolerance table (default: shipped)")
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    with exit_on_sim_error(_LOG):
        if args.command == "compare":
            return command_compare(args)
        args.model_id = registry.parse_model(args.model)
        args.docker = plants.Docker()
        return command_run(args)
    return ExitCode.INTERNAL


if __name__ == "__main__":
    try:
        sys.exit(main())
    except subprocess.SubprocessError as error:
        print(f"{_LOG} ERROR: {error}", file=sys.stderr)
        sys.exit(ExitCode.CONFIG)
    except Exception:  # noqa: BLE001 - DEC-08: an unexpected exception is an internal error, 70, not Python's 1
        traceback.print_exc()
        sys.exit(ExitCode.INTERNAL)
