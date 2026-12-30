# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""``python -m rby1_sim.isaac_pip``: the experimental Isaac Sim pip path (P5.07, docs/isaac-pip.md).

    python -m rby1_sim.isaac_pip plan --core-image rby1-sim:<version>-m_v1.3        # what run would start, as JSON
    python -m rby1_sim.isaac_pip link-check --core-image rby1-sim:<version>-m_v1.3  # the link without Isaac Sim
    python -m rby1_sim.isaac_pip run --core-image rby1-sim:<version>-m_v1.3 --headless [--accept-nvidia-eula]
    python -m rby1_sim.isaac_pip stop                                                # what a killed run left

The Core image must speak plant protocol v1 in torque mode (a P2 Core or newer); the 0.12.0 images stop with exit 4.
"""
from __future__ import annotations

import argparse
import json
import sys
from collections.abc import Sequence

from rby1_sim.cli import host
from rby1_sim.cli.docker import DockerCli, last_line
from rby1_sim.common.errors import ConfigError, MismatchError, exit_on_sim_error
from rby1_sim.config import flags
from rby1_sim.isaac_pip import launcher, preflight
from rby1_sim.isaac_pip.plan import (
    DEFAULT_CMD_PORT,
    DEFAULT_SDK_PORT,
    DEFAULT_SESSION,
    DEFAULT_STATE_PORT,
    CoreImage,
    PipSession,
    pip_state_dir,
    split_plant_args,
)

PROG = "python -m rby1_sim.isaac_pip"
_LOG = "[rby1-sim pip]"


def build_parser() -> argparse.ArgumentParser:
    parser = flags.strict_parser("Experimental: Isaac Sim from pip on this host, rby1 Core in a container (P5.07). "
                                 "Arguments after -- go to the plant unchanged.")
    parser.prog = PROG
    commands = parser.add_subparsers(dest="command", required=True, metavar="COMMAND")
    session_commands = {
        "plan": "print what run would start, as JSON, and start nothing",
        "run": "start Core and the Isaac Sim plant; stay in the foreground until either ends",
        "link-check": "start Core and an engine-less plant for --duration-s; report the link's step rate",
    }
    for name, text in session_commands.items():
        command = commands.add_parser(name, help=text, description=text, allow_abbrev=False)
        _add_session_flags(command)
        if name == "run":
            command.add_argument("--headless", action="store_true", help="no window (default: a window on DISPLAY)")
            command.add_argument("--physics-thread", action="store_true",
                                 help="experimental (P5.01): step physics in its own 2 ms thread")
            command.add_argument("--accept-nvidia-eula", action="store_true",
                                 help="accept the NVIDIA Omniverse License Agreement and store that (once)")
            command.add_argument("--privacy-consent", action="store_true",
                                 help="opt in to NVIDIA's anonymous usage data collection for this run (off by "
                                      "default; PRIVACY_CONSENT in the environment is not consent)")
        if name in ("run", "link-check"):
            command.add_argument("--ready-timeout", type=float, default=launcher.DEFAULT_READY_TIMEOUT_S,
                                 metavar="SECONDS", help="how long the session may take to get ready (default "
                                                         "%(default)g: a first start fetches Kit extensions)")
        if name == "link-check":
            command.add_argument("--duration-s", type=float, default=60.0, metavar="SECONDS",
                                 help="lockstep time to measure (default %(default)g)")
    stop = commands.add_parser("stop", help="remove what a run of the session left: plant, Core, network, locks",
                               allow_abbrev=False)
    stop.add_argument("--session", default=DEFAULT_SESSION)
    return parser


def _add_session_flags(parser: argparse.ArgumentParser) -> None:
    parser.add_argument("--core-image", required=True, metavar="REF",
                        help="a local Core image (rby1-sim:<version>-<model>); its labels select the robot")
    parser.add_argument("--session", default=DEFAULT_SESSION, help="session name (default %(default)s)")
    parser.add_argument("--sdk-port", type=int, default=DEFAULT_SDK_PORT, help="host gRPC port (default %(default)s)")
    parser.add_argument("--state-port", type=int, default=DEFAULT_STATE_PORT,
                        help="UDP port Core receives plant state on, in its container (default %(default)s)")
    parser.add_argument("--cmd-port", type=int, default=DEFAULT_CMD_PORT,
                        help="UDP port the plant receives commands on, at the bridge gateway (default %(default)s)")


def main(argv: Sequence[str] | None = None, docker: DockerCli | None = None,
         machine: launcher.Machine | None = None) -> int:
    own, plant_args = split_plant_args(list(sys.argv[1:] if argv is None else argv))
    args = build_parser().parse_args(own)
    docker = docker or DockerCli()
    machine = machine or launcher.Machine()
    say = _say
    if args.command == "stop":
        return launcher.remove_session(args.session, pip_state_dir(machine.environ, args.session), docker, machine,
                                       say)

    image = _inspect_core_image(docker, args.core_image)
    run = args.command == "run"
    if plant_args and not run:
        raise ConfigError(f"plant arguments after -- need run, not {args.command}")
    session = PipSession(args.session, image, pip_state_dir(machine.environ, args.session),
                         sdk_port=args.sdk_port, state_port=args.state_port, cmd_port=args.cmd_port,
                         headless=getattr(args, "headless", True), physics_thread=getattr(args, "physics_thread", False),
                         plant_extra_args=plant_args)
    if args.command == "plan":
        print(json.dumps(session.document(machine.python), indent=1))
        return 0

    preflight.check_host()
    if run:
        preflight.check_isaacsim()
        preflight.require_consent(args.accept_nvidia_eula, host.consent_file(machine.environ), machine.environ, say)
        for notice in preflight.usage_data_notices(machine.environ, args.privacy_consent):
            say(notice)
        plant = launcher.PlantKind.ISAAC
        plant_env = preflight.plant_environment(machine.environ, privacy_consent=args.privacy_consent)
    else:
        plant, plant_env = launcher.PlantKind.LINK_PROBE, dict(machine.environ)
    runner = launcher.PipSessionRunner(session, plant, docker, machine, plant_env=plant_env,
                                       ready_timeout_s=args.ready_timeout,
                                       probe_duration_s=getattr(args, "duration_s", 60.0))
    return runner.run()


def _inspect_core_image(docker: DockerCli, ref: str) -> CoreImage:
    result = docker.call("image", "inspect", ref)
    if result.returncode != 0:
        raise ConfigError(f"no local image {ref}: {last_line(result)}. Build a Core image with Core's simulator "
                          "image recipe, or pull one")
    documents = json.loads(result.stdout or "[]")
    if not documents:
        raise MismatchError(f"docker image inspect {ref} returned nothing")
    return CoreImage.from_inspect(ref, documents[0])


def _say(text: str) -> None:
    print(f"{_LOG} {text}", file=sys.stderr, flush=True)


def console_main() -> None:
    with exit_on_sim_error(_LOG):
        sys.exit(main())


if __name__ == "__main__":
    console_main()
