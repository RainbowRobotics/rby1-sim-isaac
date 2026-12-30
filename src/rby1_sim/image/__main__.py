# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""``python -m rby1_sim.image``: build an engine image locally, or check an image against the pins.

    python -m rby1_sim.image build --model m_v1.3 --core-image rby1-sim:0.13.0-m_v1.3 [--tag T] [--check]
    python -m rby1_sim.image build --engine mujoco --model m_v1.3 --core-image rby1-sim:0.13.0-m_v1.3
    python -m rby1_sim.image verify --model m_v1.3 [--image REF] [--allow-mismatch]
    python -m rby1_sim.image verify --model m_v1.3 --image REF --built   # a local build, without release pins
    python -m rby1_sim.image verify --engine mujoco --model m_v1.3 --image REF --built

Exit codes (DEC-08): 0 ok, 2 usage, 3 Docker, git or release.toml problem, 4 the image does not match.
"""
from __future__ import annotations

import argparse
import dataclasses
import sys
from pathlib import Path

from rby1_sim import release as release_pins
from rby1_sim.common.errors import MismatchError, UsageError, exit_on_sim_error
from rby1_sim.common.paths import SRC_DIR
from rby1_sim.image import build as image_build
from rby1_sim.image import labels as L
from rby1_sim.image.docker import DockerCommandLine
from rby1_sim.image.verify import enforce, verify_built_image, verify_pinned_image
from rby1_sim.models.registry import ModelId, parse_model


def _pinned_image(release: release_pins.Release, model: ModelId) -> release_pins.PinnedImage:
    for image in release.images:
        if (image.robot, image.version) == (model.robot, model.version):
            return image
    pinned = ", ".join(image.key for image in release.images)
    raise MismatchError(f"release.toml pins no Isaac image for {model.display_name} (pinned: {pinned})")


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="python -m rby1_sim.image", description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--root", type=Path, default=Path(SRC_DIR).parent, help="checkout with release.toml")
    commands = parser.add_subparsers(dest="command", required=True)

    engines = tuple(image_build.ENGINE_RECIPES)
    build = commands.add_parser("build", help="build an engine image on a Core image (local only)")
    build.add_argument("--engine", choices=engines, default=L.ISAAC_ENGINE,
                       help="isaac (docker/isaac.Dockerfile, default) or mujoco (docker/mujoco.Dockerfile)")
    build.add_argument("--model", required=True, help="robot model, e.g. m_v1.3 or a_v1.2")
    build.add_argument("--core-image", required=True, help="Core image rby1-sim of that model (tag or digest)")
    build.add_argument("--tag", help=f"image name (default {image_build.LOCAL_REPOSITORY}:<core>-<robot>_v<version>-"
                                     f"isaac<version>, {image_build.MUJOCO_LOCAL_REPOSITORY}:<core>-<robot>_v<version> "
                                     "for mujoco)")
    build.add_argument("--allow-dirty", action="store_true",
                       help="build the work tree with its changes (default: the committed tree of HEAD)")
    build.add_argument("--check", action="store_true", help="only run docker buildx build --check")
    build.add_argument("--platform", default="linux/amd64", help="target platform (default linux/amd64)")
    build.add_argument("--work-dir", type=Path,
                       help="where the committed tree is exported for the build (default: the system temp dir)")
    build.add_argument("buildx_args", nargs="*", metavar="-- ARGS", help="extra docker buildx build arguments")

    verify = commands.add_parser("verify", help="check an image's labels and build_info.json against release.toml")
    verify.add_argument("--engine", choices=engines, default=L.ISAAC_ENGINE,
                        help="the engine the image is for (default isaac); release.toml pins Isaac images only")
    verify.add_argument("--model", required=True, help="robot model, e.g. m_v1.3")
    verify.add_argument("--image", help="image to check (default: the one release.toml pins, by digest)")
    verify.add_argument("--built", action="store_true",
                        help="a local build: check that its labels describe its Core, not the release pins")
    verify.add_argument("--allow-mismatch", action="store_true", help="report problems as warnings (developers)")
    return parser


def main(argv: list[str] | None = None) -> int:
    args = _parser().parse_args(argv)
    images = DockerCommandLine()
    with exit_on_sim_error("[image]"):
        model = parse_model(args.model)
        if args.command == "build":
            release = release_pins.load(args.root)
            source = image_build.source_tree(args.root)
            plan = image_build.plan_build(release, model, args.core_image, images, source, args.tag,
                                          args.buildx_args, engine=args.engine)
            plan = dataclasses.replace(plan, platform=args.platform)
            image_build.run_build(plan, images, allow_dirty=args.allow_dirty, check_only=args.check,
                                  work_dir=args.work_dir)
            if not args.check:
                print(f"image={plan.tag}")
            return 0
        if args.built:
            if not args.image:
                raise UsageError("--built checks a local build: name it with --image")
            report = verify_built_image(args.image, model, images, args.engine)
        elif args.engine != L.ISAAC_ENGINE:
            raise MismatchError(f"release.toml pins no {args.engine} images yet: check a local build with --built")
        else:
            release = release_pins.load(args.root)
            report = verify_pinned_image(release, _pinned_image(release, model), images, args.image)
        enforce(report, allow_mismatch=args.allow_mismatch)
        print(f"[image] {report.reference}: {'ok' if report.ok else 'started with --allow-mismatch'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
