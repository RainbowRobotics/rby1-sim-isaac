# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The in-memory host of the ``rby1-sim`` tests: environment, platform, streams and docker."""
from __future__ import annotations

import io
import json
from collections.abc import Callable, Sequence
from dataclasses import dataclass, field
from pathlib import Path

from rby1_sim import release
from rby1_sim.cli import docker, launch_scripts
from rby1_sim.cli.main import Context, main
from rby1_sim.common.errors import ConfigError

FIXTURES = Path(__file__).parent / "fixtures"
RELEASE_TEXT = (FIXTURES / "release.toml").read_text(encoding="utf-8")
# The same pins with a Core that reads control JSON (DEC-05: newer than 0.12.0).
NEW_CORE_RELEASE_TEXT = RELEASE_TEXT.replace('version = "0.12.0"', 'version = "0.13.0"', 1)


@dataclass
class FakeDocker:
    """Records the docker command lines instead of running them."""

    code: int = 0
    missing: bool = False
    calls: list[list[str]] = field(default_factory=list)

    def __call__(self, argv: Sequence[str]) -> int:
        if self.missing:
            raise FileNotFoundError(argv[0])
        self.calls.append(list(argv))
        return self.code


def _no_real_docker(argv, *_):
    raise AssertionError(f"a CLI test reached the real docker: {list(argv)}")


class NoLocalImages:
    """The image check's docker on a host without the image: what a test sees unless it sets ``Host.images``."""

    def inspect(self, reference: str) -> dict:
        raise ConfigError(f"image {reference} is not on this host; pull or build it first")

    def read_file(self, reference: str, path: str) -> bytes | None:
        return None


@dataclass
class Result:
    code: int
    stdout: str
    stderr: str

    def json(self) -> dict:
        return json.loads(self.stdout)


@dataclass
class Host:
    tmp_path: Path
    environ: dict[str, str]
    platform: str = "linux"
    release_text: str = RELEASE_TEXT
    docker: FakeDocker = field(default_factory=FakeDocker)
    # The image check's view of docker (rby1_sim.image.docker.DockerImages); a test never reaches the real one.
    images: object = field(default_factory=NoLocalImages)
    # status/stop/reset's host (rby1_sim.cli.sessions.OpsHost) and doctor's (rby1_sim.cli.doctor.DoctorHost).
    ops: object | None = None
    doctor_host: object | None = None

    def run(self, *argv: str) -> Result:
        return self._invoke(main, argv)

    def run_script(self, *argv: str) -> Result:
        """``docker/<argv[0]>`` with the rest as its arguments (rby1_sim.cli.launch_scripts)."""
        return self._invoke(launch_scripts.main, argv)

    def _invoke(self, entry: Callable[[Sequence[str], Context], int], argv: Sequence[str]) -> Result:
        stdout, stderr = io.StringIO(), io.StringIO()
        context = Context(
            environ=self.environ,
            platform=self.platform,
            stdout=stdout,
            stderr=stderr,
            load_release=lambda: release.parse(self.release_text, "release.toml"),
            docker=docker.DockerCli(run=self.docker, capture=_no_real_docker, spawner=_no_real_docker,
                                    tied_spawner=_no_real_docker),
            images=self.images,
            ops=self.ops,
            doctor_host=self.doctor_host,
        )
        try:
            code = entry(list(argv), context)
        except SystemExit as stop:  # argparse: usage errors (2), --help and --version (0)
            code = stop.code if isinstance(stop.code, int) else 0
        return Result(code, stdout.getvalue(), stderr.getvalue())

    def profile(self, name: str, text: str) -> str:
        """A profile file in the working directory, named relative so that snapshots hold no tmp path."""
        (self.tmp_path / name).write_text(text, encoding="utf-8")
        return name
