# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""What the image checks and the local build ask of Docker, through the ``docker`` command line.

:class:`DockerImages` is the seam the checks depend on (dependency inversion): the tests give them a fake built
from ``docker image inspect`` JSON, the host gets :class:`DockerCommandLine`.
"""
from __future__ import annotations

import io
import json
import subprocess
import tarfile
from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass
from pathlib import PurePosixPath
from typing import Protocol

from rby1_sim.common.errors import ConfigError

Runner = Callable[[Sequence[str]], subprocess.CompletedProcess]


class DockerImages(Protocol):
    def inspect(self, reference: str) -> Mapping:
        """``docker image inspect`` of a local image: one object (``Id``, ``RepoDigests``, ``Config.Labels`` ...)."""

    def read_file(self, reference: str, path: str) -> bytes | None:
        """A file of the image's file system, or None when the image has no such file. Runs nothing in the image."""


def _run_captured(argv: Sequence[str]) -> subprocess.CompletedProcess:
    return subprocess.run(list(argv), capture_output=True, check=False)


@dataclass(frozen=True)
class DockerCommandLine:
    executable: str = "docker"
    run: Runner = _run_captured

    def _call(self, *args: str) -> subprocess.CompletedProcess:
        try:
            return self.run([self.executable, *args])
        except FileNotFoundError:
            raise ConfigError(f"'{self.executable}' not found on PATH; install Docker and try again") from None

    def inspect(self, reference: str) -> Mapping:
        result = self._call("image", "inspect", "--format", "{{json .}}", reference)
        if result.returncode != 0:
            raise ConfigError(f"image {reference} is not on this host ({_stderr(result)}); pull or build it first")
        try:
            document = json.loads(result.stdout)
        except json.JSONDecodeError as error:
            raise ConfigError(f"docker image inspect {reference} printed no JSON object: {error}") from None
        if not isinstance(document, Mapping):
            raise ConfigError(f"docker image inspect {reference} printed no JSON object")
        return document

    def read_file(self, reference: str, path: str) -> bytes | None:
        # A created container is never started: the file is read without running the image's entry point or GPU.
        created = self._call("create", "--pull", "never", "--network", "none", reference)
        if created.returncode != 0:
            raise ConfigError(f"docker create {reference} failed ({_stderr(created)})")
        container = created.stdout.decode().strip()
        try:
            copied = self._call("cp", f"{container}:{path}", "-")
            if copied.returncode != 0:
                return None
            return _single_file_of_tar(copied.stdout, PurePosixPath(path).name)
        finally:
            self._call("rm", "-f", container)


def _single_file_of_tar(archive: bytes, name: str) -> bytes | None:
    """``docker cp CONTAINER:FILE -`` writes a tar archive holding the one file."""
    with tarfile.open(fileobj=io.BytesIO(archive)) as tar:
        member = next((m for m in tar.getmembers() if m.isfile() and PurePosixPath(m.name).name == name), None)
        if member is None:
            return None
        extracted = tar.extractfile(member)
        return extracted.read() if extracted is not None else None


def _stderr(result: subprocess.CompletedProcess) -> str:
    text = result.stderr.decode(errors="replace").strip() if isinstance(result.stderr, bytes) else str(result.stderr)
    return text.splitlines()[-1] if text else f"exit {result.returncode}"


def labels_of(inspect: Mapping) -> dict[str, str]:
    config = inspect.get("Config") or {}
    labels = config.get("Labels") if isinstance(config, Mapping) else None
    return dict(labels) if isinstance(labels, Mapping) else {}


def digests_of(inspect: Mapping) -> set[str]:
    """Digests an image answers to: its repository digests and, in the containerd image store, its ID."""
    digests = {entry.rsplit("@", 1)[1] for entry in inspect.get("RepoDigests") or () if "@" in entry}
    image_id = inspect.get("Id")
    if isinstance(image_id, str) and image_id.startswith("sha256:"):
        digests.add(image_id)
    return digests
