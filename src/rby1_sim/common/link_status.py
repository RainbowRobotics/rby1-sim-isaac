# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The state of a plant's Core link as a file, for the other processes of its container (DEC-93).

The plant writes it; the image's supervisor (when to start Core, whether the simulator is ready), its HEALTHCHECK
(docker/common/healthcheck.sh) and ``rby1-reset`` read it. Internal to one image, whose writer and readers always
match: not a contract, and free to change.

Written only by a plant whose environment names the file. The entry points of the engine images set that for the plant
they start and not for the whole image: a second plant somebody starts with ``docker exec`` must not overwrite the
state of the first, and a plant on a host writes none. It changes when a link begins, stands or is closed, where physics holds anyway, never in the 2 ms loop.
"""
from __future__ import annotations

import enum
import json
import os
import sys
import tempfile
from collections.abc import Mapping
from dataclasses import asdict, dataclass, replace
from pathlib import Path

from rby1_sim.common.errors import ConfigError

STATUS_FILE_VARIABLE = "RBY1_LINK_STATUS_FILE"
# Where the entry points put it and everybody else looks (docker/*/entrypoint.sh, docker/common/healthcheck.sh).
IMAGE_STATUS_FILE = Path("/tmp/rby1-sim/link.json")
# Set by the supervisor for the plant it starts: it starts Core on this file alone, so a plant that cannot write it
# ends instead of waiting for a Core that never comes.
REQUIRED_VARIABLE = "RBY1_LINK_STATUS_REQUIRED"


class LinkPhase(str, enum.Enum):
    WAITING = "waiting"  # HELLO goes out, no Core has answered: the first link, a relink or a reset
    LINKED = "linked"
    CLOSED = "closed"  # the plant is ending; its exit code follows, for Isaac Sim about 10 s later


@dataclass(frozen=True)
class LinkStatus:
    phase: LinkPhase
    epoch: int = 0
    core_version: str = ""
    ever_linked: bool = False
    # What the plant knows and its container's other processes need: Core's arguments, where a reset is asked for,
    # and whether a window holds the world paused after one.
    core_args: tuple[str, ...] = ()
    reset_marker: str = ""
    headless: bool = True


def read_status(path: Path) -> LinkStatus | None:
    """The status, or None while there is none (the plant has not opened its link yet)."""
    try:
        document = json.loads(path.read_text(encoding="utf-8"))
        return LinkStatus(**{**document, "phase": LinkPhase(document["phase"]),
                             "core_args": tuple(document["core_args"])})
    except (OSError, ValueError, KeyError, TypeError):
        return None


class LinkStatusFile:
    """Publishes the plant's link state; its :meth:`publish` is the observer of a CoreLink."""

    def __init__(self, path: Path, about: LinkStatus, *, required: bool = False) -> None:
        """``about`` holds what does not change; a status left by an earlier run of the container is removed."""
        self.path = path
        self._status = about
        self._required = required
        self._failed = False
        self._guard(lambda: path.unlink(missing_ok=True))

    def publish(self, phase: LinkPhase, epoch: int, core_version: str) -> None:
        self._status = replace(self._status, phase=phase, epoch=epoch, core_version=core_version,
                               ever_linked=self._status.ever_linked or phase is LinkPhase.LINKED)
        if not self._failed:
            self._guard(self._write)

    def _write(self) -> None:
        self.path.parent.mkdir(parents=True, exist_ok=True)
        fd, temporary = tempfile.mkstemp(prefix=f".{self.path.name}.", dir=self.path.parent)
        try:
            with os.fdopen(fd, "w", encoding="utf-8") as stream:
                json.dump(asdict(self._status), stream)
            os.replace(temporary, self.path)
        except BaseException:
            Path(temporary).unlink(missing_ok=True)
            raise

    def _guard(self, action) -> None:
        try:
            action()
        except OSError as error:
            message = f"cannot write the link status {self.path}: {error}"
            if self._required and self._status.phase is not LinkPhase.CLOSED:  # an ending plant keeps its own code
                raise ConfigError(f"{message}; the image starts rby1 core when it reads it") from error
            self._failed = True
            print(f"[CoreLink] warning: {message}", file=sys.stderr, flush=True)


def status_file_from_environ(environ: Mapping[str, str], about: LinkStatus) -> LinkStatusFile | None:
    """The status file the environment asks for, None outside an engine image."""
    path = environ.get(STATUS_FILE_VARIABLE)
    return LinkStatusFile(Path(path), about, required=is_supervised(environ)) if path else None


def is_supervised(environ: Mapping[str, str]) -> bool:
    """Whether the image's supervisor started this plant and will start Core beside it."""
    return environ.get(REQUIRED_VARIABLE) == "1"
