# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Where a host-side gripper client sends commands: the defaults, a session's ``ready.json``, or explicit values."""
from __future__ import annotations

import os
from collections.abc import Mapping
from dataclasses import dataclass, replace
from pathlib import Path

from rby1_sim.common import session_files
from rby1_sim.common.constants import GRIPPER_CMD_PORT, GRIPPER_HOST, GRIPPER_STATE_PORT
from rby1_sim.common.errors import ConfigError, MismatchError


@dataclass(frozen=True)
class GripperEndpoint:
    """The plant's gripper command address and the host port a pre-P3.12 plant sends state to."""

    host: str = GRIPPER_HOST
    cmd_port: int = GRIPPER_CMD_PORT
    state_port: int = GRIPPER_STATE_PORT

    @classmethod
    def from_ready(cls, document: Mapping[str, object], origin: str = "ready.json") -> GripperEndpoint:
        """The ``gripper`` part of a ``rby1.sim.ready`` document; ConfigError without a gripper bridge."""
        if document.get("format") != session_files.READY_FORMAT:
            raise ConfigError(f"{origin} is not a {session_files.READY_FORMAT} document")
        _require_readable_version(document.get("format_version"), origin)
        gripper = document.get("gripper")
        if not isinstance(gripper, Mapping):
            raise ConfigError(f"{origin}: the session runs without the gripper bridge (start it with --gripper)")
        try:
            host, _, port = str(gripper["cmd"]).rpartition(":")
            return cls(host=host, cmd_port=int(port), state_port=int(gripper["state_port"]))
        except (KeyError, TypeError, ValueError):
            raise ConfigError(f"{origin}: invalid gripper entry {dict(gripper)!r}") from None

    @classmethod
    def from_ready_file(cls, path: os.PathLike | str) -> GripperEndpoint:
        path = Path(path)
        document = session_files.read_ready(path)
        if document is None:
            raise ConfigError(f"{path} does not exist or is not complete: is the session running and ready?")
        return cls.from_ready(document, str(path))

    @classmethod
    def for_session(cls, session: str, environ: Mapping[str, str] | None = None) -> GripperEndpoint:
        """The endpoint of a running ``rby1-sim run --session NAME`` (``default`` without --session)."""
        environ = os.environ if environ is None else environ
        return cls.from_ready_file(session_files.ready_file(environ, session))

    def with_overrides(self, host: str | None = None, cmd_port: int | None = None,
                       state_port: int | None = None) -> GripperEndpoint:
        """This endpoint with the values a caller gave explicitly (None keeps the value)."""
        changes = {key: value for key, value in (("host", host), ("cmd_port", cmd_port), ("state_port", state_port))
                   if value is not None}
        return replace(self, **changes)


def _require_readable_version(version: object, origin: str) -> None:
    # DEC-20: a major mismatch is refused (exit 4); a newer minor only adds fields, which this reader ignores.
    expected = session_files.READY_FORMAT_VERSION
    major = str(version).partition(".")[0]
    if major != expected.partition(".")[0]:
        raise MismatchError(f"{origin} is {session_files.READY_FORMAT} {version}, but this rby1_sim reads "
                            f"{expected}; use the rby1-sim release that started the session")
