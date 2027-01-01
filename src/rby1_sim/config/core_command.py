# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""How rby1 Core (``app_main``) is started next to a plant: the one place that spells its command line.

Three starters use it: ``rby1-sim run`` (``docker exec``, rby1_sim.cli.isolation), the supervisor of an engine
image started with plain ``docker run`` (rby1_sim.container.supervisor, which gets the arguments from the plant),
and the pip path (rby1_sim.isaac_pip.plan).
"""
from __future__ import annotations

import math
import os
from collections.abc import Mapping
from pathlib import Path
from typing import TYPE_CHECKING

from rby1_sim.common.errors import ConfigError
from rby1_sim.common.link_status import (
    STATUS_FILE_VARIABLE,
    LinkPhase,
    LinkStatus,
    LinkStatusFile,
    is_supervised,
    status_file_from_environ,
)
from rby1_sim.config import schema

if TYPE_CHECKING:
    from rby1_sim.models.control import EffectiveControl

# The ports of Core inside an engine image's container: its defaults (Core's app_options.h). Nothing starts it there
# with others, so the plant must use these.
SDK_PORT = 50051
STATE_PORT = 5005
CMD_PORT = 5006
# Settings of the plant that address Core or the plant itself inside the container's private network namespace.
CONTAINER_ENDPOINTS: Mapping[str, object] = {
    "link.state_port": STATE_PORT,
    "link.cmd_port": CMD_PORT,
    "core.grpc_address": f"127.0.0.1:{SDK_PORT}",
}
# Core's T_PLANT_LOST in isaac torque mode (app_main isaac --lockstep-timeout-ms, default 10000). At the default
# core.reset_settle_s it leaves the rest of it to the world reset; a longer settle raises it by as much, so the world
# reset keeps that allowance. The plant keeps Core's link paused through the settle (CoreLink.wait_paused), which
# Core honours however long; the raised limit is the fallback Core documents for a PAUSE that never arrives.
PLANT_LOST_DEFAULT_MS = 10_000


def plant_lost_timeout_ms(reset_settle_s: float) -> int | None:
    """Core's ``--lockstep-timeout-ms`` for a plant that settles ``reset_settle_s`` after a Core reset, None to keep
    Core's default (no longer settle than the default): see PLANT_LOST_DEFAULT_MS."""
    longer_settle_s = reset_settle_s - schema.KEY_BY_NAME["core.reset_settle_s"].default
    if longer_settle_s <= 0.0:
        return None
    return PLANT_LOST_DEFAULT_MS + math.ceil(round(longer_settle_s * 1000.0, 3))  # no 1 ms from float error


def core_arguments(*, plant_protocol: str | None = "torque", reset_settle_s: float | None = None,
                   control_json: str | None = None) -> list[str]:
    """Arguments of ``app_main`` for a plant in the same network namespace.

    ``plant_protocol`` None keeps Core's default (auto). ``reset_settle_s`` is the plant's core.reset_settle_s, None
    when it does not settle. ``control_json`` is a file Core can read, None for the one of its own install.
    """
    args = ["isaac", "--headless"]
    if plant_protocol is not None:
        args += ["--plant-protocol", plant_protocol]
    timeout_ms = None if reset_settle_s is None else plant_lost_timeout_ms(reset_settle_s)
    if timeout_ms is not None:
        args += ["--lockstep-timeout-ms", str(timeout_ms)]
    if control_json is not None:
        args += ["--control-json", control_json]
    return args


def require_container_endpoints(settings: Mapping[str, object], state_host: str) -> None:
    """Refuse plant settings that point past the Core an engine image starts beside the plant (ConfigError, exit 3).

    Such a plant would wait for Core without limit, with nothing in the log that says why.
    """
    wrong = [f"{name} = {settings[name]} (this image's Core uses {value})"
             for name, value in CONTAINER_ENDPOINTS.items() if name in settings and settings[name] != value]
    if state_host not in ("127.0.0.1", "localhost"):
        wrong.append(f"the state address {state_host} (this image's Core listens on 127.0.0.1)")
    if wrong:
        raise ConfigError("the image starts rby1 core beside the simulator, in one container: remove "
                          + "; ".join(wrong) + ". To publish the SDK elsewhere, change docker run -p; to use a core "
                          "of your own, set RBY1_SIM_CORE=external")


def link_status_file(environ: Mapping[str, str], *, control: EffectiveControl, work_dir: Path, reset_settle_s: float,
                     reset_marker: Path, headless: bool, endpoints: Mapping[str, object],
                     state_host: str) -> LinkStatusFile | None:
    """The status file of a plant in an engine image, with the arguments its Core needs; None anywhere else.

    Under the image's supervisor it first refuses settings that would leave the plant waiting for a Core that runs
    beside it. ``control`` names Core's control JSON also without overrides, so that both read the same file.
    """
    if is_supervised(environ):
        require_container_endpoints(endpoints, state_host)
    if STATUS_FILE_VARIABLE not in environ:
        return None
    # Absolute: Core runs in its own directory, where a path relative to the plant's would name another file.
    document = os.path.abspath(control.core_arguments(work_dir)[1])
    return status_file_from_environ(environ, LinkStatus(
        LinkPhase.WAITING, core_args=tuple(core_arguments(reset_settle_s=reset_settle_s, control_json=document)),
        reset_marker=str(reset_marker), headless=headless))
