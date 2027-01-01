# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""``docker exec CONTAINER rby1-reset``: put the robot and the world of a running simulator back to the start.

The same steps as ``rby1-sim reset``, taken inside the container: ask the plant through its reset marker, wait until
it has linked with Core again, then power the robot on (rby1_sim.isaac.session_power). Exit codes (DEC-08): 0 done and
no fault left, 3 no simulator to reset, 5 it did not come back or a fault is left.
"""
from __future__ import annotations

import argparse
import os
import sys
import time
from collections.abc import Callable, Mapping, Sequence
from pathlib import Path

from rby1_sim.common.errors import ConfigError, ExitCode, PeerLostError, exit_on_sim_error
from rby1_sim.common.link_status import STATUS_FILE_VARIABLE, LinkPhase, LinkStatus, read_status
from rby1_sim.isaac.session_power import finish_session_reset

_LOG = "[rby1-reset]"
DEFAULT_TIMEOUT_S = 120.0
POLL_S = 0.1


def request_reset(status_file: Path, timeout_s: float, *, clock: Callable[[], float] = time.monotonic,
                  sleep: Callable[[float], None] = time.sleep) -> tuple[LinkStatus, LinkStatus]:
    """Ask the plant for a world reset and wait for its new link; the status before and after."""
    before = read_status(status_file)
    if before is None or before.phase is not LinkPhase.LINKED:
        state = "has not started" if before is None else f"is {before.phase.value}"
        raise ConfigError(f"no simulator to reset: its link to rby1 core {state}. Wait for the 'ready' line in "
                          "docker logs")
    try:
        Path(before.reset_marker).touch()
    except OSError as error:
        raise ConfigError(f"cannot write the reset marker: {error}") from error
    print(f"{_LOG} reset requested; the simulator powers the robot off and resets the world", flush=True)
    if not before.headless:
        print(f"{_LOG} an Isaac Sim window holds the world paused after the reset: press Play", flush=True)
    deadline = clock() + timeout_s
    while clock() < deadline:
        # Linked and a new epoch: the epoch alone grows when the plant starts to ask Core for the new link.
        status = read_status(status_file)
        if status is not None and status.phase is LinkPhase.CLOSED:
            raise PeerLostError("the simulator ended during the reset")
        if status is not None and status.phase is LinkPhase.LINKED and status.epoch > before.epoch:
            return before, status
        sleep(POLL_S)
    raise PeerLostError(f"the simulator did not link with rby1 core again within {timeout_s:g} s")


def describe_power(power: Mapping[str, object], power_on: bool) -> list[str]:
    lines = [f"ERROR: {power['error']}"] if power.get("error") else []
    after = power.get("after") or {}
    for joint, bits in sorted((after.get("trips") or {}).items()):
        lines.append(f"{joint}: protection latch {'/'.join(bits)} still set")
    if power.get("fault") and after.get("control_manager"):
        lines.append(f"control manager {after['control_manager']}"
                     + ("" if power_on else "; run rby1-reset without --no-power-on to clear a fault"))
    return lines


def main(argv: Sequence[str] | None = None, environ: Mapping[str, str] | None = None) -> int:
    environ = os.environ if environ is None else environ
    parser = argparse.ArgumentParser(prog="rby1-reset", description="Reset the robot and the world of this simulator")
    parser.add_argument("--no-power-on", dest="power_on", action="store_false",
                        help="leave the robot powered off after the reset")
    parser.add_argument("--timeout", type=float, default=DEFAULT_TIMEOUT_S, metavar="SECONDS",
                        help="how long the simulator may take (default %(default)g)")
    args = parser.parse_args(argv)
    with exit_on_sim_error(_LOG):
        status_file = environ.get(STATUS_FILE_VARIABLE)
        if not status_file:
            raise ConfigError("this is not the container of a simulator")
        before, after = request_reset(Path(status_file), args.timeout)
    power = finish_session_reset(environ.get("ROBOT_MODEL_NAME", "").lower(), environ.get("ROBOT_MODEL_VERSION", ""),
                                 args.power_on)
    for line in describe_power(power, args.power_on):
        print(f"{_LOG} {line}", file=sys.stderr, flush=True)
    if power.get("fault") or power.get("error"):
        return int(ExitCode.PEER_LOST)
    next_step = "servo on" if args.power_on else "power on, servo on"
    print(f"{_LOG} done (epoch {before.epoch} -> {after.epoch}): {next_step} and enable the control manager to move "
          "again", flush=True)
    return int(ExitCode.OK)


if __name__ == "__main__":
    sys.exit(main())
