# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""``docker exec CONTAINER rby1-reset``: put the robot and the world of a running simulator back to the start.

The same steps as ``rby1-sim reset``, taken inside the container: ask the plant through its reset marker, wait until
it has linked with Core again, then power the robot on (rby1_sim.isaac.session_power). Exit codes (DEC-08): 0 done and
no fault left, 3 no simulator to reset, 5 it did not come back or a fault is left.
"""
from __future__ import annotations

import argparse
import contextlib
import os
import sys
import time
from collections.abc import Callable, Iterator, Mapping, Sequence
from pathlib import Path

from rby1_sim.common.errors import ConfigError, ExitCode, PeerLostError, exit_on_sim_error
from rby1_sim.common.link_status import (
    IMAGE_STATUS_FILE,
    STATUS_FILE_VARIABLE,
    LinkPhase,
    LinkStatus,
    read_status,
)
from rby1_sim.isaac.session_power import finish_session_reset

_LOG = "[rby1-reset]"
DEFAULT_TIMEOUT_S = 120.0
POLL_S = 0.1


@contextlib.contextmanager
def only_one(lock: Path, timeout_s: float, *, clock: Callable[[], float] = time.monotonic,
             sleep: Callable[[float], None] = time.sleep) -> Iterator[None]:
    """One rby1-reset at a time in this container. A `docker exec` whose client is gone goes on in the container, so a
    second call waits for the first instead of taking its new link for its own."""
    import fcntl  # Linux, where the images run; the tests load this module elsewhere too

    with lock.open("w") as stream:
        deadline = clock() + timeout_s
        said = False
        while True:
            try:
                fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
                break
            except BlockingIOError:
                if not said:
                    print(f"{_LOG} another reset is running; waiting for it", flush=True)
                    said = True
                if clock() >= deadline:
                    raise PeerLostError(f"another rby1-reset still runs after {timeout_s:g} s") from None
                sleep(POLL_S)
        yield


def request_reset(status_file: Path, timeout_s: float, *, clock: Callable[[], float] = time.monotonic,
                  sleep: Callable[[float], None] = time.sleep) -> tuple[LinkStatus, LinkStatus]:
    """Ask the plant for a world reset and wait for the new link it ends with; the status before and after."""
    before = read_status(status_file)
    if before is None or before.phase is not LinkPhase.LINKED:
        state = "has not started" if before is None else f"is {before.phase.value}"
        raise ConfigError(f"no simulator to reset: its link to rby1 core {state}. Wait for the 'ready' line in "
                          "docker logs")
    marker = Path(before.reset_marker)
    try:
        marker.touch()
    except OSError as error:
        raise ConfigError(f"cannot write the reset marker: {error}") from error
    print(f"{_LOG} reset requested; the simulator powers the robot off and resets the world", flush=True)
    if not before.headless:
        print(f"{_LOG} an Isaac Sim window holds the world paused after the reset: press Play", flush=True)
    deadline = clock() + timeout_s
    epoch = before.epoch
    while clock() < deadline:
        # Linked and a new epoch: the epoch alone grows when the plant starts to ask Core for the new link. And newer
        # than the last one seen with the marker still there, which a reset from elsewhere (Backspace) may have made.
        status = read_status(status_file)
        if status is not None and status.phase is LinkPhase.CLOSED:
            raise PeerLostError("the simulator ended during the reset")
        if marker.exists():
            epoch = epoch if status is None else status.epoch
        elif status is not None and status.phase is LinkPhase.LINKED and status.epoch > epoch:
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
        path = Path(environ.get(STATUS_FILE_VARIABLE, IMAGE_STATUS_FILE))
        if not path.parent.is_dir():
            raise ConfigError("no simulator to reset: none has started in this container")
        with only_one(path.with_name("reset.lock"), args.timeout):
            before, after = request_reset(path, args.timeout)
            power = finish_session_reset(environ.get("ROBOT_MODEL_NAME", "").lower(),
                                         environ.get("ROBOT_MODEL_VERSION", ""), args.power_on)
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
