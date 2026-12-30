# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Mock Core that replays a strict-start master log into a plant (P0.02).

For the k-th state the plant sends, it sends back the command the plant applied
at tick k of the master, byte for byte, and logs the state it received. It runs
inside the harness container (``docker exec``), so the UDP ports it binds are the
container's, never the host's. Run the plant with ``--strict-start`` and
``RBY1_REALTIME=0``: the plant then steps only when a command arrives, and the
replay is independent of wall time.

Exit codes (DEC-08): 0 done, 2 usage, 3 cannot read the master or bind,
4 master unusable (not strict-start, incomplete, a tick without a command),
5 the plant stopped sending states.
"""
from __future__ import annotations

import argparse
import hashlib
import socket
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import rbylog  # noqa: E402
from rbylog import Direction  # noqa: E402

MARKER = "[p0-replay]"


class MasterError(Exception):
    """The master log cannot drive a lockstep replay."""


def load_master(path: Path) -> tuple[dict, list[bytes], list[bytes]]:
    """States and applied commands of the master window, both in tick order."""
    log = rbylog.read(path)
    header = log.header
    if not header.get("strict_start"):
        raise MasterError("the master was not recorded with --strict-start; its start is not lockstep")
    if not header.get("complete"):
        raise MasterError("the master window is incomplete")
    records = list(log.records())
    states = {r.tick: r.payload for r in records if r.direction == Direction.STATE}
    if not states:
        raise MasterError("the master holds no state")
    first = min(states)
    ticks = range(first, first + len(states))
    if sorted(states) != list(ticks):
        raise MasterError("the master state ticks are not contiguous")
    applied = rbylog.applied_commands(records)
    missing = [tick for tick in ticks if tick not in applied]
    if missing:
        raise MasterError(f"{len(missing)} master ticks have no applied command (first: {missing[0]})")
    return header, [states[t] for t in ticks], [applied[t] for t in ticks]


def replay(
    sock: socket.socket,
    plant_addr: tuple[str, int],
    commands: list[bytes],
    writer: rbylog.RbylogWriter,
    start_timeout: float,
    step_timeout: float,
) -> list[bytes]:
    """Answer each new state with the next master command; return the states received, in order."""
    received: list[bytes] = []
    previous: bytes | None = None
    buffer = bytearray(65536)
    while len(received) < len(commands):
        sock.settimeout(start_timeout if not received else step_timeout)
        try:
            size = sock.recv_into(buffer)
        except TimeoutError as exc:
            raise TimeoutError(f"no state from the plant after {len(received)} ticks") from exc
        ns = time.monotonic_ns()
        datagram = bytes(buffer[:size])
        tick = len(received)
        # A strict-start plant resends its held state until a command arrives; an identical datagram is that resend.
        if datagram == previous:
            writer.append(Direction.STATE_RESEND, tick - 1, ns, datagram)
            continue
        writer.append(Direction.STATE, tick, ns, datagram)
        sock.sendto(commands[tick], plant_addr)
        writer.append(Direction.COMMAND, tick, time.monotonic_ns(), commands[tick])
        received.append(datagram)
        previous = datagram
    return received


def first_difference(a: list[bytes], b: list[bytes]) -> int | None:
    return next((i for i, (x, y) in enumerate(zip(a, b)) if x != y), None)


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--master", required=True, help="strict-start master log (uncompressed if no zstd here)")
    p.add_argument("--out", required=True, help="replay log to write")
    p.add_argument("--bind", default="127.0.0.1", help="state receive address (default: %(default)s)")
    p.add_argument("--state-port", type=int, default=5005, help="state receive port (default: %(default)s)")
    p.add_argument("--plant-host", default="127.0.0.1", help="command destination (default: %(default)s)")
    p.add_argument("--cmd-port", type=int, default=5006, help="command destination port (default: %(default)s)")
    p.add_argument("--start-timeout", type=float, default=60.0, help="wait for the first state [s]")
    p.add_argument("--step-timeout", type=float, default=10.0, help="wait for each later state [s]")
    args = p.parse_args(argv)

    master_path = Path(args.master)
    try:
        header, master_states, commands = load_master(master_path)
    except MasterError as exc:
        print(f"{MARKER} master unusable: {exc}", file=sys.stderr, flush=True)
        return 4
    except (OSError, rbylog.RbylogError) as exc:
        print(f"{MARKER} cannot read the master: {exc}", file=sys.stderr, flush=True)
        return 3

    master_sha256 = hashlib.sha256(master_path.read_bytes()).hexdigest()
    writer = rbylog.RbylogWriter(
        rbylog.base_header(
            "replay-core",
            master_sha256=master_sha256,
            model=header.get("model"),
            dof=header.get("dof"),
            dt=header.get("dt"),
            strict_start=True,
            ticks_requested=len(commands),
            window_start_tick=0,
        )
    )
    try:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.bind((args.bind, args.state_port))
    except OSError as exc:
        print(f"{MARKER} cannot bind {args.bind}:{args.state_port}: {exc}", file=sys.stderr, flush=True)
        return 3
    print(f"{MARKER} replaying {len(commands)} ticks from {master_path.name}", flush=True)
    try:
        received = replay(
            sock, (args.plant_host, args.cmd_port), commands, writer, args.start_timeout, args.step_timeout
        )
    except TimeoutError as exc:
        writer.header["complete"] = False
        writer.write(args.out)
        print(f"{MARKER} plant lost: {exc}", file=sys.stderr, flush=True)
        return 5
    finally:
        sock.close()

    identical = sum(a == b for a, b in zip(received, master_states))
    writer.header.update(complete=True, identical_states=identical)
    writer.write(args.out)
    diff = first_difference(received, master_states)
    print(
        f"{MARKER} complete states={len(received)} master_states={len(master_states)} "
        f"identical={identical} first_difference_tick={diff}",
        flush=True,
    )
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except SystemExit:
        raise
    except Exception as exc:  # DEC-08: an unexpected failure is an internal error
        import traceback

        traceback.print_exc()
        print(f"replay_core: internal error: {exc!r}", file=sys.stderr)
        sys.exit(70)
