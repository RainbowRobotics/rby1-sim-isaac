# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""INT/TERM as a stop request with a bounded close (wave 8): the flag, the code, the deadline, a second signal."""
from __future__ import annotations

import os
import signal
import threading

import pytest

from rby1_sim.common.stop_request import CLOSE_DEADLINE_S, StopRequest


class Exits:
    def __init__(self):
        self.codes: list[int] = []
        self.called = threading.Event()

    def __call__(self, code: int) -> None:
        self.codes.append(code)
        self.called.set()


def test_the_first_signal_only_asks_and_names_its_code() -> None:
    exits, lines = Exits(), []
    stop = StopRequest(60.0, hard_exit=exits, log=lines.append)
    assert not stop.requested and stop.exit_code is None
    stop.handle(signal.SIGTERM)
    try:
        assert stop.requested and stop.exit_code == 143 and stop.signal_name == "SIGTERM"
        assert exits.codes == [] and "SIGTERM: stopping" in lines[0]
    finally:
        stop.cancel()


def test_the_deadline_ends_a_close_path_that_hangs() -> None:
    exits = Exits()
    stop = StopRequest(0.05, hard_exit=exits, log=lambda _: None)
    stop.handle(signal.SIGINT)
    assert exits.called.wait(5.0)
    assert exits.codes == [130]


def test_a_second_signal_exits_at_once_with_its_own_code() -> None:
    exits = Exits()
    stop = StopRequest(60.0, hard_exit=exits, log=lambda _: None)
    stop.handle(signal.SIGINT)
    stop.handle(signal.SIGTERM)
    stop.cancel()
    assert exits.codes == [143]


def test_a_cancelled_deadline_does_not_exit() -> None:
    exits = Exits()
    stop = StopRequest(0.05, hard_exit=exits, log=lambda _: None)
    stop.handle(signal.SIGTERM)
    stop.cancel()
    assert not exits.called.wait(0.3)


def test_the_deadline_leaves_time_before_docker_kills_the_container() -> None:
    from rby1_sim.cli.isolation import STOP_TIMEOUT_S

    assert 5.0 < CLOSE_DEADLINE_S < STOP_TIMEOUT_S


@pytest.mark.skipif(not hasattr(signal, "SIGTERM") or os.name != "posix", reason="POSIX signals")
def test_a_real_signal_reaches_the_installed_handler() -> None:
    exits = Exits()
    stop = StopRequest(60.0, hard_exit=exits, log=lambda _: None)
    previous = stop.install()
    try:
        os.kill(os.getpid(), signal.SIGTERM)
        # Python runs the handler in the main thread at the next bytecode boundary.
        for _ in range(1000):
            if stop.requested:
                break
        assert stop.requested and stop.exit_code == 143
    finally:
        stop.cancel()
        StopRequest.restore(previous)
    assert signal.getsignal(signal.SIGTERM) is previous[signal.SIGTERM]
