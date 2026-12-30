# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Pacing and the Linux-only scheduler of the plant loop (rby1_sim.common.loop_runtime, P4.03). No MuJoCo needed.

Ported from the release's ``tests/test_mujoco_scheduler.py`` (P4.10): FIFO applies to the calling thread only, and
a refused FIFO is an error, not a silent success. The release's third test (the simulator command line on FIFO)
needs a Core and is in test_ported_mujoco_rest.py. New: the guard off Linux and the pacer.
"""
from __future__ import annotations

import json
import resource
import subprocess
import sys

import pytest
from mujoco_fixtures import REPO_ROOT

from rby1_sim.common import loop_runtime
from rby1_sim.common.errors import ConfigError

SRC = REPO_ROOT / "src"


@pytest.mark.skipif(not loop_runtime.fifo_supported() or resource.getrlimit(resource.RLIMIT_RTPRIO)[0] < 10,
                    reason="needs Linux and an rtprio soft limit >= 10")
def test_fifo_changes_only_the_calling_thread() -> None:
    """Release ``test_fifo_only_changes_the_control_thread_after_workers_exist``."""
    code = """
import json, os, sys, threading
sys.path.insert(0, sys.argv[1])
from rby1_sim.common.loop_runtime import apply_fifo_scheduler
ready, stop = threading.Event(), threading.Event()
def worker():
    ready.set()
    stop.wait()
thread = threading.Thread(target=worker)
thread.start()
ready.wait()
try:
    result = apply_fifo_scheduler(10)
    assert os.sched_getscheduler(thread.native_id) == os.SCHED_OTHER
    print(json.dumps(result))
finally:
    os.sched_setscheduler(0, os.SCHED_OTHER, os.sched_param(0))
    stop.set()
    thread.join()
"""
    run = subprocess.run([sys.executable, "-B", "-c", code, str(SRC)], capture_output=True, text=True, timeout=10)
    assert run.returncode == 0, run.stderr
    assert json.loads(run.stdout) == {"policy": "SCHED_FIFO", "priority": 10}


@pytest.mark.skipif(not loop_runtime.fifo_supported(), reason="Linux only")
def test_a_refused_fifo_is_an_error_not_a_silent_success() -> None:
    """Release ``test_fifo_permission_failure_is_not_silently_reported_as_success``."""
    code = """
import resource, sys
resource.setrlimit(resource.RLIMIT_RTPRIO, (0, 0))
sys.path.insert(0, sys.argv[1])
from rby1_sim.common.loop_runtime import apply_fifo_scheduler
from rby1_sim.common.errors import ConfigError
try:
    apply_fifo_scheduler(10)
except ConfigError as error:
    print(error)
    raise SystemExit(int(error.exit_code))
"""
    run = subprocess.run([sys.executable, "-B", "-c", code, str(SRC)], capture_output=True, text=True, timeout=10)
    # A root process with CAP_SYS_NICE ignores RLIMIT_RTPRIO; then there is nothing to refuse.
    if run.returncode == 0:
        pytest.skip("this process may set SCHED_FIFO whatever its rtprio limit (CAP_SYS_NICE)")
    assert run.returncode == 3, run.stderr
    assert "Cannot apply SCHED_FIFO priority 10" in run.stdout


@pytest.mark.parametrize("platform", ["darwin", "win32"])
def test_fifo_off_linux_is_a_configuration_error(platform) -> None:
    assert not loop_runtime.fifo_supported(platform)
    with pytest.raises(ConfigError, match="Linux only") as raised:
        loop_runtime.apply_fifo_scheduler(10, platform=platform)
    assert raised.value.exit_code == 3


def test_a_fifo_priority_outside_1_to_99_is_refused() -> None:
    if not loop_runtime.fifo_supported():
        pytest.skip("Linux only")
    with pytest.raises(ConfigError, match="1 to 99"):
        loop_runtime.apply_fifo_scheduler(100)


class FakeClock:
    """A wall clock that only moves when the code under test sleeps or a test advances it."""

    def __init__(self) -> None:
        self.now = 100.0
        self.sleeps: list[float] = []

    def __call__(self) -> float:
        self.now += 1e-7  # a spin loop must terminate
        return self.now

    def sleep(self, seconds: float) -> None:
        self.sleeps.append(seconds)
        self.now += seconds


def test_the_pacer_waits_for_each_slot_on_an_absolute_schedule() -> None:
    clock = FakeClock()
    pacer = loop_runtime.RealtimePacer(0.002, clock=clock, sleep=clock.sleep)
    start = clock.now
    for _ in range(500):
        clock.now += 0.0005  # a step that takes 0.5 ms
        pacer.wait()
    assert clock.now - start == pytest.approx(1.0, abs=1e-3)
    assert pacer.restarts == 0


def test_the_pacer_catches_up_a_late_step_and_restarts_after_a_stall() -> None:
    clock = FakeClock()
    pacer = loop_runtime.RealtimePacer(0.002, clock=clock, sleep=clock.sleep)
    pacer.wait()
    clock.now += 0.010  # 10 ms late: the next steps run back to back until the schedule is met
    sleeps = len(clock.sleeps)
    for _ in range(4):
        pacer.wait()
    assert len(clock.sleeps) == sleeps
    clock.now += 1.0  # a stall far beyond MAX_PACING_LAG_S: start a new schedule instead of a burst
    pacer.wait()
    assert pacer.restarts == 1
    clock.now += 0.0005
    pacer.wait()
    assert clock.sleeps[-1] == pytest.approx(0.002 - 0.0005 - 0.0002, abs=1e-5)


def test_the_pacer_refuses_a_period_that_is_not_positive() -> None:
    with pytest.raises(ValueError):
        loop_runtime.RealtimePacer(0.0)
