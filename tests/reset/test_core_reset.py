# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The Core half of a reset with a fake client: order of the calls and every way out (P1.08)."""
from __future__ import annotations

import threading
from dataclasses import dataclass, field
from types import SimpleNamespace

import pytest

from rby1_sim.common.grpc_address import GrpcAddress
from rby1_sim.core.ownership import CoreIdentity, LocalCoreProbe
from rby1_sim.core.reset import (
    CONNECT_TIMEOUT_MS,
    MANAGER_IDLE_TIMEOUT_S,
    BackgroundCoreReset,
    CoreResetReport,
    CoreResetter,
    ResetOutcome,
)

ADDRESS = GrpcAddress("127.0.0.1", 50051)
MODEL_A = CoreIdentity("a", "1.2", 24)


class FakeClock:
    """Time that moves only when the resetter sleeps, so the Idle wait runs without waiting."""

    def __init__(self) -> None:
        self.now = 1000.0

    def __call__(self) -> float:
        return self.now

    def sleep(self, seconds: float) -> None:
        self.now += seconds


@dataclass
class FakeClient:
    """A Core control manager as the reset sees it.

    ``manager``: "Idle", "Enabled" or a fault. ``running``: a command runs. ``polls_to_stop``: state polls after
    cancel_control until the command has ended (None: it never ends, as when physics does not step).
    ``late_commands``: commands that arrive between a state poll and the disable, which Core then refuses.
    """

    connects: bool = True
    info: tuple[str, str, int] = ("A", "v1.2", 24)
    manager: str = "Enabled"
    running: bool = False
    polls_to_stop: int | None = 2
    late_commands: int = 0
    power_off_ok: bool = True
    raise_in: str | None = None
    calls: list[tuple] = field(default_factory=list)
    _cancel_requested: bool = False

    def _call(self, name, *args):
        self.calls.append((name, *args))
        if self.raise_in == name:
            raise RuntimeError(f"gRPC call failed in {name}")

    def connect(self, max_retries, timeout_ms):
        self._call("connect", max_retries, timeout_ms)
        return self.connects

    def get_robot_info(self):
        self._call("get_robot_info")
        name, version, dof = self.info
        return SimpleNamespace(robot_model_name=name, robot_model_version=version, degree_of_freedom=dof)

    def get_control_manager_state(self):
        self._call("get_control_manager_state")
        if self.running and self._cancel_requested and self.polls_to_stop is not None:
            self.polls_to_stop -= 1
            if self.polls_to_stop <= 0:
                self.running = self._cancel_requested = False
        return SimpleNamespace(state=SimpleNamespace(name=self.manager),
                               control_state=SimpleNamespace(name="Executing" if self.running else "Idle"))

    def cancel_control(self):
        self._call("cancel_control")
        self._cancel_requested = self.running
        return False  # rby1_sdk 0.10.2 can answer False although Core took it: the reset must not rely on it

    def disable_control_manager(self):
        self._call("disable_control_manager")
        if self.manager != "Enabled":
            return self.manager == "Idle"
        if self.late_commands:
            self.late_commands -= 1
            self.running, self.polls_to_stop = True, 1
            return False
        if self.running:
            return False
        self.manager = "Idle"
        return True

    def power_off(self, dev_name):
        self._call("power_off", dev_name)
        return self.power_off_ok

    def disconnect(self):
        self._call("disconnect")


class Probe(LocalCoreProbe):
    def __init__(self, reason: str | None = None) -> None:
        object.__setattr__(self, "reason", reason)
        object.__setattr__(self, "asked", [])

    def why_not_local(self, address):
        self.asked.append(address)
        return self.reason


def resetter(client: FakeClient, probe: Probe | None = None, allow_shared_host: bool = False,
             clock: FakeClock | None = None):
    created: list[str] = []
    clock = clock or FakeClock()

    def factory(address: str) -> FakeClient:
        created.append(address)
        return client

    return CoreResetter(ADDRESS, MODEL_A, factory, allow_shared_host=allow_shared_host, probe=probe or Probe(),
                        clock=clock, sleep=clock.sleep), created


def names(client: FakeClient) -> list[str]:
    return [call[0] for call in client.calls]


def test_own_core_is_disabled_then_powered_off_and_released() -> None:
    client = FakeClient()
    core, created = resetter(client)
    report = core.reset()
    assert report.outcome is ResetOutcome.RESET and report.core_was_reset and report.powered_off
    assert not report.is_warning
    assert created == ["127.0.0.1:50051"]
    assert client.calls == [("connect", 1, CONNECT_TIMEOUT_MS), ("get_robot_info",), ("get_control_manager_state",),
                            ("disable_control_manager",), ("power_off", ".*"), ("disconnect",)]
    assert report.detail == "Core at 127.0.0.1:50051 (Model A v1.2, 24 DoF): control manager disabled, power off"


def test_an_idle_manager_is_only_powered_off() -> None:
    client = FakeClient(manager="Idle")
    report = resetter(client)[0].reset()
    assert report.outcome is ResetOutcome.RESET and report.detail.endswith(": control manager idle, power off")
    assert names(client) == ["connect", "get_robot_info", "get_control_manager_state", "power_off", "disconnect"]


def test_a_running_command_is_cancelled_and_power_off_waits_for_idle() -> None:
    """The G8 case: a reset mid-motion. Core refuses to disable while a command runs, and a power-off of an
    enabled manager is a MajorFault, so the reset cancels, waits for no command, disables, then powers off."""
    client = FakeClient(running=True, polls_to_stop=3)
    report = resetter(client)[0].reset()
    assert report.outcome is ResetOutcome.RESET, report.detail
    assert report.detail.endswith(": running command cancelled, control manager disabled, power off")
    calls = names(client)
    assert calls.count("cancel_control") == 1
    assert calls.index("cancel_control") < calls.index("disable_control_manager") < calls.index("power_off")
    assert calls.count("disable_control_manager") == 1  # asked only once no command runs: no refusal in Core's log
    assert client.manager == "Idle"


def test_a_command_that_arrives_before_the_disable_is_cancelled_too() -> None:
    client = FakeClient(running=True, late_commands=1)
    report = resetter(client)[0].reset()
    assert report.outcome is ResetOutcome.RESET, report.detail
    assert names(client).count("cancel_control") == 2 and names(client).count("disable_control_manager") == 2


def test_a_command_that_never_ends_still_powers_off_and_says_core_will_fault() -> None:
    """Physics not stepping (a paused GUI): Core cannot wind the command down. The robot still goes off before the
    world jumps back, and the report says plainly that this faults Core and how to recover."""
    clock = FakeClock()
    start = clock.now
    client = FakeClient(running=True, polls_to_stop=None)
    report = resetter(client, clock=clock)[0].reset()
    assert report.outcome is ResetOutcome.RESET_WITH_FAULT
    assert report.is_warning and report.powered_off and not report.core_was_reset
    assert "control manager NOT disabled" in report.detail and "reset_fault_control_manager()" in report.detail
    assert f"{MANAGER_IDLE_TIMEOUT_S:g} s after cancel_control" in report.detail
    assert names(client)[-2:] == ["power_off", "disconnect"]
    assert "disable_control_manager" not in names(client)
    assert MANAGER_IDLE_TIMEOUT_S <= clock.now - start < MANAGER_IDLE_TIMEOUT_S + 0.1


@pytest.mark.parametrize("fault", ["MajorFault", "MinorFault"])
def test_a_manager_already_in_a_fault_is_powered_off_and_reported(fault) -> None:
    client = FakeClient(manager=fault)
    report = resetter(client)[0].reset()
    assert report.outcome is ResetOutcome.RESET_WITH_FAULT and f"it is in {fault}" in report.detail
    assert names(client) == ["connect", "get_robot_info", "get_control_manager_state", "power_off", "disconnect"]


def test_an_abandoned_reset_sends_nothing_more() -> None:
    client = FakeClient(running=True, polls_to_stop=None)
    asked = []

    def abandoned() -> bool:
        asked.append(True)
        return len(asked) > 2

    report = resetter(client)[0].reset(abandoned=abandoned)
    assert report.outcome is ResetOutcome.TIMED_OUT and not report.powered_off
    assert "power_off" not in names(client) and names(client)[-1] == "disconnect"


def test_connect_is_one_attempt_of_two_seconds() -> None:
    assert CONNECT_TIMEOUT_MS == 2000
    client = FakeClient()
    resetter(client)[0].reset()
    assert client.calls[0] == ("connect", 1, 2000)


def test_a_core_that_fails_the_address_check_gets_no_connection_at_all() -> None:
    client = FakeClient()
    core, created = resetter(client, Probe("2 of the 2 socket(s) listening on port 50051 belong to a process "
                                           "outside this container"))
    report = core.reset()
    assert report.outcome is ResetOutcome.NOT_OWNED and report.is_warning
    assert created == [] and client.calls == []
    assert "core.allow_shared_host" in report.detail and "outside this container" in report.detail


@pytest.mark.parametrize("info", [("M", "v1.2", 26), ("A", "v1.1", 24), ("A", "v1.2", 26), ("A", "", 24)])
def test_a_core_of_another_robot_is_left_as_it_is(info) -> None:
    client = FakeClient(info=info)
    report = resetter(client)[0].reset()
    assert report.outcome is ResetOutcome.OTHER_ROBOT
    assert "disable_control_manager" not in names(client) and "power_off" not in names(client)
    assert names(client)[-1] == "disconnect"


def test_allow_shared_host_skips_only_the_address_check() -> None:
    probe = Probe("not in a container")
    client = FakeClient(info=("M", "v1.2", 26))
    core, _ = resetter(client, probe, allow_shared_host=True)
    assert core.reset().outcome is ResetOutcome.OTHER_ROBOT  # identity still checked
    assert probe.asked == []
    client = FakeClient()
    assert resetter(client, probe, allow_shared_host=True)[0].reset().outcome is ResetOutcome.RESET


def test_no_core_answering_is_unreachable() -> None:
    client = FakeClient(connects=False)
    report = resetter(client)[0].reset()
    assert report.outcome is ResetOutcome.UNREACHABLE and "2 s" in report.detail
    assert names(client) == ["connect", "disconnect"]


@pytest.mark.parametrize("where", ["connect", "get_robot_info", "get_control_manager_state", "cancel_control",
                                   "disable_control_manager", "power_off"])
def test_a_failing_call_is_reported_and_the_client_released(where) -> None:
    client = FakeClient(running=True, raise_in=where)
    report = resetter(client)[0].reset()
    assert report.outcome is ResetOutcome.FAILED and f"gRPC call failed in {where}" in report.detail
    assert names(client)[-1] == "disconnect"


def test_a_refused_power_off_fails() -> None:
    report = resetter(FakeClient(power_off_ok=False))[0].reset()
    assert report.outcome is ResetOutcome.FAILED and "refused power_off" in report.detail


def test_a_factory_that_cannot_build_a_client_fails_without_raising() -> None:
    def factory(_address):
        raise ImportError("No module named 'rby1_sdk'")

    report = CoreResetter(ADDRESS, MODEL_A, factory, probe=Probe()).reset()
    assert report.outcome is ResetOutcome.FAILED and "rby1_sdk" in report.detail


class BlockingResetter:
    """A Core reset that ends only when the test says so, the way a lockstep Core ends one only as physics steps."""

    address = ADDRESS

    def __init__(self, report: CoreResetReport | None = None) -> None:
        self.release = threading.Event()
        self.report = report or CoreResetReport(ResetOutcome.RESET, "core reset")
        self.saw_abandoned: bool | None = None

    def reset(self, abandoned):
        self.release.wait(10)
        self.saw_abandoned = abandoned()
        return self.report


def test_the_background_reset_lets_the_caller_go_on_until_it_ends() -> None:
    core = BlockingResetter()
    job = BackgroundCoreReset(core)
    assert job.poll() is None  # the plant steps on meanwhile
    core.release.set()
    assert job.wait(5)
    assert job.poll() is core.report and core.saw_abandoned is False


def test_a_background_reset_past_its_bound_is_given_up_and_told_so() -> None:
    clock = FakeClock()
    core = BlockingResetter()
    job = BackgroundCoreReset(core, timeout_s=6.0, clock=clock)
    clock.now += 5.9
    assert job.poll() is None
    clock.now += 0.2
    report = job.poll()
    assert report.outcome is ResetOutcome.TIMED_OUT and report.is_warning and not report.powered_off
    assert "within 6 s" in report.detail
    core.release.set()
    assert job.wait(5) and core.saw_abandoned is True  # a late Core gets no power_off after the world reset


def test_a_background_reset_that_raises_is_reported_as_failed() -> None:
    class Raising(BlockingResetter):
        def reset(self, abandoned):
            raise RuntimeError("bug")

    job = BackgroundCoreReset(Raising())
    assert job.wait(5)
    report = job.poll()
    assert report.outcome is ResetOutcome.FAILED and "RuntimeError('bug')" in report.detail
