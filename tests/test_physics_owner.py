# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The physics owner thread (P5.01) on a scripted plant: pass order, pause and FAULT holds, the FIFO opt-in that
warns instead of failing, the garbage collector switched off only while it runs, statistics and errors."""
from __future__ import annotations

import gc
import threading
import weakref

import pytest

from rby1_sim.common.errors import ConfigError, PeerLostError
from rby1_sim.common.physics_owner import THREAD_NAME, OwnerSettings, PhysicsOwner


class ScriptedPlant:
    """Plays a script of passes: 'step', 'pause' or 'fault'; cancels the owner when it runs out."""

    def __init__(self, script, owner_ref, clock=None):
        self.script = list(script)
        self.owner_ref = owner_ref
        self.calls: list[tuple] = []
        self.gc_enabled_in_step: list[bool] = []
        self.clock = clock
        self._current = None

    def _next(self) -> str:
        if self._current is None:
            if not self.script:
                self.owner_ref[0].stop(0)  # sets the cancel flag; the loop ends after this pass
                self._current = "pause"
            else:
                self._current = self.script.pop(0)
        return self._current

    def playing(self) -> bool:
        return self._next() != "pause"

    def hold(self) -> None:
        self.calls.append(("hold",))
        self._current = None

    def prepare(self) -> bool:
        return self._next() != "fault"

    def hold_fault(self) -> None:
        self.calls.append(("hold_fault",))
        self._current = None

    def step(self) -> None:
        self.calls.append(("step", threading.current_thread().name))
        self.gc_enabled_in_step.append(gc.isenabled())
        if self.clock is not None:
            self.clock.advance(300_000)  # 0.3 ms of work

    def publish(self, sequence: int, completed_ns: int) -> None:
        self.calls.append(("publish", sequence, completed_ns))
        self._current = None


class FakeClock:
    def __init__(self) -> None:
        self.now = 1_000_000_000

    def __call__(self) -> int:
        return self.now

    def advance(self, ns: int) -> None:
        self.now += ns


class NoPacing:
    def __init__(self, clock: FakeClock | None = None) -> None:
        self.waits = self.resets = 0
        self.clock = clock

    def wait(self) -> None:
        self.waits += 1
        if self.clock is not None:
            self.clock.advance(1_700_000)  # the rest of the 2 ms period

    def reset(self) -> None:
        self.resets += 1


def _owner(script, settings=OwnerSettings(period_s=0.002), **kwargs):
    ref: list[PhysicsOwner] = []
    clock = kwargs.pop("clock", None)
    plant = ScriptedPlant(script, ref, clock)
    owner = PhysicsOwner(plant, settings, read_scheduler=lambda: {"policy": "SCHED_OTHER", "priority": 0},
                         pacer=kwargs.pop("pacer", NoPacing(clock)), clock_ns=clock or FakeClock(), **kwargs)
    ref.append(owner)
    return owner, plant


def test_steps_publish_in_order_and_holds_restart_the_period() -> None:
    clock = FakeClock()
    pacer = NoPacing(clock)
    owner, plant = _owner(["step", "step", "pause", "step", "fault", "step"], clock=clock, pacer=pacer)
    owner.run()
    assert owner.error is None
    kinds = [call[0] for call in plant.calls]
    assert kinds == ["step", "publish", "step", "publish", "hold", "step", "publish", "hold_fault", "step",
                     "publish", "hold"]
    assert [call[1] for call in plant.calls if call[0] == "publish"] == [1, 2, 3, 4]
    stats = owner.stats.document()
    assert stats["steps"] == 4
    # Only the second step has a previous step in the same run: pause and FAULT restart the period.
    assert stats["period"]["count"] == 1
    assert stats["period"]["max_ms"] == pytest.approx(2.0)
    assert stats["work"]["max_ms"] == pytest.approx(0.3)
    assert pacer.waits == 4 and pacer.resets == 3


def test_without_realtime_the_owner_does_not_pace() -> None:
    pacer = NoPacing()
    owner, _ = _owner(["step", "step"], settings=OwnerSettings(period_s=0.002, realtime=False), pacer=pacer)
    owner.run()
    assert pacer.waits == 0


def test_the_thread_turns_the_collector_off_while_it_runs_and_back_on_after() -> None:
    assert gc.isenabled()
    owner, plant = _owner(["step", "step"])
    owner.start()
    owner.join(5.0)
    assert not owner.is_alive() and owner.error is None
    assert plant.gc_enabled_in_step == [False, False]
    assert {call[1] for call in plant.calls if call[0] == "step"} == {THREAD_NAME}
    assert gc.isenabled()
    assert PhysicsOwner.collect_garbage() >= 0.0
    gc.unfreeze()


def test_each_epoch_starts_after_a_full_collection_and_its_freeze_is_undone_at_stop() -> None:
    """Cyclic garbage of an epoch is not frozen for the process's life: collected before the next owner starts."""
    gc.unfreeze()
    clock = FakeClock()
    owner, _ = _owner(["step", "step", "step"], clock=clock)

    class Cycle:
        pass

    garbage = Cycle()
    garbage.me = garbage
    alive = weakref.ref(garbage)
    del garbage
    owner.start()
    owner.join(5.0)
    assert owner.full_collect_s >= 0.0
    assert alive() is None  # collected before the freeze, not frozen with the live objects
    assert gc.get_freeze_count() > 0  # the thread froze what was left
    assert owner.stop(1.0)
    assert gc.get_freeze_count() == 0
    # The reset gap needs the first and last step of each owner (the main thread measures across owners).
    assert 0 < owner.first_step_ns < owner.last_step_ns


def test_fifo_is_requested_only_on_opt_in_and_a_refusal_warns_and_continues() -> None:
    warnings: list[str] = []
    requested: list[int] = []

    def refuse(priority: int) -> dict:
        requested.append(priority)
        raise ConfigError("Cannot apply SCHED_FIFO priority 30 (Operation not permitted)")

    owner, plant = _owner(["step"], settings=OwnerSettings(period_s=0.002, fifo_priority=30), apply_scheduler=refuse,
                          warn=warnings.append)
    owner.run()
    assert requested == [30]
    assert owner.error is None and [c[0] for c in plant.calls][:2] == ["step", "publish"]
    assert owner.scheduling == {"policy": "SCHED_OTHER", "priority": 0}
    assert warnings and "normal scheduler" in warnings[0] and "Operation not permitted" in warnings[0]

    granted = []
    owner, _ = _owner(["step"], settings=OwnerSettings(period_s=0.002, fifo_priority=10),
                      apply_scheduler=lambda p: granted.append(p) or {"policy": "SCHED_FIFO", "priority": p})
    owner.run()
    assert granted == [10] and owner.scheduling == {"policy": "SCHED_FIFO", "priority": 10}

    untouched = []
    owner, _ = _owner(["step"], apply_scheduler=untouched.append)
    owner.run()
    assert untouched == []


def test_an_error_in_a_step_ends_the_thread_and_is_kept_for_the_main_thread() -> None:
    owner, plant = _owner(["step"])

    def lost() -> None:
        raise PeerLostError("rby1 core is gone")

    plant.step = lost
    owner.start()
    owner.join(5.0)
    assert isinstance(owner.error, PeerLostError)
    assert gc.isenabled()
    gc.unfreeze()


def test_an_owner_runs_one_epoch_and_settings_are_checked() -> None:
    owner, _ = _owner(["step"])
    owner.start()
    owner.join(5.0)
    with pytest.raises(RuntimeError):
        owner.start()
    assert owner.stop(1.0)
    gc.unfreeze()
    with pytest.raises(ValueError):
        OwnerSettings(period_s=0.0)
    with pytest.raises(ValueError):
        OwnerSettings(period_s=0.002, fifo_priority=100)
