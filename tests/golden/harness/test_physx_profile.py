# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The P0.07 PhysX profile of record_entry.py and its replay_config check, against Isaac-free stand-ins."""
from __future__ import annotations

import hashlib
import json
import signal
import sys
import types

import pytest

import rbylog
import record_entry
import replay_config
from conftest import FAKE_APP

_FAKE_MODULES = ("rby1_udp_bridge", "udp_protocol", "gripper_servers", "simulation")
L2 = {"enhanced_determinism": True, "num_threads": 4}


class _Settings:
    def __init__(self, events: list) -> None:
        self.values: dict[str, int] = {record_entry.NUM_THREADS_SETTING: 8}
        self.events = events

    def set_int(self, key: str, value: int) -> None:
        self.events.append(("set_int", key, value))
        self.values[key] = value

    def get_as_int(self, key: str) -> int:
        return self.values[key]


class _Attr:
    def __init__(self, store: dict) -> None:
        self.store = store

    def Set(self, value) -> None:  # noqa: N802 (USD API name)
        self.store["enhanced"] = value

    def Get(self):  # noqa: N802
        return self.store.get("enhanced", False)


@pytest.fixture
def isaac_stubs(monkeypatch):
    """isaacsim, isaacsim.core.api, carb.settings and pxr.PhysxSchema, recording the order of the calls."""
    events: list = []
    settings = _Settings(events)
    scene_store: dict = {}

    class SimulationApp:
        def __init__(self, config=None) -> None:
            events.append(("app", config))

    class PhysicsContext:
        def get_current_physics_scene_prim(self):
            return "/physicsScene"

    class World:
        def __init__(self, physics_dt=None, sim_params=None, **kwargs) -> None:
            events.append(("world", physics_dt, sim_params))

        def get_physics_context(self):
            return PhysicsContext()

    class PhysxSceneAPI:
        def __init__(self, prim) -> None:
            self.prim = prim

        @classmethod
        def Apply(cls, prim):  # noqa: N802
            return cls(prim)

        def CreateEnableEnhancedDeterminismAttr(self):  # noqa: N802
            events.append(("enhanced_determinism", self.prim))
            return _Attr(scene_store)

        def GetEnableEnhancedDeterminismAttr(self):  # noqa: N802
            return _Attr(scene_store)

    isaacsim = types.ModuleType("isaacsim")
    isaacsim.SimulationApp = SimulationApp
    core = types.ModuleType("isaacsim.core")
    core_api = types.ModuleType("isaacsim.core.api")
    core_api.World = World
    carb = types.ModuleType("carb")
    carb_settings = types.ModuleType("carb.settings")
    carb_settings.get_settings = lambda: settings
    carb.settings = carb_settings
    pxr = types.ModuleType("pxr")
    pxr.PhysxSchema = types.SimpleNamespace(PhysxSceneAPI=PhysxSceneAPI)
    for name, module in {"isaacsim": isaacsim, "isaacsim.core": core, "isaacsim.core.api": core_api,
                         "carb": carb, "carb.settings": carb_settings, "pxr": pxr}.items():
        monkeypatch.setitem(sys.modules, name, module)
    return types.SimpleNamespace(events=events, settings=settings, scene=scene_store, App=SimulationApp, World=World)


def test_default_profile_touches_nothing(isaac_stubs):
    record_entry.install_physx_profile(record_entry.PhysxProfile(), {})
    assert sys.modules["isaacsim"].SimulationApp is isaac_stubs.App


def test_profile_pins_threads_before_the_world_and_the_flag_after_it(isaac_stubs):
    applied: dict = {}
    record_entry.install_physx_profile(record_entry.PhysxProfile(enhanced_determinism=True, num_threads=4), applied)

    # What simulation.py does: import SimulationApp from isaacsim, start Kit, then import World and build it.
    from isaacsim import SimulationApp

    app = SimulationApp({"headless": True})
    assert isinstance(app, isaac_stubs.App)
    from isaacsim.core.api import World

    sim_params = {"solver_type": 0}
    world = World(physics_dt=0.002, sim_params=sim_params)
    assert isinstance(world, isaac_stubs.World)
    assert [e[0] for e in isaac_stubs.events] == ["app", "set_int", "world", "enhanced_determinism"]
    assert isaac_stubs.events[1] == ("set_int", record_entry.NUM_THREADS_SETTING, 4)
    # The simulator's own World arguments pass through unchanged.
    assert isaac_stubs.events[2] == ("world", 0.002, {"solver_type": 0})
    assert isaac_stubs.scene["enhanced"] is True
    assert applied == L2


def test_threads_only_leave_the_scene_flag_alone(isaac_stubs):
    applied: dict = {}
    record_entry.install_physx_profile(record_entry.PhysxProfile(num_threads=1), applied)
    sys.modules["isaacsim"].SimulationApp()
    sys.modules["isaacsim.core.api"].World()
    assert "enhanced_determinism" not in [e[0] for e in isaac_stubs.events]
    assert applied == {"enhanced_determinism": False, "num_threads": 1}


# ---------------------------------------------------------------------------
# Header and replay_config check
# ---------------------------------------------------------------------------


@pytest.fixture
def isolated_entry(isaac_stubs):
    saved_path, saved_argv = list(sys.path), list(sys.argv)
    saved_sigterm = signal.getsignal(signal.SIGTERM)
    for name in _FAKE_MODULES:
        sys.modules.pop(name, None)
    yield
    for name in _FAKE_MODULES:
        sys.modules.pop(name, None)
    sys.path[:], sys.argv[:] = saved_path, saved_argv
    signal.signal(signal.SIGTERM, saved_sigterm)


def _run(tmp_path, name, *own_args, expected_exit=0):
    out = tmp_path / name
    argv = ["--app-dir", str(FAKE_APP), "--out", str(out), "--record-ticks", "3", "--strict-start", *own_args,
            "--", "--udp", "--model", "a", "--steps", "6"]
    assert record_entry.main(argv) == expected_exit
    return out


def test_master_without_profile_and_declared_l2_replay(monkeypatch, tmp_path, isolated_entry):
    monkeypatch.setenv("RBY1_PHYSICS_DEVICE", "cpu")
    master = _run(tmp_path, "master.rbylog")
    master_header = rbylog.read(master).header
    assert master_header["physx"] == replay_config.DEFAULT_PHYSX
    assert master_header["physx_applied"] is None
    del master_header["physx"]  # a P0.06 master predates the key; it means the same
    sha = hashlib.sha256(master.read_bytes()).hexdigest()
    master_physx = json.dumps(replay_config.physx_profile(master_header))
    monkeypatch.setenv("RBY1_REALTIME", "0")

    replay = _run(tmp_path, "l2.rbylog", "--replay-of", sha, "--replay-master-device", "cpu",
                  "--replay-master-physx", master_physx, "--physx-enhanced-determinism", "--physx-threads", "4")
    header = rbylog.read(replay).header
    assert header["physx"] == L2
    assert header["physx_override"] == {"master": replay_config.DEFAULT_PHYSX, "replay": L2}
    # The fake simulation builds no World, so the profile never reached an engine: the check must say so.
    assert header["physx_applied"] == {}
    assert any(line.startswith("physx_applied:")
               for line in replay_config.config_differences(master_header, sha, header))
    header["physx_applied"] = dict(L2)  # what a real Isaac replay reads back
    assert replay_config.config_differences(master_header, sha, header) == []
    header["physx_applied"]["num_threads"] = 8
    assert replay_config.config_differences(master_header, sha, header) == [
        "physx_applied.num_threads: requested 4, the engine reports 8"]
    header["physx_applied"]["num_threads"] = 4

    header["physx_override"] = None  # an undeclared profile change is a configuration difference
    assert any(line.startswith("physx:") for line in replay_config.config_differences(master_header, sha, header))


def test_same_profile_as_the_master_declares_no_override(monkeypatch, tmp_path, isolated_entry):
    replay = _run(tmp_path, "same.rbylog", "--replay-of", "x",
                  "--replay-master-physx", json.dumps(replay_config.DEFAULT_PHYSX))
    assert rbylog.read(replay).header["physx_override"] is None


def test_physx_usage_errors(tmp_path, isolated_entry):
    _run(tmp_path, "x.rbylog", "--physx-threads", "-1", expected_exit=2)
    _run(tmp_path, "x.rbylog", "--replay-master-physx", "[1]", expected_exit=2)
    _run(tmp_path, "x.rbylog", "--replay-master-physx", "{", expected_exit=2)


def test_physx_cli_prints_the_master_profile(tmp_path, capsys):
    header = rbylog.base_header("record", model="a")
    path = rbylog.RbylogWriter(header).write(tmp_path / "m.rbylog", compression="none")
    assert replay_config.main(["physx", str(path)]) == 0
    assert json.loads(capsys.readouterr().out) == replay_config.DEFAULT_PHYSX
