# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Offline checks of the experimental P5.09 GPU dynamics switch and its session and record wiring."""
from __future__ import annotations

import importlib.machinery
import json
import sys
import types

import closed_loop
import gpu_dynamics
import traced_session
from test_acceptance_tools import _launch

GPU_READBACK = {"uses_gpu_dynamics": True, "sim_device": "cpu", "scene": {"enableGPUDynamics": True,
                                                                         "broadphaseType": "GPU"}}


# --- the GPU dynamics switch ---------------------------------------------------------------------------------------


def test_wrap_simulation_enables_gpu_dynamics_after_the_constructor_once(monkeypatch, capsys) -> None:
    calls = []
    monkeypatch.setattr(gpu_dynamics, "enable", lambda: calls.append("enable") or GPU_READBACK)

    class Simulation:
        def __init__(self, value):
            calls.append(("init", value))

    gpu_dynamics.wrap_simulation(Simulation)
    gpu_dynamics.wrap_simulation(Simulation)  # idempotent: a second import hook pass must not enable twice
    Simulation(7)
    assert calls == [("init", 7), "enable"]
    line = capsys.readouterr().out.strip()
    assert line.startswith(gpu_dynamics.LOG_PREFIX)
    assert json.loads(line.removeprefix(gpu_dynamics.LOG_PREFIX))["uses_gpu_dynamics"] is True


def test_app_loader_decorates_the_module_it_loads(monkeypatch) -> None:
    wrapped = []
    monkeypatch.setattr(gpu_dynamics, "wrap_simulation", lambda cls: wrapped.append(cls))

    class Inner:
        def create_module(self, spec):
            return None

        def exec_module(self, module):
            module.Simulation = type("Simulation", (), {})

    module = types.ModuleType(gpu_dynamics.APP_MODULE)
    gpu_dynamics._AppLoader(Inner()).exec_module(module)
    assert wrapped == [module.Simulation]


def test_import_hook_needs_the_environment_and_installs_once(monkeypatch) -> None:
    monkeypatch.setattr(sys, "meta_path", list(sys.meta_path))
    assert not gpu_dynamics.install_import_hook({})
    assert gpu_dynamics.install_import_hook({gpu_dynamics.ENV: "1"})
    assert not gpu_dynamics.install_import_hook({gpu_dynamics.ENV: "1"})
    finders = [f for f in sys.meta_path if isinstance(f, gpu_dynamics._AppFinder)]
    assert len(finders) == 1
    assert finders[0].find_spec("json", None) is None  # every other module loads untouched


def test_app_finder_wraps_only_the_app_module(tmp_path, monkeypatch) -> None:
    spec = importlib.machinery.ModuleSpec(gpu_dynamics.APP_MODULE, loader=object())
    monkeypatch.setattr(importlib.machinery.PathFinder, "find_spec", staticmethod(lambda name, path: spec))
    found = gpu_dynamics._AppFinder().find_spec(gpu_dynamics.APP_MODULE, None)
    assert isinstance(found.loader, gpu_dynamics._AppLoader)


def test_pth_line_imports_the_module_under_its_mounted_name() -> None:
    line = (traced_session.HERE / "p509_gpu_dynamics.pth").read_text().strip()
    module = dict(traced_session.GPU_DYNAMICS_FILES)["gpu_dynamics.py"].removesuffix(".py")
    assert line == f"import {module}; {module}.install_import_hook()"  # site runs .pth lines that start with import


# --- session wiring ------------------------------------------------------------------------------------------------


def test_gpu_dynamics_launch_mounts_the_hook_and_sets_its_environment(tmp_path) -> None:
    plain = _launch(tmp_path)
    launch = traced_session.traced(lambda *a, **k: plain, None, "trace", (), gpu_dynamics=True)()
    args = launch.run_args()
    image_at = args.index("engine:local")
    assert args[image_at + 1:] == plain.plant_args()
    extra = args[image_at - 6:image_at]
    assert extra[-2:] == ["--env", f"{gpu_dynamics.ENV}=1"]
    for (source, name), (flag, mount) in zip(traced_session.GPU_DYNAMICS_FILES, [extra[0:2], extra[2:4]]):
        assert flag == "--mount"
        assert mount == (f"type=bind,src={traced_session.HERE / source},"
                         f"dst={traced_session.IMAGE_SITE_PACKAGES}/{name},readonly")
    assert launch.core_exec_args() == plain.core_exec_args()


def test_record_reads_the_gpu_dynamics_readback_from_the_plant_log(tmp_path) -> None:
    log = tmp_path / "plant.log"
    log.write_text(f"start\n{gpu_dynamics.LOG_PREFIX} {json.dumps(GPU_READBACK)}\nmore\n")
    assert closed_loop._gpu_dynamics_readback(log) == GPU_READBACK
    assert closed_loop._gpu_dynamics_readback(tmp_path / "missing.log") is None
    log.write_text("no readback here\n")
    assert closed_loop._gpu_dynamics_readback(log) is None
