# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Which PhysX dynamics the Isaac plant's settings select, and an experimental switch to GPU dynamics (P5.09).

On Isaac Sim 6.2 the plant's ``physics_device="gpu"`` does not reach PhysX: ``World`` gets ``use_gpu_pipeline``
but no ``device``, ``SimulationManager`` keeps its ``cpu`` device, so the physics scene is built with
``enableGPUDynamics = false`` and the MBP broadphase. Only ``/physics/suppressReadback`` changes. ``readback()``
reports the settings and the physics scene flags as they were written, so a run records what it asked PhysX for
rather than its ``physics_device`` label. It is not a runtime measurement: ``uses_gpu_dynamics`` follows from the
flags (which ``enable()`` itself writes), and in a session it is taken before the first reset. That GPU dynamics
really ran has to come from the run (an L4 replay leaving the CPU reference within a few ticks, the real-time
factor dropping; docs/acceptance/p5.09.md).

``enable()`` turns the plant's scene into a GPU-dynamics scene (GPU solver and broadphase) and keeps the CPU
readback the plant reads every state through. It must run after ``Simulation`` is constructed and before the first
``world.reset()`` (``Simulation.initial_reset``), because PhysX reads the scene flags when the simulation starts.
It is an experiment of the CPU/GPU comparison, not a product mode: the product runs CPU dynamics (DEC-23).

Two ways in:

- in process (``torque_replay_plant.py --gpu-dynamics``): call ``enable()`` between construction and reset;
- in a session (``closed_loop.py record --gpu-dynamics``): ``traced_session.py`` mounts this file and
  ``p509_gpu_dynamics.pth`` into the image's ``site-packages`` and sets ``RBY1_SIM_P509_GPU_DYNAMICS=1``. The
  ``.pth`` line calls ``install_import_hook()``, which wraps ``Simulation.__init__`` once ``rby1_sim.isaac.app``
  is imported (Decorator pattern on the constructor, so the plant's own code stays unchanged).
"""
from __future__ import annotations

import functools
import importlib.abc
import importlib.machinery
import json
import os
import sys

ENV = "RBY1_SIM_P509_GPU_DYNAMICS"
APP_MODULE = "rby1_sim.isaac.app"
LOG_PREFIX = "[p509-gpu-dynamics]"


def readback() -> dict:
    """The settings as written: SimulationManager's device and flags, the physics scene flags and the readback.

    The plant's joint I/O goes through the CPU tensor API (``SingleArticulation``), so ``sim_device`` stays ``cpu``
    even with GPU dynamics: what ``enable()`` selects is the GPU solver behind the CPU API, not the full GPU pipeline.
    """
    import carb
    from isaacsim.core.simulation_manager import SimulationManager

    out: dict = {}
    for name, getter in (("sim_device", SimulationManager.get_physics_sim_device),
                         ("gpu_dynamics", SimulationManager.is_gpu_dynamics_enabled),
                         ("broadphase", SimulationManager.get_broadphase_type)):
        try:
            out[name] = getter()
        except Exception as error:  # noqa: BLE001 - a fact we cannot read is reported, not fatal
            out[name] = f"unreadable: {error}"
    out["suppress_readback"] = carb.settings.get_settings().get("/physics/suppressReadback")
    try:
        out["scene"] = _scene_flags()
    except Exception as error:  # noqa: BLE001
        out["scene"] = {"unreadable": str(error)}
    scene = out["scene"]
    # Derived from the written flags, not measured: PhysX reports no runtime "GPU dynamics active" fact here.
    out["uses_gpu_dynamics"] = bool(scene.get("enableGPUDynamics")) and scene.get("broadphaseType") == "GPU"
    return out


def _scene_flags() -> dict:
    import omni.usd
    from pxr import PhysxSchema

    stage = omni.usd.get_context().get_stage()
    for prim in stage.Traverse():
        if prim.HasAPI(PhysxSchema.PhysxSceneAPI):
            api = PhysxSchema.PhysxSceneAPI(prim)
            return {"path": str(prim.GetPath()), "enableGPUDynamics": api.GetEnableGPUDynamicsAttr().Get(),
                    "broadphaseType": api.GetBroadphaseTypeAttr().Get(), "solverType": api.GetSolverTypeAttr().Get()}
    return {}


def enable() -> dict:
    """GPU solver and broadphase on the plant's scene, CPU readback kept; returns ``readback()`` (flags as written)."""
    import carb
    from isaacsim.core.simulation_manager import SimulationManager

    SimulationManager.enable_gpu_dynamics(flag=True)
    SimulationManager.set_broadphase_type("GPU")
    SimulationManager.enable_ccd(flag=False)  # PhysX GPU dynamics has no CCD
    # The plant reads every joint state on the CPU in its 2 ms loop; a suppressed readback would leave it stale.
    carb.settings.get_settings().set_bool("/physics/suppressReadback", False)
    return readback()


def wrap_simulation(simulation_cls: type) -> type:
    """Make ``simulation_cls`` switch its scene to GPU dynamics at the end of its constructor (idempotent)."""
    original = simulation_cls.__init__
    if getattr(original, "_p509_wrapped", False):
        return simulation_cls

    @functools.wraps(original)
    def init(self, *args, **kwargs):
        original(self, *args, **kwargs)
        facts = enable()
        print(f"{LOG_PREFIX} {json.dumps(facts, sort_keys=True, default=str)}", flush=True)

    init._p509_wrapped = True
    simulation_cls.__init__ = init
    return simulation_cls


class _AppLoader(importlib.abc.Loader):
    def __init__(self, inner: importlib.abc.Loader):
        self._inner = inner

    def create_module(self, spec):
        return self._inner.create_module(spec)

    def exec_module(self, module) -> None:
        self._inner.exec_module(module)
        wrap_simulation(module.Simulation)


class _AppFinder(importlib.abc.MetaPathFinder):
    """Wraps the loader of ``rby1_sim.isaac.app`` so that its ``Simulation`` is decorated right after import."""

    def find_spec(self, fullname, path, target=None):
        if fullname != APP_MODULE:
            return None
        spec = importlib.machinery.PathFinder.find_spec(fullname, path)
        if spec is not None and spec.loader is not None:
            spec.loader = _AppLoader(spec.loader)
        return spec


def install_import_hook(environ=os.environ) -> bool:
    """Install the hook when ``RBY1_SIM_P509_GPU_DYNAMICS=1``; True when installed (called from the .pth line)."""
    if environ.get(ENV) != "1" or any(isinstance(finder, _AppFinder) for finder in sys.meta_path):
        return False
    sys.meta_path.insert(0, _AppFinder())
    return True
