# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Runs a checkout's ``simulation.py`` without Isaac Sim and prints the settings it would run with.

    python profile_capture.py <src dir> [simulation.py arguments]

Used by ``test_profile_parity.py`` to compare this checkout with 4bb8828 (the flat layout before
the profile): both entry points run unchanged up to their simulation loop, with Isaac Sim, the
private codec, ``rby1_sdk``, sockets and the gripper server replaced by recorders, so nothing
binds a port or connects anywhere. The last stdout line is ``CAPTURE <json>``.

Since P3.03 the plant has no Python servo and no legacy link, so the capture keeps what both trees still
share: the link's addresses and the gripper ports, not the servo constants.
"""
from __future__ import annotations

import json
import os
import runpy
import select
import socket
import sys
import time
import types

SRC = os.path.abspath(sys.argv[1])
SIM_ARGS = sys.argv[2:]
sys.path[:0] = [SRC, os.path.dirname(os.path.abspath(__file__))]

import isaac_stubs  # noqa: E402

isaac_stubs.install()

captured: dict[str, object] = {"sockets": [], "sdk": [], "gripper_server": None}


class Reached(BaseException):
    """Raised at the first iteration of the simulation loop, after everything is constructed.

    A BaseException, like KeyboardInterrupt: the app turns any Exception from its loop into exit 70 (DEC-08),
    and this is a stop signal of the capture, not an error of the app.
    """

    def __init__(self, simulation):
        super().__init__("reached the simulation loop")
        self.simulation = simulation


class FakeSocket:
    def __init__(self, *args, **kwargs):
        self.bound = None

    def bind(self, address):
        self.bound = list(address)
        captured["sockets"].append(self.bound)

    def getsockname(self):
        # The P1.03 link reads its bound port back (port 0 binds an ephemeral one); nothing is bound here.
        return tuple(self.bound) if self.bound else ("0.0.0.0", 0)

    def setblocking(self, flag):
        pass

    def setsockopt(self, *args):
        pass

    def settimeout(self, value):
        pass

    def sendto(self, data, address):
        return len(data)

    def recvfrom_into(self, buffer):
        raise BlockingIOError

    def close(self):
        pass


def fake_select(read, write, error, timeout=None):
    time.sleep(timeout or 0.0)
    return [], [], []


socket.socket = FakeSocket
select.select = fake_select


class FakeSimulationApp:
    def __init__(self, config, *args, **kwargs):
        captured["simulation_app"] = dict(config)

    def is_running(self):
        raise Reached(sys._getframe(1).f_locals["self"])

    def close(self):
        pass


class FakeScene:
    def get_object(self, name):
        return None


class FakeWorld:
    def __init__(self, **kwargs):
        captured["world"] = kwargs
        self.scene = FakeScene()

    def add_task(self, task):
        pass

    def reset(self):
        pass

    def initialize_physics(self):
        pass

    def pause(self):
        pass

    def play(self):
        pass

    def is_playing(self):
        return False


class FakeTask:
    def __init__(self, **kwargs):
        captured["task"] = {key: (value if isinstance(value, (str, bool, int, float, type(None)))
                                  else type(value).__name__) for key, value in kwargs.items()}


class FakeGripperServer:
    def __init__(self, name, **kwargs):
        captured["gripper_server"] = {"name": name, **kwargs, "started": False}

    def start(self):
        captured["gripper_server"]["started"] = True

    def close(self):
        pass


class FakeRobot:
    def connect(self):
        return False


def fake_create_robot(address, model):
    captured["sdk"].append([address, model])
    return FakeRobot()


import isaacsim  # noqa: E402
import isaacsim.core.api  # noqa: E402

isaacsim.SimulationApp = FakeSimulationApp
isaacsim.core.api.World = FakeWorld
sys.modules["rby1_sdk"] = types.SimpleNamespace(create_robot=fake_create_robot)

PACKAGE_LAYOUT = os.path.isdir(os.path.join(SRC, "rby1_sim"))
if PACKAGE_LAYOUT:
    import tempfile

    from rby1_sim.devices import gripper_servers
    from rby1_sim.isaac import app as app_module
    from rby1_sim.isaac import task as task_module

    try:  # P1/P2 checkouts; the constants left the servo package in P3.03
        from rby1_sim.common import constants
    except ImportError:
        from rby1_sim.servo_legacy import constants

    # The headless reset marker (P1.08) of a capture lives in a private directory, not the host's /tmp/rby1-sim.
    app_module.DEFAULT_RESET_MARKER = os.path.join(tempfile.mkdtemp(prefix="rby1-capture-"), "reset")
    # The background compile gate would watch the host's CUDA JIT cache and this process's CPU time: nothing
    # compiles in a capture, so it passes at once.
    if hasattr(app_module, "GpuCompileSettleGate"):
        app_module.Simulation.wait_for_background_compile = staticmethod(lambda gate: None)
    # The torque plant reads the Core image's control JSON before Isaac starts; a checkout has none. Without a
    # control JSON the link claims the default friction model, which changes no setting captured here.
    if hasattr(app_module, "load_torque_plant_control"):
        app_module.load_torque_plant_control = lambda *args, **kwargs: None
        app_module.describe_torque_plant_control = lambda *args, **kwargs: "control JSON (none in a capture)"
else:
    import config as constants
    import gripper_servers
    import rby1_task as task_module
task_module.RBY1Task = FakeTask
gripper_servers.create_gripper_server = FakeGripperServer

sys.argv = [os.path.join(SRC, "simulation.py"), *SIM_ARGS]
try:
    runpy.run_path(sys.argv[0], run_name="__main__")
except Reached as reached:
    sim = reached.simulation
    bridge = getattr(sim, "udp_bridge", None)
    core_link = getattr(sim, "core_link", None)
    captured["simulation"] = {
        "robot_model": sim.robot_model,
        "gripper_name": sim.gripper_name,
        "gripper_enabled": sim.gripper_enabled,
        "headless": sim._headless,
        "rendering_dt": sim._rendering_dt,
        "timing_log": sim._timing_log,
        "realtime": sim._realtime,
        "grpc_reset_settle_seconds": sim._grpc_reset_settle_seconds,
        "physics_dt": sim._physics_dt,
    }
    if PACKAGE_LAYOUT and sim.core_resetter is not None:
        # Since P1.08 the reset's gRPC client is created at reset time, not at startup: create it here, so the
        # address and SDK model name it uses are compared with the client 4bb8828 created at startup.
        sim.core_resetter.create_client()
    # Where the link sends states and listens for commands, whichever link it is: the legacy UDP bridge of
    # 4bb8828 or the torque plant's CoreLink (P3.01). The bind address and the codec are compared elsewhere.
    if bridge is not None:
        captured["link"] = {"state_send_addr": list(bridge.state_send_addr), "cmd_recv_port": bridge.cmd_recv_port}
    elif core_link is not None:
        captured["link"] = {"state_send_addr": list(core_link.state_send_addr),
                            "cmd_recv_port": core_link.command_recv_address[1]}
    else:
        captured["link"] = None
    captured["gripper_ports"] = {name: getattr(constants, name) for name in (
        "GRIPPER_HOST", "GRIPPER_CMD_PORT", "GRIPPER_STATE_PORT")}
    del captured["sockets"]  # the links bind different sockets for the same ports
    print("CAPTURE " + json.dumps(captured, sort_keys=True))
