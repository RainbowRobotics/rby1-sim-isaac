# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""record_entry.py hooks on a P1 package src/, where the flat names are P1.01 shims of rby1_sim.

The fake app covers the 4bb8828 flat layout. Here the recorder patches the real shims and the
test checks that the package code the Isaac task runs (``rby1_sim.common.udp_link``,
``rby1_sim.isaac.task``, ``rby1_sim.devices.gripper_servers``) calls the wrappers. It runs in a
subprocess because it stubs Isaac Sim and loads the simulator modules, which must not leak into
the other harness tests.

The recorder captures the legacy UDP link of lockstep masters. Since P3.03 the plant of this checkout
speaks plant protocol v1 (torque) and has no legacy link, so the test loads the last P1 package src/
from git, the newest layout the recorder serves.
"""
from __future__ import annotations

import subprocess
import sys
import textwrap

from conftest import FAKE_APP, REPO_ROOT

_SCRIPT = textwrap.dedent(
    """
    import importlib.util
    import sys
    import warnings
    from pathlib import Path

    import numpy as np

    repo, src, fake_app, out = Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3]), Path(sys.argv[4])
    sys.path[:0] = [str(repo / "tools" / "golden"), str(src), str(repo / "tests")]

    # The image's private codec is not here; the fake app's stand-in has the same two functions.
    spec = importlib.util.spec_from_file_location("udp_protocol", fake_app / "udp_protocol.py")
    codec = importlib.util.module_from_spec(spec)
    sys.modules["udp_protocol"] = codec
    spec.loader.exec_module(codec)

    import isaac_stubs

    isaac_stubs.install()
    warnings.simplefilter("ignore", FutureWarning)

    import rbylog
    import record_entry
    from rbylog import Direction

    recorder = record_entry.TickRecorder(rbylog.RbylogWriter(rbylog.base_header("record")), out, 2, True)
    record_entry.install_recording_hooks(recorder, None, strict_start=True, resend_s=0.02)

    from rby1_sim.common import rt_protocol, udp_link
    from rby1_sim.devices import gripper_servers
    from rby1_sim.isaac import task

    assert task.RBY1UdpBridge is udp_link.RBY1UdpBridge
    assert udp_link.RBY1UdpBridge.get_latest_command_with_status.__qualname__.startswith("install_strict_start.")
    assert gripper_servers.create_gripper_server.__qualname__.startswith("wrap_gripper_factory.")

    # P1.08: a simulator reset is noted at the tick of the next state.
    from rby1_sim.isaac import app

    assert app.Simulation.reset_world.__qualname__.startswith("install_reset_recording.")


    class CapturingSocket:
        def __init__(self):
            self.sent = []

        def sendto(self, data, addr):
            self.sent.append(bytes(data))


    # No __init__: it would bind the command port on the host.
    bridge = object.__new__(udp_link.RBY1UdpBridge)
    bridge._send_sock = CapturingSocket()
    bridge.state_send_addr = ("unused", 0)  # never reached: the socket is a fake
    dof = 26
    q = np.zeros(dof)
    bridge._state_resend_count = 0
    bridge.send_state(0.0, np.ones(dof, dtype=bool), q, q, q, q)
    assert recorder.states_sent == 1 and bridge._send_sock.sent

    # P1.07: the link's own resend sends the same bytes and is recorded as a resend, not as a new state.
    assert bridge.resend_state()
    assert bridge._send_sock.sent[1] == bridge._send_sock.sent[0]
    assert recorder.states_sent == 1
    assert recorder.writer.counts[Direction.STATE_RESEND] == 1

    command = rt_protocol.CommandPacketEncoder(dof).encode(
        np.zeros(dof, dtype=bool), q, np.full(dof, 10, dtype=np.uint32), q, False
    )
    assert udp_link.parse_robot_command_packet(bytes(command)) is not None
    assert recorder.writer.counts[Direction.STATE] == 1
    assert recorder.writer.counts[Direction.COMMAND] == 1
    print("ok")
    """
)


def test_hooks_reach_the_package_modules_through_the_shims(tmp_path, package_servo_src) -> None:
    result = subprocess.run(
        [sys.executable, "-c", _SCRIPT, str(REPO_ROOT), str(package_servo_src), str(FAKE_APP),
         str(tmp_path / "rec.rbylog")],
        capture_output=True,
        text=True,
        check=False,
    )
    assert result.returncode == 0 and result.stdout.strip().endswith("ok"), result.stderr
