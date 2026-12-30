# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""``python -m rby1_sim.isaac_pip.link_probe`` against the mock Core on loopback (P5.07): handshake from a host copy
of Core's install (``--core-dir``), the command port on ``--cmd-bind``, lockstep, and the JSON report."""
from __future__ import annotations

import json
import shutil
import socket
from pathlib import Path

from mock_core_v1 import MockCoreV1

from rby1_sim.isaac_pip import link_probe
from rby1_sim.models import control, registry
from rby1_sim.vendor.plant_protocol import plant_protocol as pp

FIXTURE = Path(__file__).resolve().parents[1] / "control" / "fixtures" / "valid" / "full_m_1.3.json"


def _free_udp_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
        probe.bind(("127.0.0.1", 0))
        return probe.getsockname()[1]


def test_probe_links_steps_and_reports(tmp_path):
    core_dir = tmp_path / "core"
    (core_dir / "sim" / "control").mkdir(parents=True)
    shutil.copy(FIXTURE, core_dir / "sim" / "control" / "m_1.3.json")
    effective = control.load_control(registry.parse_model("m_1.3"), control_dir=core_dir / "sim" / "control")
    friction = pp.FrictionModel[effective.friction_model.upper()]
    cmd_port = _free_udp_port()
    report = tmp_path / "report.json"
    with MockCoreV1(("127.0.0.1", cmd_port), friction_model=friction) as mock:
        link_probe.main(["--model", "m_1.3", "--core-dir", str(core_dir), "--state-ip", "127.0.0.1",
                         "--state-port", str(mock.address[1]), "--cmd-port", str(cmd_port), "--cmd-bind", "127.0.0.1",
                         "--duration-s", "0.2", "--report", str(report)])
    document = json.loads(report.read_text())
    assert document["format"] == "rby1.sim.link-probe" and document["steps"] == 100
    assert document["core_version"] == "0.13.0" and document["steps_per_s"] > 0
    assert document["missed_deadline_ms"] == 3.0 and 0 <= document["missed_deadlines"] <= 100
    # 100 answered steps; the state that closes the last period may be answered too before the link closes.
    assert mock.ticks in (100, 101) and mock.resets == 1 and not mock.faults
