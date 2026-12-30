# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""kit_signals (wave 9): the tools that start Kit themselves keep Ctrl-C's 130 and their output, although Kit's
SimulationApp installs a SIGINT handler that ends the process with 0 at once. Isaac-free stand-ins only."""
from __future__ import annotations

import shutil
import signal
import sys
import types

import pytest

import kit_signals
import rbylog
import record_entry
from conftest import FAKE_APP

_FAKE_MODULES = ("rby1_udp_bridge", "udp_protocol", "gripper_servers", "simulation")


def kits_handler(_number, _frame):  # stands in for SimulationApp's handler (app.shutdown(), sys.exit(0))
    raise AssertionError("Kit's SIGINT handler must not run")


def fake_isaacsim() -> types.ModuleType:
    """An ``isaacsim`` whose SimulationApp installs its own SIGINT handler while it starts, as Kit's does."""
    module = types.ModuleType("isaacsim")

    class SimulationApp:
        def __init__(self, config=None) -> None:
            self.config = config
            signal.signal(signal.SIGINT, kits_handler)

    module.SimulationApp = SimulationApp
    return module


@pytest.fixture
def saved_signals():
    saved = {number: signal.getsignal(number) for number in (signal.SIGINT, signal.SIGTERM)}
    yield
    for number, handler in saved.items():
        signal.signal(number, handler)


def test_the_hook_runs_after_kit_has_installed_its_handler(saved_signals) -> None:
    module = fake_isaacsim()
    base = module.SimulationApp
    ours = []

    def handler(number, frame):
        ours.append(number)

    assert kit_signals.after_kit_starts(lambda: signal.signal(signal.SIGINT, handler), module)
    app = module.SimulationApp({"headless": True})
    assert isinstance(app, base) and app.config == {"headless": True}
    signal.raise_signal(signal.SIGINT)
    assert ours == [signal.SIGINT]


def test_without_isaac_sim_nothing_is_installed(monkeypatch) -> None:
    monkeypatch.setitem(sys.modules, "isaacsim", None)  # import isaacsim raises ImportError
    assert kit_signals.after_kit_starts(lambda: pytest.fail("no Kit, no hook")) is False


def test_ctrl_c_names_the_tool_and_what_it_keeps(saved_signals, capsys) -> None:
    exits: list[int] = []
    ctrl_c = kit_signals.CtrlC(exits.append, prefix="[effort_clamp]", keeps="the trials so far are written")
    ctrl_c.install()
    signal.raise_signal(signal.SIGINT)
    assert ctrl_c.requested and exits == []
    assert "[effort_clamp] SIGINT: stopping; the trials so far are written" in capsys.readouterr().err
    signal.raise_signal(signal.SIGINT)
    assert exits == [kit_signals.EXIT_INTERRUPTED] == [130]


SIGINT_APP = '''\
"""simulation.py stand-in: starts "Kit", sends states, then gets Ctrl-C while it steps."""
import signal

import numpy as np
from isaacsim import SimulationApp

from rby1_udp_bridge import RBY1UdpBridge

app = SimulationApp({"headless": True})
bridge = RBY1UdpBridge()
q = np.zeros(24)
for step in range(3):
    bridge.send_state(0.002 * (step + 1), np.ones(24, dtype=bool), q, q, q, q)
signal.raise_signal(signal.SIGINT)
raise AssertionError("the recorder's handler ends the process")
'''


class HardExit(Exception):
    def __init__(self, code: int) -> None:
        super().__init__(code)
        self.code = code


def test_the_recorder_keeps_its_log_and_exits_130_on_ctrl_c_once_kit_runs(tmp_path, monkeypatch,
                                                                         saved_signals) -> None:
    app_dir = tmp_path / "app"
    shutil.copytree(FAKE_APP, app_dir)
    (app_dir / "simulation.py").write_text(SIGINT_APP)
    monkeypatch.setitem(sys.modules, "isaacsim", fake_isaacsim())
    for name in _FAKE_MODULES:
        monkeypatch.delitem(sys.modules, name, raising=False)
    monkeypatch.setattr(sys, "path", list(sys.path))
    monkeypatch.setattr(sys, "argv", list(sys.argv))

    def hard_exit(code: int) -> None:
        raise HardExit(code)

    monkeypatch.setattr(record_entry.os, "_exit", hard_exit)
    out = tmp_path / "rec.rbylog"
    with pytest.raises(HardExit) as ended:
        record_entry.main(["--app-dir", str(app_dir), "--out", str(out), "--record-ticks", "50", "--strict-start",
                           "--", "--udp", "--model", "a"])
    assert ended.value.code == 130
    log = rbylog.read(out)
    assert log.header["complete"] is False
    for name in _FAKE_MODULES:
        sys.modules.pop(name, None)
