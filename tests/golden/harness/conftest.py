# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Offline tests of the P0 harness tools (rbylog, decode, record_entry, replay_core).

They need numpy and pytest only: no Isaac Sim, no Docker, no Core. Sockets, where
used, bind ephemeral ports on 127.0.0.1.
"""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import pytest

HERE = Path(__file__).resolve().parent
REPO_ROOT = HERE.parents[2]
for path in (REPO_ROOT / "tools" / "golden", REPO_ROOT / "src"):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from rby1_sim.common import rt_protocol  # noqa: E402

FAKE_APP = HERE / "fake_app"


def state_packet(dof: int, t: float, value: float = 0.0) -> bytes:
    ones = np.ones(dof, dtype=bool)
    q = np.full(dof, value)
    return bytes(rt_protocol.StatePacketEncoder(dof).encode(t, ones, q, q * 0.5, q * 0.0, q * 2.0))


def command_packet(dof: int, target: float = 0.0, finished: bool = False) -> bytes:
    encoder = rt_protocol.CommandPacketEncoder(dof)
    return bytes(
        encoder.encode(
            np.zeros(dof, dtype=bool),
            np.full(dof, target),
            np.full(dof, 10, dtype=np.uint32),
            np.zeros(dof),
            finished,
        )
    )


@pytest.fixture
def make_state():
    return state_packet


@pytest.fixture
def make_command():
    return command_packet
