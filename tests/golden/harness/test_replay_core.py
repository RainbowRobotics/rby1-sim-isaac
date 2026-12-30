# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
from __future__ import annotations

import socket
import threading

import pytest

import rbylog
import replay_core
from rbylog import Direction


def _master(tmp_path, make_state, make_command, strict=True, complete=True, drop_command_at=None):
    writer = rbylog.RbylogWriter(rbylog.base_header("record", model="a", strict_start=strict, complete=complete))
    for tick in range(3):
        writer.append(Direction.STATE, tick, tick, make_state(24, t=0.002 * (tick + 1)))
        if tick != drop_command_at:
            writer.append(Direction.COMMAND, tick, tick, make_command(24, target=0.0))
            writer.append(Direction.COMMAND, tick, tick, make_command(24, target=float(tick)))
    return writer.write(tmp_path / "master.rbylog", compression="none")


def test_master_must_be_strict_complete_and_answered(tmp_path, make_state, make_command):
    with pytest.raises(replay_core.MasterError, match="strict-start"):
        replay_core.load_master(_master(tmp_path, make_state, make_command, strict=False))
    with pytest.raises(replay_core.MasterError, match="incomplete"):
        replay_core.load_master(_master(tmp_path, make_state, make_command, complete=False))
    with pytest.raises(replay_core.MasterError, match="no applied command"):
        replay_core.load_master(_master(tmp_path, make_state, make_command, drop_command_at=1))


def test_replay_answers_each_new_state_with_the_applied_command(tmp_path, make_state, make_command):
    _, states, commands = replay_core.load_master(_master(tmp_path, make_state, make_command))
    assert commands == [make_command(24, target=float(t)) for t in range(3)]

    core = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    core.bind(("127.0.0.1", 0))
    plant = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    plant.bind(("127.0.0.1", 0))
    plant.settimeout(5.0)
    got: list[bytes] = []

    def fake_plant() -> None:
        # Tick 0 is resent before the first command arrives, as a strict-start plant does.
        plant.sendto(states[0], core.getsockname())
        plant.sendto(states[0], core.getsockname())
        for tick in range(3):
            got.append(plant.recv(65536))
            if tick < 2:
                plant.sendto(states[tick + 1], core.getsockname())

    thread = threading.Thread(target=fake_plant)
    thread.start()
    writer = rbylog.RbylogWriter(rbylog.base_header("replay-core"))
    try:
        received = replay_core.replay(core, plant.getsockname(), commands, writer, 5.0, 5.0)
    finally:
        thread.join(5.0)
        core.close()
        plant.close()
    assert received == states
    assert got == commands
    assert writer.counts[Direction.STATE] == 3 and writer.counts[Direction.COMMAND] == 3
    assert writer.counts[Direction.STATE_RESEND] <= 1  # the duplicate may still be queued when tick 0 is answered


def test_lost_plant_times_out(tmp_path, make_state, make_command):
    _, _, commands = replay_core.load_master(_master(tmp_path, make_state, make_command))
    core = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    core.bind(("127.0.0.1", 0))
    try:
        with pytest.raises(TimeoutError):
            replay_core.replay(core, ("127.0.0.1", 9), commands, rbylog.RbylogWriter({}), 0.2, 0.2)
    finally:
        core.close()
