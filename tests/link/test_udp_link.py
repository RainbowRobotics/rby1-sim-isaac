# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""UDP lockstep link on the public codec (P1.03), over loopback on ephemeral ports.

A fake Core socket stands on the other side. Each receive test runs in both
modes of the link: inline (the simulation thread reads the socket) and threaded.
"""
from __future__ import annotations

import inspect
import socket
from collections.abc import Callable, Iterator

import numpy as np
import pytest

from rby1_sim.common import rt_protocol as rt
from rby1_sim.common import udp_link
from rby1_sim.common.rt_protocol import PacketCheck
from rby1_sim.common.udp_link import RBY1UdpBridge

DOF = 24
TIMEOUT_S = 2.0
LOOPBACK = "127.0.0.1"


class FakeCore:
    """Core's end of the link: receives states, sends command datagrams to the plant."""

    def __init__(self) -> None:
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((LOOPBACK, 0))
        self.sock.settimeout(TIMEOUT_S)
        self.port = self.sock.getsockname()[1]
        self.plant_address: tuple[str, int] | None = None

    def send(self, datagram: bytes) -> None:
        self.sock.sendto(datagram, self.plant_address)

    def receive(self) -> bytes:
        return self.sock.recv(65535)

    def close(self) -> None:
        self.sock.close()


def command_packet(dof: int = DOF, value: float = 1.0, finished: bool = False) -> bytes:
    mode = np.zeros(dof, dtype=bool)
    mode[:2] = True
    target = np.linspace(-1.0, 1.0, dof) * value
    gain = np.arange(dof, dtype=np.uint32) % 11
    torque = np.full(dof, 0.25 * value)
    return bytes(rt.CommandPacketEncoder(dof).encode(mode, target, gain, torque, finished))


def reframe(covered: bytes) -> bytes:
    """Give the bytes before the CRC a consistent len field, CRC and end marker."""
    packet = bytearray(covered) + b"\x00\x25\x25"
    length = len(packet) - 4
    packet[2:4] = length.to_bytes(2, "little")
    packet[-3] = rt.crc8(packet[:-3])
    return bytes(packet)


def truncated_with_valid_crc(packet: bytes, missing: int = 8) -> bytes:
    """The packet without its last ``missing`` payload bytes, with len and CRC fixed up to match."""
    return reframe(packet[:-3][:-missing])


@pytest.fixture
def core() -> Iterator[FakeCore]:
    fake = FakeCore()
    yield fake
    fake.close()


@pytest.fixture(params=[True, False], ids=["inline", "threaded"])
def make_link(request, core: FakeCore) -> Iterator[Callable[..., RBY1UdpBridge]]:
    links: list[RBY1UdpBridge] = []

    def make(**kwargs) -> RBY1UdpBridge:
        link = RBY1UdpBridge(
            state_send_ip=LOOPBACK,
            state_send_port=core.port,
            cmd_recv_port=0,
            inline_recv=request.param,
            cmd_recv_ip=LOOPBACK,
            **kwargs,
        )
        core.plant_address = link.command_recv_address
        links.append(link)
        return link

    yield make
    for link in links:
        link.close()


def assert_command_equals(command: udp_link.LinkCommand, packet: bytes) -> None:
    expected = rt.parse_robot_command_packet(packet)
    assert command is not None and expected is not None
    for got, want in zip(command, expected):
        np.testing.assert_array_equal(got, want)


# --- acceptance (P1.03): a truncated valid-CRC packet, then a valid one ------------------------------------------


def test_truncated_valid_crc_packet_is_counted_and_the_next_valid_one_is_delivered(make_link, core) -> None:
    link = make_link()
    valid = command_packet()
    bad = truncated_with_valid_crc(valid)
    assert rt.validate(bad, rt.PacketKind.COMMAND) is PacketCheck.SIZE  # the CRC itself is right

    core.send(bad)
    core.send(valid)
    command, new, seq = link.wait_for_command_after(0, timeout=TIMEOUT_S)

    assert new and seq == 1
    assert_command_equals(command, valid)
    assert link.rejected_packet_count == 1
    assert link.rejected_packet_counts() == {PacketCheck.SIZE: 1}


# --- every kind of malformed datagram ----------------------------------------------------------------------------

VALID = command_packet()
MALFORMED = {
    "empty": (b"", PacketCheck.SHORT),
    "garbage": (b"\x24\x24garbage", PacketCheck.LEN),
    "start marker": (b"\x23" + VALID[1:], PacketCheck.START),
    "trailing byte": (VALID + b"\x00", PacketCheck.LEN),
    "truncated, len not fixed": (VALID[:-5], PacketCheck.LEN),
    "end marker": (VALID[:-1] + b"\x26", PacketCheck.END),
    "crc": (VALID[:-3] + bytes([VALID[-3] ^ 0x01]) + VALID[-2:], PacketCheck.CRC),
    "other dof": (command_packet(dof=DOF + 2), PacketCheck.DOF),
    "state packet": (bytes(rt.StatePacketEncoder(DOF).encode(
        0.0, np.ones(DOF, bool), np.zeros(DOF), np.zeros(DOF), np.zeros(DOF), np.zeros(DOF))), PacketCheck.SIZE),
}


@pytest.mark.parametrize("name", list(MALFORMED))
def test_each_malformed_datagram_is_counted_by_reason_and_skipped(make_link, core, name) -> None:
    datagram, reason = MALFORMED[name]
    link = make_link(expected_dof=DOF)
    core.send(datagram)
    core.send(VALID)
    command, new, _ = link.wait_for_command_after(0, timeout=TIMEOUT_S)
    assert new
    assert_command_equals(command, VALID)
    assert link.rejected_packet_counts() == {reason: 1}


def test_a_rejected_datagram_keeps_the_last_valid_command(make_link, core) -> None:
    link = make_link()
    first = command_packet(value=1.0)
    core.send(first)
    command, _, seq = link.wait_for_command_after(0, timeout=TIMEOUT_S)

    for _ in range(50):
        core.send(truncated_with_valid_crc(command_packet(value=9.0)))
    later, new, later_seq = link.wait_for_command_after(seq, timeout=0.3)

    assert not new and later_seq == seq == 1
    assert later is command and link.get_latest_command() is command
    assert link.rejected_packet_count == 50
    core.send(command_packet(value=2.0))
    _, new, seq = link.wait_for_command_after(seq, timeout=TIMEOUT_S)
    assert new and seq == 2


def test_the_first_rejection_is_reported_once(make_link, core, capsys) -> None:
    link = make_link()
    for _ in range(3):
        core.send(b"\x00" * 10)
    core.send(VALID)
    link.wait_for_command_after(0, timeout=TIMEOUT_S)
    assert capsys.readouterr().out.count("Dropped a malformed command datagram (START, 10 bytes)") == 1
    assert link.rejected_packet_count == 3


def test_any_dof_is_accepted_without_expected_dof(make_link, core) -> None:
    link = make_link()
    seq = 0
    for dof in (24, 26):
        packet = command_packet(dof=dof)
        core.send(packet)
        command, new, seq = link.wait_for_command_after(seq, timeout=TIMEOUT_S)
        assert new
        assert_command_equals(command, packet)


def test_a_valid_command_longer_than_4096_bytes_arrives_whole(make_link, core) -> None:
    # The earlier bridge read into 4096 bytes: the kernel cut such a datagram, and the codec then refused it.
    link = make_link()
    packet = command_packet(dof=200)
    assert len(packet) > 4096
    core.send(packet)
    command, new, _ = link.wait_for_command_after(0, timeout=TIMEOUT_S)
    assert new
    assert_command_equals(command, packet)
    assert link.rejected_packet_count == 0


# --- the rest of the link contract -------------------------------------------------------------------------------


def test_the_command_is_a_link_command_with_owned_arrays(make_link, core) -> None:
    link = make_link()
    core.send(command_packet(value=1.0))
    first, _, seq = link.wait_for_command_after(0, timeout=TIMEOUT_S)
    core.send(command_packet(value=3.0))
    link.wait_for_command_after(seq, timeout=TIMEOUT_S)

    assert isinstance(first, udp_link.LinkCommand)
    assert first._fields[:5] == rt.RobotCommand._fields
    # The receive buffer was reused for the second datagram; the first command must not change with it.
    np.testing.assert_array_equal(first.target, np.linspace(-1.0, 1.0, DOF))


def test_the_command_still_unpacks_into_the_seven_fields_of_the_0_12_bridge(make_link, core) -> None:
    # DEC-16: code written for the 0.12.0 bridge unpacks (mode, target, fbg, ff, finished, kp, kd).
    link = make_link()
    core.send(VALID)
    command, _, _ = link.wait_for_command_after(0, timeout=TIMEOUT_S)
    _mode, target, _feedback_gain, _feedforward_torque, _finished, kp, kd = command
    assert kp is None and kd is None
    assert target is command.target
    assert_command_equals(command, VALID)


def test_send_state_reaches_core_as_a_valid_state_packet(make_link, core) -> None:
    link = make_link()
    q = np.linspace(0.0, 1.0, DOF)
    link.send_state(0.25, np.ones(DOF, dtype=bool), q, -q, q * 0.0, 2.0 * q)
    state = rt.parse_robot_state_packet(core.receive(), expected_dof=DOF)
    assert state is not None and state.t == 0.25
    np.testing.assert_array_equal(state.position, q)
    np.testing.assert_array_equal(state.torque, 2.0 * q)


def test_wait_times_out_without_a_command(make_link) -> None:
    link = make_link()
    assert link.wait_for_command_after(0, timeout=0.05) == (None, False, 0)
    assert link.get_latest_command_with_status(0) == (None, False, 0)


def test_timing_statistics_keep_their_keys(make_link, core) -> None:
    link = make_link()
    core.send(VALID)
    link.wait_for_command_after(0, timeout=TIMEOUT_S)
    stats = link.consume_timing_stats()
    assert set(stats) == {
        "wait_count", "immediate_count",
        "wait_total_avg_ms", "wait_total_max_ms",
        "recv_to_ready_avg_ms", "recv_to_ready_max_ms",
        "ready_to_return_avg_ms", "ready_to_return_max_ms",
        "recv_to_return_avg_ms", "recv_to_return_max_ms",
    }
    assert stats["wait_count"] + stats["immediate_count"] == 1
    assert link.consume_timing_stats()["wait_count"] == 0  # consumed


def test_close_stops_the_receive_thread(core) -> None:
    link = RBY1UdpBridge(LOOPBACK, core.port, 0, inline_recv=False, cmd_recv_ip=LOOPBACK)
    thread = link._recv_thread
    link.close()
    assert thread is not None and not thread.is_alive()
    assert link.wait_for_command_after(0, timeout=None) == (None, False, 0)  # returns at once once closed


def test_a_busy_command_port_raises(core) -> None:
    with pytest.raises(OSError):
        RBY1UdpBridge(LOOPBACK, core.port, core.port, inline_recv=True, cmd_recv_ip=LOOPBACK)


def test_ports_and_addresses_are_arguments_with_the_protocol_defaults() -> None:
    # Checked on the signature: constructing with the defaults would bind the host's 5006.
    parameters = inspect.signature(RBY1UdpBridge).parameters
    assert parameters["state_send_port"].default == udp_link.DEFAULT_STATE_PORT == 5005
    assert parameters["cmd_recv_port"].default == udp_link.DEFAULT_COMMAND_PORT == 5006
    assert parameters["cmd_recv_ip"].kind is inspect.Parameter.KEYWORD_ONLY
    assert parameters["expected_dof"].default is None


def test_the_codec_functions_are_looked_up_at_call_time(make_link, core, monkeypatch) -> None:
    # The P0 golden recorder wraps these two module globals; the link must call whatever is there now.
    calls: list[tuple] = []
    parse = udp_link.parse_robot_command_packet
    build = udp_link.build_robot_state_packet

    def spy_parse(datagram, *args, **kwargs):
        calls.append(("parse", bytes(datagram), kwargs))
        return parse(datagram, *args, **kwargs)

    def spy_build(*args, **kwargs):
        calls.append(("build",))
        return build(*args, **kwargs)

    monkeypatch.setattr(udp_link, "parse_robot_command_packet", spy_parse)
    monkeypatch.setattr(udp_link, "build_robot_state_packet", spy_build)
    link = make_link(expected_dof=DOF)
    q = np.zeros(DOF)
    link.send_state(0.0, np.ones(DOF, dtype=bool), q, q, q, q)
    core.receive()
    core.send(VALID)
    link.wait_for_command_after(0, timeout=TIMEOUT_S)
    assert calls == [("build",), ("parse", VALID, {"expected_dof": DOF})]



def test_the_port_guard_is_active(refuse_reserved) -> None:
    # Checked without a real bind: if the guard were broken, a bind attempt would reach the host's port.
    assert socket.socket.bind.__name__ == "guarded_bind"
    assert socket.socket.sendto.__name__ == "guarded_sendto"
    for port in (5005, 5006, 5007, 5008, 50051):
        with pytest.raises(AssertionError):
            refuse_reserved((LOOPBACK, port))
    refuse_reserved((LOOPBACK, 0))


def test_an_ephemeral_bind_that_lands_on_a_reserved_port_is_moved(bind_with_extra_reserved) -> None:
    # The kernel cannot be made to hand out 50051, so the first port it picks is declared reserved instead.
    first_pick: list[int] = []

    def first_pick_is_reserved(port: int) -> bool:
        if not first_pick:
            first_pick.append(port)
        return port == first_pick[0]

    with (
        socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as plant,
        socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as peer,
    ):
        plant.settimeout(TIMEOUT_S)
        bind_with_extra_reserved(plant, (LOOPBACK, 0), first_pick_is_reserved)
        port = plant.getsockname()[1]
        assert first_pick and port != first_pick[0]
        assert plant.gettimeout() == TIMEOUT_S
        peer.sendto(b"moved", (LOOPBACK, port))
        assert plant.recv(16) == b"moved"
