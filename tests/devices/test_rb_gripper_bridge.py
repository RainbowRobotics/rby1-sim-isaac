# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The rb_gripper bridge over loopback (P3.12): wire format, where the plant sends state, and the present values
``SimDynamixelBus`` reports in the robot's ``DynamixelBus`` format (DEC-37)."""
from __future__ import annotations

import json
import socket
import time

import numpy as np
import pytest

from rby1_sim.common import session_files
from rby1_sim.common.errors import ConfigError, MismatchError
from rby1_sim.devices import rb_gripper_protocol as protocol
from rby1_sim.devices.gripper_endpoint import GripperEndpoint
from rby1_sim.devices.gripper_servers import (
    BaseGripperServer,
    CustomGripperServer,
    GripperJointState,
    RbGripperServer,
    create_gripper_server,
)
from rby1_sim.devices.gripper_servers.rb_gripper import default_gateways
from rby1_sim.devices.sim_dynamixel_bus import SimDynamixelBus

LOOPBACK = "127.0.0.1"
POSITION_MODE = SimDynamixelBus.CurrentBasedPositionControlMode
# Register resolution as rby1_sdk converts it (dynamixel_bus.cpp).
RAD_PER_COUNT = 2 * 3.141592 / 4096
RAD_S_PER_COUNT = 0.229 * 2 * 3.141592 / 60
A_PER_COUNT = 2.69 / 1000


def _free_udp_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
        probe.bind((LOOPBACK, 0))
        return probe.getsockname()[1]


def _wait_for(predicate, timeout: float = 2.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        value = predicate()
        if value:
            return value
        time.sleep(0.01)
    raise AssertionError("timed out")


@pytest.fixture
def server():
    started = []

    def start(open_sign: float = -1.0, state_port: int | None = None, **kwargs) -> RbGripperServer:
        srv = RbGripperServer(cmd_bind_host=LOOPBACK, cmd_bind_port=0, state_send_host=LOOPBACK,
                              state_send_port=state_port or _free_udp_port(), open_sign=open_sign, **kwargs)
        srv.start()
        started.append(srv)
        return srv

    yield start
    for srv in started:
        srv.close()


@pytest.fixture
def bus():
    opened = []

    def open_(srv: RbGripperServer, **kwargs) -> SimDynamixelBus:
        kwargs.setdefault("state_port", _free_udp_port())
        b = SimDynamixelBus("sim", sim_host=LOOPBACK, cmd_port=srv.command_address[1], **kwargs)
        b.open_port()
        opened.append(b)
        return b

    yield open_
    for b in opened:
        b.close_port()


# --- wire format -----------------------------------------------------------------------------------------------------

def test_command_and_state_round_trip() -> None:
    flags = protocol.CommandFlag.HOMED | protocol.CommandFlag.REPLY_TO_SENDER
    command = protocol.decode_command(protocol.encode_command(flags, 0.25, 0.75))
    assert command == protocol.GripperCommand(flags, 0.25, 0.75)
    buffer = bytearray(protocol.STATE_WITH_DYNAMICS.size)
    sent = protocol.GripperState(0.5, 0.25, 1.5, 2.0, -2.0, 10.0, -4.0, has_dynamics=True)
    size = protocol.pack_state_into(buffer, sent)
    assert (size, protocol.decode_state(buffer, size)) == (32, sent)


def test_a_pre_p3_12_reader_reads_the_longer_state() -> None:
    """Revision 1 appends to revision 0: the old reader's check (n >= 16, magic, first 16 bytes) still holds."""
    buffer = bytearray(protocol.STATE_WITH_DYNAMICS.size)
    protocol.pack_state_into(buffer, protocol.GripperState(0.5, 0.25, 1.5, 1.0, 1.0, 3.0, 3.0, True))
    magic, _reserved, left, right, sim_time = protocol.STATE_BASE.unpack_from(buffer)
    assert (magic, left, right, sim_time) == (protocol.STATE_MAGIC, 0.5, 0.25, 1.5)


def test_a_revision_0_state_has_no_dynamics() -> None:
    packet = protocol.STATE_BASE.pack(protocol.STATE_MAGIC, 0, 0.5, 0.5, 2.0)
    assert protocol.decode_state(packet) == protocol.GripperState(0.5, 0.5, 2.0)


def test_a_state_without_dynamics_is_packed_as_revision_0() -> None:
    buffer = bytearray(protocol.STATE_WITH_DYNAMICS.size)
    size = protocol.pack_state_into(buffer, protocol.GripperState(0.5, 0.25, 1.5))
    assert (size, bytes(buffer[:size])) == (16, protocol.STATE_BASE.pack(protocol.STATE_MAGIC, 0, 0.5, 0.25, 1.5))


@pytest.mark.parametrize("packet", [b"", b"\x43\x47" + bytes(9), protocol.STATE_BASE.pack(0x1234, 0, 0, 0, 0)])
def test_short_or_foreign_packets_are_ignored(packet: bytes) -> None:
    assert protocol.decode_command(packet) is None
    assert protocol.decode_state(packet) is None


# --- where the plant sends state -------------------------------------------------------------------------------------

def _client(timeout: float = 2.0, host: str = LOOPBACK) -> socket.socket:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((host, 0))
    sock.settimeout(timeout)
    return sock


def _publish(srv: RbGripperServer, meters=(-0.05, -0.05), velocities=None, efforts=None, sim_time=1.0) -> None:
    srv.publish_joint_state(GripperJointState(np.array(meters), sim_time,
                                              None if velocities is None else np.array(velocities),
                                              None if efforts is None else np.array(efforts)))


def test_state_answers_the_sender_that_asks_for_it(server) -> None:
    srv = server()
    with _client() as client:
        client.sendto(protocol.encode_command(protocol.CommandFlag.HOMED | protocol.CommandFlag.REPLY_TO_SENDER,
                                              0.0, 0.0), srv.command_address)
        _wait_for(lambda: srv.state_destination == client.getsockname())
        _publish(srv)
        data, peer = client.recvfrom(64)
    assert peer == srv.command_address  # replies leave from the command socket
    assert protocol.decode_state(data).has_dynamics


def test_state_goes_to_the_senders_address_at_the_state_port_without_the_reply_flag(server) -> None:
    """A pre-P3.12 bus binds the state port and does not set the flag: same address, the configured port."""
    with _client() as receiver:
        srv = server(state_port=receiver.getsockname()[1])
        with _client() as sender:
            sender.sendto(protocol.encode_command(protocol.CommandFlag.HOMED, 0.0, 0.0), srv.command_address)
            _wait_for(lambda: srv.state_destination == (LOOPBACK, receiver.getsockname()[1]))
        _publish(srv)
        assert protocol.decode_state(receiver.recvfrom(64)[0]) is not None


def test_state_goes_to_the_configured_host_until_a_command_arrives(server) -> None:
    with _client() as receiver:
        srv = server(state_port=receiver.getsockname()[1])
        assert srv.state_destination == (LOOPBACK, receiver.getsockname()[1])
        srv.set_present(0.5, 0.5, 3.0)
        packet = receiver.recvfrom(64)[0]
    # set_present carries no dynamics, so it goes out as revision 0: "not measured", not a measured zero.
    assert len(packet) == protocol.STATE_BASE.size
    assert protocol.decode_state(packet) == protocol.GripperState(0.5, 0.5, 3.0)


def test_an_untrusted_sender_is_obeyed_but_does_not_move_the_state_stream(server) -> None:
    """With host networking anyone on the LAN can reach the command port; only trusted senders redirect state."""
    trusted, untrusted = "127.0.0.2", LOOPBACK
    with _client() as receiver:
        srv = server(state_port=receiver.getsockname()[1], trusted_reply_hosts=(trusted,))
        configured = srv.state_destination
        with _client(host=untrusted) as stranger:
            flags = protocol.CommandFlag.HOMED | protocol.CommandFlag.REPLY_TO_SENDER
            stranger.sendto(protocol.encode_command(flags, 0.5, 0.5), srv.command_address)
            _wait_for(lambda: srv.get_targets()["homed"])
            assert srv.state_destination == configured
        with _client(host=trusted) as client:
            client.sendto(protocol.encode_command(flags, 0.5, 0.5), srv.command_address)
            _wait_for(lambda: srv.state_destination == client.getsockname())


def test_by_default_loopback_and_the_configured_state_host_are_trusted(server) -> None:
    srv = server()
    assert {LOOPBACK} <= srv.trusted_reply_hosts


def test_default_gateways_reads_the_route_table(tmp_path) -> None:
    table = tmp_path / "route"
    table.write_text(
        "Iface\tDestination\tGateway \tFlags\tRefCnt\tUse\tMetric\tMask\n"
        "eth0\t00000000\t010012AC\t0003\t0\t0\t0\t00000000\n"   # default via 172.18.0.1
        "eth0\t000012AC\t00000000\t0001\t0\t0\t0\t0000FFFF\n",  # on-link subnet, no gateway
        encoding="ascii")
    assert default_gateways(table) == {"172.18.0.1"}
    assert default_gateways(tmp_path / "absent") == frozenset()


@pytest.mark.parametrize("open_sign", [-1.0, 1.0])
def test_the_state_is_closeness_rate_and_closing_force_for_both_finger_signs(server, open_sign: float) -> None:
    """v1.2 opens at -0.05 m, v1.3 at +0.05 m: the same physical motion gives the same state."""
    srv = server(open_sign=open_sign)
    with _client() as client:
        client.sendto(protocol.encode_command(protocol.CommandFlag.HOMED | protocol.CommandFlag.REPLY_TO_SENDER,
                                              0.0, 0.0), srv.command_address)
        _wait_for(lambda: srv.state_destination == client.getsockname())
        # Halfway, closing at 0.01 m/s, pressing with 20 N: closing is toward 0 m, i.e. -open_sign.
        _publish(srv, meters=(open_sign * 0.025,) * 2, velocities=(-open_sign * 0.01,) * 2,
                 efforts=(-open_sign * 20.0, -open_sign * 5.0))
        state = protocol.decode_state(client.recvfrom(64)[0])
    assert state.left_closeness == pytest.approx(0.5)
    assert state.left_rate == pytest.approx(0.2)
    assert (state.left_force, state.right_force) == pytest.approx((20.0, 5.0))


@pytest.mark.parametrize("open_sign", [-1.0, 1.0])
def test_the_physics_loop_state_is_the_same_packet_as_publish_joint_state(server, open_sign: float) -> None:
    """publish_finger_state (MuJoCo plant, no state objects) and publish_joint_state (Isaac plant) agree byte for
    byte."""
    srv = server(open_sign=open_sign)
    meters, velocities, efforts = (open_sign * 0.02, open_sign * 0.04), (0.01, -0.03), (-12.0, 7.5)
    with _client() as client:
        client.sendto(protocol.encode_command(protocol.CommandFlag.HOMED | protocol.CommandFlag.REPLY_TO_SENDER,
                                              0.0, 0.0), srv.command_address)
        _wait_for(lambda: srv.state_destination == client.getsockname())
        _publish(srv, meters=meters, velocities=velocities, efforts=efforts, sim_time=2.5)
        srv.publish_finger_state(np.array(meters), np.array(velocities), np.array(efforts), 2.5)
        packets = [client.recvfrom(64)[0] for _ in range(2)]
    assert packets[0] == packets[1]


@pytest.mark.parametrize("open_sign", [-1.0, 1.0])
def test_the_physics_loop_targets_follow_the_latest_homed_command(server, open_sign: float) -> None:
    srv = server(open_sign=open_sign)
    out = np.full(2, np.nan)
    assert not srv.finger_targets_into(out) and np.isnan(out).all()  # nothing before the client homes
    with _client() as client:
        client.sendto(protocol.encode_command(protocol.CommandFlag.HOMED, 0.25, 1.0), srv.command_address)
        _wait_for(lambda: srv.get_targets()["homed"])
    assert srv.finger_targets_into(out)
    np.testing.assert_array_equal(out, srv.get_target_positions(None, 0.0))
    assert out == pytest.approx((open_sign * 0.0375, 0.0))


def test_a_server_from_before_p3_12_keeps_working_through_publish_joint_state() -> None:
    seen = []

    class OldServer(BaseGripperServer):
        def publish_state(self, current_positions, simulation_time):
            seen.append((list(current_positions), simulation_time))

    OldServer().publish_joint_state(GripperJointState(np.array([0.1, 0.2]), 4.0, np.zeros(2), np.zeros(2)))
    assert seen == [([0.1, 0.2], 4.0)]


def test_create_gripper_server_builtin_plugin_and_unknown_names() -> None:
    assert isinstance(create_gripper_server("rb_gripper", cmd_bind_port=0), RbGripperServer)
    # A user gripper without a server of its own loads and takes no commands (before P3.12b: ValueError).
    assert isinstance(create_gripper_server("my_hand", cmd_bind_port=0), CustomGripperServer)
    made = create_gripper_server("my_hand", factory=lambda **kwargs: RbGripperServer(**kwargs), cmd_bind_port=0)
    assert isinstance(made, RbGripperServer)
    with pytest.raises(ConfigError, match="not a rby1_sim"):
        create_gripper_server("my_hand", factory=lambda **kwargs: object())


# --- SimDynamixelBus present values -----------------------------------------------------------------------------------

def _enable_position_mode(b: SimDynamixelBus) -> None:
    b.group_sync_write_operating_mode([(0, POSITION_MODE), (1, POSITION_MODE)])
    b.group_sync_write_torque_enable([(0, 1), (1, 1)])


def _states(b: SimDynamixelBus) -> dict:
    return dict(b.get_motor_states([0, 1]))


def _states_when(b: SimDynamixelBus, condition) -> dict:
    """The motor states once ``condition(states)`` holds (the plant's packet arrives on another thread)."""
    def ready():
        states = _states(b)
        return states if condition(states) else None
    return _wait_for(ready)


def test_the_bus_receives_state_without_the_state_port(server, bus) -> None:
    """The plant answers the command socket, so a held state port (another client, a session lock) does not
    matter any more."""
    srv = server()
    with _client() as holder:
        b = bus(srv, state_port=holder.getsockname()[1])
        _enable_position_mode(b)
        _wait_for(lambda: srv.get_targets()["homed"])
        _publish(srv, meters=(0.0, 0.0))  # closed
        _wait_for(lambda: _states(b)[0].position < -0.78)


def test_present_values_in_the_robots_units_signs_and_resolution(server, bus) -> None:
    srv = server(open_sign=-1.0)
    b = bus(srv)
    b.set_torque_constant([2.0, 1.0])
    _enable_position_mode(b)
    _wait_for(lambda: srv.get_targets()["homed"])
    # Half closed (closeness 0.5), closing at 0.02 m/s, each finger pressing 30 N toward closed.
    _publish(srv, meters=(-0.025, -0.025), velocities=(0.02, 0.02), efforts=(30.0, 30.0))
    states = _states_when(b, lambda s: abs(s[0].position) < 1e-3 and s[0].velocity)
    left, right = states[0], states[1]
    span, travel = 2 * 0.785398, 0.05
    assert left.position == pytest.approx(0.0, abs=RAD_PER_COUNT)
    # Closing turns the motor negative; 0.02 m/s over 0.05 m travel = 0.4 /s of a 1.57 rad span.
    assert left.velocity == pytest.approx(-0.4 * span, abs=RAD_S_PER_COUNT)
    # 30 N over 0.05 m / 1.57 rad needs -0.955 N*m at the motor; current = torque / torque constant.
    torque = -30.0 * travel / span
    assert left.current == pytest.approx(torque / 2.0, abs=A_PER_COUNT)
    assert right.current == pytest.approx(torque, abs=A_PER_COUNT)
    for state in (left, right):
        assert state.torque == 0.0  # rby1_sdk's GetMotorStates leaves it unset
        assert state.temperature == 25 and state.torque_enable is True
        # Every value is a whole number of register counts, as on the robot.
        for value, unit in ((state.position, RAD_PER_COUNT), (state.velocity, RAD_S_PER_COUNT),
                            (state.current, A_PER_COUNT)):
            assert value / unit == pytest.approx(round(value / unit), abs=1e-6)
    # The raw registers as group_fast_sync_read returns them: 2-byte current unsigned, 4-byte values signed.
    raw_current = dict(b.group_fast_sync_read([0], SimDynamixelBus.AddrPresentCurrent, 2))[0]
    assert raw_current == round(torque / 2.0 / A_PER_COUNT) & 0xFFFF and raw_current > 0x8000
    raw_velocity = dict(b.group_fast_sync_read([0], SimDynamixelBus.AddrPresentVelocity, 4))[0]
    assert raw_velocity == round(left.velocity / RAD_S_PER_COUNT) < 0


def test_torque_off_reports_no_current_and_homing_reports_the_goal_current(server, bus) -> None:
    srv = server()
    b = bus(srv)
    _enable_position_mode(b)
    _wait_for(lambda: srv.get_targets()["homed"])
    _publish(srv, meters=(0.0, 0.0), efforts=(-40.0, -40.0))
    _wait_for(lambda: _states(b)[0].current)
    b.group_sync_write_torque_enable([(0, 0), (1, 0)])
    assert _states(b)[0].current == 0.0
    b.group_sync_write_operating_mode([(0, SimDynamixelBus.CurrentControlMode)])
    b.group_sync_write_torque_enable([(0, 1)])
    b.group_sync_write_send_torque([(0, 0.3)])
    homing = _states(b)[0]
    assert (homing.current, homing.velocity) == (pytest.approx(0.3, abs=A_PER_COUNT), 0.0)


def test_a_revision_0_plant_still_drives_position(server, bus) -> None:
    """A plant from before P3.12 sends the 16-byte packet to the state port, not to the command socket."""
    srv = server()
    state_port = _free_udp_port()
    b = bus(srv, state_port=state_port)
    _enable_position_mode(b)
    _wait_for(lambda: srv.get_targets()["homed"])
    with _client() as old_plant:
        old_plant.sendto(protocol.STATE_BASE.pack(protocol.STATE_MAGIC, 0, 1.0, 1.0, 2.0), (LOOPBACK, state_port))
        state = _states_when(b, lambda s: s[0].position < -0.78)[0]
    assert (state.velocity, state.current) == (0.0, 0.0)


def test_motor_state_fields_match_rby1_sdk() -> None:
    rby = pytest.importorskip("rby1_sdk")
    sdk_fields = {name for name in dir(rby.DynamixelBus.MotorState) if not name.startswith("_")}
    sim_state = SimDynamixelBus("sim", sim_host=LOOPBACK, cmd_port=_free_udp_port(),
                                state_port=_free_udp_port()).get_motor_states([0])[0][1]
    assert set(type(sim_state).__slots__) == sdk_fields
    reference = rby.DynamixelBus.MotorState()
    for name in sdk_fields:
        assert type(getattr(sim_state, name)) is type(getattr(reference, name)), name


# --- endpoint ----------------------------------------------------------------------------------------------------------

def _write_ready(state_home, session: str, gripper) -> None:
    directory = state_home / "rby1-sim" / session
    directory.mkdir(parents=True)
    (directory / "ready.json").write_text(json.dumps({"format": "rby1.sim.ready", "format_version": "1.0",
                                                      "gripper": gripper}), encoding="utf-8")


def test_the_bus_takes_its_endpoint_from_a_sessions_ready_json(tmp_path) -> None:
    environ = {"XDG_STATE_HOME": str(tmp_path)}
    _write_ready(tmp_path, "lab", {"cmd": "127.0.0.1:50662", "state_port": 50663, "state_host": "x"})
    assert SimDynamixelBus.for_session("lab", environ=environ).endpoint == GripperEndpoint(LOOPBACK, 50662, 50663)
    # An explicit value wins over the session's.
    assert SimDynamixelBus("sim", session="lab", environ=environ, cmd_port=50664).endpoint.cmd_port == 50664


def test_a_session_that_is_not_ready_or_has_no_gripper_is_a_config_error(tmp_path) -> None:
    environ = {"XDG_STATE_HOME": str(tmp_path)}
    with pytest.raises(ConfigError, match="is the session running"):
        SimDynamixelBus.for_session("absent", environ=environ)
    _write_ready(tmp_path, "nogripper", None)
    with pytest.raises(ConfigError, match="without the gripper bridge"):
        SimDynamixelBus.for_session("nogripper", environ=environ)


@pytest.mark.parametrize("version", ["2.0", None])
def test_a_ready_file_of_another_major_version_is_a_mismatch(version) -> None:
    document = {"format": "rby1.sim.ready", "format_version": version,
                "gripper": {"cmd": "127.0.0.1:50662", "state_port": 50663}}
    expected = session_files.READY_FORMAT_VERSION
    with pytest.raises(MismatchError, match=f"rby1.sim.ready {version}, but this rby1_sim reads {expected}") as caught:
        GripperEndpoint.from_ready(document)
    assert caught.value.exit_code == 4


def test_a_ready_file_of_a_newer_minor_version_is_read() -> None:
    document = {"format": "rby1.sim.ready", "format_version": "1.7",
                "gripper": {"cmd": "127.0.0.1:50662", "state_port": 50663}}
    assert GripperEndpoint.from_ready(document) == GripperEndpoint(LOOPBACK, 50662, 50663)


def test_the_defaults_without_a_session_are_unchanged() -> None:
    assert SimDynamixelBus("sim").endpoint == GripperEndpoint()
