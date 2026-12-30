# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""A fake rby1 Core SDK gRPC server: answers the calls a simulator reset makes and records every call.

It serves raw bytes through a generic handler, so no generated protobuf code is needed: the few messages
are written and read by hand below, with the field numbers of the rby1-sdk protos (rb/api/robot_info.proto,
power.proto, control_manager.proto, robot_state.proto, header.proto). Its control manager is a small state
machine (:class:`FakeCore` ``manager``), enough to show the order cancel, disable, power off on the wire. The real rby1_sdk client talks to it like to Core. It binds an
ephemeral port on 127.0.0.1, never Core's 50051.

The server runs in a child process: rby1_sdk's ``get_robot_info`` keeps the GIL while it waits for the
answer, so a server thread in the test's own interpreter could never answer it. Each call is appended to a
JSON-lines file the test reads.
"""
from __future__ import annotations

import argparse
import json
import subprocess
import sys
from concurrent import futures
from dataclasses import dataclass
from pathlib import Path

GET_ROBOT_INFO = "/rb.api.RobotInfoService/GetRobotInfo"
GET_CONTROL_MANAGER_STATE = "/rb.api.RobotStateService/GetControlManagerState"
CANCEL_CONTROL = "/rb.api.ControlManagerService/CancelControl"
CONTROL_MANAGER_COMMAND = "/rb.api.ControlManagerService/ControlManagerCommand"
POWER_COMMAND = "/rb.api.PowerService/PowerCommand"

POWER_ON, POWER_OFF = 1, 2  # PowerCommandRequest.Command
CM_DISABLE = 2  # ControlManagerCommandRequest.Command
_CM_STATE_IDLE, _CM_STATE_ENABLED = 1, 2  # ControlManagerState.State
_CONTROL_IDLE, _CONTROL_EXECUTING = 1, 2  # ControlManagerState.ControlState
_CODE_OK = 1  # CommonError.Code
_POWER_STATUS_SUCCESS = 1  # PowerCommandResponse.Status

# FakeCore.manager: the control manager at the first call.
MANAGER_IDLE = "idle"  # already disabled
MANAGER_ENABLED = "enabled"  # enabled, no command running
MANAGER_RUNNING = "running"  # a command runs; cancel_control ends it
MANAGER_STUCK = "stuck"  # a command runs and cancel_control does not end it (Core's loop does not advance)
MANAGERS = (MANAGER_IDLE, MANAGER_ENABLED, MANAGER_RUNNING, MANAGER_STUCK)


# -- protobuf wire format (only varint and length-delimited fields are needed) -------------------------------------

def _varint(value: int) -> bytes:
    out = bytearray()
    while True:
        byte, value = value & 0x7F, value >> 7
        out.append(byte | (0x80 if value else 0))
        if not value:
            return bytes(out)


def _field_varint(number: int, value: int) -> bytes:
    return _varint(number << 3) + _varint(value)


def _field_bytes(number: int, value: bytes) -> bytes:
    return _varint(number << 3 | 2) + _varint(len(value)) + value


def parse_fields(data: bytes) -> dict[int, list]:
    """Top-level fields of a message: ``{number: [int or bytes, ...]}``."""
    fields: dict[int, list] = {}
    i = 0

    def read_varint() -> int:
        nonlocal i
        shift = result = 0
        while True:
            byte = data[i]
            i += 1
            result |= (byte & 0x7F) << shift
            shift += 7
            if not byte & 0x80:
                return result

    while i < len(data):
        key = read_varint()
        number, wire = key >> 3, key & 7
        if wire == 0:
            fields.setdefault(number, []).append(read_varint())
        elif wire == 2:
            length = read_varint()
            fields.setdefault(number, []).append(data[i:i + length])
            i += length
        elif wire == 1:
            i += 8
        elif wire == 5:
            i += 4
        else:
            raise ValueError(f"wire type {wire}")
    return fields


def robot_info_response(model_name: str, model_version: str, dof: int) -> bytes:
    """GetRobotInfoResponse{robot_info = RobotInfo{robot_model_name, robot_model_version, degree_of_freedom,
    joint_infos}}."""
    joints = b"".join(_field_bytes(5, _field_bytes(1, f"joint_{i}".encode())) for i in range(dof))
    info = (_field_bytes(12, model_name.encode()) + _field_bytes(16, model_version.encode())
            + _field_varint(4, dof) + joints)
    return _field_bytes(2, info)


# The host's default Core and plant ports (DEC-18): a test server must never take one of them.
RESERVED_PORTS = frozenset({50051, 5005, 5006, 5007, 5008})


class FakeControlManager:
    """Core's rule that matters to the reset: no disable while a command runs."""

    def __init__(self, manager: str) -> None:
        self.state = _CM_STATE_IDLE if manager == MANAGER_IDLE else _CM_STATE_ENABLED
        self.running = manager in (MANAGER_RUNNING, MANAGER_STUCK)
        self.cancel_ends_command = manager != MANAGER_STUCK

    def message(self) -> bytes:
        """ControlManagerState{state, control_state}."""
        control = _CONTROL_EXECUTING if self.running else _CONTROL_IDLE
        return _field_varint(1, self.state) + _field_varint(3, control)

    def cancel(self) -> None:
        if self.cancel_ends_command:
            self.running = False

    def disable(self) -> None:
        if self.state == _CM_STATE_ENABLED and not self.running:
            self.state = _CM_STATE_IDLE


def answer(method: str, model_name: str, model_version: str, dof: int, manager: FakeControlManager) -> bytes:
    if method == GET_ROBOT_INFO:
        return robot_info_response(model_name, model_version, dof)
    if method == GET_CONTROL_MANAGER_STATE:
        return _field_bytes(2, manager.message())
    if method == CANCEL_CONTROL:
        manager.cancel()
        return _field_bytes(1, _field_bytes(4, _field_varint(1, _CODE_OK)))
    if method == CONTROL_MANAGER_COMMAND:
        manager.disable()  # the reset sends no other command
        return _field_bytes(2, manager.message())
    if method == POWER_COMMAND:
        return _field_varint(2, _POWER_STATUS_SUCCESS)
    return b""  # any other call: an empty (default) response


def serve(model_name: str, model_version: str, dof: int, manager_kind: str, calls_file: Path) -> None:
    """Child process: serve until killed; print the port once, append ``{"method", "request"}`` per call."""
    import threading

    import grpc

    manager = FakeControlManager(manager_kind)
    lock = threading.Lock()  # two server threads: one call at a time keeps the state machine and the file in order

    def handle(method: str):
        def unary(request: bytes, _context) -> bytes:
            with lock:
                with calls_file.open("a") as out:
                    out.write(json.dumps({"method": method, "request": request.hex()}) + "\n")
                return answer(method, model_name, model_version, dof, manager)

        return grpc.unary_unary_rpc_method_handler(unary)

    class Handler(grpc.GenericRpcHandler):
        def service(self, handler_call_details):
            return handle(handler_call_details.method)

    # The kernel's ephemeral range contains 50051: draw again rather than serve on Core's port.
    while True:
        server = grpc.server(futures.ThreadPoolExecutor(max_workers=2))
        server.add_generic_rpc_handlers((Handler(),))
        port = server.add_insecure_port("127.0.0.1:0")
        if port not in RESERVED_PORTS:
            break
        server.stop(grace=None)
    server.start()
    print(port, flush=True)
    server.wait_for_termination()


@dataclass
class FakeCore:
    """What the fake Core reports."""

    model_name: str = "A"
    model_version: str = "v1.2"
    dof: int = 24
    manager: str = MANAGER_ENABLED


class FakeCoreServer:
    """``with FakeCoreServer(core, tmp_path) as port: ...`` serves ``core`` on 127.0.0.1:port in a child process."""

    def __init__(self, core: FakeCore, work_dir: Path) -> None:
        self.core = core
        self.calls_file = Path(work_dir) / "fake_core_calls.jsonl"
        self.calls_file.write_text("")
        self._process: subprocess.Popen | None = None

    def __enter__(self) -> int:
        self._process = subprocess.Popen(
            [sys.executable, __file__, self.core.model_name, self.core.model_version, str(self.core.dof),
             self.core.manager, str(self.calls_file)], stdout=subprocess.PIPE, text=True)
        line = self._process.stdout.readline()
        if not line.strip().isdigit():
            self._process.kill()
            raise RuntimeError("the fake Core server did not start")
        self.port = int(line)
        return self.port

    def __exit__(self, *_exc) -> None:
        self._process.kill()
        self._process.wait(timeout=10)

    def calls(self) -> list[tuple[str, dict[int, list]]]:
        """``(method, request fields)`` of every call so far, in order."""
        # A handler writes and closes its line before it answers, so every answered call is in the file.
        lines = self.calls_file.read_text().splitlines()
        return [(entry["method"], parse_fields(bytes.fromhex(entry["request"])))
                for entry in map(json.loads, lines)]

    def methods(self) -> list[str]:
        return [method for method, _ in self.calls()]


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="fake rby1 Core SDK gRPC server (tests only)")
    parser.add_argument("model_name")
    parser.add_argument("model_version")
    parser.add_argument("dof", type=int)
    parser.add_argument("manager", choices=MANAGERS)
    parser.add_argument("calls_file", type=Path)
    args = parser.parse_args()
    serve(args.model_name, args.model_version, args.dof, args.manager, args.calls_file)
