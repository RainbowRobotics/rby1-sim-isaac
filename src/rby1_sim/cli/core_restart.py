# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""``rby1-sim core restart``: restart only a session's Core; the plant links again without an Isaac Sim restart.

Core runs as a ``docker exec`` child of the session's own ``rby1-sim run``, which ends the session when Core ends.
So this command does not touch Core itself; it asks that run, through a request file it polls (as ``stop`` does),
and the run stops Core, starts it again and says so in a state file. The plant notices the silence within
``T_RELINK`` and links to the new Core with ``epoch + 1`` (plant protocol v1, P3.01), physics held meanwhile.

1. With ``--control-override``: merge the patches over the image's control JSON inside the session container
   (:mod:`rby1_sim.isaac.core_control`, sent as source) and write the effective document there. A patch that
   fails a check, or changes what the running plant applies (it keeps its own document), exits 3 or 4 before
   Core is touched.
2. Write ``core-restart.request``; wait for the run's answer in ``core-restart.state``. The request stays until the
   plant links to the new Core (or the session ends), so a second restart meanwhile is refused instead of
   replacing a Core the first one still waits for.
3. Wait until ready.json names a new epoch (the plant linked to the new Core), relaying the plant's link lines.
4. Print Core's ``[App] Control JSON: ... (effective sha256 ...)`` line from core.log on stdout, check that the hash
   is the one step 1 computed, and that Core's gRPC port answers.

Every Core call happens in the session's network namespace: a restart never reaches the host's Core at 50051.
"""
from __future__ import annotations

import datetime
import json
import os
import re
import uuid
from collections.abc import Callable, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import TextIO

from rby1_sim.cli import diagnostics, host, isolation, sessions
from rby1_sim.cli.docker import last_line
from rby1_sim.cli.sessions import OpsHost, SessionState, SessionView
from rby1_sim.common.errors import ConfigError, ExitCode, MismatchError, PeerLostError
from rby1_sim.config import profile as run_profile
from rby1_sim.models import control as control_json
from rby1_sim.models import registry

DEFAULT_TIMEOUT_S = 120.0
POLL_S = 0.2
# The control helper's result line (rby1_sim.isaac.core_control.RESULT_PREFIX; tests keep the two equal).
RESULT_PREFIX = "rby1-sim-core-control: "
REQUEST_FORMAT = "rby1.sim.core-restart-request"
STATE_FORMAT = "rby1.sim.core-restart-state"
FORMAT_VERSION = "1.0"
# Core's start-up line about its control JSON (core/main.cpp), or the one of a Core image without control files.
CORE_CONTROL_LINE = re.compile(r"\[App\] (?:Control JSON: .*|No control JSON .*)$")
CORE_SHA256 = re.compile(r"effective sha256 ([0-9a-f]{64})")
_PLANT_LINK_PREFIX = "[CoreLink] "


class Phase:
    """How far the run got with a restart (``core-restart.state``)."""

    STARTED = "started"  # the old Core ended and app_main was started again
    LINKED = "linked"  # and the plant linked to it: the restart is closed
    FAILED = "failed"  # nothing was restarted; ``message`` says why


# --- the files the command and the run exchange ----------------------------------------------------------------------


@dataclass(frozen=True)
class RestartRequest:
    """``core-restart.request``: one restart; ``control_json`` is the container path of the document Core is to
    run, None to keep the one it runs now."""

    id: str
    control_json: str | None
    requested_by: int
    requested_at: str

    def render(self) -> str:
        return json.dumps({"format": REQUEST_FORMAT, "format_version": FORMAT_VERSION, "id": self.id,
                           "control_json": self.control_json, "requested_by": self.requested_by,
                           "requested_at": self.requested_at}, indent=2) + "\n"

    @classmethod
    def parse(cls, text: str) -> RestartRequest | None:
        document = _document(text, REQUEST_FORMAT)
        if document is None or not isinstance(document.get("id"), str):
            return None
        control = document.get("control_json")
        return cls(document["id"], control if isinstance(control, str) else None,
                   _integer(document.get("requested_by")) or 0, str(document.get("requested_at") or ""))


@dataclass(frozen=True)
class RestartState:
    """``core-restart.state``: the run's answer to the request ``id``."""

    id: str
    phase: str
    message: str
    # Size of core.log when the new Core started: its start-up lines follow.
    core_log_offset: int = 0
    previous_exit: int | None = None

    def render(self) -> str:
        return json.dumps({"format": STATE_FORMAT, "format_version": FORMAT_VERSION, "id": self.id,
                           "phase": self.phase, "message": self.message, "core_log_offset": self.core_log_offset,
                           "previous_exit": self.previous_exit}, indent=2) + "\n"

    @classmethod
    def parse(cls, text: str) -> RestartState | None:
        document = _document(text, STATE_FORMAT)
        if document is None or not isinstance(document.get("id"), str):
            return None
        return cls(document["id"], str(document.get("phase")), str(document.get("message") or ""),
                   _integer(document.get("core_log_offset")) or 0, _integer(document.get("previous_exit")))


def _integer(value: object) -> int | None:
    # A hand-edited or foreign file must not end the run that reads it: anything but an integer counts as absent.
    return value if isinstance(value, int) and not isinstance(value, bool) else None


def _document(text: str, expected: str) -> dict | None:
    try:
        document = json.loads(text)
    except ValueError:
        return None
    if not isinstance(document, dict) or document.get("format") != expected:
        return None
    return document if str(document.get("format_version", "")).partition(".")[0] == "1" else None


def read_request(path: Path) -> RestartRequest | None:
    try:
        return RestartRequest.parse(path.read_text(encoding="utf-8"))
    except (OSError, UnicodeDecodeError):
        return None


def read_state(path: Path) -> RestartState | None:
    try:
        return RestartState.parse(path.read_text(encoding="utf-8"))
    except (OSError, UnicodeDecodeError):
        return None


# --- the command -----------------------------------------------------------------------------------------------------


def parse_overrides(values: Sequence[str]) -> list[control_json.ControlOverride]:
    """Each ``--control-override`` value is a JSON object, or the path of a file that holds one (exit 3 otherwise).

    A value that starts with ``{`` is JSON; anything else names a file, so a typo in JSON is not read as a path.
    """
    layers = []
    for index, value in enumerate(values, start=1):
        source = f"--control-override #{index}" if len(values) > 1 else "--control-override"
        if value.lstrip().startswith("{"):
            text = value
        else:
            source = f"{source} {value}"
            try:
                text = Path(value).read_text(encoding="utf-8")
            except (OSError, UnicodeDecodeError) as error:
                raise ConfigError(f"--control-override {value!r}: not a JSON object and not a readable file "
                                  f"({error.strerror if isinstance(error, OSError) else error})") from None
        try:
            patch = control_json.loads_strict(text, source)
        except control_json.ControlJsonError as error:
            raise ConfigError(f"{source}: not valid JSON: {error.finding.message}") from None
        if not isinstance(patch, dict):
            raise ConfigError(f"{source}: must be a JSON object")
        layers.append(control_json.ControlOverride(source=source, patch=patch, text=text))
    return layers


@dataclass(frozen=True)
class RestartResult:
    epoch_before: int
    epoch_after: int
    # Core's control JSON start-up line, from "[App]" on.
    control_line: str
    # The hash the control helper computed for --control-override; None when Core kept its document.
    expected_sha256: str | None

    @property
    def core_sha256(self) -> str | None:
        match = CORE_SHA256.search(self.control_line)
        return match.group(1) if match else None


def restart_core(ops: OpsHost, name: str, overrides: Sequence[control_json.ControlOverride], *,
                 timeout_s: float = DEFAULT_TIMEOUT_S, err: TextIO,
                 say: Callable[[str], None]) -> RestartResult:
    """Restart the Core of a ready session; DEC-08: 3 not ready or an invalid override, 4 an override of another
    contract or a Core that runs another document, 5 when Core or the plant does not come back."""
    view = _ready_view(ops, name)
    epoch = view.epoch
    assert epoch is not None
    request_file = view.state_dir / isolation.CORE_RESTART_REQUEST_FILE
    if request_file.exists():
        raise ConfigError(f"a Core restart of session {name!r} is already in progress ({request_file}); wait for it")
    restart_id = uuid.uuid4().hex
    control, expected = (None, None)
    if overrides:
        control, expected = _write_control(ops, view, overrides, restart_id, err)
        say(f"control JSON for the new Core: {control} (sha256 {expected})")
    tail = diagnostics.LogTail(view.state_dir / "plant.log")
    request = RestartRequest(restart_id, control, os.getpid(),
                             ops.now().astimezone(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"))
    _create_request(request_file, request.render(), name)
    say(f"Core restart requested (epoch {epoch}); the plant holds physics until the new Core links")
    deadline = ops.clock() + timeout_s
    state = _wait_for_answer(ops, view, restart_id, deadline, timeout_s)
    if state.phase not in (Phase.STARTED, Phase.LINKED):
        raise PeerLostError(f"session {name!r}: Core was not restarted: {state.message}")
    say(state.message)
    current = _wait_for_link(ops, view, epoch, restart_id, tail, deadline, timeout_s, err, say)
    line = _core_control_line(ops, view, state.core_log_offset, deadline)
    if line is None:
        raise PeerLostError(f"the new Core linked but logged no control JSON line within {timeout_s:g} s; see "
                            f"{view.state_dir / 'core.log'}")
    result = RestartResult(epoch, current.epoch or epoch, line, expected)
    if expected is not None and result.core_sha256 != expected:
        raise MismatchError(f"the new Core runs control JSON sha256 {result.core_sha256}, not the {expected} of "
                            "--control-override; see the line above")
    if ops.docker.call(*isolation.grpc_probe_args(view.container)).returncode != 0:
        raise PeerLostError(f"the new Core's gRPC port does not answer; see {view.state_dir / 'core.log'}")
    return result


def _ready_view(ops: OpsHost, name: str) -> SessionView:
    view = sessions.inspect_session(ops, name)
    if view.state is not SessionState.READY or view.epoch is None:
        hint = sessions.HINTS.get(view.state, "start it with rby1-sim run")
        raise ConfigError(f"session {name!r} is {view.state.value}, not ready; {hint.format(name=name)}")
    return view


def _robot(view: SessionView) -> registry.ModelId:
    robot = (view.ready or {}).get("robot") or {}
    return registry.ModelId(str(robot.get("model")), str(robot.get("version")))


def _helper_source() -> str:
    # Read as text, never imported here: it runs on the image's rby1_sim, the one that matches the image's Core.
    return (Path(__file__).resolve().parents[1] / "isaac" / "core_control.py").read_text(encoding="utf-8")


def _write_control(ops: OpsHost, view: SessionView, overrides: Sequence[control_json.ControlOverride],
                   restart_id: str, err: TextIO) -> tuple[str, str]:
    """Merge and check the overrides in the session container; returns the document's path there and its hash."""
    model = _robot(view)
    # On the host first, with the schema the host has: a patch of an unknown key is refused without docker.
    run_profile.check_control_overrides(tuple(overrides), model)
    out = f"{isolation.CONTAINER_CORE_RESTART_DIR}/{restart_id}.json"
    # The image's own Python (the MuJoCo image has no /isaac-sim/python.sh), as reset uses.
    image_python = sessions.container_runtime(ops, view.container).image_python
    args = ["exec", view.container, image_python, "-c", _helper_source(), "--model", model.robot,
            "--version", model.version, "--out", out]
    for layer in overrides:
        args += ["--override", layer.text if layer.text is not None else json.dumps(layer.patch)]
    result = ops.docker.call(*args)
    document = _result_line(result.stdout or "")
    if document is None:
        raise PeerLostError(f"the control JSON step in {view.container} printed no result ({last_line(result)})")
    if "error" in document:
        code = int(document.get("exit_code") or ExitCode.CONFIG)
        error_type = MismatchError if code == ExitCode.MISMATCH else ConfigError
        raise error_type(f"--control-override refused: {document['error']}")
    for note in document.get("notes") or ():
        print(f"core restart: note: {note}", file=err, flush=True)
    return str(document["path"]), str(document["sha256"])


def _result_line(stdout: str) -> dict | None:
    for line in reversed(stdout.splitlines()):
        if line.startswith(RESULT_PREFIX):
            try:
                document = json.loads(line.removeprefix(RESULT_PREFIX))
            except ValueError:
                return None
            return document if isinstance(document, dict) else None
    return None


def _create_request(path: Path, text: str, name: str) -> None:
    """Write the request only if none is pending: two restarts at once would answer each other's request."""
    temporary = path.with_name(f".{path.name}.{os.getpid()}.tmp")
    temporary.write_text(text, encoding="utf-8")
    try:
        os.link(temporary, path)  # atomic and exclusive, unlike a rename
    except FileExistsError:
        raise ConfigError(f"a Core restart of session {name!r} is already in progress ({path}); wait for it") \
            from None
    finally:
        temporary.unlink(missing_ok=True)


def _still_ready(ops: OpsHost, view: SessionView) -> SessionView:
    current = sessions.inspect_session(ops, view.name)
    if current.state is not SessionState.READY:
        # The run ends the session when the new Core exits (an invalid document exits 3) or the plant gives up.
        raise PeerLostError(f"session {view.name!r} stopped being ready during the Core restart (now "
                            f"{current.state.value}); see {view.state_dir / 'core.log'} and "
                            f"{view.state_dir / 'plant.log'}")
    return current


def _wait_for_answer(ops: OpsHost, view: SessionView, restart_id: str, deadline: float,
                     timeout_s: float) -> RestartState:
    state_file = view.state_dir / isolation.CORE_RESTART_STATE_FILE
    while True:
        state = read_state(state_file)
        if state is not None and state.id == restart_id:
            return state
        _still_ready(ops, view)
        if ops.clock() >= deadline:
            _withdraw_request(view.state_dir / isolation.CORE_RESTART_REQUEST_FILE, restart_id)
            raise PeerLostError(f"rby1-sim run did not take the Core restart request within {timeout_s:g} s "
                                "(an rby1-sim run older than core restart?)")
        ops.sleep(POLL_S)


def _wait_for_link(ops: OpsHost, view: SessionView, epoch: int, restart_id: str, tail: diagnostics.LogTail,
                   deadline: float, timeout_s: float, err: TextIO, say: Callable[[str], None]) -> SessionView:
    while True:
        for line in tail.lines():
            if line.startswith(_PLANT_LINK_PREFIX):
                print(line, file=err, flush=True)
        current = _still_ready(ops, view)
        if current.epoch is not None and current.epoch > epoch:
            say(f"the plant linked to the new Core at epoch {current.epoch}")
            return current
        if ops.clock() >= deadline:
            # Close this restart, so another one may follow; the run still takes the plant's late link.
            _withdraw_request(view.state_dir / isolation.CORE_RESTART_REQUEST_FILE, restart_id)
            dump = diagnostics.request_thread_dump(ops.docker, view.container, view.state_dir / "plant.log")
            raise PeerLostError(f"the plant did not link to the new Core within {timeout_s:g} s (epoch still "
                                f"{epoch}); {dump}; see {view.state_dir / 'plant.log'} and "
                                f"{view.state_dir / 'core.log'}")
        ops.sleep(POLL_S)


def _withdraw_request(path: Path, restart_id: str) -> None:
    request = read_request(path)
    if request is not None and request.id == restart_id:
        path.unlink(missing_ok=True)


def _core_control_line(ops: OpsHost, view: SessionView, offset: int, deadline: float) -> str | None:
    """Core's control JSON start-up line among the lines it wrote to core.log after ``offset``."""
    path = view.state_dir / "core.log"
    while True:
        try:
            with path.open("r", encoding="utf-8", errors="replace") as log:
                log.seek(offset)
                text = log.read()
        except OSError:
            text = ""
        for line in text.splitlines():
            match = CORE_CONTROL_LINE.search(line)
            if match:
                return match.group(0)
        if ops.clock() >= deadline:
            return None
        ops.sleep(POLL_S)


def describe(result: RestartResult) -> list[str]:
    """What the restart left, for the terminal."""
    kept = "the control JSON it ran" if result.expected_sha256 is None else "the --control-override document"
    return [f"core restart done: epoch {result.epoch_before} -> {result.epoch_after}, Core runs {kept}; it starts "
            "powered off, servo off: power on, servo on and enable the control manager to move again"]


# Writers of the run's side, kept next to the readers above.
def write_state(path: Path, state: RestartState) -> None:
    host.write_private_file(path, state.render())
