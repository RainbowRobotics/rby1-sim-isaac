# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""What a session needs from the host besides Docker: its state directory, port checks and locks, the NVIDIA
license consent and an X11 cookie for the container.

Nothing here needs root: the state directory is the user's, the port check reads the kernel's socket tables, the
cookie is written with ``xauth`` into a file only the session's container reads (no ``xhost``, no ACL, no sudo).
"""
from __future__ import annotations

import datetime
import ipaddress
import os
import re
import shutil
import socket
import subprocess
import time
from collections.abc import Callable, Iterable, Mapping
from contextlib import suppress
from dataclasses import dataclass
from pathlib import Path

from rby1_sim.cli import processes
from rby1_sim.common.errors import ConfigError
# Re-exported: the session directory rule is shared with host-side clients (SimDynamixelBus reads ready.json).
from rby1_sim.common.session_files import state_dir  # noqa: F401
from rby1_sim.common.usage_data import TELEMETRY_OFF_VARIABLE

try:
    import tomllib
except ModuleNotFoundError:  # Python < 3.11 (Ubuntu 22.04)
    import tomli as tomllib

# --- directories ----------------------------------------------------------------------------------------------------


def _home(environ: Mapping[str, str]) -> Path:
    return Path(environ["HOME"]) if environ.get("HOME") else Path.home()


def config_dir(environ: Mapping[str, str]) -> Path:
    """``${XDG_CONFIG_HOME:-$HOME/.config}/rby1-sim`` (decisions.md, user side)."""
    base = environ.get("XDG_CONFIG_HOME") or str(_home(environ) / ".config")
    return Path(base).expanduser() / "rby1-sim"


def _xdg(environ: Mapping[str, str], name: str) -> Path | None:
    # The XDG base directory spec: a relative path in these variables is invalid and ignored. It matters here, as
    # the session directory becomes a docker bind mount source, which must be absolute.
    value = environ.get(name)
    return Path(value) if value and Path(value).is_absolute() else None


def port_lock_root(environ: Mapping[str, str]) -> Path:
    """The DEC-18 lock root every harness and session of a host shares."""
    explicit = environ.get("RBY1_SIM_PORT_LOCK_DIR")
    if explicit:
        return Path(explicit)
    return (_xdg(environ, "XDG_RUNTIME_DIR") or Path("/tmp")) / "rby1-sim" / "port-locks"


def prepare_state_dir(path: Path) -> Path:
    """Create the session directory with mode 0700.

    The files the container reads (profile, X11 cookie) are world-readable inside it, because the container user
    (uid 1234) is not the host user; the 0700 directory keeps every other host user from reaching them.
    """
    try:
        path.mkdir(parents=True, exist_ok=True)
        path.chmod(0o700)
    except OSError as error:
        raise ConfigError(f"cannot create the session directory {path}: {error}") from None
    return path


def write_container_file(path: Path, text: str) -> Path:
    """A file the container user reads through a read-only bind mount (see :func:`prepare_state_dir`)."""
    temporary = path.with_name(f".{path.name}.tmp")
    temporary.write_text(text, encoding="utf-8")
    temporary.chmod(0o644)
    os.replace(temporary, path)
    return path


def write_private_file(path: Path, text: str) -> Path:
    """A file only host commands read, written whole (a reader sees the old file or the new one)."""
    temporary = path.with_name(f".{path.name}.tmp")
    temporary.write_text(text, encoding="utf-8")
    os.replace(temporary, path)
    return path


def sessions_root(environ: Mapping[str, str]) -> Path:
    """The directory that holds every session directory (:func:`state_dir`)."""
    return state_dir(environ, "_").parent


# --- the process that owns a session ---------------------------------------------------------------------------------

@dataclass(frozen=True)
class RunnerRecord:
    """``runner.pid``: the ``rby1-sim run`` process that owns a session, and the session it owns.

    ``started`` is the process's start time (:mod:`rby1_sim.cli.processes`): with it a PID that the system gave to
    another program since, also another session's run, is not taken for the owner. Empty when the host could not
    tell it; such a record is judged by its PID alone.
    """

    pid: int
    session: str
    started: str = ""

    def render(self) -> str:
        return f"pid={self.pid}\nsession={self.session}\nstarted={self.started}\n"

    @classmethod
    def parse(cls, text: str) -> RunnerRecord | None:
        """None for a record without a PID or a session: nothing it names can be checked."""
        fields = dict(line.partition("=")[::2] for line in text.splitlines() if "=" in line)
        pid, session = fields.get("pid", "").strip(), fields.get("session", "").strip()
        if not pid.isdigit() or not session:
            return None
        return cls(int(pid), session, fields.get("started", "").strip())

    @classmethod
    def of_process(cls, pid: int, session: str, probe: processes.ProcessProbe | None = None) -> RunnerRecord:
        return cls(pid, session, (probe or processes.PROBE).start_token(pid) or "")


def read_runner_record(path: Path) -> RunnerRecord | None:
    """A session's ``runner.pid``, None when the file is missing or names no run."""
    try:
        return RunnerRecord.parse(path.read_text(encoding="utf-8"))
    except (OSError, UnicodeDecodeError):
        return None


def runner_alive(record: RunnerRecord | None, session: str, probe: processes.ProcessProbe | None = None) -> bool:
    """Whether the run that ``record`` names still runs and owns ``session``.

    The PID must run and, where both start times are known, have started when the record says: a reused PID, even
    one of another session's run, is not the owner.
    """
    if record is None or record.session != session or record.pid <= 0:
        return False
    probe = probe or processes.PROBE
    if not probe.running(record.pid):
        return False
    if not record.started:
        return True
    started = probe.start_token(record.pid)
    # Unknown now (the process ended a moment ago, or cannot be read): its PID ran, so on the safe side.
    return started is None or started == record.started


# --- ports ----------------------------------------------------------------------------------------------------------

_PROC_TABLES = {"tcp": ("/proc/net/tcp", "/proc/net/tcp6"), "udp": ("/proc/net/udp", "/proc/net/udp6")}
_TCP_LISTEN = "0A"


@dataclass(frozen=True)
class Port:
    number: int
    protocol: str  # "tcp" or "udp"

    def __str__(self) -> str:
        return f"{self.protocol}:{self.number}"


def ports_in_use(ports: Iterable[Port], read: Callable[[str], str] | None = None) -> list[Port]:
    """The ports some socket of this network namespace has bound (TCP listening, UDP bound), as ``ss -tlnu`` shows.

    Reads the kernel's tables instead of binding a test socket: a check must not take the port it checks, and
    another session may be about to. On a host without ``/proc/net`` (macOS, Windows) nothing is reported and
    Docker's own refusal of a taken port is the check.
    """
    read = read or _read_text
    busy: dict[str, set[int]] = {}
    for protocol, tables in _PROC_TABLES.items():
        numbers: set[int] = set()
        for table in tables:
            try:
                text = read(table)
            except OSError:
                continue
            numbers |= _bound_ports(text, listening_only=protocol == "tcp")
        busy[protocol] = numbers
    return [port for port in ports if port.number in busy.get(port.protocol, set())]


def _read_text(path: str) -> str:
    return Path(path).read_text(encoding="ascii", errors="replace")


def _bound_ports(table: str, listening_only: bool) -> set[int]:
    numbers = set()
    for row in table.splitlines()[1:]:
        fields = row.split()
        if len(fields) < 4 or ":" not in fields[1]:
            continue
        if listening_only and fields[3] != _TCP_LISTEN:
            continue
        numbers.add(int(fields[1].rsplit(":", 1)[1], 16))
    return numbers


_DISCARD_PORT = 9  # RFC 863; connecting a UDP socket sends nothing, it only needs some port number


def address_is_local(address: str) -> bool:
    """Whether ``address`` (an IPv4 or IPv6 literal) is one of this host that a client can connect to.

    Binds port 0, so it never takes a port a session is about to use. Linux and Docker also bind the broadcast
    address of a local subnet, which no client can connect to; the kernel refuses to connect a socket without
    ``SO_BROADCAST`` to one. The wildcard address (``0.0.0.0``, ``::``) names every address of the host; Windows does
    not connect to it.
    """
    family = socket.AF_INET6 if ":" in address else socket.AF_INET
    try:
        with socket.socket(family, socket.SOCK_DGRAM) as probe:
            probe.bind((address, 0))
            if not ipaddress.ip_address(address).is_unspecified:
                probe.connect((address, _DISCARD_PORT))
    except OSError:
        return False
    return True


# DEC-18 lock record, shared with tools/golden/harness.sh: the same file name and lines, so each tool sees the
# other's locks as held.
OWNER_FILE = "owner"
# The first P3.09 commits wrote only the PID, in this file; it is still read.
_LEGACY_PID_FILE = "pid"
# A lock directory exists for a moment before its owner record (mkdir, then the record): within this age a lock
# without a record is held, after it the creator is taken to have died in between.
OWNERLESS_GRACE_S = 10.0
# What PortLock._record returns for a record it cannot judge.
_UNREADABLE = "unreadable"


@dataclass(frozen=True)
class LockOwner:
    """The ``owner`` record of a DEC-18 lock: the container that will hold the port, and the process taking it."""

    container: str = ""
    pid: int | None = None
    created: str = ""

    def render(self) -> str:
        return f"container={self.container}\npid={'' if self.pid is None else self.pid}\ncreated={self.created}\n"

    @classmethod
    def parse(cls, text: str) -> LockOwner | None:
        """None for a record that names neither a container nor a PID: its owner cannot be checked."""
        fields = dict(line.partition("=")[::2] for line in text.splitlines() if "=" in line)
        pid_text = fields.get("pid", "").strip()
        pid = int(pid_text) if pid_text.isdigit() else None
        owner = cls(fields.get("container", "").strip(), pid, fields.get("created", "").strip())
        return owner if owner.container or owner.pid is not None else None


class PortLock:
    """The DEC-18 per-port lock: a directory created with ``mkdir`` (atomic), holding the :class:`LockOwner` record.

    A lock is stale, and taken over, only when its record names a container that is not running and a PID that
    is not running. Anything this lock cannot judge (no record yet, an unreadable record) counts as held: a refused
    start (exit 3) costs a retry, a stolen port costs a session. Takeovers of one port are serialised by a second
    ``mkdir`` lock, so two processes that both find the same stale lock cannot remove each other's new one.

    Not a context manager on purpose: the session holds its locks from before ``docker run`` until its cleanup,
    across several methods.
    """

    def __init__(self, root: Path, port: Port, *, container: str, pid: int | None = None,
                 container_running: Callable[[str], bool] | None = None,
                 clock: Callable[[], float] = time.time):
        self.root = root
        self.path = root / str(port.number)
        self.port = port
        self.owner = LockOwner(container, os.getpid() if pid is None else pid)
        # None: containers cannot be asked about, so a lock naming one counts as held.
        self._container_running = container_running
        self._clock = clock
        self.held = False

    def acquire(self) -> None:
        try:
            self.root.mkdir(parents=True, exist_ok=True)
            try:
                self.path.mkdir()
            except FileExistsError:
                self._take_over_stale()
            else:
                self._write_owner()
        except OSError as error:
            raise ConfigError(f"cannot take the port lock {self.path}: {error}") from None
        self.held = True

    def release(self) -> None:
        if not self.held:
            return
        self.held = False
        # Only our own record: a lock that someone took over (it looked stale to them) is theirs now.
        record = self._record()
        if isinstance(record, LockOwner) and (record.container, record.pid) == (self.owner.container,
                                                                                 self.owner.pid):
            with suppress(OSError):
                self._discard(self.path)

    def holder(self) -> str | None:
        """Who holds the port's lock now, None when it is free or stale (``rby1-sim doctor``; takes nothing)."""
        return self._holder()

    # --- internals ---------------------------------------------------------------------------------------------------

    def _take_over_stale(self) -> None:
        mutex = self.root / f".{self.port.number}.takeover"
        try:
            mutex.mkdir()
        except FileExistsError:
            if not self._older_than_grace(mutex):
                raise ConfigError(f"port {self.port.number} is being locked by another process (lock "
                                  f"{self.path}); choose another port") from None
            # A takeover whose process died; nothing else ever removes it.
            mutex.rmdir()
            mutex.mkdir()
        try:
            holder = self._holder()
            if holder is not None:
                raise ConfigError(f"port {self.port.number} is locked by {holder} (another session or harness on "
                                  f"this host, lock {self.path}); choose another port")
            with suppress(FileNotFoundError):
                self._discard(self.path)
            try:
                self.path.mkdir()
            except FileExistsError:
                # A plain mkdir won the port while the stale lock was away.
                raise ConfigError(f"port {self.port.number} was just locked by another process (lock "
                                  f"{self.path}); choose another port") from None
            self._write_owner()
        finally:
            with suppress(OSError):
                mutex.rmdir()

    def _holder(self) -> str | None:
        """Who holds the existing lock, or None when it is stale."""
        record = self._record()
        if record is None:
            try:
                fresh = not self._older_than_grace(self.path)
            except FileNotFoundError:
                return None
            return "a process that is creating it (no owner record yet)" if fresh else None
        if record == _UNREADABLE:
            return "an owner this version cannot check (unreadable owner record)"
        assert isinstance(record, LockOwner)
        if record.container and (self._container_running is None or self._container_running(record.container)):
            return f"container {record.container}"
        if record.pid is not None and _pid_running(record.pid):
            return f"process {record.pid}"
        return None

    def _record(self) -> LockOwner | str | None:
        """The lock's owner, "unreadable" for a record that cannot be judged, None when it has none (yet)."""
        try:
            text = (self.path / OWNER_FILE).read_text(encoding="utf-8")
        except FileNotFoundError:
            try:
                legacy = (self.path / _LEGACY_PID_FILE).read_text(encoding="ascii").strip()
            except FileNotFoundError:
                return None
            except (OSError, UnicodeDecodeError):
                return _UNREADABLE
            return LockOwner(pid=int(legacy)) if legacy.isdigit() else _UNREADABLE
        except (OSError, UnicodeDecodeError):
            return _UNREADABLE
        return LockOwner.parse(text) or _UNREADABLE

    def _write_owner(self) -> None:
        created = datetime.datetime.fromtimestamp(self._clock(), datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
        record = LockOwner(self.owner.container, self.owner.pid, created)
        # Written whole and renamed: a reader sees no record or a complete one, never a partial line.
        temporary = self.path / f".{OWNER_FILE}.tmp"
        temporary.write_text(record.render(), encoding="utf-8")
        os.replace(temporary, self.path / OWNER_FILE)

    def _older_than_grace(self, path: Path) -> bool:
        return self._clock() - path.stat().st_mtime > OWNERLESS_GRACE_S

    def _discard(self, path: Path) -> None:
        # Renamed away first, so the port's directory disappears in one step and a new lock can never be removed
        # half-way by the cleanup of the old one.
        tombstone = self.root / f".{self.port.number}.removed-{self.owner.pid}-{time.monotonic_ns()}"
        os.rename(path, tombstone)
        shutil.rmtree(tombstone, ignore_errors=True)


def release_locks_of(root: Path, container: str) -> list[int]:
    """Remove the DEC-18 locks that name ``container`` and no running process: what a killed session left behind.

    For ``rby1-sim stop`` once the session's container is gone. A lock whose process still runs stays: that process
    (a run still cleaning up, or one that just took the port over) releases it itself.
    """
    released = []
    try:
        entries = sorted(root.iterdir())
    except OSError:
        return released
    for entry in entries:
        if not entry.name.isdigit() or not entry.is_dir():
            continue
        try:
            owner = LockOwner.parse((entry / OWNER_FILE).read_text(encoding="utf-8"))
        except (OSError, UnicodeDecodeError):
            continue
        if owner is None or owner.container != container or (owner.pid is not None and _pid_running(owner.pid)):
            continue
        tombstone = root / f".{entry.name}.removed-{os.getpid()}-{time.monotonic_ns()}"
        try:
            os.rename(entry, tombstone)
        except OSError:
            continue
        shutil.rmtree(tombstone, ignore_errors=True)
        released.append(int(entry.name))
    return released


def first_free_port(candidates: Iterable[int], root: Path, read: Callable[[str], str] | None = None) -> int | None:
    """The first TCP port of ``candidates`` that no socket binds and no DEC-18 lock reserves (a hint, not a lock)."""
    candidates = list(candidates)
    busy = {port.number for port in ports_in_use([Port(number, "tcp") for number in candidates], read)}
    return next((number for number in candidates if number not in busy and not (root / str(number)).exists()), None)


def _pid_running(pid: int) -> bool:
    return processes.PROBE.running(pid)


# --- NVIDIA license consent (DEC-45) ---------------------------------------------------------------------------------

CONSENT_FILE_NAME = "consent.toml"
EULA_KEY = "nvidia_isaac_sim_eula_accepted"
EULA_NAME = "NVIDIA Isaac Sim Additional Software and Materials License"
EULA_URL = ("https://www.nvidia.com/en-us/agreements/enterprise-software/"
            "isaac-sim-additional-software-and-materials-license/")


def consent_file(environ: Mapping[str, str]) -> Path:
    return config_dir(environ) / CONSENT_FILE_NAME


def eula_accepted(path: Path, key: str = EULA_KEY) -> bool:
    """Whether the consent file holds ``nvidia_isaac_sim_eula_accepted = true`` (the file docker/run.sh writes too),
    or ``key = true`` for another license (the pip path's, rby1_sim.isaac_pip.preflight)."""
    try:
        document = tomllib.loads(path.read_text(encoding="utf-8"))
    except FileNotFoundError:
        return False
    except (OSError, UnicodeDecodeError, tomllib.TOMLDecodeError) as error:
        raise ConfigError(f"the license consent file {path} cannot be read: {error}") from None
    return document.get(key) is True


def store_eula_consent(path: Path, now: datetime.datetime | None = None) -> None:
    """Record the consent, keeping the file's other keys; the same lines docker/run.sh --accept-nvidia-eula writes."""
    now = now or datetime.datetime.now(datetime.timezone.utc)
    kept = []
    if path.is_file():
        own = re.compile(rf"^\s*{EULA_KEY}(_at)?\s*=|^# (NVIDIA Isaac Sim license consent|Delete the two)")
        kept = [line for line in path.read_text(encoding="utf-8").splitlines() if not own.match(line)]
    lines = [
        "# NVIDIA Isaac Sim license consent for rby1-sim (DEC-45), written by --accept-nvidia-eula.",
        f"# Delete the two {EULA_KEY} lines to withdraw it.",
        f"{EULA_KEY} = true",
        f'{EULA_KEY}_at = "{now.strftime("%Y-%m-%dT%H:%M:%SZ")}"',
        *kept,
    ]
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        temporary = path.with_name(f".{path.name}.tmp")
        temporary.write_text("\n".join(lines) + "\n", encoding="utf-8")
        os.replace(temporary, path)
    except OSError as error:
        raise ConfigError(f"cannot write the license consent to {path}: {error}") from None


# --- NVIDIA usage data (DEC-45, DEC-88) -------------------------------------------------------------------------------

# What NVIDIA documents for its container; only the start scripts of its image read it, not Isaac Sim's python.sh,
# which runs the plant.
PRIVACY_VARIABLE = "PRIVACY_CONSENT"


def usage_data_environment(consent: bool) -> dict[str, str]:
    """Environment of an Isaac Sim container: usage data only with ``--privacy-consent``.

    ``0`` is the opt-in for the plant and the renderer, which turn the data off when the variable is unset
    (:mod:`rby1_sim.common.usage_data`).
    """
    return {PRIVACY_VARIABLE: "Y" if consent else "N", TELEMETRY_OFF_VARIABLE: "0" if consent else "1"}


def usage_data_notices(environ: Mapping[str, str], consent: bool) -> tuple[str, ...]:
    """Said when the caller's environment has PRIVACY_CONSENT, which is no consent, as ACCEPT_EULA is none."""
    if not environ.get(PRIVACY_VARIABLE):
        return ()
    decided = ("collection is on for this run because of --privacy-consent" if consent else
               "collection is off; --privacy-consent turns it on for one run")
    return (f"{PRIVACY_VARIABLE} in your environment is not taken as consent (DEC-88): NVIDIA usage data {decided}",)


# --- X11 --------------------------------------------------------------------------------------------------------------

# A local display reached through /tmp/.X11-unix: ":1", ":1.0", "unix:1".
_LOCAL_DISPLAY = re.compile(r"(?:unix)?:(\d+)(?:\.\d+)?")
# FamilyWild: the cookie then matches the container's host name too, which differs from the host's.
_FAMILY_WILD = "ffff"
XauthRunner = Callable[[list[str], str | None], subprocess.CompletedProcess]


def _run_xauth(argv: list[str], stdin: str | None) -> subprocess.CompletedProcess:
    return subprocess.run(argv, input=stdin, capture_output=True, text=True, check=False)


def local_display_number(display: str) -> int | None:
    """The display number of a display on this host's X socket directory, None for a TCP display."""
    match = _LOCAL_DISPLAY.fullmatch(display)
    return int(match.group(1)) if match else None


def write_display_cookie(display: str, destination: Path, environ: Mapping[str, str],
                         run: XauthRunner = _run_xauth) -> Path:
    """Copy the cookie of ``display`` into ``destination`` for the container, with the wildcard family.

    The container gets this one cookie through a read-only mount; the X server stays closed to everyone else (the
    earlier ``docker/run.sh`` opened it with ``xhost +local:`` to every local user).
    """
    source = ["xauth"] + (["-f", environ["XAUTHORITY"]] if environ.get("XAUTHORITY") else [])
    try:
        listed = run([*source, "nlist", display], None)
    except FileNotFoundError:
        raise ConfigError("the Isaac Sim window needs xauth (Ubuntu: apt install xauth); or run with --headless") from None
    rows = [row for row in listed.stdout.splitlines() if row.strip()]
    if listed.returncode != 0 or not rows:
        raise ConfigError(f"no X11 cookie for DISPLAY={display} (xauth nlist: "
                          f"{(listed.stderr or 'empty').strip()}); log in to the desktop session, or run with "
                          "--headless")
    destination.unlink(missing_ok=True)
    merged = run(["xauth", "-f", str(destination), "nmerge", "-"],
                 "".join(_FAMILY_WILD + row[4:] + "\n" for row in rows))
    if merged.returncode != 0:
        raise ConfigError(f"cannot write the X11 cookie {destination}: {merged.stderr.strip()}")
    destination.chmod(0o644)
    return destination
