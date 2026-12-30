# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Host side of a session (P3.09): port checks and locks (DEC-18), license consent (DEC-45), X11 cookie."""
from __future__ import annotations

import os
import re
import stat
import subprocess
import sys
from pathlib import Path

import pytest

from rby1_sim.cli import host
from rby1_sim.common.errors import ConfigError

TCP = """  sl  local_address rem_address   st tx_queue rx_queue tr tm->when retrnsmt   uid  timeout inode
   0: 0100007F:C351 00000000:0000 0A 00000000:00000000 00:00000000 00000000  1000        0 1 1
   1: 0100007F:C5A1 0100007F:C351 01 00000000:00000000 00:00000000 00000000  1000        0 2 1
"""
TCP6 = """  sl  local_address                         remote_address                        st
   0: 00000000000000000000000000000000:C5A2 00000000000000000000000000000000:0000 0A
"""
UDP = """  sl  local_address rem_address   st tx_queue rx_queue tr tm->when retrnsmt   uid  timeout inode ref pointer drops
 100: 00000000:138D 00000000:0000 07 00000000:00000000 00:00000000 00000000  1000        0 3 2
"""


def _tables(path: str) -> str:
    try:
        return {"/proc/net/tcp": TCP, "/proc/net/tcp6": TCP6, "/proc/net/udp": UDP}[path]
    except KeyError:
        raise FileNotFoundError(path) from None


def test_listening_tcp_and_bound_udp_ports_are_in_use() -> None:
    ports = [host.Port(50001, "tcp"), host.Port(50594, "tcp"), host.Port(50593, "tcp"), host.Port(5005, "udp"),
             host.Port(5005, "tcp"), host.Port(50682, "tcp")]
    # 50001 listens (0100007F:C351), 50594 listens on :: (tcp6); 50593 is only a connected client socket.
    assert host.ports_in_use(ports, _tables) == [host.Port(50001, "tcp"), host.Port(50594, "tcp"),
                                                 host.Port(5005, "udp")]


def test_no_proc_tables_reports_nothing() -> None:
    def missing(path: str) -> str:
        raise FileNotFoundError(path)

    assert host.ports_in_use([host.Port(50051, "tcp")], missing) == []


def _lock(root, number: int = 50681, *, container: str = "rby1-sim-s1", running=frozenset(), **options):
    return host.PortLock(root, host.Port(number, "tcp"), container=container,
                         container_running=lambda name: name in running, **options)


def _dead_pid() -> int:
    dead = subprocess.Popen([sys.executable, "-c", "pass"])
    dead.wait()
    return dead.pid


def _harness_record(root, number: int, container: str, pid: int | str) -> None:
    """A lock as tools/golden/harness.sh lock_port leaves it."""
    (root / str(number)).mkdir(parents=True)
    (root / str(number) / "owner").write_text(f"container={container}\npid={pid}\ncreated=2026-12-20T00:00:00Z\n")


def test_port_lock_is_exclusive_and_released(tmp_path) -> None:
    first = _lock(tmp_path)
    first.acquire()
    record = (tmp_path / "50681" / "owner").read_text()
    # The harness's owner record (DEC-18), so each tool reads the other's locks.
    assert re.fullmatch(rf"container=rby1-sim-s1\npid={os.getpid()}\ncreated=\d{{4}}-\d\d-\d\dT\d\d:\d\d:\d\dZ\n",
                        record)
    with pytest.raises(ConfigError, match="locked by process"):
        _lock(tmp_path, container="rby1-sim-s2").acquire()
    first.release()
    assert sorted(tmp_path.iterdir()) == []
    second = _lock(tmp_path)
    second.acquire()
    second.release()


@pytest.mark.skipif(sys.platform == "win32", reason="no safe PID probe on Windows: a lock owner counts as running")
def test_harness_lock_is_held_while_its_container_runs_and_stale_after(tmp_path) -> None:
    _harness_record(tmp_path, 50651, "rby1-p0-harness-a", _dead_pid())
    (tmp_path / "50651" / "extra").write_text("a non-empty lock directory")
    with pytest.raises(ConfigError, match="locked by container rby1-p0-harness-a"):
        _lock(tmp_path, 50651, running={"rby1-p0-harness-a"}).acquire()
    # Without a way to ask docker, a lock naming a container counts as held.
    with pytest.raises(ConfigError, match="locked by container"):
        host.PortLock(tmp_path, host.Port(50651, "tcp"), container="rby1-sim-s1").acquire()
    lock = _lock(tmp_path, 50651)
    lock.acquire()
    assert "container=rby1-sim-s1\n" in (tmp_path / "50651" / "owner").read_text()
    lock.release()
    assert sorted(tmp_path.iterdir()) == []


@pytest.mark.parametrize("record", ["", "garbage\n", "container=\npid=\n"])
def test_owner_record_that_cannot_be_judged_is_held(tmp_path, record) -> None:
    (tmp_path / "50681").mkdir()
    (tmp_path / "50681" / "owner").write_text(record)
    with pytest.raises(ConfigError, match="cannot check") as error:
        _lock(tmp_path).acquire()
    assert error.value.exit_code == 3
    assert (tmp_path / "50681" / "owner").read_text() == record


def test_lock_without_owner_record_is_held_within_the_grace_period(tmp_path) -> None:
    (tmp_path / "50681").mkdir()
    created = (tmp_path / "50681").stat().st_mtime
    with pytest.raises(ConfigError, match="no owner record yet"):
        _lock(tmp_path, clock=lambda: created + 1).acquire()
    late = _lock(tmp_path, clock=lambda: created + host.OWNERLESS_GRACE_S + 1)
    late.acquire()
    assert late.held
    late.release()


def test_concurrent_takeover_of_the_same_port_is_refused(tmp_path) -> None:
    _harness_record(tmp_path, 50681, "rby1-sim-gone", _dead_pid())
    (tmp_path / ".50681.takeover").mkdir()
    now = (tmp_path / ".50681.takeover").stat().st_mtime
    with pytest.raises(ConfigError, match="being locked by another process"):
        _lock(tmp_path, clock=lambda: now + 1).acquire()
    # A takeover lock whose process died is removed after the grace period.
    lock = _lock(tmp_path, clock=lambda: now + host.OWNERLESS_GRACE_S + 1)
    lock.acquire()
    assert lock.held and not (tmp_path / ".50681.takeover").exists()
    lock.release()


@pytest.mark.skipif(sys.platform == "win32", reason="no safe PID probe on Windows: a lock owner counts as running")
def test_stale_lock_of_the_first_p3_09_format_is_taken_over(tmp_path) -> None:
    (tmp_path / "50682").mkdir()
    (tmp_path / "50682" / "pid").write_text(f"{_dead_pid()}\n")
    lock = _lock(tmp_path, 50682)
    lock.acquire()
    assert lock.held and not (tmp_path / "50682" / "pid").exists()
    lock.release()


def test_release_leaves_a_lock_that_someone_else_now_holds(tmp_path) -> None:
    lock = _lock(tmp_path)
    lock.acquire()
    (tmp_path / "50681" / "owner").write_text("container=rby1-sim-other\npid=1\ncreated=x\n")
    lock.release()
    assert (tmp_path / "50681" / "owner").exists()


def test_first_free_port_skips_bound_and_locked_ports(tmp_path) -> None:
    (tmp_path / "50682").mkdir()
    tcp = f"header\n 0: 0100007F:{50681:04X} 00000000:0000 0A\n"

    def read(path: str) -> str:
        if path == "/proc/net/tcp":
            return tcp
        raise FileNotFoundError(path)

    assert host.first_free_port(range(50681, 50691), tmp_path, read) == 50683
    assert host.first_free_port([50681, 50682], tmp_path, read) is None


HARNESS = Path(__file__).resolve().parents[2] / "tools" / "golden" / "harness.sh"


def _harness_lock_port(root, port: int, name: str, *, running: str = "") -> subprocess.CompletedProcess:
    """lock_port of the P0 harness itself, with docker, ss and the messages stubbed."""
    script = "\n".join([
        f'LOCK_ROOT="{root}"; LOCK_GRACE_S=10',
        'die() { echo "die $1: $2"; exit "$1"; }',
        'info() { echo "info: $*"; }',
        "port_in_use() { return 1; }",
        f'docker() {{ [[ "$*" == *"name=^{running}\\$"* && -n "{running}" ]] && echo c0ffee; return 0; }}',
        subprocess.run(["sed", "-n", "/^lock_port() {/,/^}/p", str(HARNESS)], capture_output=True, text=True,
                       check=True).stdout,
        f'lock_port {port} {name} && echo locked',
    ])
    return subprocess.run(["bash", "-c", script], capture_output=True, text=True, check=False)


@pytest.mark.skipif(sys.platform != "linux", reason="the P0 harness is a Linux bash script")
def test_harness_and_cli_read_each_other_s_locks(tmp_path) -> None:
    cli_lock = _lock(tmp_path)
    cli_lock.acquire()
    # The harness sees a live CLI lock as held: its pid runs (this test).
    result = _harness_lock_port(tmp_path, 50681, "rby1-p0-harness-a")
    assert result.returncode == 3 and f"locked by pid {os.getpid()}" in result.stdout
    cli_lock.release()
    # A lock the CLI is still creating (no owner record yet) is held for the harness too.
    (tmp_path / "50681").mkdir()
    result = _harness_lock_port(tmp_path, 50681, "rby1-p0-harness-a")
    assert result.returncode == 3 and "being locked" in result.stdout
    (tmp_path / "50681").rmdir()
    # And the harness's own lock is held for the CLI while its container runs.
    assert _harness_lock_port(tmp_path, 50681, "rby1-p0-harness-a").stdout.strip().endswith("locked")
    assert not (tmp_path / "50681" / ".owner.tmp").exists()
    with pytest.raises(ConfigError, match="locked by"):
        _lock(tmp_path, running={"rby1-p0-harness-a"}).acquire()


@pytest.mark.skipif(sys.platform == "win32", reason="XDG_RUNTIME_DIR is a POSIX path")
def test_lock_root_follows_dec_18(tmp_path) -> None:
    assert host.port_lock_root({"RBY1_SIM_PORT_LOCK_DIR": str(tmp_path)}) == tmp_path
    assert host.port_lock_root({"XDG_RUNTIME_DIR": "/run/user/7"}).as_posix() == "/run/user/7/rby1-sim/port-locks"
    assert host.port_lock_root({}).as_posix() == "/tmp/rby1-sim/port-locks"


def test_consent_round_trip_keeps_other_keys_and_the_line_of_earlier_scripts(tmp_path) -> None:
    path = tmp_path / "rby1-sim" / "consent.toml"
    assert not host.eula_accepted(path)
    path.parent.mkdir()
    path.write_text('other = "kept"\n', encoding="utf-8")
    host.store_eula_consent(path)
    text = path.read_text(encoding="utf-8")
    assert host.eula_accepted(path)
    assert 'other = "kept"' in text
    # The line the docker/run.sh of earlier checkouts reads the same file for.
    assert re.search(r"^[ \t]*nvidia_isaac_sim_eula_accepted[ \t]*=[ \t]*true[ \t]*(#.*)?$", text, re.MULTILINE)
    host.store_eula_consent(path)
    assert path.read_text(encoding="utf-8").count("nvidia_isaac_sim_eula_accepted = true") == 1


def test_unreadable_consent_file_is_an_environment_error(tmp_path) -> None:
    path = tmp_path / "consent.toml"
    path.write_text("not toml =", encoding="utf-8")
    with pytest.raises(ConfigError):
        host.eula_accepted(path)


class FakeXauth:
    def __init__(self, listed: str, code: int = 0):
        self.listed, self.code = listed, code
        self.calls: list[tuple[list[str], str | None]] = []

    def __call__(self, argv: list[str], stdin: str | None) -> subprocess.CompletedProcess:
        self.calls.append((argv, stdin))
        if "nlist" in argv:
            return subprocess.CompletedProcess(argv, self.code, self.listed, "")
        destination = argv[argv.index("-f") + 1]
        with open(destination, "w", encoding="utf-8") as stream:  # xauth creates the file with mode 0600
            stream.write(stdin or "")
        os.chmod(destination, 0o600)
        return subprocess.CompletedProcess(argv, 0, "", "")


def test_cookie_gets_the_wildcard_family_and_is_readable_by_the_container_only(tmp_path) -> None:
    session_dir = host.prepare_state_dir(tmp_path / "state" / "s1")
    xauth = FakeXauth("0100 0006 6b6a732d766d 0001 31 0012 4d49542d4d414749432d434f4f4b49452d31 0010 abcd\n")
    cookie = host.write_display_cookie(":1", session_dir / "display.xauth", {"XAUTHORITY": "/run/user/1/x"}, xauth)
    assert xauth.calls[0][0] == ["xauth", "-f", "/run/user/1/x", "nlist", ":1"]
    assert xauth.calls[1][1].startswith("ffff 0006 ")
    if sys.platform == "win32":
        return  # no POSIX modes; the X11 path is Linux only
    assert stat.S_IMODE(cookie.stat().st_mode) == 0o644
    assert stat.S_IMODE(session_dir.stat().st_mode) == 0o700


def test_no_cookie_or_no_xauth_is_an_environment_error(tmp_path) -> None:
    with pytest.raises(ConfigError, match="no X11 cookie"):
        host.write_display_cookie(":1", tmp_path / "c", {}, FakeXauth(""))

    def missing(argv, stdin):
        raise FileNotFoundError(argv[0])

    with pytest.raises(ConfigError, match="needs xauth"):
        host.write_display_cookie(":1", tmp_path / "c", {}, missing)


@pytest.mark.parametrize("display, number", [(":0", 0), (":1.0", 1), ("unix:12", 12), ("localhost:10.0", None),
                                             ("host:0", None), ("", None)])
def test_local_display_number(display, number) -> None:
    assert host.local_display_number(display) == number
