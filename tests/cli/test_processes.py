# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The per-host process probes behind ``runner.pid`` and the DEC-18 locks: Linux, ps (macOS) and Windows."""
from __future__ import annotations

import os
import subprocess
import sys
from pathlib import Path

import pytest

from rby1_sim.cli import host, processes

# /proc/<pid>/stat of a process whose name holds a space and a ')': field 22 (starttime) is 98765.
STAT = "4242 (rby1 sim) x) S 1 4242 4242 0 -1 4194560 1 0 0 0 0 0 0 0 20 0 1 0 98765 1000 10 18446744073709551615\n"


def test_linux_start_time_is_field_22_even_with_a_parenthesis_in_the_name(tmp_path) -> None:
    (tmp_path / "4242").mkdir()
    (tmp_path / "4242" / "stat").write_text(STAT)
    probe = processes.LinuxProbe(tmp_path)
    assert probe.start_token(4242) == "linux:98765"
    assert probe.start_token(4243) is None
    (tmp_path / "4242" / "stat").write_text("4242 (short) S 1\n")
    assert probe.start_token(4242) is None


@pytest.mark.skipif(not sys.platform.startswith("linux"), reason="reads this host's /proc")
def test_linux_probe_on_this_process() -> None:
    probe = processes.LinuxProbe()
    token = probe.start_token(os.getpid())
    assert token and token.startswith("linux:") and token == probe.start_token(os.getpid())
    assert probe.running(os.getpid())
    record = host.RunnerRecord.of_process(os.getpid(), "a", probe)
    assert record.started == token and host.runner_alive(record, "a", probe)


def test_ps_probe_reads_lstart_and_tolerates_a_missing_ps() -> None:
    seen = []

    def run(argv, **kwargs):
        seen.append((argv, kwargs["env"]["LC_ALL"]))
        return subprocess.CompletedProcess(argv, 0, "Sun Dec 20 12:00:01 2026\n", "")

    assert processes.PsProbe(run).start_token(7) == "ps:Sun Dec 20 12:00:01 2026"
    assert seen == [(["ps", "-o", "lstart=", "-p", "7"], "C")]
    gone = processes.PsProbe(lambda argv, **kwargs: subprocess.CompletedProcess(argv, 1, "", ""))
    assert gone.start_token(7) is None

    def missing(argv, **kwargs):
        raise FileNotFoundError("ps")

    assert processes.PsProbe(missing).start_token(7) is None


class FakeKernel32:
    """The four kernel32 calls WindowsProbe makes, for processes by PID: (exit code, creation FILETIME)."""

    def __init__(self, processes_by_pid: dict[int, tuple[int, int]], denied: frozenset[int] = frozenset()):
        self.processes = processes_by_pid
        self.denied = denied
        self.error = 0
        self.open_handles: set[int] = set()

    def OpenProcess(self, access, inherit, pid):  # noqa: N802 - the Windows API's name
        assert access == processes.WindowsProbe.PROCESS_QUERY_LIMITED_INFORMATION and inherit is False
        if pid in self.denied:
            self.error = processes.WindowsProbe.ERROR_ACCESS_DENIED
            return 0
        if pid not in self.processes:
            self.error = processes.WindowsProbe.ERROR_INVALID_PARAMETER
            return 0
        self.open_handles.add(pid)
        return pid

    def GetExitCodeProcess(self, handle, code):  # noqa: N802
        code.contents.value = self.processes[handle][0]
        return 1

    def GetProcessTimes(self, handle, creation, exited, kernel, user):  # noqa: N802
        created = self.processes[handle][1]
        creation.contents.low, creation.contents.high = created & 0xFFFFFFFF, created >> 32
        return 1

    def CloseHandle(self, handle):  # noqa: N802
        self.open_handles.discard(handle)
        return 1


def test_windows_probe_never_kills_and_tells_live_ended_missing_and_foreign_processes(monkeypatch) -> None:
    def no_kill(pid, number):
        raise AssertionError("os.kill terminates a process on Windows")

    monkeypatch.setattr(os, "kill", no_kill)
    created = (31_000_000 << 32) | 12345
    kernel32 = FakeKernel32({10: (processes.WindowsProbe.STILL_ACTIVE, created), 11: (0, created)},
                            denied=frozenset({12}))
    probe = processes.WindowsProbe(kernel32, last_error=lambda: kernel32.error)
    assert probe.running(10)
    assert not probe.running(11)  # ended, its handle still held somewhere
    assert not probe.running(13)  # no such process (ERROR_INVALID_PARAMETER): the case os.kill raised OSError for
    assert probe.running(12)  # another user's: exists
    assert probe.start_token(10) == f"windows:{created}"
    assert probe.start_token(13) is None
    assert kernel32.open_handles == set()
    record = host.RunnerRecord.of_process(10, "a", probe)
    assert host.runner_alive(record, "a", probe)
    # the PID reused by a process that started later
    kernel32.processes[10] = (processes.WindowsProbe.STILL_ACTIVE, created + 1)
    assert not host.runner_alive(record, "a", probe)


def test_windows_probe_errs_on_the_running_side() -> None:
    class Broken:
        def OpenProcess(self, *args):  # noqa: N802
            raise OSError("access")

    probe = processes.WindowsProbe(Broken(), last_error=lambda: 0)
    assert probe.running(10) and probe.start_token(10) is None


def test_the_probe_follows_the_host() -> None:
    assert isinstance(processes.host_probe("linux", "posix"), processes.LinuxProbe)
    assert isinstance(processes.host_probe("darwin", "posix"), processes.PsProbe)
    assert isinstance(processes.host_probe("win32", "nt"), processes.WindowsProbe)


def test_port_locks_use_the_probe_so_a_windows_lock_of_an_ended_run_is_stale(tmp_path, monkeypatch) -> None:
    kernel32 = FakeKernel32({})
    monkeypatch.setattr(processes, "PROBE", processes.WindowsProbe(kernel32, last_error=lambda: kernel32.error))
    root = tmp_path / "locks"
    (root / "50681").mkdir(parents=True)
    (root / "50681" / host.OWNER_FILE).write_text("container=rby1-sim-a\npid=4321\ncreated=x\n")
    lock = host.PortLock(root, host.Port(50681, "tcp"), container="rby1-sim-b", container_running=lambda name: False)
    assert lock.holder() is None
    assert host.release_locks_of(root, "rby1-sim-a") == [50681]
    assert not Path(root / "50681").exists()
