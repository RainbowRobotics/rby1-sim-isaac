# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""What this host says about a process: whether it runs, and when it started.

``rby1-sim status``, ``stop`` and the DEC-18 port locks judge an owner by its PID. A PID alone is not an identity:
the system hands it to another program once the owner has ended. The start time, recorded next to the PID and
compared later, tells the owner from that program.

Strategy pattern, one probe per kind of host, because each reads processes differently and a wrong probe does
harm: on Windows ``os.kill(pid, 0)`` does not probe, it terminates the process (TerminateProcess).

- Linux: ``kill(pid, 0)`` and the start time in ticks since boot, ``/proc/<pid>/stat`` field 22.
- Other POSIX hosts (macOS): ``kill(pid, 0)`` and ``ps -o lstart=``.
- Windows: OpenProcess with query rights only, GetExitCodeProcess and GetProcessTimes (the creation time).

Every probe answers "running" when it cannot tell (an error, another user's process): a live owner taken for dead
loses its session, a dead one taken for live costs a wait or a manual step.
"""
from __future__ import annotations

import ctypes
import os
import subprocess
import sys
from collections.abc import Callable
from pathlib import Path
from typing import Protocol


class ProcessProbe(Protocol):
    def running(self, pid: int) -> bool:
        """Whether a process of the PID exists (True when that cannot be told)."""

    def start_token(self, pid: int) -> str | None:
        """When the process started, as text that only equals itself for the same process; None when unknown."""


class LinuxProbe:
    def __init__(self, proc: Path = Path("/proc")):
        self._proc = proc

    def running(self, pid: int) -> bool:
        return _posix_running(pid)

    def start_token(self, pid: int) -> str | None:
        try:
            text = (self._proc / str(pid) / "stat").read_text(encoding="ascii", errors="replace")
        except OSError:
            return None
        # The command name (field 2) is in parentheses and may hold spaces or ')'; the fields after the last ')'
        # start with field 3, so field 22 (starttime) is the 20th of them.
        fields = text.rpartition(")")[2].split()
        return f"linux:{fields[19]}" if len(fields) > 19 and fields[19].isdigit() else None


class PsProbe:
    """POSIX hosts without ``/proc`` (macOS)."""

    def __init__(self, run: Callable[..., subprocess.CompletedProcess] = subprocess.run):
        self._run = run

    def running(self, pid: int) -> bool:
        return _posix_running(pid)

    def start_token(self, pid: int) -> str | None:
        try:
            result = self._run(["ps", "-o", "lstart=", "-p", str(pid)], capture_output=True, text=True,
                               check=False, timeout=5, env={**os.environ, "LC_ALL": "C"})
        except (OSError, subprocess.SubprocessError):
            return None
        started = " ".join(result.stdout.split())
        return f"ps:{started}" if result.returncode == 0 and started else None


def _posix_running(pid: int) -> bool:
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    except OSError:  # PermissionError: another user's process
        return True
    return True


class _FileTime(ctypes.Structure):
    _fields_ = [("low", ctypes.c_uint32), ("high", ctypes.c_uint32)]


class WindowsProbe:
    """kernel32 through ctypes; never ``os.kill``, which terminates a process on Windows."""

    PROCESS_QUERY_LIMITED_INFORMATION = 0x1000
    STILL_ACTIVE = 259
    ERROR_ACCESS_DENIED = 5
    ERROR_INVALID_PARAMETER = 87  # OpenProcess of a PID that no process has

    def __init__(self, kernel32=None, last_error: Callable[[], int] | None = None):
        # Loaded on first use: ctypes.WinDLL exists only on Windows, and tests pass a fake.
        self._kernel32 = kernel32
        self._last_error = last_error

    def running(self, pid: int) -> bool:
        try:
            handle = self._open(pid)
            if handle is None:
                return self._error() != self.ERROR_INVALID_PARAMETER
            try:
                code = ctypes.c_uint32()
                if not self._api().GetExitCodeProcess(handle, ctypes.pointer(code)):
                    return True
                # A process that ended with code 259 reads as running: the API's known ambiguity, on the safe side.
                return code.value == self.STILL_ACTIVE
            finally:
                self._api().CloseHandle(handle)
        except (OSError, AttributeError):
            return True

    def start_token(self, pid: int) -> str | None:
        try:
            handle = self._open(pid)
            if handle is None:
                return None
            try:
                times = [_FileTime() for _ in range(4)]  # creation, exit, kernel, user
                if not self._api().GetProcessTimes(handle, *(ctypes.pointer(time) for time in times)):
                    return None
                return f"windows:{(times[0].high << 32) | times[0].low}"
            finally:
                self._api().CloseHandle(handle)
        except (OSError, AttributeError):
            return None

    def _open(self, pid: int):
        handle = self._api().OpenProcess(self.PROCESS_QUERY_LIMITED_INFORMATION, False, pid)
        return handle or None

    def _api(self):
        if self._kernel32 is None:
            self._kernel32 = _load_kernel32()
        return self._kernel32

    def _error(self) -> int:
        return self._last_error() if self._last_error else ctypes.get_last_error()  # type: ignore[attr-defined]


def _load_kernel32():
    kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)  # type: ignore[attr-defined]
    handle, dword = ctypes.c_void_p, ctypes.c_uint32
    # Declared, not left to ctypes' int default, which would cut a 64-bit HANDLE.
    kernel32.OpenProcess.restype = handle
    kernel32.OpenProcess.argtypes = (dword, ctypes.c_int, dword)
    kernel32.GetExitCodeProcess.argtypes = (handle, ctypes.POINTER(dword))
    kernel32.GetProcessTimes.argtypes = (handle, *(ctypes.POINTER(_FileTime),) * 4)
    kernel32.CloseHandle.argtypes = (handle,)
    return kernel32


def host_probe(platform: str = sys.platform, os_name: str = os.name) -> ProcessProbe:
    if os_name == "nt":
        return WindowsProbe()
    if platform.startswith("linux"):
        return LinuxProbe()
    return PsProbe()


PROBE: ProcessProbe = host_probe()
