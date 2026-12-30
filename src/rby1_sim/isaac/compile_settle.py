# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Hold the link with rby1 core while Isaac Sim still compiles GPU code in the background.

On a first start with empty caches, Isaac Sim's renderer keeps compiling after the application reports that it is
up, even headless: first CUDA kernels, which the CUDA driver compiles from PTX into its JIT cache
(``~/.nv/ComputeCache``, ``/isaac-sim/.nv/ComputeCache`` in the engine image), then ray-tracing shaders on Kit's
worker threads (into Kit's cache, ``/isaac-sim/kit/cache``). A PhysX step on the main thread meanwhile waits for the
GPU driver now and then, and on a machine with few CPUs the compile also takes the CPUs that the plant and Core
need, so a lockstep step can take hundreds of milliseconds. Core ticks only when the plant does, which is right for
lockstep, so the state the SDK sees keeps its timestamp until that step ends. Once the caches are filled, a start
compiles nothing.

Neither Isaac Sim nor the driver reports the end of that work, so the gate watches three of its traces while the
main thread does nothing else: the CUDA JIT cache growing, Kit's cache growing, and the CPU time the plant process
spends outside the main thread. It returns once all of them have been quiet long enough; a start with filled caches
passes after one short look.

Only the standard library: tests run it without Isaac Sim.
"""
from __future__ import annotations

import contextlib
import os
import re
import time
from collections.abc import Callable, Iterator, Mapping
from dataclasses import dataclass
from pathlib import Path

from rby1_sim.common.compile_wait import COMPILE_PROGRESS_MARKER, COMPILE_STALL_S, MAX_LINK_DEADLINE_S

# A first start compiles on one worker thread (CUDA JIT, about one busy core) and then on all of Kit's task threads
# (shaders), which take every CPU the process may use while the main thread waits. At rest the plant's other
# threads use about 0.3 core, with bursts of up to 3 cores for about a second while physics initialises; JIT cache
# growth flags the single-thread part. With few CPUs the shader compile cannot reach 4 cores, so the threshold is
# half of the usable CPUs there.
DEFAULT_MAX_BUSY_CORES = 4.0
BUSY_SHARE_OF_USABLE_CPUS = 0.5
# The longest pause between two JIT cache writes measured on an RTX 5090 (Isaac Sim 6.2) was 0.7 s.
DEFAULT_QUIET_S = 3.0
# Kit writes shaders in batches: during the measured compile its cache sometimes did not grow for 5-10 s. Writes
# below 1 MiB happen on every start (logs, locks), also with filled caches, and do not count.
DEFAULT_SHADER_QUIET_S = 15.0
SHADER_GROWTH_BYTES = 1 << 20
# One look of this length tells a start with filled caches, which then links at once.
DEFAULT_FIRST_LOOK_S = 0.5
# Busy CPU is announced only once it lasts this long (cache growth at once), not for a short burst.
DEFAULT_ANNOUNCE_AFTER_S = 2.0
# Counted from when the gate is built (before Isaac Sim starts), so a slow Isaac Sim startup shortens the wait
# instead of adding to it: a launcher may give the whole start as little as 300 s. A compile that still makes
# progress then moves the deadline, up to MAX_LINK_DEADLINE_S, and the launchers wait along (compile_wait). One that
# does not is reported and the plant links anyway: steps may stall, but a plant that never links looks like a hang.
DEFAULT_LINK_DEADLINE_S = 240.0
# While it waits, a line this often tells the user (and launch tools reading the log) that it still makes progress.
DEFAULT_PROGRESS_EVERY_S = 30.0
DEFAULT_POLL_S = 0.25

# A held lock in /proc/PID/fdinfo: "lock:\t1: POSIX  ADVISORY  WRITE 42 08:02:1234 0 EOF".
_WRITE_LOCK = re.compile(r"^lock:.*\bWRITE\b", re.MULTILINE)


@dataclass(frozen=True)
class CacheFootprint:
    """What a compile cache holds: a compile adds files or grows the index, so either number changes."""

    files: int = 0
    size_bytes: int = 0


@dataclass(frozen=True)
class SettleResult:
    """How :meth:`GpuCompileSettleGate.wait` ended."""

    waited_s: float
    settled: bool             # False: a link deadline came while the background was still busy
    jit_cache_grew: bool      # the CUDA JIT cache grew after the plant started
    shader_cache_grew: bool   # the plant wrote at least SHADER_GROWTH_BYTES into Kit's cache after it started


def jit_cache_dir(environ: Mapping[str, str]) -> Path | None:
    """The CUDA driver's JIT cache directory as the driver picks it, or None when the driver keeps no cache."""
    if environ.get("CUDA_CACHE_DISABLE", "0") == "1":
        return None
    if path := environ.get("CUDA_CACHE_PATH"):
        return Path(path)
    home = environ.get("HOME")
    return Path(home) / ".nv" / "ComputeCache" if home else None


def kit_cache_dir(environ: Mapping[str, str]) -> Path | None:
    """Kit's cache (shaders among others) next to the Kit executable; Isaac Sim's ``python.sh`` sets
    ``CARB_APP_PATH``. None outside such a launch: the CPU and the JIT cache then decide alone."""
    app_path = environ.get("CARB_APP_PATH")
    return Path(app_path) / "cache" if app_path else None


def measure_cache(directory: Path | None) -> CacheFootprint:
    """Files and bytes under ``directory`` (no directory, or a missing one, is an empty cache)."""
    files = size = 0
    if directory is None:
        return CacheFootprint()
    for root, _dirs, names in os.walk(directory):
        for name in names:
            try:
                size += os.stat(os.path.join(root, name)).st_size
            except OSError:  # the driver replaces entries while it writes
                continue
            files += 1
    return CacheFootprint(files, size)


class OwnCacheGrowth:
    """How much this process added to a cache directory that other sessions may fill at the same time (P3.09).

    On Isaac Sim 6.2 with driver 615 the GPU driver gives each process a shader file of its own, which the process
    keeps open under a write lock, and Kit keeps its derived data open. While this process holds such a locked file,
    only the files it opened count, so another session's compile is not taken for this one's. Without one (another
    driver or Isaac Sim version, which may write its files and close them) nothing tells whose a file is, and the
    whole directory counts: waiting for another session's compile is better than missing this one's.
    """

    def __init__(self, directory: Path | None, proc_dir: Path = Path("/proc/self")):
        self._directory = None if directory is None else Path(os.path.realpath(directory))
        self._proc_dir = proc_dir
        self._own: set[str] = set()     # opened by this process, now or earlier
        self._locked: set[str] = set()  # those it held under a write lock
        self._sizes_at_start = dict(self._sizes())

    def _sizes(self) -> Iterator[tuple[str, int]]:
        if self._directory is None:
            return
        for root, _dirs, names in os.walk(self._directory):
            for name in names:
                path = os.path.join(root, name)
                with contextlib.suppress(OSError):  # replaced or removed meanwhile
                    yield path, os.stat(path).st_size

    def _find_own_files(self) -> None:
        inside = f"{self._directory}{os.sep}"
        with contextlib.suppress(OSError):
            for name in os.listdir(self._proc_dir / "fd"):
                with contextlib.suppress(OSError):  # closed meanwhile
                    target = os.readlink(self._proc_dir / "fd" / name)
                    # Lock files are open too; they never hold compiled code.
                    if not target.startswith(inside) or target.endswith(".lock"):
                        continue
                    self._own.add(target)
                    # The kernel lists the locks of this process here. Probing the file itself would need a second
                    # descriptor, and closing that one drops the driver's POSIX lock.
                    if _WRITE_LOCK.search((self._proc_dir / "fdinfo" / name).read_text()):
                        self._locked.add(target)

    def __call__(self, _directory: Path | None = None) -> CacheFootprint:
        """The growth since the start, as a footprint."""
        if self._directory is None:
            return CacheFootprint()
        self._find_own_files()
        now = dict(self._sizes())
        # A file that is gone (a temporary one, renamed since) says nothing about the files that are there now.
        self._own &= now.keys()
        self._locked &= now.keys()
        paths = self._own if self._locked else now.keys()
        grown = sum(max(now[path] - self._sizes_at_start.get(path, 0), 0) for path in paths)
        return CacheFootprint(len(paths), grown)


def background_cpu_seconds() -> float:
    """CPU time of this process outside the calling thread; the caller is the main thread, which only waits."""
    return time.process_time() - time.thread_time()


def cgroup_cpu_quota(cgroup_root: Path = Path("/sys/fs/cgroup")) -> float | None:
    """The CPUs the cgroup quota allows (``docker run --cpus``), or None without a quota."""
    try:  # cgroup v2: "<quota> <period>" or "max <period>"
        quota, period = (cgroup_root / "cpu.max").read_text().split()[:2]
        return None if quota == "max" else int(quota) / int(period)
    except (OSError, ValueError):
        pass
    try:  # cgroup v1: a quota of -1 means none
        quota_us = int((cgroup_root / "cpu" / "cpu.cfs_quota_us").read_text())
        period_us = int((cgroup_root / "cpu" / "cpu.cfs_period_us").read_text())
        return quota_us / period_us if quota_us > 0 and period_us > 0 else None
    except (OSError, ValueError):
        return None


def usable_cpus(cgroup_root: Path = Path("/sys/fs/cgroup")) -> float:
    """The CPUs this process may run on (affinity, ``--cpuset-cpus``), capped by the cgroup quota."""
    cpus = float(len(os.sched_getaffinity(0)) if hasattr(os, "sched_getaffinity") else os.cpu_count() or 1)
    quota = cgroup_cpu_quota(cgroup_root)
    return min(cpus, quota) if quota is not None else cpus


def busy_cores_for(cpus: float) -> float:
    """Background CPU from which the plant counts as compiling, for a process that may use ``cpus`` CPUs."""
    return min(DEFAULT_MAX_BUSY_CORES, BUSY_SHARE_OF_USABLE_CPUS * cpus)


class _CacheWatch:
    """One compile cache: what it held when the plant started and whether a look sees new work in it.

    ``min_growth_bytes`` 0 counts any change (the JIT cache rewrites its index per kernel); above 0 only that much
    growth counts (Kit's cache also takes small writes that compile nothing).

    The measure can drop: Kit replaces files, and :class:`OwnCacheGrowth` stops counting another session's files once
    it can tell them apart. The next look then compares with the lower value, or it would miss the work until that
    exceeds the old one.
    """

    def __init__(self, directory: Path | None, min_growth_bytes: int,
                 measure: Callable[[Path | None], CacheFootprint]):
        self.directory = directory
        self._min_growth_bytes = min_growth_bytes
        self._measure = measure
        self.baseline = self.reference = measure(directory)
        self.current = self.baseline

    def look(self) -> bool:
        """Measure; True when the cache took new work since the last look that did (or since the plant started)."""
        self.current = self._measure(self.directory)
        if self._min_growth_bytes == 0:
            moved = self.current != self.reference
        else:
            moved = self.current.size_bytes - self.reference.size_bytes >= self._min_growth_bytes
        if moved or self.current.size_bytes < self.reference.size_bytes:
            self.reference = self.current
        return moved

    @property
    def grown_bytes(self) -> int:
        return max(self.current.size_bytes - self.baseline.size_bytes, 0)


class GpuCompileSettleGate:
    """Takes the cache footprints when the plant starts; :meth:`wait` returns once the background is quiet.

    Build it before ``SimulationApp`` starts (the JIT compile begins during Isaac Sim's startup, and the link
    deadline counts from then) and call :meth:`wait` from the main thread right before the plant links with Core.
    """

    def __init__(
        self,
        cache_dir: Path | None,
        *,
        shader_cache_dir: Path | None = None,
        busy_cores: float | None = None,
        quiet_s: float = DEFAULT_QUIET_S,
        shader_quiet_s: float = DEFAULT_SHADER_QUIET_S,
        first_look_s: float = DEFAULT_FIRST_LOOK_S,
        announce_after_s: float = DEFAULT_ANNOUNCE_AFTER_S,
        link_deadline_s: float = DEFAULT_LINK_DEADLINE_S,
        max_link_deadline_s: float = MAX_LINK_DEADLINE_S,
        stall_s: float = COMPILE_STALL_S,
        progress_every_s: float = DEFAULT_PROGRESS_EVERY_S,
        poll_s: float = DEFAULT_POLL_S,
        clock: Callable[[], float] = time.monotonic,
        measure: Callable[[Path | None], CacheFootprint] = measure_cache,
        measure_shaders: Callable[[Path | None], CacheFootprint] | None = None,
        background_cpu: Callable[[], float] = background_cpu_seconds,
    ):
        self.cache_dir = cache_dir
        self.shader_cache_dir = shader_cache_dir
        self.busy_cores = busy_cores_for(usable_cpus()) if busy_cores is None else busy_cores
        self._quiet_s = quiet_s
        self._shader_quiet_s = shader_quiet_s
        self._first_look_s = first_look_s
        self._announce_after_s = announce_after_s
        self._progress_every_s = progress_every_s
        self._poll_s = poll_s
        self._clock = clock
        self._background_cpu = background_cpu
        self._jit = _CacheWatch(cache_dir, 0, measure)
        self._shaders = _CacheWatch(shader_cache_dir, SHADER_GROWTH_BYTES, measure_shaders or measure)
        self._link_deadline = clock() + link_deadline_s
        self._max_link_deadline = clock() + max(link_deadline_s, max_link_deadline_s)
        self._stall_s = stall_s

    @classmethod
    def from_environ(cls, environ: Mapping[str, str]) -> GpuCompileSettleGate:
        # The shader compile takes minutes, so another session's must not hold this link. The CUDA kernels take
        # seconds, and the driver writes them into one cache without a file per process.
        shader_cache_dir = kit_cache_dir(environ)
        return cls(jit_cache_dir(environ), shader_cache_dir=shader_cache_dir,
                   measure_shaders=OwnCacheGrowth(shader_cache_dir))

    def wait(self, report: Callable[[str], None], idle: Callable[[float], None] = time.sleep) -> SettleResult:
        """Return once the JIT cache and the background CPU have been quiet for ``quiet_s`` and Kit's cache for
        ``shader_quiet_s`` (``first_look_s`` if neither cache took work since the plant started and nothing is
        busy). At the link deadline it returns although the background is busy, unless the caches still grow: such
        a compile may go on up to the longest deadline. ``idle(seconds)`` passes the time between two looks;
        ``report`` gets the lines for the user.
        """
        start = self._clock()
        # Work during Isaac Sim's startup counts as work seen now.
        jit_grew, shaders_grew = self._jit.look(), self._shaders.look()
        last_busy = start if jit_grew else None          # JIT cache or CPU
        last_shader_write = start if shaders_grew else None
        # Growth of either cache is what tells progress from being stuck; busy CPUs alone do not.
        last_growth = start if jit_grew or shaders_grew else None
        reported_growth: float | None = None
        cpu_busy_since: float | None = None
        announced_at: float | None = None
        sample_time, sample_cpu = start, self._background_cpu()
        while True:
            idle(self._poll_s)
            now, cpu = self._clock(), self._background_cpu()
            cores = (cpu - sample_cpu) / max(now - sample_time, 1e-9)
            sample_time, sample_cpu = now, cpu
            if self._jit.look():
                jit_grew, last_busy, last_growth = True, now, now
            if self._shaders.look():
                shaders_grew, last_shader_write, last_growth = True, now, now
            if cores >= self.busy_cores:
                last_busy = now
                if cpu_busy_since is None:
                    cpu_busy_since = now
            else:
                cpu_busy_since = None
            waited = now - start

            compiling = jit_grew or shaders_grew
            if announced_at is None and (compiling or (
                    cpu_busy_since is not None and now - cpu_busy_since >= self._announce_after_s)):
                # Busy CPUs alone prove no compile, so that line must not make launchers wait longer (compile_wait).
                doing = f"is {COMPILE_PROGRESS_MARKER}" if compiling else "is busy, probably compiling GPU code,"
                report(f"Isaac Sim {doing} in the background (CUDA kernels and shaders; this "
                       "happens when its caches are empty, e.g. on the first start). The simulator links with "
                       "rby1 core once it is done, so that the compile cannot stall lockstep steps. Keep Isaac "
                       "Sim's cache directories between runs to skip this.")
                announced_at, reported_growth = now, last_growth
            elif announced_at is not None and now - announced_at >= self._progress_every_s:
                grown = (f"since the start Kit's cache grew {self._shaders.grown_bytes / 1e6:.0f} MB, the CUDA JIT "
                         f"cache {self._jit.grown_bytes / 1e6:.0f} MB")
                if last_growth != reported_growth:
                    report(f"{COMPILE_PROGRESS_MARKER}: waited {waited:.0f} s; {grown}")
                else:
                    report(f"the background is busy, but compiled nothing new since the last line: waited "
                           f"{waited:.0f} s; {grown}")
                announced_at, reported_growth = now, last_growth

            if self._quiet(now, start, last_busy, last_shader_write):
                if announced_at is not None:
                    report(f"GPU compile done; waited {waited:.1f} s")
                return SettleResult(waited, True, jit_grew, shaders_grew)
            # Only work seen can hold the link: a start that took long but compiles nothing still gets its look.
            if now >= self._link_deadline and (last_busy is not None or last_shader_write is not None):
                quiet_since = start if last_growth is None else last_growth
                stuck = last_growth is None or now - last_growth >= self._stall_s
                if stuck or now >= self._max_link_deadline:
                    why = (f"nothing new was compiled for {now - quiet_since:.0f} s" if stuck
                           else "this is the longest the simulator waits")
                    report(f"WARNING: Isaac Sim had not finished compiling GPU code {waited:.0f} s into the wait and "
                           f"{why}; linking with rby1 core anyway, so that launch tools waiting for the simulator do "
                           f"not give up. Until the compile ends, lockstep steps may stall and the timestamps of "
                           f"Core's robot state jump. What was compiled stays in the caches, so the next start has "
                           f"less to do.")
                    return SettleResult(waited, False, jit_grew, shaders_grew)

    def _quiet(self, now: float, start: float, last_busy: float | None, last_shader_write: float | None) -> bool:
        if last_busy is None and last_shader_write is None:
            return now - start >= self._first_look_s  # nothing busy yet: one first look decides
        return ((last_busy is None or now - last_busy >= self._quiet_s)
                and (last_shader_write is None or now - last_shader_write >= self._shader_quiet_s))
