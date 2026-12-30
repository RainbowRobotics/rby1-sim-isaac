# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The gate that holds the link with rby1 core while Isaac Sim compiles GPU code in the background.

The clock, the compile caches and the background CPU time are scripted, so every case runs instantly and states what
the plant would see on a start with filled caches, a first start on a large and on a small machine, and a compile
that does not end.
"""
from __future__ import annotations

import re
import sys
from pathlib import Path

import pytest

from rby1_sim.cli.isolation import DEFAULT_READY_TIMEOUT_S
from rby1_sim.common.compile_wait import COMPILE_PROGRESS_MARKER, COMPILE_STALL_S, MAX_LINK_DEADLINE_S
from rby1_sim.isaac.compile_settle import (
    DEFAULT_LINK_DEADLINE_S,
    SHADER_GROWTH_BYTES,
    CacheFootprint,
    GpuCompileSettleGate,
    OwnCacheGrowth,
    _CacheWatch,
    busy_cores_for,
    cgroup_cpu_quota,
    jit_cache_dir,
    kit_cache_dir,
    measure_cache,
    usable_cpus,
)

REPO = Path(__file__).resolve().parents[1]
POLL_S = 0.25
JIT, KIT = Path("/jit"), Path("/kit")
MB = 1_000_000


class ScriptedBackground:
    """A plant whose compile caches and background CPU follow a script; ``idle`` advances the clock.

    Script times are seconds after the gate starts waiting; the gate is built (the plant starts) ``startup_s``
    earlier, so a cache write at a negative time happened during Isaac Sim's startup.
    """

    def __init__(self, *, cache_writes: tuple[float, ...] = (), kit_writes: tuple[tuple[float, int], ...] = (),
                 busy: tuple[tuple[float, float, float], ...] = (), idle_cores: float = 0.3,
                 startup_s: float = 60.0):
        self.start = 100.0 + startup_s
        self.now = self.start - startup_s
        self._cache_writes = cache_writes      # times at which the JIT cache grows by one entry
        self._kit_writes = kit_writes          # (time, bytes) Kit's cache grows by
        self._busy = busy                      # (from, to, cores)
        self._idle_cores = idle_cores
        self._cpu = 0.0
        self.lines: list[str] = []

    def clock(self) -> float:
        return self.now

    def idle(self, seconds: float) -> None:
        t0, self.now = self.now - self.start, self.now + seconds
        t1 = self.now - self.start
        cores = max((c for lo, hi, c in self._busy if lo < t1 and hi > t0), default=self._idle_cores)
        self._cpu += cores * seconds

    def background_cpu(self) -> float:
        return self._cpu

    def measure(self, directory: Path | None) -> CacheFootprint:
        t = self.now - self.start
        if directory == KIT:
            return CacheFootprint(100, 8 * MB + sum(size for at, size in self._kit_writes if at <= t))
        grown = sum(1 for at in self._cache_writes if at <= t)
        return CacheFootprint(10 + grown, 1000 * (10 + grown))

    def gate(self, cache_dir: Path | None = JIT, *, shader_cache_dir: Path | None = KIT, busy_cores: float = 4.0,
             **kwargs) -> GpuCompileSettleGate:
        return GpuCompileSettleGate(cache_dir, shader_cache_dir=shader_cache_dir, busy_cores=busy_cores,
                                    clock=self.clock, background_cpu=self.background_cpu, measure=self.measure,
                                    poll_s=POLL_S, **kwargs)

    def wait(self, gate: GpuCompileSettleGate):
        self.now = self.start
        return gate.wait(self.lines.append, idle=self.idle)


def test_filled_caches_link_after_one_short_look_without_a_message() -> None:
    # Kit writes a little on every start (logs, locks), also with filled caches.
    plant = ScriptedBackground(kit_writes=((-10.0, 220_000), (0.2, 280_000)))
    result = plant.wait(plant.gate())
    assert result.settled and not result.jit_cache_grew and not result.shader_cache_grew
    assert result.waited_s == pytest.approx(0.5)
    assert plant.lines == []


@pytest.mark.parametrize("busy_cores", [4.0, busy_cores_for(4)])
def test_a_short_physics_init_burst_is_not_announced(busy_cores: float) -> None:
    # Measured on filled caches: up to 3 cores for about a second while physics initialises. On 4 CPUs (threshold
    # 2 cores) that counts as busy, so the gate waits quiet_s after it, but says nothing.
    plant = ScriptedBackground(busy=((0.0, 1.0, 3.0),))
    result = plant.wait(plant.gate(busy_cores=busy_cores))
    assert result.settled
    assert result.waited_s == pytest.approx(0.5 if busy_cores > 3.0 else 4.0)
    assert plant.lines == []


def test_jit_cache_grown_during_startup_waits_until_quiet() -> None:
    # The cache grew between plant start and the gate, and keeps growing for 4 s more.
    plant = ScriptedBackground(cache_writes=(-20.0, -0.5, 1.2, 1.9, 3.0, 4.0))
    result = plant.wait(plant.gate())
    assert result.settled and result.jit_cache_grew
    assert result.waited_s == pytest.approx(4.0 + 3.0)
    assert len(plant.lines) == 2
    assert plant.lines[0].startswith("Isaac Sim is still compiling GPU code in the background")
    assert plant.lines[1] == "GPU compile done; waited 7.0 s"


def test_shader_compile_after_the_jit_keeps_the_gate_closed() -> None:
    # The measured first start: JIT cache writes, a 1 s gap, then 16 busy worker threads.
    plant = ScriptedBackground(cache_writes=(-5.0, 0.25, 1.0, 2.0), busy=((3.0, 60.0, 16.0),))
    result = plant.wait(plant.gate(shader_cache_dir=None))
    assert result.settled
    assert result.waited_s == pytest.approx(60.0 + 3.0, abs=POLL_S)


def test_on_four_cpus_the_shader_compile_still_keeps_the_gate_closed() -> None:
    # Measured with --cpuset-cpus=0-3: a fixed 4-core threshold let the plant link 3 s after the JIT, while Kit's
    # task threads compiled on every CPU (at most 4 cores, 3.9 seen by the gate). Without Kit's cache to watch, the
    # CPU threshold alone must hold the gate.
    script = {"cache_writes": (-5.0, 0.25, 1.0, 2.0), "busy": ((3.0, 120.0, 3.9),)}
    fixed = ScriptedBackground(**script)
    assert fixed.wait(fixed.gate(shader_cache_dir=None, busy_cores=4.0)).waited_s == pytest.approx(5.0)

    scaled = ScriptedBackground(**script)
    result = scaled.wait(scaled.gate(shader_cache_dir=None, busy_cores=busy_cores_for(4)))
    assert result.settled
    assert result.waited_s == pytest.approx(120.0 + 3.0, abs=POLL_S)


def test_growing_kit_cache_keeps_the_gate_closed_when_the_cpu_looks_quiet() -> None:
    # A CPU signal below the threshold (e.g. a quota the gate does not see): Kit's cache grows 5 MB every 8 s.
    writes = tuple((t, 5 * MB) for t in range(0, 41, 8))
    plant = ScriptedBackground(kit_writes=writes, busy=((0.0, 45.0, 1.5),))
    result = plant.wait(plant.gate(busy_cores=2.0))
    assert result.settled and result.shader_cache_grew and not result.jit_cache_grew
    assert result.waited_s == pytest.approx(40.0 + 15.0, abs=POLL_S)
    assert plant.lines[0].startswith("Isaac Sim is still compiling")


def test_busy_background_without_jit_is_announced_after_two_seconds() -> None:
    plant = ScriptedBackground(busy=((0.0, 10.0, 12.0),))
    result = plant.wait(plant.gate())
    assert result.settled and not result.jit_cache_grew
    assert result.waited_s == pytest.approx(13.0, abs=POLL_S)
    assert plant.lines[0].startswith("Isaac Sim is busy, probably compiling GPU code, in the background")
    assert plant.lines[-1].startswith("GPU compile done")


def test_a_long_wait_reports_its_progress() -> None:
    writes = tuple((float(t), 3 * MB) for t in range(0, 70, 5))
    plant = ScriptedBackground(kit_writes=writes, busy=((0.0, 70.0, 16.0),))
    result = plant.wait(plant.gate())
    assert result.settled
    progress = [line for line in plant.lines if line.startswith("still compiling GPU code")]
    assert len(progress) == 2
    assert re.fullmatch(r"still compiling GPU code: waited 30 s; since the start Kit's cache grew 21 MB, "
                        r"the CUDA JIT cache 0 MB", progress[0])


def test_a_compile_that_never_ends_is_reported_and_the_plant_links_at_the_deadline() -> None:
    # The deadline counts from when the gate was built (60 s before the wait starts here).
    plant = ScriptedBackground(busy=((0.0, 1e9, 16.0),))
    result = plant.wait(plant.gate(link_deadline_s=90.0))
    assert not result.settled
    assert result.waited_s == pytest.approx(30.0)
    assert plant.lines[-1].startswith("WARNING: Isaac Sim had not finished compiling GPU code 30 s into the wait and "
                                      "nothing new was compiled for 30 s")
    # Launchers give a plant more time on every line with the marker; these lines must not buy any.
    assert not [line for line in plant.lines if COMPILE_PROGRESS_MARKER in line]


# What the gate saw on 4 CPUs of an RTX 5090 host (Kit's cache growth per 30 s, MB): 396 s of compile, longer than
# the first link deadline. No 30 s without new shaders.
MEASURED_4_CPU_GROWTH_MB = (318, 8, 13, 7, 2, 16, 7, 5, 21, 12, 12, 9, 13)


def test_the_measured_four_cpu_compile_moves_the_deadline_and_links_without_a_warning() -> None:
    writes = tuple((30.0 * i + 1.0, mb * MB) for i, mb in enumerate(MEASURED_4_CPU_GROWTH_MB))
    plant = ScriptedBackground(cache_writes=(-5.0, 1.0), kit_writes=writes, busy=((0.0, 393.0, 3.9),), startup_s=40.0)
    result = plant.wait(plant.gate(busy_cores=busy_cores_for(4)))
    assert result.settled and result.waited_s > DEFAULT_LINK_DEADLINE_S
    assert result.waited_s == pytest.approx(396.0, abs=2 * POLL_S)
    assert not any("WARNING" in line for line in plant.lines)
    # Every line on the way tells a launcher to wait on.
    assert all(COMPILE_PROGRESS_MARKER in line for line in plant.lines[:-1]) and len(plant.lines) > 10


def test_a_compile_that_stops_making_progress_links_after_the_stall_time() -> None:
    # The caches grow for 300 s, then the CPUs stay busy without adding anything.
    writes = tuple((float(t), 3 * MB) for t in range(0, 301, 10))
    plant = ScriptedBackground(kit_writes=writes, busy=((0.0, 1e9, 16.0),), startup_s=60.0)
    result = plant.wait(plant.gate())
    assert not result.settled
    assert result.waited_s == pytest.approx(300.0 + COMPILE_STALL_S, abs=2 * POLL_S)
    assert "nothing new was compiled for 90 s" in plant.lines[-1]
    last_progress = max(i for i, line in enumerate(plant.lines) if COMPILE_PROGRESS_MARKER in line)
    assert "compiled nothing new since the last line" in plant.lines[last_progress + 1]


def test_a_compile_that_progresses_forever_links_at_the_longest_deadline() -> None:
    writes = tuple((float(t), 3 * MB) for t in range(0, 3000, 10))
    plant = ScriptedBackground(kit_writes=writes, busy=((0.0, 1e9, 16.0),), startup_s=60.0)
    result = plant.wait(plant.gate())
    assert not result.settled
    assert 60.0 + result.waited_s == pytest.approx(MAX_LINK_DEADLINE_S, abs=POLL_S)
    assert "the longest the simulator waits" in plant.lines[-1]


def test_a_slow_isaac_startup_shortens_the_wait_instead_of_adding_to_it() -> None:
    plant = ScriptedBackground(busy=((0.0, 1e9, 16.0),), startup_s=230.0)
    result = plant.wait(plant.gate())
    assert not result.settled
    assert 230.0 + result.waited_s == pytest.approx(DEFAULT_LINK_DEADLINE_S, abs=POLL_S)


def test_a_late_start_with_filled_caches_still_links_without_a_warning() -> None:
    plant = ScriptedBackground(startup_s=DEFAULT_LINK_DEADLINE_S + 50.0)
    result = plant.wait(plant.gate())
    assert result.settled and result.waited_s == pytest.approx(0.5)
    assert plant.lines == []


def test_the_link_deadline_fits_the_ready_timeout_of_a_session() -> None:
    # The run counts from the start of the container, which first starts Python and imports rby1_sim (seconds).
    container_to_gate_s = 25.0
    assert DEFAULT_LINK_DEADLINE_S + POLL_S + container_to_gate_s <= DEFAULT_READY_TIMEOUT_S


@pytest.mark.parametrize(("cpus", "expected"), [(64.0, 4.0), (16.0, 4.0), (8.0, 4.0), (6.0, 3.0), (4.0, 2.0),
                                                (2.0, 1.0), (1.5, 0.75)])
def test_busy_threshold_follows_the_usable_cpus(cpus: float, expected: float) -> None:
    assert busy_cores_for(cpus) == expected


@pytest.mark.parametrize(
    ("files", "expected"),
    [
        ({"cpu.max": "400000 100000\n"}, 4.0),
        ({"cpu.max": "150000 100000\n"}, 1.5),
        ({"cpu.max": "max 100000\n"}, None),
        ({"cpu/cpu.cfs_quota_us": "200000\n", "cpu/cpu.cfs_period_us": "100000\n"}, 2.0),
        ({"cpu/cpu.cfs_quota_us": "-1\n", "cpu/cpu.cfs_period_us": "100000\n"}, None),
        ({}, None),
    ],
)
def test_cgroup_cpu_quota_v2_and_v1(tmp_path: Path, files: dict[str, str], expected: float | None) -> None:
    for name, text in files.items():
        (tmp_path / name).parent.mkdir(parents=True, exist_ok=True)
        (tmp_path / name).write_text(text)
    assert cgroup_cpu_quota(tmp_path) == expected


def test_usable_cpus_is_capped_by_the_quota(tmp_path: Path) -> None:
    (tmp_path / "cpu.max").write_text("50000 100000\n")
    assert usable_cpus(tmp_path) == 0.5
    assert usable_cpus(tmp_path / "none") >= 1.0


@pytest.mark.parametrize(
    ("environ", "expected"),
    [
        ({"HOME": "/isaac-sim"}, Path("/isaac-sim/.nv/ComputeCache")),
        ({"HOME": "/h", "CUDA_CACHE_PATH": "/jit"}, Path("/jit")),
        ({"HOME": "/h", "CUDA_CACHE_DISABLE": "1"}, None),
        ({"HOME": "/h", "CUDA_CACHE_DISABLE": "0"}, Path("/h/.nv/ComputeCache")),
        ({}, None),
    ],
)
def test_jit_cache_dir_follows_the_driver(environ: dict[str, str], expected: Path | None) -> None:
    assert jit_cache_dir(environ) == expected


def test_kit_cache_dir_is_next_to_the_kit_executable() -> None:
    assert kit_cache_dir({"CARB_APP_PATH": "/isaac-sim/kit"}) == Path("/isaac-sim/kit/cache")
    assert kit_cache_dir({}) is None


def test_from_environ_watches_both_caches() -> None:
    gate = GpuCompileSettleGate.from_environ({"HOME": "/nonexistent-home", "CARB_APP_PATH": "/nonexistent-kit"})
    assert gate.cache_dir == Path("/nonexistent-home/.nv/ComputeCache")
    assert gate.shader_cache_dir == Path("/nonexistent-kit/cache")
    assert 0.0 < gate.busy_cores <= 4.0


def test_measure_cache_counts_files_and_bytes(tmp_path: Path) -> None:
    (tmp_path / "a" / "b").mkdir(parents=True)
    (tmp_path / "index").write_bytes(b"x" * 32)
    (tmp_path / "a" / "b" / "entry").write_bytes(b"y" * 100)
    assert measure_cache(tmp_path) == CacheFootprint(2, 132)
    assert measure_cache(tmp_path / "missing") == CacheFootprint()
    assert measure_cache(None) == CacheFootprint()


POSIX_WRITE_LOCK = "lock:\t1: POSIX  ADVISORY  WRITE 42 08:02:1234 0 EOF\n"


class FakeProc:
    """A /proc/PID: the files a process has open, and the locks it holds on them."""

    def __init__(self, root: Path):
        self.root = root
        self._next = 3
        (root / "fd").mkdir(parents=True)
        (root / "fdinfo").mkdir()

    def open(self, path: Path, *, locked: bool = False) -> str:
        descriptor, self._next = str(self._next), self._next + 1
        (self.root / "fd" / descriptor).symlink_to(path)
        (self.root / "fdinfo" / descriptor).write_text("pos:\t0\nflags:\t02\n" + (POSIX_WRITE_LOCK if locked else ""))
        return descriptor

    def close(self, descriptor: str) -> None:
        (self.root / "fd" / descriptor).unlink()
        (self.root / "fdinfo" / descriptor).unlink()


@pytest.fixture
def proc(tmp_path: Path) -> FakeProc:
    return FakeProc(tmp_path / "proc")


@pytest.fixture
def cache(tmp_path: Path) -> Path:
    (tmp_path / "cache").mkdir()
    return tmp_path / "cache"


def test_another_sessions_shaders_in_a_shared_cache_are_not_this_plants_compile(cache: Path, proc: FakeProc) -> None:
    (cache / "slot0.bin").write_bytes(b"x" * 100)   # filled by an earlier start; this process gets it
    (cache / "instance0.lock").write_bytes(b"")
    proc.open(cache / "slot0.bin", locked=True)
    proc.open(cache / "instance0.lock", locked=True)
    proc.open(cache.parent / "elsewhere")
    growth = OwnCacheGrowth(cache, proc.root)
    (cache / "slot1.bin").write_bytes(b"y" * 5000)  # the other session compiles into its own file
    assert growth() == CacheFootprint(1, 0)
    (cache / "slot0.bin").write_bytes(b"x" * 170)
    assert growth() == CacheFootprint(1, 70)


def test_a_new_file_of_this_process_counts_whole_and_stays_after_it_is_closed(cache: Path, proc: FakeProc) -> None:
    growth = OwnCacheGrowth(cache, proc.root)
    (cache / "slot0.bin").write_bytes(b"x" * 300)
    descriptor = proc.open(cache / "slot0.bin", locked=True)
    assert growth() == CacheFootprint(1, 300)
    proc.close(descriptor)
    assert growth() == CacheFootprint(1, 300)


def test_without_an_own_file_the_whole_cache_counts(tmp_path: Path) -> None:
    (tmp_path / "old").write_bytes(b"x" * 100)
    growth = OwnCacheGrowth(tmp_path, tmp_path / "no-proc")
    (tmp_path / "new").write_bytes(b"y" * 40)
    assert growth() == CacheFootprint(2, 40)
    assert OwnCacheGrowth(None)() == CacheFootprint()


def test_an_open_index_does_not_hide_files_that_are_written_and_closed(cache: Path, proc: FakeProc) -> None:
    # A driver that keeps no shader file open: the one open file neither grows nor is locked.
    (cache / "index").write_bytes(b"i" * 10)
    proc.open(cache / "index")
    growth = OwnCacheGrowth(cache, proc.root)
    for n in range(1, 4):
        (cache / f"shader{n}").write_bytes(b"s" * 1000)
        assert growth() == CacheFootprint(1 + n, 1000 * n)


def test_a_renamed_temporary_file_does_not_hide_later_files(cache: Path, proc: FakeProc) -> None:
    growth = OwnCacheGrowth(cache, proc.root)
    (cache / "shader.tmp").write_bytes(b"s" * 1000)
    descriptor = proc.open(cache / "shader.tmp", locked=True)
    assert growth() == CacheFootprint(1, 1000)
    proc.close(descriptor)
    (cache / "shader.tmp").rename(cache / "shader1")
    (cache / "shader2").write_bytes(b"s" * 500)
    assert growth() == CacheFootprint(2, 1500)


@pytest.mark.skipif(sys.platform != "linux", reason="reads /proc/self/fdinfo")
def test_the_kernel_names_a_file_this_process_holds_locked(cache: Path) -> None:
    import fcntl

    (cache / "foreign").write_bytes(b"f")
    with (cache / "own").open("wb") as own:
        fcntl.lockf(own, fcntl.LOCK_EX | fcntl.LOCK_NB)  # a POSIX lock, as the GPU driver takes
        growth = OwnCacheGrowth(cache)
        (cache / "foreign").write_bytes(b"f" * 100)
        assert growth() == CacheFootprint(1, 0)
        fcntl.lockf(own, fcntl.LOCK_UN)
    assert OwnCacheGrowth(cache)() == CacheFootprint(2, 0)  # another reader, no lock: the whole directory


def test_a_compile_that_writes_and_closes_files_next_to_an_open_index_moves_the_deadline(
        cache: Path, proc: FakeProc) -> None:
    # 2 MB every 20 s for 400 s, as on 4 CPUs, on a layout the gate does not know.
    (cache / "index").write_bytes(b"i")
    proc.open(cache / "index")
    growth = OwnCacheGrowth(cache, proc.root)
    plant = ScriptedBackground(busy=((0.0, 400.0, 3.9),), startup_s=40.0)
    gate = plant.gate(cache_dir=None, busy_cores=2.0, measure_shaders=growth)
    written = 0

    def idle(seconds: float) -> None:
        nonlocal written
        plant.idle(seconds)
        if written < 20 and plant.now - plant.start >= 20.0 * (written + 1):
            written += 1
            with (cache / f"shader{written}").open("wb") as shader:
                shader.truncate(2 * MB)

    plant.now = plant.start
    result = gate.wait(plant.lines.append, idle=idle)
    assert result.settled and result.shader_cache_grew
    assert result.waited_s == pytest.approx(415.0, abs=2 * POLL_S)
    assert sum(COMPILE_PROGRESS_MARKER in line for line in plant.lines) >= 13


def test_own_growth_counts_at_once_after_another_sessions_files_were_counted() -> None:
    # The first look finds no file of this process yet, so it takes the other session's 300 MB for its own.
    sizes = iter(mb * MB for mb in (0, 300, 20, 60, 60, 120))
    watch = _CacheWatch(KIT, SHADER_GROWTH_BYTES, lambda _directory: CacheFootprint(1, next(sizes)))
    assert [watch.look() for _ in range(5)] == [True, False, True, False, True]
    assert watch.grown_bytes == 120 * MB


def test_without_caches_the_cpu_alone_decides() -> None:
    plant = ScriptedBackground(busy=((0.0, 5.0, 16.0),))
    result = plant.wait(plant.gate(cache_dir=None, shader_cache_dir=None))
    assert result.settled and result.waited_s == pytest.approx(8.0, abs=POLL_S)
