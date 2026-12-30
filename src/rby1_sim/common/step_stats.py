# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Step-time statistics of a physics loop: fixed-bin histograms that a 2 ms loop can feed (P5.01).

Engine-neutral and standard library only. :class:`StepStats` keeps two :class:`DurationHistogram` s per loop:

- ``period``: from the end of one physics step to the end of the next, the rate Core sees (lockstep wait and
  pacing included). A period above ``stall_ns`` is a stall.
- ``work``: the step itself (torque applied, physics stepped, state sent), without the wait for Core.

:class:`PhaseStats` splits the same steps into named phases, one shorter histogram each.

Recording writes into lists allocated at construction (no buffer grows per step); percentiles are read off the
bins, so they are exact to one bin width (10 us by default), and the maximum is exact.
"""
from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

__all__ = [
    "DEFAULT_BIN_NS",
    "DEFAULT_PHASE_RANGE_NS",
    "DEFAULT_RANGE_NS",
    "DEFAULT_STALL_NS",
    "DurationHistogram",
    "DurationSummary",
    "PhaseStats",
    "StepStats",
]

DEFAULT_BIN_NS = 10_000           # 10 us: well below the 2 ms period, so p50/p99 are meaningful
DEFAULT_RANGE_NS = 200_000_000    # 200 ms; longer durations fall in the overflow bin, the maximum stays exact
# A phase is a part of one step; the short range keeps reading and merging several phases quick, because that runs in
# the main thread and holds the GIL the physics thread needs.
DEFAULT_PHASE_RANGE_NS = 20_000_000
DEFAULT_STALL_NS = 50_000_000     # the P5.01 acceptance: no step gap of 50 ms or more


@dataclass(frozen=True)
class DurationSummary:
    """Percentiles [ms] of one histogram; each percentile is the upper edge of its bin (a conservative read)."""

    count: int
    p50_ms: float
    p99_ms: float
    p999_ms: float
    max_ms: float
    mean_ms: float

    def document(self) -> dict[str, float | int]:
        return {"count": self.count, "p50_ms": self.p50_ms, "p99_ms": self.p99_ms, "p999_ms": self.p999_ms,
                "max_ms": self.max_ms, "mean_ms": self.mean_ms}


class DurationHistogram:
    """Durations [ns] in bins of ``bin_ns`` up to ``range_ns``, plus one overflow bin; allocation-free recording."""

    def __init__(self, bin_ns: int = DEFAULT_BIN_NS, range_ns: int = DEFAULT_RANGE_NS):
        if bin_ns <= 0 or range_ns < bin_ns:
            raise ValueError(f"need 0 < bin_ns <= range_ns, got bin_ns={bin_ns}, range_ns={range_ns}")
        self.bin_ns = int(bin_ns)
        self._last_bin = range_ns // bin_ns  # the overflow bin
        self._bins = [0] * (self._last_bin + 1)
        self.count = 0
        self.total_ns = 0
        self.max_ns = 0

    def record(self, duration_ns: int) -> None:
        index = duration_ns // self.bin_ns
        self._bins[index if index < self._last_bin else self._last_bin] += 1
        self.count += 1
        self.total_ns += duration_ns
        if duration_ns > self.max_ns:
            self.max_ns = duration_ns

    def count_at_least(self, threshold_ns: int) -> int:
        """Recorded durations of at least ``threshold_ns`` (exact when it is a multiple of the bin width)."""
        first = min(threshold_ns // self.bin_ns, self._last_bin)
        return sum(self._bins[first:])

    def percentile_ns(self, fraction: float) -> int:
        """Upper edge of the bin that holds the ``fraction`` quantile (the maximum when it lies in the overflow)."""
        if not 0.0 <= fraction <= 1.0:
            raise ValueError(f"fraction must be in [0, 1], got {fraction}")
        if self.count == 0:
            return 0
        # The smallest rank r with r >= fraction * count; the epsilon keeps 0.99 * 100 at rank 99, not 100.
        rank = max(1, math.ceil(fraction * self.count - 1e-9))
        seen = 0
        for index, count in enumerate(self._bins):
            seen += count
            if seen >= rank:
                return self.max_ns if index == self._last_bin else min((index + 1) * self.bin_ns, self.max_ns)
        return self.max_ns

    def merge(self, other: "DurationHistogram") -> None:
        """Add ``other`` (same bins) to this histogram: the totals of several epochs."""
        if (other.bin_ns, other._last_bin) != (self.bin_ns, self._last_bin):
            raise ValueError("histograms with different bins cannot be merged")
        for index, count in enumerate(other._bins):
            if count:
                self._bins[index] += count
        self.count += other.count
        self.total_ns += other.total_ns
        self.max_ns = max(self.max_ns, other.max_ns)

    def summary(self) -> DurationSummary:
        mean = self.total_ns / self.count / 1e6 if self.count else 0.0
        return DurationSummary(self.count, self.percentile_ns(0.5) / 1e6, self.percentile_ns(0.99) / 1e6,
                               self.percentile_ns(0.999) / 1e6, self.max_ns / 1e6, mean)


class StepStats:
    """Period and work histograms of one physics loop, with the stall count (see the module docstring)."""

    def __init__(self, stall_ns: int = DEFAULT_STALL_NS, bin_ns: int = DEFAULT_BIN_NS,
                 range_ns: int = DEFAULT_RANGE_NS):
        self.stall_ns = int(stall_ns)
        self.period = DurationHistogram(bin_ns, range_ns)
        self.work = DurationHistogram(bin_ns, range_ns)
        self.stalls = 0

    def record(self, work_ns: int, period_ns: int) -> None:
        """One step: its work time and, after the first step of a run, the period since the previous step end.

        ``period_ns`` < 0 means "no previous step" (first step, or the first after a pause or a FAULT hold).
        """
        self.work.record(work_ns)
        if period_ns >= 0:
            self.period.record(period_ns)
            if period_ns >= self.stall_ns:
                self.stalls += 1

    def merge(self, other: "StepStats") -> None:
        self.period.merge(other.period)
        self.work.merge(other.work)
        self.stalls += other.stalls

    def document(self) -> dict[str, object]:
        return {"steps": self.work.count, "stalls": self.stalls, "stall_ms": self.stall_ns / 1e6,
                "period": self.period.summary().document(), "work": self.work.summary().document()}

    def describe(self) -> str:
        period, work = self.period.summary(), self.work.summary()
        return (f"{work.count} steps, period p50 {period.p50_ms:.3f} / p99 {period.p99_ms:.3f} / max "
                f"{period.max_ms:.3f} ms, work p50 {work.p50_ms:.3f} / p99 {work.p99_ms:.3f} / max {work.max_ms:.3f} ms, "
                f"{self.stalls} stall(s) >= {self.stall_ns / 1e6:g} ms")


class PhaseStats:
    """Time per named phase of a step: one histogram per phase, in the order the phases run.

    A step is recorded whole (:meth:`record`), so every phase has the same count and the means add up to the time the
    phases take together.
    """

    def __init__(self, names: Sequence[str], bin_ns: int = DEFAULT_BIN_NS, range_ns: int = DEFAULT_PHASE_RANGE_NS):
        self.names = tuple(names)
        self._histograms = tuple(DurationHistogram(bin_ns, range_ns) for _ in self.names)

    def record(self, *durations_ns: int) -> None:
        """One step: the duration of every phase, in the order of ``names``."""
        for histogram, duration_ns in zip(self._histograms, durations_ns, strict=True):
            histogram.record(duration_ns)

    def merge(self, other: "PhaseStats") -> None:
        if other.names != self.names:
            raise ValueError(f"phases {other.names} cannot be merged into {self.names}")
        for histogram, more in zip(self._histograms, other._histograms):
            histogram.merge(more)

    def document(self) -> dict[str, dict[str, float | int]]:
        return {name: histogram.summary().document() for name, histogram in zip(self.names, self._histograms)}
