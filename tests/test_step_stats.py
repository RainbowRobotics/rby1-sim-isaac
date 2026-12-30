# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Step-time histograms of the physics thread (P5.01): percentiles to one bin, exact maximum, stalls, merging."""
from __future__ import annotations

import pytest

from rby1_sim.common.step_stats import DurationHistogram, PhaseStats, StepStats


def test_percentiles_are_the_upper_edge_of_their_bin_and_the_maximum_is_exact() -> None:
    histogram = DurationHistogram(bin_ns=10_000, range_ns=1_000_000)
    for _ in range(98):
        histogram.record(2_003)  # bin 0
    histogram.record(15_000)     # bin 1
    histogram.record(37_123)     # bin 3
    summary = histogram.summary()
    assert summary.count == 100
    assert summary.p50_ms == pytest.approx(0.010)
    assert summary.p99_ms == pytest.approx(0.020)  # rank 99 is the 15 us sample: its bin ends at 20 us
    assert summary.max_ms == pytest.approx(0.037123)
    assert histogram.percentile_ns(1.0) == 37_123  # never above the largest sample


def test_durations_beyond_the_range_land_in_the_overflow_bin_and_keep_the_exact_maximum() -> None:
    histogram = DurationHistogram(bin_ns=10_000, range_ns=100_000)
    histogram.record(5_000)
    histogram.record(7_654_321)
    assert histogram.percentile_ns(0.99) == 7_654_321
    assert histogram.count_at_least(100_000) == 1


def test_an_empty_histogram_reads_zero_and_bad_arguments_are_refused() -> None:
    assert DurationHistogram().summary().p99_ms == 0.0
    with pytest.raises(ValueError):
        DurationHistogram(bin_ns=0)
    with pytest.raises(ValueError):
        DurationHistogram().percentile_ns(1.5)


def test_step_stats_count_stalls_only_on_periods_and_skip_the_first_step() -> None:
    stats = StepStats(stall_ns=50_000_000)
    stats.record(300_000, -1)            # first step of a run: no period
    stats.record(310_000, 2_000_000)
    stats.record(320_000, 49_999_999)
    stats.record(330_000, 50_000_000)    # exactly the threshold counts
    document = stats.document()
    assert document["steps"] == 4
    assert document["period"]["count"] == 3
    assert document["stalls"] == 1
    assert "1 stall(s) >= 50 ms" in stats.describe()


def test_merge_adds_epochs_and_refuses_other_bins() -> None:
    first, second = StepStats(), StepStats()
    first.record(100_000, 2_000_000)
    second.record(200_000, 60_000_000)
    first.merge(second)
    assert (first.work.count, first.period.count, first.stalls) == (2, 2, 1)
    assert first.period.max_ns == 60_000_000
    with pytest.raises(ValueError):
        first.period.merge(DurationHistogram(bin_ns=1_000))


def test_phases_are_recorded_step_by_step_and_their_means_add_up() -> None:
    phases = PhaseStats(("prepare", "simulate"))
    phases.record(200_000, 1_100_000)
    phases.record(400_000, 25_000_000)  # beyond the 20 ms range: the maximum and the mean stay exact
    document = phases.document()
    assert list(document) == ["prepare", "simulate"]
    assert document["prepare"]["count"] == document["simulate"]["count"] == 2
    assert document["simulate"]["max_ms"] == 25.0
    assert document["prepare"]["mean_ms"] + document["simulate"]["mean_ms"] == pytest.approx(26.7 / 2)
    with pytest.raises(ValueError):
        phases.record(1)  # a step names every phase


def test_phases_merge_by_name() -> None:
    first, second = PhaseStats(("a", "b")), PhaseStats(("a", "b"))
    first.record(1_000_000, 2_000_000)
    second.record(3_000_000, 4_000_000)
    first.merge(second)
    assert [first.document()[name]["mean_ms"] for name in "ab"] == [2.0, 3.0]
    with pytest.raises(ValueError):
        first.merge(PhaseStats(("a", "c")))
