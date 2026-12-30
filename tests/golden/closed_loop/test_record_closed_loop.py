# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The closed-loop matrix recorder (P0.06) without Isaac Sim or Docker: harness runs and decoding are faked."""
from __future__ import annotations

import json
import subprocess
from pathlib import Path
from types import SimpleNamespace

import catalog
import decode
import pytest
import rbylog
import record_closed_loop as rcl


def timing(late: float | None, *, lockstep: bool = True, errors: int = 0) -> dict:
    return {"states": 100, "lockstep": lockstep, "errors": errors, "late_fraction": late,
            "mean_interval_ms": 2.0, "max_interval_ms": 4.0, "start_hold_ms": None,
            "reset_hold_ms": []}


def write_log(path: Path, scenario_sha256: str = "0" * 64) -> Path:
    header = rbylog.base_header("record", model="a", dof=24, dt=0.002, strict_start=True, complete=True,
                                physics_device="cpu", scenario={"name": "G1", "sha256": scenario_sha256})
    return rbylog.RbylogWriter(header).write(path, compression="none")


def test_gate_failures_name_every_reason():
    assert decode.timing_gate_failures(0, True, 0.0099) == []
    assert decode.timing_gate_failures(0, True, 0.01) == ["late intervals 1.00% >= 1%"]
    assert decode.timing_gate_failures(2, False, None) == ["2 decode errors", "not lockstep", "no state intervals"]


def test_a_passing_attempt_always_ranks_before_a_failing_one():
    assert rcl.attempt_rank(timing(0.008)) < rcl.attempt_rank(timing(0.005, lockstep=False))
    assert rcl.attempt_rank(timing(0.002)) < rcl.attempt_rank(timing(0.008))
    assert rcl.attempt_rank(timing(0.02)) < rcl.attempt_rank(timing(None))


@pytest.fixture
def fake_harness(monkeypatch):
    """Each harness run writes its --out file; the decoded timing per attempt comes from a list."""
    timings: list[dict] = []

    def run(command, env=None, check=False):
        out = Path(command[command.index("--out") + 1])
        write_log(out)
        out.with_name(out.name.removesuffix(".rbylog") + ".core.log").write_text("core\n")
        return subprocess.CompletedProcess(command, 0)

    def timing_of(log):
        index = int(log.name.rsplit(".attempt", 1)[1].split(".")[0])
        return timings[index - 1]

    monkeypatch.setattr(rcl.subprocess, "run", run)
    monkeypatch.setattr(rcl, "timing_of", timing_of)
    return timings


def args(**overrides) -> SimpleNamespace:
    return SimpleNamespace(**{"max_attempts": 3, "lock": None, "sdk_python": "python", **overrides})


def test_a_failing_attempt_with_fewer_late_intervals_does_not_replace_a_passing_one(fake_harness, tmp_path):
    fake_harness += [timing(0.005, lockstep=False), timing(0.008), timing(0.001)]
    entry = rcl.record_cell(rcl.Cell("a", "cpu", "strict", "G1"), tmp_path, args())
    assert [a.kept for a in entry.attempts] == [False, True]  # stops at the first passing attempt
    assert sorted(p.name for p in tmp_path.iterdir()) == ["a_cpu_strict_G1.core.log", "a_cpu_strict_G1.rbylog"]


def test_among_failing_attempts_the_fewest_late_intervals_is_kept(fake_harness, tmp_path):
    fake_harness += [timing(0.05), timing(0.02), timing(0.03)]
    entry = rcl.record_cell(rcl.Cell("a", "cpu", "strict", "G1"), tmp_path, args())
    assert [a.kept for a in entry.attempts] == [False, True, False]
    assert all(a.cpu is None or 0.0 <= a.cpu["steal_mean"] <= 1.0 for a in entry.attempts)


def test_manifest_marks_gate_failures_provisional(monkeypatch, tmp_path):
    write_log(tmp_path / "a_cpu_strict_G1.rbylog", catalog.get("G1").sha256())
    write_log(tmp_path / "a_cpu_strict_G2.rbylog")
    late = {"a_cpu_strict_G1.rbylog": 0.002, "a_cpu_strict_G2.rbylog": 0.05}
    monkeypatch.setattr(rcl, "timing_of", lambda log: timing(late[log.name]))
    manifest = rcl.build_manifest(tmp_path)
    assert manifest["schema_version"] == "1.1"
    assert manifest["provisional"] is True and manifest["provisional_count"] == 1
    records = {r["file"]: r for r in manifest["recordings"]}
    assert records["a_cpu_strict_G1.rbylog"]["provisional"] is False
    assert records["a_cpu_strict_G2.rbylog"]["provisional"] is True
    assert records["a_cpu_strict_G2.rbylog"]["gate_failures"] == ["late intervals 5.00% >= 1%"]
    # a recording made from other catalog files says so
    assert records["a_cpu_strict_G1.rbylog"]["scenario_matches_catalog"] is True
    assert records["a_cpu_strict_G2.rbylog"]["scenario_matches_catalog"] is False


def test_manifest_decodes_again_when_a_cached_timing_lacks_a_key(monkeypatch, tmp_path):
    log = write_log(tmp_path / "a_cpu_strict_G1.rbylog")
    old = {k: v for k, v in timing(0.002).items() if k != "mean_interval_ms"}
    (tmp_path / rcl.MANIFEST_NAME).write_text(json.dumps({"recordings": [
        {"file": log.name, "sha256": rcl.sha256_file(log), "timing": old, "attempts": [{"kept": True}]}]}))
    monkeypatch.setattr(rcl, "timing_of", lambda _log: timing(0.003))
    record = rcl.build_manifest(tmp_path)["recordings"][0]
    assert record["timing"]["late_fraction"] == 0.003 and record["attempts"] == [{"kept": True}]


def test_timing_keys_match_what_timing_of_returns(monkeypatch, tmp_path):
    report = decode.Report(path="x", model="a", expected_dof=24)
    monkeypatch.setattr(decode, "decode", lambda _log: (report, {}))
    assert set(rcl.timing_of(tmp_path / "x.rbylog")) == rcl.TIMING_KEYS


def test_a_missing_or_failing_cell_exits_4(monkeypatch, tmp_path):
    monkeypatch.setattr(rcl, "record_cell", lambda cell, out_dir, _args: rcl.Entry(cell))
    rc = rcl.main(["record", "--out-dir", str(tmp_path / "out"), "--models", "a", "--devices", "cpu",
                   "--modes", "strict", "--scenarios", "G1", "--accept-nvidia-eula"])
    assert rc == 4


def test_cpu_sampler_reports_shares():
    with rcl.CpuSampler(period_s=0.05) as sampler:
        sum(i * i for i in range(200_000))
    summary = sampler.summary()
    if summary is None:
        pytest.skip("no /proc/stat")
    assert 0.0 <= summary["steal_mean"] <= 1.0 and 0.0 <= summary["busy_mean"] <= 1.0


def test_g8_is_recorded_only_when_named_and_with_a_resetting_snapshot(monkeypatch, tmp_path):
    assert "G8" not in rcl.DEFAULT_SCENARIOS and "G7" in rcl.DEFAULT_SCENARIOS
    monkeypatch.delenv("P0_SRC_DIR", raising=False)
    monkeypatch.setattr(rcl, "record_cell", lambda cell, out_dir, _args: rcl.Entry(cell))
    argv = ["record", "--out-dir", str(tmp_path / "out"), "--models", "a", "--devices", "cpu", "--modes", "strict",
            "--scenarios", "G8", "--accept-nvidia-eula"]
    with pytest.raises(SystemExit) as caught:
        rcl.main(argv)
    assert caught.value.code == 2
    monkeypatch.setenv("P0_SRC_DIR", str(tmp_path / "snapshot"))
    assert rcl.main(argv) == 4  # past the check; the stubbed cell records nothing
