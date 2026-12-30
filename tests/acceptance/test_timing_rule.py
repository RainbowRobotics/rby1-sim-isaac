# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""tools/acceptance/timing_rule.py: which metrics of a record may be judged, and the plant's real-time factor (DEC-91)."""
from __future__ import annotations

import io
import json
import types
from datetime import datetime, timezone

import pytest

import closed_loop
import rbylog
import timing_rule
from rby1_sim.isaac import physics_process
from timing_rule import FAIL, NOT_EVALUABLE, PASS, REPORTED

RISE = {"name": "rise", "kind": "rise_time", "value": 0.030, "low": 0.024, "high": 0.036}
DELAY = {"name": "delay", "kind": "impedance_delay_50", "value": 0.020, "low": 0.018, "high": 0.026}
OVERSHOOT = {"name": "overshoot", "kind": "overshoot", "value": 12.0, "low": 8.0, "high": 18.0}
CHIRP = {"name": "3 Hz", "kind": "chirp_ratio", "frequency_hz": 3, "value": 1.01, "low": 0.95, "high": 1.05}


def record(*metrics: dict, rtf: float | None = 1.0, source: str = "physics_status", **changes) -> dict:
    return {"name": "r", "completed": True, "physics_thread": True, "rt_loop_wall_over_nominal": 1.0,
            "plant_rtf": None if rtf is None else {"value": rtf, "source": source}, "metrics": list(metrics), **changes}


def verdicts(result: dict) -> dict[str, str]:
    return {metric["name"]: metric["verdict"] for metric in result["metrics"]}


def test_a_real_time_record_is_judged_on_every_metric() -> None:
    result = timing_rule.judge_record(record(RISE, DELAY, OVERSHOOT, CHIRP))
    assert set(verdicts(result).values()) == {PASS} and result["verdict"] == PASS and result["times_evaluable"]
    late = timing_rule.judge_record(record(RISE | {"value": 0.040}, OVERSHOOT))
    assert verdicts(late) == {"rise": FAIL, "overshoot": PASS} and late["verdict"] == FAIL


@pytest.mark.parametrize("changes, reason", [
    ({"rtf": 0.9899}, "real-time factor 0.9899 < 0.99"),
    ({"rtf": 1.02}, "not paced"),
    ({"physics_thread": False}, "--physics-thread"),
    ({"rt_loop_wall_over_nominal": 1.0026}, "real-time loop wall/nominal 1.0026"),
    ({"rt_loop_wall_over_nominal": 0.998}, "real-time loop wall/nominal 0.9980"),
    ({"rt_loop_wall_over_nominal": None}, "wall time was not measured"),
])
@pytest.mark.parametrize("inside", [True, False])
def test_a_late_record_judges_ratios_and_no_times(changes, reason, inside) -> None:
    """In both directions: a slow plant neither passes a delay it stretched into the limits nor fails one it moved out."""
    value = 0.025 if inside else 0.5
    result = timing_rule.judge_record(record(RISE | {"value": value}, DELAY | {"value": value}, OVERSHOOT, CHIRP,
                                             **changes))
    assert verdicts(result) == {"rise": NOT_EVALUABLE, "delay": NOT_EVALUABLE, "overshoot": PASS, "3 Hz": PASS}
    assert result["verdict"] == NOT_EVALUABLE and not result["times_evaluable"]
    assert any(reason in text for text in result["metrics"][0]["reasons"])


@pytest.mark.parametrize("rtf, evaluable", [(0.99, True), (1.01, True)])
def test_the_limits_themselves_are_valid(rtf, evaluable) -> None:
    assert timing_rule.judge_record(record(RISE, rtf=rtf))["times_evaluable"] is evaluable


@pytest.mark.parametrize("changes, reason", [
    ({"rtf": None}, "was not measured"),
    ({"source": "core_state_stream"}, "not from the plant's own steps"),
    ({"completed": False}, "did not complete"),
])
def test_a_record_without_the_plant_s_own_rate_is_no_pass_for_any_metric(changes, reason) -> None:
    result = timing_rule.judge_record(record(RISE, OVERSHOOT, CHIRP, **changes))
    assert set(verdicts(result).values()) == {NOT_EVALUABLE} and result["verdict"] == NOT_EVALUABLE
    assert any(reason in text for text in result["reasons"])


def test_an_impedance_run_without_the_loop_is_judged_and_a_step_is_not() -> None:
    result = timing_rule.judge_record(record(RISE, DELAY, rt_loop_wall_over_nominal="not_used"))
    assert verdicts(result) == {"rise": NOT_EVALUABLE, "delay": PASS}


@pytest.mark.parametrize("changes, caution", [
    ({"command_latency_growth_ms": 0.0}, None),
    ({"command_latency_growth_ms": 2.0}, None),
    ({"command_latency_growth_ms": 12.0}, "grew by 12.0 ms"),
    ({"command_latency_growth_ms": None}, "not measured"),
    ({}, "not measured"),
])
@pytest.mark.parametrize("rise, verdict", [(0.030, PASS), (0.040, FAIL)])
def test_growing_command_latency_is_a_caution_and_no_verdict(changes, caution, rise, verdict) -> None:
    """A loop on time can still run on queued commands, so its ratio of 1.0 alone must not read as 'on time'."""
    result = timing_rule.judge_record(record(RISE | {"value": rise}, **changes))
    assert result["verdict"] == verdict
    assert [caution in text for text in result["cautions"]] == ([] if caution is None else [True])


@pytest.mark.parametrize("judged", [
    record(DELAY, OVERSHOOT, CHIRP, rt_loop_wall_over_nominal="not_used"),
    record(RISE, OVERSHOOT, rtf=0.8),
])
def test_a_record_without_a_judged_rise_time_has_no_caution(judged) -> None:
    assert timing_rule.judge_record(judged)["cautions"] == []


def test_the_command_prints_cautions(monkeypatch, capsys) -> None:
    records = [record(RISE), record(RISE, command_latency_growth_ms=0.0)]
    document = {"schema": timing_rule.RECORDS_SCHEMA, "schema_version": "1.0", "records": records}
    monkeypatch.setattr("sys.stdin", io.StringIO(json.dumps(document)))
    assert timing_rule.main(["judge", "-"]) == 0
    printed = capsys.readouterr()
    assert json.loads(printed.out)["records_with_cautions"] == 1 and printed.err.count("caution, r:") == 1


def test_rise_minus_latency_and_the_chirp_above_3_hz_are_never_verdicts() -> None:
    outside = {"value": 9.0, "low": 0.0, "high": 1.0}
    result = timing_rule.judge_record(record({"name": "d", "kind": "rise_minus_latency", **outside},
                                             {"name": "5 Hz", "kind": "chirp_ratio", "frequency_hz": 5, **outside},
                                             {"name": "gap", "kind": "impedance_delay_50", "gated": False, "value": 9}))
    assert set(verdicts(result).values()) == {REPORTED}
    assert result["verdict"] == NOT_EVALUABLE  # nothing was judged, so it is not a pass


@pytest.mark.parametrize("broken", [
    record(RISE) | {"rtf": 1.0},
    {key: value for key, value in record(RISE).items() if key != "plant_rtf"},
    record(RISE, physics_thread="yes"),
    record(RISE, rtf=float("nan")),
    record(RISE, rtf=0.0),
    record(OVERSHOOT, rtf=-3),
    record(RISE, plant_rtf={"value": 1.0, "source": "plant_log", "window_s": 0.0}),
    record(RISE, rt_loop_wall_over_nominal="unknown"),
    record(RISE, command_latency_growth_ms=-1.0),
    record(RISE, command_latency_growth_ms="0"),
    record("x"),
    record(None),
    record({key: value for key, value in RISE.items() if key != "high"}),
    record(RISE | {"kind": "rise"}),
    record(RISE | {"value": None}),
    record(RISE | {"low": 1.0}),
    record(RISE | {"limit": 1.0}),
    record({key: value for key, value in CHIRP.items() if key != "frequency_hz"}),
    record(OVERSHOOT | {"frequency_hz": 1}),
])
def test_a_malformed_record_is_an_error(broken) -> None:
    with pytest.raises(ValueError):
        timing_rule.judge_record(broken)


@pytest.mark.parametrize("records, code, verdict", [
    ([record(RISE), record(OVERSHOOT, rtf=0.8)], 0, PASS),
    ([record(RISE), record(RISE, rtf=0.8)], 3, NOT_EVALUABLE),
    ([record(RISE, rtf=0.8), record(RISE | {"value": 1.0})], 4, FAIL),
])
def test_the_command_judges_stdin(monkeypatch, capsys, tmp_path, records, code, verdict) -> None:
    document = {"schema": timing_rule.RECORDS_SCHEMA, "schema_version": "1.0", "records": records}
    monkeypatch.setattr("sys.stdin", io.StringIO(json.dumps(document)))
    out = tmp_path / "verdict.json"
    assert timing_rule.main(["judge", "-", "--json", str(out)]) == code
    printed = json.loads(capsys.readouterr().out)
    assert printed == json.loads(out.read_text())
    assert printed["schema"] == timing_rule.VERDICT_SCHEMA and printed["decision"] == "DEC-91"
    assert printed["verdict"] == verdict and sum(printed["counts"].values()) == len(records)


@pytest.mark.parametrize("document", ["[]", "{}", "not json", *(json.dumps(
    {"schema": timing_rule.RECORDS_SCHEMA, "schema_version": "1.0", "records": records})
    for records in ([], [record("x")], [record(OVERSHOOT, rtf=-3)]))])
def test_the_command_exits_3_on_a_document_it_cannot_read(tmp_path, document) -> None:
    path = tmp_path / "records.json"
    path.write_text(document)
    assert timing_rule.main(["judge", str(path)]) == 3


# --- the plant's real-time factor ------------------------------------------------------------------------------------


def status(seconds: float, steps: int, **changes) -> dict:
    return {"format": physics_process.STATUS_FORMAT, "pid": 7, "monotonic_ns": int(seconds * 1e9), "epochs": 1,
            "total_stats": {"steps": steps}, **changes}


def test_plant_rtf_from_the_physics_thread_s_status_files(tmp_path, capsys) -> None:
    rate = timing_rule.plant_rtf_from_status(status(10, 1_000), status(70, 28_000))
    assert rate.value == pytest.approx(0.9) and rate.record_field()["source"] == "physics_status"
    paths = [tmp_path / "start.json", tmp_path / "end.json"]
    for path, document in zip(paths, (status(0, 0), status(10, 5_000))):
        path.write_text(json.dumps(document))
    assert timing_rule.main(["plant-rtf", "--status", *map(str, paths)]) == 0
    printed = json.loads(capsys.readouterr().out)
    assert printed["value"] == pytest.approx(1.0)
    # what the command prints goes into a record as it is
    assert timing_rule.judge_record(record(RISE, plant_rtf=printed))["verdict"] == PASS


@pytest.mark.parametrize("changes", [{"pid": 8}, {"epochs": 2}, {"format": "x"}, {"monotonic_ns": 0}])
def test_status_files_that_do_not_give_a_rate_are_refused(changes) -> None:
    with pytest.raises(ValueError):
        timing_rule.plant_rtf_from_status(status(0, 0), status(10, 5_000, **changes))


T0 = datetime(2026, 12, 22, 10, 0, 0, tzinfo=timezone.utc).timestamp()


def log_lines(wall_dts: list[float], gap_after: int | None = None, gap_s: float = 0.0) -> list[str]:
    lines, now = ["2026-12-22T10:00:00.000000000Z [Simulation] ready\n"], T0
    for i, wall_dt in enumerate(wall_dts):
        now += wall_dt + (gap_s if i == gap_after else 0.0)
        stamp = datetime.fromtimestamp(now, timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.%f") + "000Z"
        lines.append(f"{stamp} wall_dt={wall_dt:.3f}s, sim_dt=1.000s, rtf={1.0 / wall_dt:.3f}\n")
    return lines


def test_plant_rtf_from_the_log_covers_only_the_window() -> None:
    lines = log_lines([1.0] * 10 + [1.25] * 20 + [1.0] * 10)
    assert timing_rule.plant_rtf_from_log(lines, T0 + 11.5, T0 + 33.0).value == pytest.approx(0.8)
    assert timing_rule.plant_rtf_from_log(lines, T0 + 1.5, T0 + 8.5).value == pytest.approx(1.0)


def test_a_stall_at_the_edge_of_the_window_counts() -> None:
    lines = log_lines([1.0] * 5 + [3.0] + [1.0] * 5)
    assert timing_rule.plant_rtf_from_log(lines, T0 + 1.5, T0 + 6.0).value < 0.8


@pytest.mark.parametrize("lines, until", [
    (log_lines([1.0] * 10), 20.0),                                  # the log ends inside the window
    (log_lines([1.0] * 20, gap_after=10, gap_s=1.6), 15.0),         # a world reset
    ([line.split(" ", 1)[1] for line in log_lines([1.0] * 20)], 15.0),  # no time stamps
    (log_lines([1.0] * 20), 0.5),                                   # an empty window
])
def test_a_log_that_does_not_cover_the_window_is_refused(lines, until) -> None:
    with pytest.raises(ValueError):
        timing_rule.plant_rtf_from_log(lines, T0 + 1.0, T0 + until)


def test_plant_rtf_from_the_log_command(tmp_path, capsys) -> None:
    log = tmp_path / "plant.log"
    log.write_text("".join(log_lines([1.0] * 20)))
    base = ["plant-rtf", "--plant-log", str(log)]
    assert timing_rule.main([*base, "--since", "2026-12-22T10:00:02Z", "--until", str(T0 + 12)]) == 0
    assert json.loads(capsys.readouterr().out)["source"] == "plant_log"
    with pytest.raises(SystemExit) as usage:
        timing_rule.main([*base, "--since", "2026-12-22T10:00:02Z"])
    assert usage.value.code == 2


def test_plant_rtf_from_a_harness_recording(tmp_path, capsys) -> None:
    header = rbylog.base_header("test", model="a")
    writer = rbylog.RbylogWriter(header)
    # the first state waits 5 s for Core; then 2.5 ms per 2 ms step
    for tick in range(101):
        writer.append(rbylog.Direction.STATE, tick, 0 if tick == 0 else 5_000_000_000 + tick * 2_500_000, b"")
    path = writer.write(tmp_path / "r.rbylog", "none")
    assert timing_rule.main(["plant-rtf", "--rbylog", str(path)]) == 0
    result = json.loads(capsys.readouterr().out)
    assert result["value"] == pytest.approx(0.8) and result["source"] == "plant_datagrams"
    path.write_bytes(b"not a recording")
    assert timing_rule.main(["plant-rtf", "--rbylog", str(path)]) == 3


def test_rt_loop_ratio() -> None:
    assert timing_rule.rt_loop_wall_over_nominal([10.0 + 0.0021 * i for i in range(501)]) == pytest.approx(1.05)
    with pytest.raises(ValueError):
        timing_rule.rt_loop_wall_over_nominal([1.0])


# --- closed_loop.py record --------------------------------------------------------------------------------------------


def test_record_measures_the_plant_s_rate_and_keeps_the_stamped_log(monkeypatch, tmp_path) -> None:
    def docker_logs(argv, stdout, **_) -> types.SimpleNamespace:
        assert argv[:3] == ["docker", "logs", "--timestamps"] and argv[-1] == "rby1-sim-s"
        stdout.write("".join(log_lines([1.0] * 20)))
        return types.SimpleNamespace(returncode=0)

    monkeypatch.setattr(closed_loop.subprocess, "run", docker_logs)
    summary = closed_loop._plant_rtf("s", T0 + 2.0, T0 + 20.0, tmp_path)
    assert summary["plant_rtf"]["value"] == pytest.approx(1.0) and summary["plant_rtf"]["source"] == "plant_log"
    assert timing_rule.judge_record(record(RISE, **summary))["verdict"] == PASS
    assert "wall_dt=" in (tmp_path / closed_loop.STAMPED_PLANT_LOG).read_text()
    missing = closed_loop._plant_rtf("s", T0 + 2.0, T0 + 90.0, tmp_path)
    assert missing["plant_rtf"] is None and "do not cover" in missing["plant_rtf_error"]


@pytest.mark.parametrize("flags, passed", [([], False), (["--physics-thread"], True)])
def test_record_passes_the_physics_thread_on(monkeypatch, tmp_path, flags, passed) -> None:
    commands = []
    monkeypatch.setenv("XDG_STATE_HOME", str(tmp_path / "state"))
    monkeypatch.setattr(closed_loop.subprocess, "Popen", lambda argv, **k: commands.append(argv))
    monkeypatch.setattr(closed_loop, "_wait_for", lambda path, timeout, process: False)
    monkeypatch.setattr(closed_loop, "_end", lambda *args: args[-1])
    closed_loop.main(["record", "--model", "m_v1.3", "--image", "i", "--session", "s", "--sdk-port", "50651",
                      "--out-dir", str(tmp_path), "--sdk-python", "py", "--command", "true", *flags])
    assert ("--physics-thread" in commands[0]) is passed
