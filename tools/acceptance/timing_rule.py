#!/usr/bin/env python3
# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The timing rule of the simulation acceptance runs (DEC-91): which metric of which record may be judged.

    timing_rule.py judge RECORDS.json|- [--json OUT]            # "-": read the records from stdin
    timing_rule.py plant-rtf --status START.json END.json       # physics.json of a --physics-thread session
    timing_rule.py plant-rtf --plant-log LOG --since T --until T   # docker logs --timestamps rby1-sim-NAME
    timing_rule.py plant-rtf --rbylog LOG                       # a recording of tools/golden/harness.sh

A simulator slower than real time, or one whose real-time command loop fell behind, changes some metrics and leaves
others alone (docs/acceptance/timing-rule.md has the data):

- ``rise_time`` and ``impedance_delay_50`` are times. They are judged only when the run used ``--physics-thread``,
  the plant's real-time factor is at least 0.99 and the real-time command loop took its nominal time. An impedance
  run that streams its commands without that loop is judged on the first two (a reading of DEC-91, not its text).
- A loop on time does not mean that its commands arrived on time: a queued command costs the loop no cycle. So a
  judged ``rise_time`` carries a caution, and keeps its verdict, when ``command_latency_growth_ms`` is more than one
  control tick or was not measured.
- ``overshoot`` and ``chirp_ratio`` up to 3 Hz are ratios that lateness does not move: late records count.
- ``chirp_ratio`` above 3 Hz is advisory (DEC-78): reported, never judged.
- ``rise_minus_latency`` is never a verdict: that latency holds the servo's own delay, so a servo that became slower
  would leave the number unchanged. It is reported for diagnosis.

The plant's real-time factor comes from the plant's own steps against wall time. Core's state stream cannot give it:
Core publishes on its own clock and repeats a state when the plant is behind, so its span reads 1.000 at any plant
speed. A record without the factor is ``not_evaluable`` as a whole, never a pass.

Other tools use :func:`judge` (or :func:`judge_record`), or run the command with JSON on stdin. The module needs the
standard library only (``--rbylog`` alone also needs the packages of tools/golden). Input::

    {"schema": "rby1.sim.acceptance.timing_records", "schema_version": "1.0", "records": [
      {"name": "step_right_arm_3", "completed": true, "physics_thread": true,
       "plant_rtf": {"value": 1.0, "source": "physics_status"},          # or null: not measured
       "rt_loop_wall_over_nominal": 1.0,                                 # "not_used": no such loop; null: not measured
       "command_latency_growth_ms": 0.0,                                 # optional: largest minus smallest, its steps
       "metrics": [{"name": "rise", "kind": "rise_time", "value": 0.031, "low": 0.02, "high": 0.04},
                   {"name": "5 Hz", "kind": "chirp_ratio", "frequency_hz": 5, "value": 1.04, "low": 0.9, "high": 1.1}]}]}

Units are the caller's; ``low`` and ``high`` are its limits, so no reference data lives here. ``"gated": false`` makes
a metric a reported one (then the limits may be left out). An unknown key is an error, not a missing measurement.
``plant_rtf`` takes the output of ``plant-rtf`` and the ``plant_rtf`` of a ``closed_loop.py`` summary as they are.

Exit codes (DEC-08): ``judge`` 0 every record passes, 4 a judged metric is outside its limits, 3 nothing failed but a
record cannot be evaluated (the run or the host, not the simulator, has to change), 2 usage. Both commands: 3 an
input cannot be read.
"""
from __future__ import annotations

import argparse
import json
import math
import re
import sys
from collections.abc import Iterable, Sequence
from dataclasses import asdict, dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

RECORDS_SCHEMA = "rby1.sim.acceptance.timing_records"
VERDICT_SCHEMA = "rby1.sim.acceptance.timing_verdict"
SCHEMA_VERSION = "1.0"
DECISION = "DEC-91"

MIN_PLANT_RTF = 0.99
# Derived, not decided: a paced plant catches up but never runs ahead, so more than this is an unpaced run or a wrong
# measurement, and it would shorten the times the way a slow plant stretches them.
MAX_PLANT_RTF = 1.01
# Derived from stored records (docs/acceptance/timing-rule.md): real-time runs stay within 0.0001 of the nominal time,
# and nothing lies between that and 1.0026. It finds a loop that fell behind the wall clock, not a queued command.
RT_LOOP_TOLERANCE = 0.001
GATED_CHIRP_MAX_HZ = 3.0  # DEC-78
STEP_S = 0.002            # the control tick of the plant protocol
# One tick is the resolution of a latency counted in ticks. Derived; whether more should gate is not decided.
MAX_LATENCY_GROWTH_MS = 1e3 * STEP_S

RT_LOOP_NOT_USED = "not_used"

PHYSICS_STATUS, PLANT_LOG, PLANT_DATAGRAMS = "physics_status", "plant_log", "plant_datagrams"
PLANT_RTF_SOURCES = (PHYSICS_STATUS, PLANT_LOG, PLANT_DATAGRAMS)

TIME_KINDS = ("rise_time", "impedance_delay_50")
RATIO_KINDS = ("overshoot", "chirp_ratio")
DIAGNOSTIC_KINDS = ("rise_minus_latency",)
KINDS = TIME_KINDS + RATIO_KINDS + DIAGNOSTIC_KINDS

PASS, FAIL, NOT_EVALUABLE, REPORTED = "pass", "fail", "not_evaluable", "reported"

RECORD_KEYS = {"name", "completed", "physics_thread", "plant_rtf", "rt_loop_wall_over_nominal", "metrics"}
OPTIONAL_RECORD_KEYS = {"command_latency_growth_ms"}
METRIC_KEYS = {"name", "kind", "value"}
OPTIONAL_METRIC_KEYS = {"low", "high", "gated", "frequency_hz"}


# --- the rule -------------------------------------------------------------------------------------------------------


def judge(document: dict[str, Any]) -> dict[str, Any]:
    """The verdict document of a records document; raises ValueError for a document that does not follow the schema."""
    if document.get("schema") != RECORDS_SCHEMA or document.get("schema_version") != SCHEMA_VERSION:
        raise ValueError(f"not a {RECORDS_SCHEMA} {SCHEMA_VERSION} document")
    records = document.get("records")
    if not isinstance(records, list) or not records:
        raise ValueError("records must be a list with at least one record")
    judged = [judge_record(record) for record in records]
    return {"schema": VERDICT_SCHEMA, "schema_version": SCHEMA_VERSION, "decision": DECISION,
            "rule": {"physics_thread": True, "plant_rtf_min": MIN_PLANT_RTF, "plant_rtf_max": MAX_PLANT_RTF,
                     "rt_loop_tolerance": RT_LOOP_TOLERANCE, "gated_chirp_max_hz": GATED_CHIRP_MAX_HZ},
            "verdict": _combine(record["verdict"] for record in judged),
            "counts": {verdict: sum(record["verdict"] == verdict for record in judged)
                       for verdict in (PASS, FAIL, NOT_EVALUABLE)},
            "records_with_cautions": sum(bool(record["cautions"]) for record in judged),
            "records": judged}


def judge_record(record: dict[str, Any]) -> dict[str, Any]:
    """One record's metrics, each with a verdict and, when it is not judged, the reason."""
    _check_keys(record, RECORD_KEYS, OPTIONAL_RECORD_KEYS, "record")
    name = record["name"]
    for key in ("completed", "physics_thread"):
        if not isinstance(record[key], bool):
            raise ValueError(f"{name}: {key} must be true or false")
    if not isinstance(record["metrics"], list):
        raise ValueError(f"{name}: metrics must be a list")
    unusable = _unusable_reasons(record)
    untimed = _untimed_reasons(record)
    cautions = _latency_cautions(record)
    metrics = [_judge_metric(name, metric, unusable, untimed, record["rt_loop_wall_over_nominal"])
               for metric in record["metrics"]]
    gated = [metric["verdict"] for metric in metrics if metric["verdict"] != REPORTED]
    judged_rise = any(metric["kind"] == "rise_time" and metric["verdict"] in (PASS, FAIL) for metric in metrics)
    # A record with nothing to judge must not read as a pass.
    return {"name": name, "verdict": _combine(gated) if gated else NOT_EVALUABLE,
            "times_evaluable": not unusable and not untimed, "reasons": unusable + untimed,
            "cautions": cautions if judged_rise else [], "metrics": metrics}


def _combine(verdicts: Iterable[str]) -> str:
    seen = set(verdicts)
    return FAIL if FAIL in seen else NOT_EVALUABLE if NOT_EVALUABLE in seen else PASS


def _unusable_reasons(record: dict[str, Any]) -> list[str]:
    """Why no metric of the record may be judged."""
    reasons = [] if record["completed"] else ["the experiment did not complete"]
    rtf = record["plant_rtf"]
    if rtf is None:
        return [*reasons, "the plant's real-time factor was not measured"]
    _check_keys(rtf, {"value", "source"}, {"window_s"}, f"{record['name']}: plant_rtf")
    if rtf["source"] not in PLANT_RTF_SOURCES:
        reasons.append(f"the real-time factor comes from {rtf['source']!r}, not from the plant's own steps "
                       f"({', '.join(PLANT_RTF_SOURCES)})")
    for key in ("value", "window_s"):
        if key in rtf and _finite(rtf[key], f"{record['name']}: plant_rtf.{key}") <= 0:
            raise ValueError(f"{record['name']}: plant_rtf.{key} {rtf[key]} is not above 0")
    return reasons


def _untimed_reasons(record: dict[str, Any]) -> list[str]:
    """Why the record's times may not be judged (the ratios still may)."""
    reasons = [] if record["physics_thread"] else ["the run did not use --physics-thread"]
    if record["plant_rtf"] is not None:
        value = record["plant_rtf"]["value"]
        if value < MIN_PLANT_RTF:
            reasons.append(f"plant real-time factor {value:.4f} < {MIN_PLANT_RTF:g}")
        elif value > MAX_PLANT_RTF:
            reasons.append(f"plant real-time factor {value:.4f} > {MAX_PLANT_RTF:g}: the plant was not paced")
    loop = record["rt_loop_wall_over_nominal"]
    if loop is None:
        reasons.append("the real-time loop's wall time was not measured")
    elif loop != RT_LOOP_NOT_USED:
        _finite(loop, f"{record['name']}: rt_loop_wall_over_nominal")
        if abs(loop - 1.0) > RT_LOOP_TOLERANCE:
            reasons.append(f"real-time loop wall/nominal {loop:.4f} is not within {RT_LOOP_TOLERANCE:g} of 1")
    return reasons


def _latency_cautions(record: dict[str, Any]) -> list[str]:
    """What the loop's wall time cannot show about the record's rise times."""
    growth = record.get("command_latency_growth_ms")
    if growth is None:
        return ["the growth of the command latency within the record was not measured"]
    if _finite(growth, f"{record['name']}: command_latency_growth_ms") < 0:
        raise ValueError(f"{record['name']}: command_latency_growth_ms {growth} is below 0")
    if growth > MAX_LATENCY_GROWTH_MS + 1e-6:  # a difference of two float times
        return [f"the command latency grew by {growth:.1f} ms within the record, more than one control tick"]
    return []


def _judge_metric(record: str, metric: dict[str, Any], unusable: list[str], untimed: list[str],
                  rt_loop: float | str | None) -> dict[str, Any]:
    if not isinstance(metric, dict):
        raise ValueError(f"{record}: metric {metric!r} must be an object")
    where = f"{record}: metric {metric.get('name')!r}"
    _check_keys(metric, METRIC_KEYS, OPTIONAL_METRIC_KEYS, where)
    kind = metric["kind"]
    if kind not in KINDS:
        raise ValueError(f"{where}: unknown kind {kind!r} (one of {', '.join(KINDS)})")
    if (kind == "chirp_ratio") != ("frequency_hz" in metric):
        raise ValueError(f"{where}: frequency_hz belongs to a chirp_ratio, and only to it")

    def result(verdict: str, reasons: Sequence[str] = ()) -> dict[str, Any]:
        return {**metric, "verdict": verdict, "reasons": list(reasons)}

    if kind in DIAGNOSTIC_KINDS:
        return result(REPORTED, ["a diagnosis, not a verdict: the latency holds the servo's own delay"])
    if kind == "chirp_ratio" and _finite(metric["frequency_hz"], where) > GATED_CHIRP_MAX_HZ:
        return result(REPORTED, [f"above {GATED_CHIRP_MAX_HZ:g} Hz: advisory (DEC-78)"])
    if not metric.get("gated", True):
        return result(REPORTED, ["not gated by the caller"])
    if "low" not in metric or "high" not in metric:
        raise ValueError(f"{where}: a gated metric needs low and high")
    low, high = _finite(metric["low"], where), _finite(metric["high"], where)
    if low > high:
        raise ValueError(f"{where}: low {low} > high {high}")
    reasons = list(unusable)
    if kind in TIME_KINDS:
        reasons += untimed
        if kind == "rise_time" and rt_loop == RT_LOOP_NOT_USED:
            # A step's commands go through that loop; only the impedance experiments stream theirs without it.
            reasons.append("a rise time needs the real-time loop's wall time")
    if reasons:
        return result(NOT_EVALUABLE, reasons)
    return result(PASS if low <= _finite(metric["value"], where) <= high else FAIL)


def _check_keys(mapping: Any, required: set[str], optional: set[str], where: str) -> None:
    if not isinstance(mapping, dict):
        raise ValueError(f"{where} must be an object")
    missing, unknown = required - mapping.keys(), mapping.keys() - required - optional
    if missing or unknown:
        raise ValueError(f"{where}: missing keys {sorted(missing)}, unknown keys {sorted(unknown)}")


def _finite(value: Any, where: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"{where}: {value!r} is not a finite number")
    return float(value)


# --- the measurements the rule needs --------------------------------------------------------------------------------


@dataclass(frozen=True)
class PlantRate:
    """Simulated time over wall time of the plant's own steps; ``value`` and ``source`` are a record's ``plant_rtf``."""

    value: float
    source: str
    window_s: float

    def document(self) -> dict[str, Any]:
        return asdict(self)

    def record_field(self) -> dict[str, Any]:
        return {"value": self.value, "source": self.source}


def plant_rtf_from_status(start: dict[str, Any], end: dict[str, Any], step_s: float = STEP_S) -> PlantRate:
    """From two ``physics.json`` files of one ``--physics-thread`` session, without a reset between them."""
    import physics_stall  # the reader of the same files; imported here so that judge() stands alone

    for status in (start, end):
        if status.get("format") != physics_stall.STATUS_FORMAT:
            raise ValueError(f"not a {physics_stall.STATUS_FORMAT} file")
    window_s = (end["monotonic_ns"] - start["monotonic_ns"]) / 1e9
    if start["pid"] != end["pid"] or window_s <= 0:
        raise ValueError("the two files are not a start and a later end of one plant process")
    if start["epochs"] != end["epochs"]:
        raise ValueError("the world was reset between the two files: the time of the reset is not the plant's rate")
    steps = end["total_stats"]["steps"] - start["total_stats"]["steps"]
    return PlantRate(steps * step_s / window_s, PHYSICS_STATUS, window_s)


_LOG_LINE = re.compile(r"^(\d{4}-\d\d-\d\dT\d\d:\d\d:\d\d)(\.\d+)?(Z|[+-]\d\d:\d\d) "
                       r"wall_dt=([\d.]+)s, sim_dt=([\d.]+)s, rtf=")
_LOG_GAP_S = 0.5  # stamp jitter; a world reset takes longer than a second


def plant_rtf_from_log(lines: Iterable[str], since_s: float, until_s: float) -> PlantRate:
    """From the plant's step-rate lines (one per 500 steps) with Docker's time stamps, for a window in epoch seconds.

    Both engines and both loops print them. The lines must cover the whole window without a gap: a plant that stood
    still at an edge of the window, or was reset in it, would otherwise look fast.
    """
    if not since_s < until_s:
        raise ValueError("the window ends before it starts")
    spans = []  # (start, end, wall_dt, sim_dt)
    for line in lines:
        match = _LOG_LINE.match(line)
        if match is None:
            continue
        stamp, fraction, zone, wall_dt, sim_dt = match.groups()
        end = datetime.fromisoformat(stamp + ("+00:00" if zone == "Z" else zone)).timestamp() + float(fraction or 0)
        if end >= since_s and end - float(wall_dt) <= until_s:
            spans.append((end - float(wall_dt), end, float(wall_dt), float(sim_dt)))
    if not spans or spans[0][0] > since_s + _LOG_GAP_S or spans[-1][1] < until_s - _LOG_GAP_S:
        raise ValueError("the log's step-rate lines do not cover the window (is it a docker logs --timestamps log?)")
    wall_s, covered_s = sum(span[2] for span in spans), spans[-1][1] - spans[0][0]
    if covered_s - wall_s > _LOG_GAP_S:
        raise ValueError(f"{covered_s - wall_s:.1f} s of the window are in no step-rate line: a reset, or a lost log")
    return PlantRate(sum(span[3] for span in spans) / wall_s, PLANT_LOG, wall_s)


def plant_rtf_from_states(ticks: Sequence[int], stamps_ns: Sequence[int], step_s: float = STEP_S) -> PlantRate:
    """From the plant's state datagrams: one per physics step, stamped where the plant sends them.

    The first interval is left out: a plant holds its first state until Core answers.
    """
    if len(ticks) != len(stamps_ns) or len(ticks) < 3:
        raise ValueError("need the tick and the time stamp of at least three states")
    window_s = (int(stamps_ns[-1]) - int(stamps_ns[1])) / 1e9
    steps = int(ticks[-1]) - int(ticks[1])
    if window_s <= 0 or steps <= 0:
        raise ValueError("the states do not advance")
    return PlantRate(steps * step_s / window_s, PLANT_DATAGRAMS, window_s)


def rt_loop_wall_over_nominal(host_times_s: Sequence[float], step_s: float = STEP_S) -> float:
    """Wall time of the real-time command loop over the time its cycles stand for, from the host time of each cycle."""
    if len(host_times_s) < 2:
        raise ValueError("need the host time of at least two cycles")
    return (float(host_times_s[-1]) - float(host_times_s[0])) / (step_s * (len(host_times_s) - 1))


def _rtf_from_rbylog(path: Path) -> PlantRate:
    golden = Path(__file__).resolve().parents[1] / "golden"
    if str(golden) not in sys.path:
        sys.path.insert(0, str(golden))
    import rbylog

    try:
        log = rbylog.read(path)
    except rbylog.RbylogError as error:
        raise ValueError(f"{path}: {error}") from None
    if log.header.get("resets"):
        raise ValueError(f"{path}: the world was reset in the recording")
    states = [record for record in log.records() if record.direction == rbylog.Direction.STATE]
    return plant_rtf_from_states([record.tick for record in states], [record.ns for record in states])


# --- command line ---------------------------------------------------------------------------------------------------


def _time(text: str) -> float:
    """Epoch seconds, or an ISO 8601 time (UTC unless it names a zone)."""
    try:
        return float(text)
    except ValueError:
        pass
    try:
        stamp = datetime.fromisoformat(text.replace("Z", "+00:00"))
    except ValueError:
        raise argparse.ArgumentTypeError(f"{text!r} is neither epoch seconds nor an ISO 8601 time") from None
    return (stamp if stamp.tzinfo else stamp.replace(tzinfo=timezone.utc)).timestamp()


def _read_json(path: Path) -> dict[str, Any]:
    document = json.loads(path.read_text(encoding="utf-8") if str(path) != "-" else sys.stdin.read())
    if not isinstance(document, dict):
        raise ValueError(f"{path}: not a JSON object")
    return document


def _judge_command(args: argparse.Namespace) -> int:
    result = judge(_read_json(args.records))
    text = json.dumps(result, indent=1)
    if args.json:
        args.json.write_text(text + "\n", encoding="utf-8")
    print(text)
    for record in result["records"]:
        for caution in record["cautions"]:
            print(f"timing_rule: caution, {record['name']}: {caution}", file=sys.stderr)
    return {PASS: 0, FAIL: 4, NOT_EVALUABLE: 3}[result["verdict"]]


def _plant_rtf_command(args: argparse.Namespace) -> int:
    if args.status:
        rate = plant_rtf_from_status(*(_read_json(path) for path in args.status))
    elif args.plant_log:
        with args.plant_log.open(encoding="utf-8", errors="replace") as lines:
            rate = plant_rtf_from_log(lines, args.since, args.until)
    else:
        rate = _rtf_from_rbylog(args.rbylog)
    print(json.dumps(rate.document()))
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n", 1)[0])
    commands = parser.add_subparsers(dest="command", required=True)
    judge_parser = commands.add_parser("judge", help="judge the records of a JSON document")
    judge_parser.add_argument("records", type=Path, help=f"a {RECORDS_SCHEMA} file, or - for stdin")
    judge_parser.add_argument("--json", type=Path, help="also write the verdicts here")
    judge_parser.set_defaults(func=_judge_command)
    rtf_parser = commands.add_parser("plant-rtf", help="the plant's real-time factor from its own steps")
    source = rtf_parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--status", type=Path, nargs=2, metavar=("START", "END"),
                        help="physics.json before and after the record")
    source.add_argument("--plant-log", type=Path, help="output of docker logs --timestamps; with --since and --until")
    source.add_argument("--rbylog", type=Path, help="a recording of the P0 harness")
    rtf_parser.add_argument("--since", type=_time, help="start of the record: epoch seconds or ISO 8601")
    rtf_parser.add_argument("--until", type=_time, help="end of the record")
    rtf_parser.set_defaults(func=_plant_rtf_command)
    args = parser.parse_args(argv)
    if args.command == "plant-rtf" and len({value is None for value in (args.plant_log, args.since, args.until)}) > 1:
        parser.error("--plant-log, --since and --until go together")
    try:
        return args.func(args)
    except (OSError, ValueError, KeyError, TypeError) as error:
        print(f"timing_rule: {error}", file=sys.stderr)
        return 3


if __name__ == "__main__":
    sys.exit(main())
