# Timing rule of the simulation acceptance runs

Status: adopted 2026-12-27 ([DEC-91](../decisions.md#acceptance-rules)), with the stored records of 2026-12-22 judged
again. No simulation was run for this page.

A simulator that runs slower than real time, or whose command loop fell behind, changes some of the metrics of a
step or chirp experiment and leaves others alone. This page says which metric of which record may be judged.
`tools/acceptance/timing_rule.py` applies it.

Every result comes from the simulator. No robot was used, and no robot measurement or limit is quoted (DEC-28).
Tags: [오프] offline, [시뮬] simulation.

## The rule

| Metric | Judged when |
|---|---|
| 90 % rise time | The run used `--physics-thread`, the plant's real-time factor is 0.99 or more, and the real-time command loop took its nominal time |
| Impedance 50 % delay | The same. Exception, derived and not decided: today's impedance experiments stream their commands without the real-time loop, so there is no such time to measure. The record then says so and the other two conditions decide ([below](#what-is-derived-not-decided)) |
| Overshoot, step and impedance | Also in a late record |
| Chirp ratio up to 3 Hz | Also in a late record |
| Chirp ratio above 3 Hz | Never, advisory (DEC-78) |
| Rise time minus command latency | Never, a diagnosis only |

- **Not evaluable is not a pass.** A metric that may not be judged is `not_evaluable`, whether its value lies inside
  the limits or outside.
- **A record without the plant's real-time factor is not evaluable as a whole**, and so is an experiment that did not
  complete.
- The factor comes from the **plant's own steps** against wall time. Core's state stream cannot give it: Core
  publishes on its own clock and repeats a state when the plant is behind, so the stream's span is 1.000 at any plant
  speed.
- The share of late state intervals (over 3 ms) is not a criterion any more. It is worth reporting, but it separates
  neither slow plants nor wrong rise times.

The rule was made for the Isaac Sim plant. The MuJoCo plant has no `--physics-thread`, so its times are not
evaluable under it.

The recording gate of the P0 masters (less than 1 % late intervals, [harness.md](../../tools/golden/harness.md)) is
another rule for another purpose and stays.

### What is derived, not decided

The decision names three conditions for both times and gives no number for the loop. Three parts are this page's:

| Part | Value | Where it comes from |
|---|---|---|
| Real-time loop, wall time over nominal time | within 0.001 of 1 | The simulator step records of 2026-12-22 and of two earlier batches. Real-time runs stay within 0.0001 and the next record is at 1.0026; 0.001 lies in that gap and is ten times the spread of the good runs. It finds a loop that **fell behind the wall clock**. It does not find queued commands (next section), and it refuses some good records: many records with a later loop still have a normal rise time |
| Plant real-time factor, upper limit | 1.01 | A paced plant catches up but does not run ahead (largest value seen: 1.0001). More means an unpaced run or a wrong measurement, and it shortens the times the way a slow plant stretches them |
| Impedance delay without the real-time loop | judged on the physics thread and the factor alone | The loop these records do not use cannot delay them. Under the literal text every impedance delay recorded so far would be not evaluable. **The failure of P3.16 (d) rests on this reading** |

In lockstep the loop follows the plant, so for a step record the first limit is the stricter one: a plant at 0.99
gives a loop at about 1.01. For impedance records only the factor and the physics thread decide. No record lies
between 0.987 and 0.9999, so how rise times behave in that range is not known.

### What the loop's wall time does not show

A ratio of 1.000 says that the loop kept its pace, not that its commands arrived on time. Commands can queue on the
way to the joints: every later one is then a tick or more older, no cycle is lost, and the ratio stays at 1.000. The
rise times of the rest of the record grow with it.

So a record can carry `command_latency_growth_ms`: the largest minus the smallest command latency over the steps of
the record. When it is more than one control tick (2 ms), or missing, a judged rise time gets a **caution**. The
verdict stays; the output lists the caution and the command prints it on stderr. Whether it should make the rise time
not evaluable is a question for the project owner.

- The 12 step records with `--physics-thread` below grew by 0 or 2 ms, so none of them has a caution.
- The growth does not show a latency that was there before the first step. Compare the latency itself with a good
  record of the same joint for that.

## Why these metrics

From 182 completed records of 2026-12-22 [시뮬], A v1.2, late share 7–23 %, plant real-time factor 0.75–1.00:

| Metric | What lateness does | Judged in a late record |
|---|---|---|
| Step overshoot | Range over all records: up to 0.03 percentage points on the arm joints, 0.5 on `torso_1`, 1.0 on `torso_3`; the table's tolerance is 5 | yes |
| Impedance overshoot | Range up to 0.07 percentage points | yes |
| Chirp ratio up to 3 Hz | Range up to 0.005; tolerance 5 % | yes |
| Rise time | Follows the command latency, which grew by up to 50 ms within a record; 23 of 88 records leave the tolerance | no |
| Impedance 50 % delay | Stretches as the plant slows down, toward the limits: a slow plant turns a failure into a pass | no |

- A factor of 0.99 or more keeps 12 of the 88 step records, all with `--physics-thread`, with no rise time out of
  tolerance.
- With `--physics-thread` the factor stayed at 1.000 at the same load and with up to 15 % late intervals. Those late
  intervals did not move the rise time.
- **Rise minus latency** is constant within 0.7 ms on the arm joints, which makes it look like a good gate. It is not:
  the latency is the time until the joint torque reacts, so it holds the servo's own delay. In a sweep that changed
  only the servo's delay, the latency and the rise time moved together by 4 ms and their difference did not move.

## Records judged again

[오프] on stored [시뮬] records. **Judged again, not run again.**

### P3.16 (d)

**Fails**, on the impedance 50 % delay of `right_arm_4` and `right_arm_0`; rise, overshoot and chirp up to 3 Hz pass.
The delays are judged without the real-time loop's time ([above](#what-is-derived-not-decided)); if that is not
accepted, (d) is not evaluable instead.
Table and details: [p3.md](p3.md#judged-again-on-2026-12-27). It used to be "not evaluable".

### P1.14, items 2 and 3

The P1 plant (730025b) against the 4bb8828 plant. Both have the default loop only, and ran at a real-time factor
below 0.99 in every record, so **no rise time and no delay is evaluable**.

| Item | Judged against | Records | Rtf | Overshoot | Chirp ≤ 3 Hz | Rise, delay |
|---|---|---|---|---|---|---|
| 2, A v1.2 | Reference table tolerances | 4 P1 batches, 44 of 48 experiments completed | 0.82–0.90 | 36/36 pass | 24/24 pass | 0 evaluable |
| 2, A v1.2 | Min–max band of 4 batches on 4bb8828 | the same | | 18/36 inside; largest excess 0.32 percentage points (`torso_3`), 0.02 elsewhere | 19/24 inside; largest excess 0.0004 | 0 evaluable |
| 3, M v1.2 and M v1.3 | Min–max band of 3 runs per cell on 4bb8828; no reference table exists | 12 P1 recordings of G2 and G3 | 0.78–0.85 | 33/78 inside; largest excess 0.012 percentage points | 68/132 inside; largest excess 0.00001 | 0 evaluable |

- **Neither item passes.** The timing half is not evaluable, and the band half, read as written, is not met.
- No difference between the two plants is visible in the overshoot and chirp values: the excesses are far below any
  tolerance, and a min–max band of three or four runs excludes many values of an identical plant too. A band with
  floors, as DEC-75 has for P3.16 (c), would be another rule; it is not decided.
- One of the four P1 batches of item 2 had passed a relaxed late-share gate that was tried on 2026-12-22. That pass is
  void: its impedance delays came from a plant at 0.83–0.84 of real time, and the one of `right_arm_4` would leave the
  limits when scaled to real time (an estimate).
- The times of item 3 are counted in plant steps, so a slow plant does not stretch them. The rule still does not
  judge them; they were inside the band.
- Item 2 cannot be made evaluable on these two plants with the physics thread, which they do not have.

## How to use it

For one record, or a batch of them:

1. Run with the physics thread. `closed_loop.py record --physics-thread` starts the session, runs a scenario or
   `--command`, keeps the plant's log with time stamps (`plant.timestamped.log`) and stores the plant's real-time
   factor over the whole run in `summary.json` (`plant_rtf`).
2. Get the plant's real-time factor for the window of each record:

   ```bash
   docker logs --timestamps rby1-sim-NAME > plant.timestamped.log      # while the session still runs
   python tools/acceptance/timing_rule.py plant-rtf --plant-log plant.timestamped.log --since T0 --until T1
   python tools/acceptance/timing_rule.py plant-rtf --status START.json END.json    # two copies of physics.json
   python tools/acceptance/timing_rule.py plant-rtf --rbylog RECORDING.rbylog       # a P0 harness recording
   ```

   The log's lines must cover the window. A reset inside it is an error, because the time of a reset is not the
   plant's rate.
3. Get the wall time of the real-time command loop over its nominal time from the client's time of each cycle
   (`timing_rule.rt_loop_wall_over_nominal`), and the growth of the command latency over the steps of the record.
4. Judge. The limits of each metric are the caller's, so a tool with its own reference table needs only this:

   ```bash
   python tools/acceptance/timing_rule.py judge RECORDS.json --json VERDICT.json     # or - for stdin
   ```

   ```json
   {"schema": "rby1.sim.acceptance.timing_records", "schema_version": "1.0", "records": [
     {"name": "step_right_arm_3", "completed": true, "physics_thread": true,
      "plant_rtf": {"value": 1.0, "source": "plant_log", "window_s": 60.0},
      "rt_loop_wall_over_nominal": 1.0,
      "command_latency_growth_ms": 0.0,
      "metrics": [
        {"name": "rise", "kind": "rise_time", "value": 0.031, "low": 0.02, "high": 0.04},
        {"name": "overshoot", "kind": "overshoot", "value": 12.0, "low": 8.0, "high": 18.0}]}]}
   ```

   `plant_rtf` is what step 2 prints, or the one of `summary.json`, as it is; `window_s` is optional.
   `command_latency_growth_ms` is optional too, and without it a judged rise time has a caution.

   Exit code 0: every record passes, with or without cautions. 4: a judged metric is outside its limits. 3: nothing
   failed, but a record is not evaluable, or the input cannot be read. The values above are examples.

In Python, `timing_rule.judge(document)` and `timing_rule.judge_record(record)` do the same. The module needs the
standard library only.
