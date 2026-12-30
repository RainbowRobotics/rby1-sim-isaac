# L2 plant-replay determinism and tolerances (P0.07)

L2 compares a fresh plant replay of a strict-start master with the canonical
replay `S_ref` of the same master (plan §7). This page records how far
repeated replays of the same master are apart (the spread), the gate derived
from it, and the evidence behind the PhysX settings. The numbers are
aggregates of simulator replays only: no state values, no robot data
(DEC-28). The replays and `S_ref` stay in the private golden directory,
listed with their sha256 in its `determinism.json`.

The machine-readable gates are in [`l2_gates.json`](l2_gates.json), keyed by
the master's sha256. `tools/golden/replay_compare.py S_REF S_RERUN` applies
them; `tools/golden/harness.md` has the commands.

## Setup

| Item | Value |
|---|---|
| Masters | P0.06 strict-start closed-loop recordings, 0.12.0 images, sources 4bb8828 |
| Plant per replay | a new harness container, so a new Isaac Sim process (`harness.sh replay`) |
| PhysX profile | `--physx-profile l2`: `physxScene:enableEnhancedDeterminism = true`, `/persistent/physics/numThreads = 4` |
| Profile read back | in every replay header (`physx_applied`): the scene flag and the carb setting as set |
| Pacing | `RBY1_REALTIME=0`: the plant steps only when the mock Core answers, so wall time and host load do not enter |
| Gripper | the master's applied gripper targets are injected tick by tick |
| Alignment | tick index from tick 0 (strict start); Core timestamps are not used |
| Runs | 5 per master; `S_ref` = run 1 |
| Spread | the largest `max |Δ|` over every pair of the 5 runs (10 pairs), per field, over the whole master |
| Gate | CPU: `bitwise` if the spread is 0, else `tolerance = max(10 × spread, 1e-9)` per field; GPU: `metric_only` |
| Minimum | `analyze` refuses a master with fewer than 5 runs or a NaN/inf state; `replay_compare.py` refuses a `bitwise` or `tolerance` gate of fewer than 5 runs |
| Device | a gate holds only for the device it was measured on (the last part of its cell) |

## Spread table (measured 2026-12-20)

All rows: 5 runs, `--physx-profile l2`, one new plant process per run. Spread
0 means the 5 runs are byte-identical in every state datagram (positions,
velocities, currents, torques, time and ready flags) over the whole master.
"S_ref vs master" compares the canonical replay with the master recording; it
is not a determinism figure (see below). Its `max |Δq|` includes the wheel
joints, whose positions are multi-turn angles.

| Cell (model/scenario/device) | Ticks | Runs | Identical runs | Spread q [rad] | Spread dq [rad/s] | Spread current [A] | Spread tau [N·m] | First difference tick | S_ref = master | S_ref vs master: max \|Δq\| [rad] | Gate |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|---:|---|
| a/G1/cpu | 2970 | 5 | 5 | 0 | 0 | 0 | 0 | - | no, from tick 0 | 0.00571 | bitwise |
| a/G2/cpu | 5640 | 5 | 5 | 0 | 0 | 0 | 0 | - | no, from tick 0 | 0.00707 | bitwise |
| a/G3/cpu | 4630 | 5 | 5 | 0 | 0 | 0 | 0 | - | no, from tick 0 | 0.00686 | bitwise |
| a/G4/cpu | 6089 | 5 | 5 | 0 | 0 | 0 | 0 | - | no, from tick 0 | 0.0069 | bitwise |
| a/G5/cpu | 3714 | 5 | 5 | 0 | 0 | 0 | 0 | - | no, from tick 0 | 0.0152 | bitwise |
| a/G6/cpu | 3046 | 5 | 5 | 0 | 0 | 0 | 0 | - | no, from tick 0 | 0.00554 | bitwise |
| a/G7/cpu | 4061 | 5 | 5 | 0 | 0 | 0 | 0 | - | no, from tick 0 | 0.00613 | bitwise |
| m/G1/cpu | 2723 | 5 | 5 | 0 | 0 | 0 | 0 | - | no, from tick 12 | 0.000633 | bitwise |
| m/G2/cpu | 5576 | 5 | 5 | 0 | 0 | 0 | 0 | - | no, from tick 12 | 0.000968 | bitwise |
| m/G3/cpu | 4378 | 5 | 5 | 0 | 0 | 0 | 0 | - | no, from tick 12 | 0.000633 | bitwise |
| m/G4/cpu | 6125 | 5 | 5 | 0 | 0 | 0 | 0 | - | no, from tick 12 | 0.000633 | bitwise |
| m/G5/cpu | 4913 | 5 | 5 | 0 | 0 | 0 | 0 | - | no, from tick 12 | 0.00172 | bitwise |
| m/G6/cpu | 2632 | 5 | 5 | 0 | 0 | 0 | 0 | - | no, from tick 12 | 0.000633 | bitwise |
| m_v1.3/G1/cpu | 2689 | 5 | 5 | 0 | 0 | 0 | 0 | - | no, from tick 12 | 0.000644 | bitwise |
| m_v1.3/G2/cpu | 5385 | 5 | 5 | 0 | 0 | 0 | 0 | - | no, from tick 12 | 0.00103 | bitwise |
| m_v1.3/G3/cpu | 4252 | 5 | 5 | 0 | 0 | 0 | 0 | - | no, from tick 12 | 0.000644 | bitwise |
| m_v1.3/G4/cpu | 6044 | 5 | 5 | 0 | 0 | 0 | 0 | - | no, from tick 12 | 0.000644 | bitwise |
| m_v1.3/G5/cpu | 4974 | 5 | 5 | 0 | 0 | 0 | 0 | - | no, from tick 12 | 0.00164 | bitwise |
| m_v1.3/G6/cpu | 2405 | 5 | 5 | 0 | 0 | 0 | 0 | - | no, from tick 12 | 0.000644 | bitwise |
| a/G2/gpu | 5604 | 5 | 5 | 0 | 0 | 0 | 0 | - | no, from tick 0 | 0.00677 | metric_only |
| a/G5/gpu | 3934 | 5 | 5 | 0 | 0 | 0 | 0 | - | no, from tick 0 | 0.0295 | metric_only |
| m/G2/gpu | 5585 | 5 | 5 | 0 | 0 | 0 | 0 | - | no, from tick 12 | 0.000971 | metric_only |
| m/G5/gpu | 4846 | 5 | 5 | 0 | 0 | 0 | 0 | - | no, from tick 12 | 0.00223 | metric_only |
| m_v1.3/G2/gpu | 5503 | 5 | 5 | 0 | 0 | 0 | 0 | - | no, from tick 12 | 0.00103 | metric_only |
| m_v1.3/G5/gpu | 4740 | 5 | 5 | 0 | 0 | 0 | 0 | - | no, from tick 12 | 0.00139 | metric_only |

Result: the CPU spread is 0 for all 19 masters (3 models × G1–G6, plus G7
with the gripper on A), so every CPU gate is `bitwise`; there was no non-zero
CPU spread to investigate. The 6 GPU cells measured (G2 joint motion and G5
base driving for each model) are byte-identical as well; they stay
`metric_only` as the plan says, because the GPU path has no documented
guarantee and only these 6 of its 19 masters were run.

GPU gap: the other 13 GPU strict masters (G1, G3, G4, G6 of each model and
G7 on A) were not replayed and have no entry in `l2_gates.json`.
`replay_compare.py` compares a GPU master without an entry as `metric_only`
(it reports the numbers and says that no gate was measured), so an L2 run on
those masters is reported, not judged, exactly as with a measured GPU gate.
A CPU master without an entry fails (exit 4).

Acceptance: a fresh 6th replay of each of the 19 CPU masters, made after the
gates were written, passes `replay_compare.py S_ref S_rerun` (19/19 `bitwise`,
every state datagram identical).

## Why enhanced determinism and a pinned worker count

- PhysX guarantees identical results "between runs if simulating the exact
  same scene (same actors inserted in the same order) using the same
  time-stepping scheme and same PhysX release running on the same platform",
  and states that "the simulation behavior is not influenced by the number of
  worker threads". `eENABLE_ENHANCED_DETERMINISM` additionally makes an
  island's result independent of the other islands in the scene, "at the
  expense of performance" (PhysX 5.4.1 SDK guide, Rigid Body Dynamics,
  Enhanced Determinism:
  <https://nvidia-omniverse.github.io/PhysX/physx/5.4.1/docs/RigidBodyDynamics.html>).
- Isaac Lab states the same for its scenes with rigid bodies and
  articulations, on the same hardware and Isaac Sim version
  (<https://isaac-sim.github.io/IsaacLab/v3.0.0/source/how-to/reproducibility.html>).
- The guide makes no statement about GPU determinism, so the GPU rows are
  measured and reported, never gated (plan §7).

The plan pins both anyway, so that a replay never depends on a default of
the host or the Isaac version: the worker count is fixed and recorded, and
the flag protects the robot's island from any helper body a later plant adds.

## Evidence for the profile (sweep, 2026-12-20)

One replay each of `a/G2/cpu`, `m/G5/cpu` and `m_v1.3/G2/cpu`, compared
byte for byte:

| Replay | Against `S_ref` (`l2`, 4 threads) | Against the master |
|---|---|---|
| `l2` with `--physx-threads 1` | identical (3/3) | differs (A from tick 0, M from tick 12) |
| `l2` with `--physx-threads 16` | identical (3/3) | differs (A from tick 0, M from tick 12) |
| `--physx-profile master` (no flag, default worker count) | differs (A from tick 0, M from tick 12) | identical (3/3) |

- The worker count does not change the result, as the PhysX guide says. The
  replay headers read the setting back as 1, 4 and 16; whether omni.physx
  really ran that many workers cannot be observed from Python (it dispatches
  on the carb task pool), so the sweep shows independence of the setting, not
  of a verified worker count.
- Enhanced determinism is what makes an `l2` replay differ from its master:
  with the flag off, a replay reproduces the master bit for bit; with it on,
  the states differ in the last bits from the first state on Model A
  (about 1e-13 rad) and from tick 12 on Model M.
- The open-loop replay amplifies such last-bit differences. On Model A the
  body joints stay within about 2e-12 rad for 30 ticks and then jump to
  about 3e-5 rad in one step at tick 31 (`torso_0` first, with a 53 N·m
  torque difference); they end up to 3e-4 rad apart, the wheels up to 3e-2 rad.
  A plant that is not bit-identical to this one therefore cannot be judged
  with a tolerance of the order of the spread: L2 here is a bitwise gate.

## Consequences for other streams

- Every L2 replay runs `harness.sh replay <master> --physx-profile l2`.
  `replay_compare.py` refuses a run made with another profile than its gate,
  and a run whose header asks for the profile while `physx_applied` shows the
  engine did not get it.
- A changed plant (P1.01 package layout, P1.03 public codec, P1.07
  handshake) runs as a `P0_SRC_DIR` snapshot in the pinned image and needs
  `--allow-plant-change` in `harness.sh replay` and `replay_compare.py`; the
  differing image, source, asset, codec and version entries are listed in
  the result. Model, dt, gripper, device, simulator settings and the PhysX
  profile must still match. A torque-only plant (P3.16 a, L4, P5.11) cannot
  run through `harness.sh replay` yet (see `tools/golden/harness.md`).
- An `l2` replay is not bitwise equal to its master: enhanced determinism
  changes the solver's arithmetic, so the states differ in the last bits
  within the first 12 ticks, and the open-loop replay then drifts (column
  "S_ref vs master"). L2 compares with `S_ref`, never with the master. A
  replay with the `master` profile (no flag, engine default worker count)
  reproduces the master bit for bit.
- A torque-only plant (P3, L4) that must reproduce `S_ref` has to run the same
  PhysX profile.
- All P0.06 masters are still provisional (late-interval gate, see
  `tools/golden/harness.md`), and so is every gate in `l2_gates.json`
  (`provisional: true`). Re-recorded masters have new sha256 values and need a
  new P0.07 run before L2 can use them.
