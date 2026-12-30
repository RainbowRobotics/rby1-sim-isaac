# Three-plant SIL (P4.07)

The same rby1-sdk scenarios on three plants behind one Core, and a comparison of what Core reports:

| Plant | What runs | Where |
|---|---|---|
| a | `app_main sim --headless`: Core's built-in MuJoCo, internal lockstep (P2.20b), wall-clock paced | MuJoCo engine image, a container of its own |
| b | Python MuJoCo plant + `app_main isaac --plant-protocol torque` | `rby1-sim run --engine mujoco` |
| c | Isaac Sim plant + `app_main isaac --plant-protocol torque` | `rby1-sim run --engine isaac` (GPU) |

a and b run in CI on a CPU runner (`.github/workflows/images.yml`, job `sil`) once release.toml pins a Core image
that reads control JSON; until then the job skips with a notice and runs nothing. It uploads the records, logs and
`summary.json` as the artifact `sil-<model>` (without the image's control JSON). c is a manual run on a machine
with a GPU; the formal Isaac reference is the P3.16 acceptance.

## Running it

```bash
pip install -e ".[sdk]"
python -m rby1_sim.image build --engine mujoco --model m_v1.3 --core-image <rby1-sim Core image>   # once
python tools/sil/three_plant.py run --model m_v1.3 --mujoco-image <MuJoCo engine image> --out sil-out
# with Isaac Sim (plant c) as well:
python tools/sil/three_plant.py run --model m_v1.3 --mujoco-image <MuJoCo image> \
    --isaac-image <Isaac engine image> --accept-nvidia-eula --plants a,b,c --out sil-out
python tools/sil/three_plant.py compare --out sil-out      # judge the saved records again
```

- The engine images need a Core that reads control JSON (P2 or later). release.toml still pins Core 0.12.0, so
  `rby1-sim run` would refuse the overrides the comparison needs; `session_shim.py` checks that the image installs
  Core's control JSON and plans the session as if release.toml pinned that Core (and hands Core-only overrides to
  an Isaac session). Nothing else of the session changes.
- Every plant is reached through `127.0.0.1:<port>` only: a on 50656, b on 50657, c on 50658 (`--ports`), each
  with the DEC-18 port lock and a check of the kernel's socket tables. Core's own 50051 and UDP 5005/5006 stay
  inside the containers.
- The plants run one at a time, each twice (below), so a run takes about 4 minutes for a and b. Plant c uses the
  compiled GPU code that the sessions of this host share, the volumes `rby1-isaac-cache-VERSION-*`
  ([Shared compile caches](../../docs/cli.md#shared-compile-caches): how to remove them for a cold start or to free
  the space). The first start that fills them compiles for minutes; `--ready-timeout` (default 900 s) is extended
  meanwhile. Plant c's other cache volumes are `rby1-sim-sil-c-*`; they hold no compiled shaders, except those left
  from versions before the shared caches.
- `run` refuses an output directory that already holds records: every record in it is judged together, so the
  records of an earlier run (other code, image or plants) would be mixed in. `compare` judges a directory again.
- Output: `records/<plant>-<run>.{npz,json}` (the state stream at 500 Hz and the scenario windows), `logs/`,
  `control.json` (the control JSON of the image, for the friction terms), `summary.json` (every check) and
  `report.txt` (the worst check of each kind).
- Exit codes (DEC-08): 0 every gate passed, 4 a gate failed or no gated check ran (advisory checks alone, e.g.
  `--plants a --runs trajectory`), 3 environment (Docker, a port, an image, a used output directory), 5 a plant
  was lost, refused a scenario, left a gap in its state stream, or a record lacks what the comparison needs
  (written by an older `three_plant.py`), 70 internal.

## Runs and scenarios

`scenarios.py` holds the catalog; joints go by their Core names.

| Run | Control override | Scenarios |
|---|---|---|
| `gravity` | `observation.current = ideal`; body and head `static_friction`, `dynamic_friction`, `viscous_friction` = 0 | Holds at five poses (zero, ready, arms forward, torso lean, asymmetric with the head turned): move in 3 s, settle 2 s, average 1 s |
| `trajectory` | `observation.current = ideal` | Steps of `torso_1`, `torso_4`, `right_arm_1`, `right_arm_3`, `right_arm_5`, `right_arm_6`, `head_0` from the ready pose (2 s each); a 0.2-2 Hz chirp of 0.05 rad on `right_arm_3`, streamed at 100 Hz; a joint impedance hold of the right arm with `right_arm_3` offset by 0.1 rad |

- `observation.current = ideal` in both runs: sim mode does not apply the firmware observation path yet (Core logs
  it at start-up), the isaac HAL does, and its integer truncation moves the reported torque of a resting joint by
  up to 0.1 N·m, twice the gravity gate. The comparison is of plants, so the observation model is held equal, as
  in the P3.16 comparison runs.
- Frictionless holds: at rest without friction a joint's drive torque is its gravity term, so the gate measures
  mass and centre of mass, not where friction stopped the joint.
- The Isaac Sim plant of this release refuses every `--control-override` (its entry point honours only P1 keys).
  Its observation override reaches Core directly; its friction cannot be removed, so its gravity checks allow the
  rest band (limit + `max(static, dynamic)` of the joint), skip the base tilt fit and are advisory: the gravity
  acceptance of plant c is not met by this tool (two-sided approaches to each hold, which cancel the band, would
  be needed).

## Gates

`compare.py` judges, `tolerances.toml` declares the limits.

- **Gravity** (the plan row's 0.05 N·m), on the mean drive torque of every body and head joint over each hold
  window of the frictionless holds:
  - **against the URDF with the base tilt taken out**, per plant (the reading of the plan row that DEC-76 adopts):
    the gravity term of Core's own model (`Robot.get_dynamics()`, at the plant's mean position). That term assumes a level base, while the simulated base stands on its wheel contacts and
    tilts as the pose moves the centre of mass: up to 0.13 mrad in the MuJoCo plants, which alone moves the
    `torso_1` term by up to 0.057 N·m in the torso lean pose. `drive.py` therefore also records the term's
    derivatives by base roll and pitch, and `compare.py` fits the two angles to the residual of all gated joints
    (least squares) and gates what is left at 0.05 N·m per joint. The fitted tilt is gated as well
    (`max_base_tilt_rad`, 0.25 mrad, about twice the largest tilt the MuJoCo base takes), so a mass error cannot
    hide in a large tilt: the 6.6 N·m `torso_1` class needs a tilt of over 10 mrad. The price is that an error
    which looks like a tilt within the bound is not seen. Injected into recorded holds, a single-joint error fails
    the gate from 0.05-0.07 N·m on the arm, head and upper torso joints and from about 0.1 N·m on `torso_0` and
    `torso_1`, whose terms carry most of the tilt (up to 0.13 N·m on `torso_0`);
  - **between every pair of plants**, without a fit. a and b read the same MJCF, so this pair cannot see a model
    error they share; the URDF gate above is the one that can.
- **Trajectories**: per plant pair, on a 2 ms grid that starts when each plant's command left the client (Core
  stamps its state with `CLOCK_MONOTONIC`, the host's clock):

  | Metric | Quantity |
  |---|---|
  | `step_rms_rad` | stepped joint, RMS of the position difference over the record |
  | `step_final_rad`, `step_final_torque_nm` | stepped joint, mean position and drive torque over the last 0.3 s |
  | `chirp_rms_rad` | chirp joint, RMS of the position difference |
  | `impedance_final_rad`, `impedance_final_torque_nm` | offset joint, mean position and drive torque over the last 0.5 s |

  `limit = floor + friction_factor × friction term`, where the friction term is what a difference of friction
  can move the quantity by, computed per joint from the control JSON of the image: `F0 = max(static, dynamic)`
  at rest and `F0 + viscous × v_peak` along a motion, divided by the stiffness (servo kp, or the impedance
  stiffness) for positions. a and b run the same MuJoCo 3.2.0 model (P4.02) and follow the same trajectory, so
  they also stop at the same point of a joint's friction band: their friction factor is 0 in every metric, and a
  torque-path difference at rest fails at the floor (0.2 N·m, 0.5-1 mrad). A repeat of plant a against itself
  differs as much as a against b (largest final torque 0.001-0.004 N·m, `step_rms_rad` 0.0006 rad). PhysX (c)
  maps friction differently (static, dynamic and viscous joint friction against MuJoCo's one `frictionloss` level
  and damping), so its pairs carry the friction terms, 2·F0 in the final windows (a resting joint can stop
  anywhere in a band 2·F0 wide), and wider floors for the rest of the engine.

## Results on the development host (2026-12-21, M v1.3)

The saved records were judged again on 2026-12-22 under the adopted gate (`three_plant.py compare`), not run again:
742 checks, 412 of them gated, 0 failed, the same result in every number.

All [sim], a P2 Core image (label `com.rainbow-robotics.rby1.core.commit` 45ef6ef, Core version 0.12.0), load
average 18-30 from other work on the host.

| Comparison | Result |
|---|---|
| a, b against the URDF, base tilt taken out (2 runs) | largest 0.0003 N·m (gate 0.05); fitted tilt 0.02-0.13 mrad, largest in the torso lean pose (bound 0.25 mrad); a and b agree on it to 0.004 mrad |
| a, b against the URDF with a level base (for comparison) | largest 0.057 N·m, `torso_1` in the torso lean pose |
| a-b gravity pair (2 runs) | largest 0.002 N·m (gate 0.05) |
| a-b trajectories (2 runs), and a repeat of a against itself | 24 checks pass per run; largest `step_rms_rad` 0.0006 rad, `chirp_rms_rad` 0.0001 rad (floors 0.002), final torque 0.007 N·m (floor 0.2) |
| a-c, b-c trajectories (manual, one run of an Isaac engine image of sim b2d8b4a on the same Core) | 24 checks per pair pass; largest `step_rms_rad` 0.0088 rad (`head_0`, limit 0.0116), `impedance_final_rad` 0.0068 rad (limit 0.049), `chirp_rms_rad` 0.0006 rad (limit 0.010) |
| c gravity (advisory) | not measurable in this release: the Isaac plant keeps its friction, and the torso joints rest at the edge of their friction band in every pose |

## Files

| File | What it does |
|---|---|
| `three_plant.py` | Command line: runs the plants one at a time, saves the records, judges them |
| `scenarios.py` | The scenario catalog and the control override of each run |
| `drive.py` | rby1-sdk client: brings Core up, runs a run's scenarios, records the state stream, URDF gravity term |
| `plants.py` | The plant launchers (Strategy pattern): Core sim mode container, `rby1-sim run` sessions |
| `session_shim.py` | `rby1-sim run` with the image's Core standing in for the pinned one; Core-only overrides |
| `compare.py` | The gates on saved records |
| `tolerances.toml` | The declared limits |
| `ci_job.py` | The CI job: build the MuJoCo image on release.toml's Core image, run a and b |
