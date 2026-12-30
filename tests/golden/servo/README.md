# Servo golden vectors (servo model v1)

These files pin the joint servo of rby1-sim-isaac **4bb8828** (the Python PD in
`src/rby1_controller.py` and `src/rby1_task.py`; the P1 releases held the same code in
`src/rby1_sim/servo_legacy/controller.py` and `src/rby1_sim/isaac/task.py`). P3.03 removed that servo from
the package; the controller stays, frozen and test-only, as `tools/golden/reference_servo.py`, which
`test_reference_servo_replay.py` replays every vector through. They are the reference for the
Core virtual joint driver (`servo_model: v1`, DEC-29): Core P2.12 replays them
without conversion and must match bit for bit.

| Path | Content |
|---|---|
| `params/<robot>_<version>__<variant>.json` | S00: effective servo parameters per joint (P0.04, `tools/golden/dump_servo_params.py`) |
| `<robot>_<version>/<scenario>__<variant>.json` + `.f64` | Golden vectors S01–S16, S12b and S12c (P0.05, `tools/golden/gen_servo_vectors.py`) |
| `../MANIFEST.json` | `tests/golden/MANIFEST.json`: size and sha256 of every file above |
| `check_reference.py` | Independent numpy reference of servo v1 that re-checks every vector |
| `test_servo_golden.py` | pytest suite (no Isaac Sim needed); regenerates from a 4bb8828 `src/` taken from git |
| `test_reference_servo_replay.py` | Replays every vector through `tools/golden/reference_servo.py` |

Robots: `a_1.2` (Model A v1.2), `m_1.2` (Model M v1.2), `m_1.3` (Model M v1.3).
Variants: `fitted` (default), `measured`, `equal` (`RBY1_FF_DELAY`), `no_delay`
(`RBY1_SERVO_PROFILE=no_delay`), plus `-w<W>` (`RBY1_PD_VELOCITY_WINDOW`) and
`-torque_eps<eps>` (`RBY1_FRICTION_MODEL=torque`, `RBY1_FRICTION_VELOCITY_EPS`,
with `.` written as `p`).

## Commands

```bash
uv venv --python 3.12 .venv-golden && . .venv-golden/bin/activate
uv pip install -r tools/golden/requirements.txt

mkdir -p /tmp/servo-v1 && git archive 4bb8828 src | tar -x -C /tmp/servo-v1   # frozen servo sources
python tools/golden/dump_servo_params.py --src /tmp/servo-v1/src   # S00 -> tests/golden/servo/params/
python tools/golden/gen_servo_vectors.py --src /tmp/servo-v1/src   # vectors + tests/golden/MANIFEST.json (~20 s, 16 processes)
python tests/golden/servo/check_reference.py    # independent re-check of every vector
python -m pytest tests/golden/servo             # all of the above as tests (~1 min)
```

The committed files come only from the frozen 4bb8828 servo sources (blob SHAs in
`tools/golden/golden_provenance.py`). The generators load either source layout: the flat
4bb8828 `src/` (`config.py`, `rby1_task.py`, ...) or the `src/rby1_sim` package of a P1 release
that holds the same code. This checkout's `src/` has no servo since P3.03: the default `--src`
exits 3 and names the command below. With other sources than 4bb8828 (a P1 package layout) they
refuse to write into `tests/golden/servo` (exit 3) and run only as a regression run into another
`--out` directory, whose files are then compared with the committed ones
(`test_vectors_regenerate`, `test_params_dump_regenerates`; the tests take both source trees from
git, `tests/golden/conftest.py`). To regenerate the committed files, point `--src` at a 4bb8828
`src/` (`git archive 4bb8828 src | tar -x -C <dir>`).

The generators import the real servo modules behind stubs for `isaacsim`, `omni`, `carb`, `pxr`,
the articulation, the UDP link and the gripper servers (`rby1_robot`, `rby1_udp_bridge`,
`gripper_servers`, or their `rby1_sim` modules), and drive `RBY1Task.post_reset`,
`post_physics_step`, `pre_step` and `PDController` unmodified. The servo constants read the servo
switches at import time, so every (robot, variant) runs in its own process with the `RBY1_*`
environment set before the import.

**Reproducibility.** Regenerating on the same host and tool versions gives
byte-identical files (checked by regenerating twice and comparing sha256).
Across hosts:

- Payloads without friction (`friction_model: none`) use only IEEE-754
  `+ - * /` and comparisons, so they should be identical on every host. Checked
  on x86_64 with numpy's X86_V3 and baseline kernels; arm64 was not run.
- Torque-friction payloads (S14) are **not** host-independent. `tau_out` uses
  numpy's float64 `tanh`, and numpy picks a SIMD kernel at run time. The X86_V3
  (AVX2/FMA) kernel differs from libm by up to 3 ulp (numpy 2.5.5, probes of
  2 000 001 points: 47 % differ in [-1, 1], 1.3 % in [-300, 300]). The baseline
  kernel (`NPY_DISABLE_CPU_FEATURES=X86_V3`, or a CPU without AVX2/FMA) equals
  libm, so there the S14 payloads differ from the committed ones in `tau_out`
  (all other columns stay bit-identical). The committed S14 vectors were made
  on X86_V3; `ext.host.numpy_dispatch` records the kernel of each file.
- Headers differ in `generator.numpy_version`, `generator.cpu_flags` and
  `ext.host`, and in `payload_sha256` of the friction vectors.

`test_vectors_regenerate` therefore compares friction `tau_out` within the
DEC-19 gate (1e-12 N·m), every other column bit for bit, and the headers without
those host-specific keys and without the provenance of the sources and tools
(`generator`, `ext.tool_blob_shas`). It passes with both numpy kernels on this host.

**MANIFEST.** `gen_servo_vectors.py` writes `tests/golden/MANIFEST.json`, the
path of the decision register (DEC-44), with paths relative to `tests/golden/`.
It pins the committed files: a `.json` entry changes whenever a header is
regenerated on another host (host-specific keys above), while `.f64` entries
change only for friction vectors on another numpy kernel. A full generator run
rewrites the whole file; P0.09 (`verify_manifest.py`, private closed-loop
hashes) has to merge into it or take over this step.

## Parameter files (S00, `rby1.servo.params` 1.0)

One file per robot and delay variant, read back from the running 4bb8828 code
after `post_reset`. These are the seed values for the P2 control JSON.

- `joints[]` in SDK order: `group` (after side-strip, wheel fallback,
  head → `arm_wrist`, M v1.3 `arm_6` → `arm_wrist`), `kp`/`kd` (float32-exact
  decimals), `delay_ticks`/`ff_delay_ticks`, `torque_limit` (USD maxForce,
  float32), torque-mode friction `friction_coulomb`/`friction_viscous` (binary64,
  0 for wheels), `physx_profile` (the `motor_profiles.py` entry PhysX gets in the
  default `engine` friction mode; wheels use `default`), and `provenance` per value
  (`identified` / `measured` / `assumed`).
- `groups`: the same values per group; the dump fails if a group is not uniform.
- `history_depth`: Python's ring depth (max delay + 1). Any larger depth gives
  the same output.
- `env`: the switches of the run. `RBY1_FRICTION_MODEL=torque` is set only so
  that `post_reset` fills the friction coefficients; gains and delays do not
  depend on it.
- The `"head"` rows of the 4bb8828 delay tables and `_MOTOR_PD_GAINS` are never
  read (head resolves to `arm_wrist`), so the effective fitted head delay is 7/5.

## File format (DEC-19, `rby1.servo.golden` 1.0)

A vector is a header `<stem>.json` (UTF-8) and a payload `<stem>.f64`: raw
IEEE-754 binary64, little endian, no padding or compression. Size =
`ticks × Σ width × 8` bytes. Columns are stored one after another in header
order (`layout: column-major`). Inside a column the values are **tick-major**:
a column of width w is a C-ordered `(ticks, w)` block, so value (k, j) of a
column that starts at byte offset `o` is at `o + (k × w + j) × 8`. Joint order
is the SDK order in `joint_names` (`kRobotJointNames`).

The top level of the header holds exactly the keys DEC-19 requires: `schema`,
`schema_version`, `robot`, `model_version`, `scenario`, `variant`,
`servo_model`, `friction_model`, `dt`, `ticks`, `columns`, `byte_order`, `dtype`,
`layout`, `payload_sha256` and `generator` (`commit`, `source_blob_shas`,
`numpy_version`, `cpu_flags`). `ticks` is the number of stored rows, so the
payload size rule holds for every file (S15: 100 rows of a 100 000-tick run).

Everything else sits under the one key **`ext`**. It is part of
`rby1.servo.golden` 1.0 but not yet in the decision register; a strict reader
needs this entry before P2.12 (proposed for S0.01):

| `ext` key | Meaning |
|---|---|
| `description` | What the scenario exercises |
| `reset_rule` | Always `v1` (see Reset below) |
| `joint_names`, `mobility_dof` | SDK joint order; the first `mobility_dof` joints are wheels |
| `servo` | The driver configuration for the replay: `kp`, `kd`, `torque_limit` (float32-exact decimals), `delay_ticks`, `ff_delay_ticks`, `history_depth` (Python's ring depth), `pd_velocity_window`, `friction_coulomb`, `friction_viscous` (all 0 when `friction_model` is `none`), `friction_velocity_eps`, `servo_profile`, `ff_delay_mode` |
| `sampling` | S15 only: `every`, `total_ticks` (ticks run), `stored`, `inputs`; only rows with `(tick + 1) % every == 0` are stored |
| `tolerance` | `gate_abs` [N·m] and which columns must be bit-identical |
| `params_ref` | The S00 file of the same robot and delay variant |
| `env` | The `RBY1_*` switches the vector was generated with |
| `tool_blob_shas` | Git blob SHAs of the generator files |
| `host` | `python_version`, `machine`, `byteorder`, `numpy_dispatch` (SIMD kernel of float64 `tanh`); host-specific |

Columns (n = number of joints):

| Column | Width | Meaning |
|---|---|---|
| `tick` | 1 | S15 only: tick index of the stored row |
| `reset` | 1 | 1 = Reset() before this tick's Observe. Tick 0 is always 1 |
| `q` | n | Observed joint position [rad], wheels already unwrapped (multi-turn) |
| `cmd_present` | 1 | 1 = a new command arrives this tick |
| `cmd_mode` | n | 1 = velocity (integrated), 0 = position |
| `cmd_target` | n | Position [rad] or velocity [rad/s] target |
| `cmd_fbg_u32` | n | Raw feedback gain from the packet (uint32, exact in binary64) |
| `cmd_ff` | n | Feedforward torque [N·m] |
| `dq_pd` | n | Velocity used by the D term this tick [rad/s] |
| `target_pos`, `target_vel` | n | Current (undelayed) targets after ApplyCommand |
| `delayed_target` | n | Target the P term used (`delay_ticks` old) |
| `fbg_eff`, `ff_eff` | n | Feedback gain and feedforward the Step used (`ff_delay_ticks` old) |
| `tau_drive` | n | Clipped drive torque; this is what the state packet reports |
| `tau_out` | n | Torque applied to the joint: `tau_drive` minus torque-mode friction |

Ticks without a command store zeros in the `cmd_*` columns. `friction_model:
none` vectors were generated with the 4bb8828 default (`physx`, i.e. `engine`);
the driver adds no friction in either mode, so they cover both.

## Servo v1 operations (exact floating-point order)

One Core tick = `Observe(q)` → `ApplyCommand` (if `cmd_present`) → `Step(q)`.
This regroups the Python lockstep (`post_physics_step` of tick k, then
`pre_step` of tick k+1). All state is binary64.

```
Reset():
  target_pos = 0; target_vel = 0; fbg = 1.0; ff = 0
  every ring row := (target_pos, fbg, ff); ring index unchanged (rows are uniform)
  have_prev = false; dq_pd = 0; window = 0; window_index = 0
  fill_on_observe = true

Observe(q):
  if fill_on_observe:                        // servo v1 Reset rule (DEC-06), see below
      target_pos = q; every ring row := (q, fbg, ff); fill_on_observe = false
  if !have_prev: prev_q = q; have_prev = true; return     // dq_pd stays 0
  window[window_index][j] = (q[j] - prev_q[j]) / dt       // divide by dt = 1.0/500.0, never * 500
  window_index = (window_index + 1) % W
  dq_pd[j] = (((window[0][j] + window[1][j]) + ...) + window[W-1][j]) / W   // slot order
  prev_q = q

ApplyCommand(mode, target, fbg_u32, ff_in):
  velocity joint: target_pos[j] = target_pos[j] + (target[j] * dt); target_vel[j] = target[j]
  position joint: target_pos[j] = target[j];                      target_vel[j] = 0.0
  fbg[j] = clamp((double)fbg_u32[j] / 10.0, 0.0, 1.0)            // 11..UINT32_MAX -> 1.0
  ff[j] = ff_in[j]

Step(q) -> tau_drive, tau_out:
  idx = (idx + 1) % D; ring[idx] = (target_pos, fbg, ff)          // push BEFORE lookup
  r  = (idx - delay[j])    mod D  (non-negative)
  rf = (idx - ff_delay[j]) mod D
  pe = ring_t[r][j] - q[j]
  ve = target_vel[j] - dq_pd[j]                                   // target_vel is not delayed
  a = kp[j] * pe;  b = kd[j] * ve;  s = a + b
  t = ring_g[rf][j] * s + ring_f[rf][j]                           // fbg and ff use ff_delay
  tau_drive[j] = t < -lim[j] ? -lim[j] : (t > lim[j] ? lim[j] : t)  // NaN passes through
  tau_out[j] = tau_drive[j] - (fc[j] * tanh(dq_pd[j] / eps) + fv[j] * dq_pd[j])   // friction torque only
```

- Delay 0 is the command applied in the same tick; delay d is the value that was
  current d Steps ago. Delays count Steps, not commands.
- Any ring depth D > max(delay, ff_delay) gives identical results (checked by
  `check_reference.py` at the minimum depth, depth 16 and, where valid, 3 and 10).
- Reset rule. 4bb8828 fills the ring with target 0 (`_initialize_pd_controller`),
  which kicks the joints toward 0 when a Reset happens away from 0. Servo v1
  changes only this (DEC-06): on the first Observe after a Reset the ring and
  `target_pos` take the observed q (`fbg` 1.0, `ff` 0 as left by Reset). The
  generator implements it with the real `PDController.reset_delay()` after setting
  `target_pos`. Every scenario except **S12b** has body q = 0 at every Reset, and
  the generator checks that the 4bb8828 rule and the v1 rule give byte-identical
  payloads there; S12b and S12c are the only vectors where they differ. Setting
  `target_pos` (not only the ring) matters only when no command follows the
  Reset in the same tick: **S12c** covers it (Reset at non-zero body q, then 12
  ticks without a command; a ring-only fill would pull the body toward 0 once
  each joint's delay has passed). DEC-06 names only the ring; setting
  `target_pos` too is this generator's reading of it, to be confirmed in
  S0/P2.11.
- Wheels: the plant unwraps wheel positions; `q` already holds the unwrapped value.
  4bb8828 also copies the first observed wheel q into `target_pos` before the first
  command; the v1 Reset rule covers that.
- Do not port the dead branch of `PDController._push_target` (`rby1_controller.py:88-94`):
  before the first `reset_delay()` the first push fills every row with the first
  command. The task always calls `reset_delay()` first, so it never runs. Always
  Reset after construction.
- `integrated_velocity_mode` (`rby1_controller.py:43`) is never read. `update_gains`
  has no caller; runtime gain changes are not part of v1 (no S18).

## Numeric rules for bit-identical results

1. kp, kd and the torque limits are float32 values. Use the decimals in the
   header or `params/` as written: they are exactly representable in float32 and
   binary64. Friction coefficients and eps are binary64 and are not rounded.
2. Divide by `dt` and by `eps`; do not multiply by reciprocals. Keep the
   association of the pseudo code (`s = a + b`, `t = g * s + f`).
3. Compile the driver with `-ffp-contract=off` (GCC contracts `a*b+c` into FMA
   in GNU mode; arm64 would emit `fmadd`).
4. Use scalar `std::tanh`. numpy's X86_V3 `tanh` differs from libm by a few ulp
   (see Reproducibility), so `tau_out` of torque-friction
   vectors is compared with 1e-12 N·m. Worst case between the stored vectors
   (numpy X86_V3) and `check_reference.py` (`math.tanh`): 3.6e-15 N·m. Vectors
   regenerated on numpy's baseline kernel match `math.tanh` bit for bit.
5. Clamp with comparisons as above, never `fmin`/`fmax`, so NaN behaves like
   `np.clip`.
6. No allocation in Step: ring depth and window size are fixed at construction.

Gates: vectors with `friction_model: none` must match bit for bit (gate
1e-9 N·m, record the ulp difference). Torque-friction vectors: every column
bit for bit except `tau_out`, which must be within 1e-12 N·m.

## Scenario matrix

R = a_1.2, m_1.2, m_1.3. V = fitted, measured, equal, no_delay.

| ID | Scenario | Robots × variants | Ticks |
|---|---|---|---|
| S00 | Effective parameter table (`params/`) | R × V | — |
| S01 | Hold: q 0, target 0, fbg 10, ff 0 | a_1.2 | 40 |
| S02 | Staggered ±2e-3 rad steps, one joint per group (torso_1, torso_4, right_arm_1/3/5/6, head_0, left_arm_1/3/5/6 with the opposite sign), q held | R × V | 60 |
| S03 | Random targets near q, ff, fbg 0..10 every tick; q random walk | R | 150 |
| S04 | fbg 10 → 0 with an ff ramp → 10 while the target ramps; q lags | R × V | 80 |
| S05 | fbg 0..10, 11, 100, UINT32_MAX | a_1.2 | 40 |
| S06 | fbg 0: torque = delayed ff | a_1.2 | 60 |
| S07 | Clip: ±10 rad errors, ff exactly ±limit, one ulp past it, ff 50 (arm_6 21.763 on v1.2, 70 on v1.3) | R | 70 |
| S08 | Wheel velocity mode: constant, changed, zero, wheel q lagging | a_1.2, m_1.2 | 80 |
| S09 | Non-zero wheel q (3.0, −2.0, …) on the first Observe; Reset at tick 30 re-syncs | a_1.2, m_1.2 | 50 |
| S10 | First Observe gives dq 0, then the raw difference | a_1.2 | 12 |
| S11 | PD velocity window W = 1, 3, 10 | a_1.2 | 40 |
| S12 | Reset at tick 50 after steps and impedance, body q 0 at the Reset | R | 100 |
| S12b | Reset at tick 0 and 50 at non-zero body q (v1 Reset rule) | R | 100 |
| S12c | Reset at tick 0 and 30 at non-zero body q, then 12 ticks without a command (v1 Reset sets `target_pos` too) | R | 60 |
| S13 | Ticks without a new command (Python semantics; reference only, Core lockstep always has one) | a_1.2 | 60 |
| S14 | Torque-mode friction, eps 0.03 and 0.01: near-zero, large and reversing velocity | R | 100 |
| S15 | 100 000 ticks of wheel velocity commands, friction none; every 1000th row stored | m_1.2 | 100 rows |
| S16 | right_arm_2 position → velocity → position (reference only) | a_1.2 | 50 |
| S17 | Same input at ring depth 9 vs 16 | C++ only (P2.12); `check_reference.py` covers the Python side | — |
| S18 | Runtime gain change | Not generated: no caller in 4bb8828 | — |
| S19 | NaN input | Documented below, not stored | — |

**S15 inputs** (formula, so Core can rebuild them; integer arithmetic until the
last cast). For tick k = 0 … 99 999 and wheel w = 0 … 3 (Model M):

```
reset      = (k == 0)
q[w]       = (double)(abs((k + 1000*w) % 4000 - 2000) - 1000) * 2^-16   // body q = 0
cmd every tick: mode = 1 for wheels, 0 for body; fbg = 10; ff = 0; body target = 0
target[w]  = SPEEDS[(k / 1000 + w) % 7]     // integer division
SPEEDS     = {0.0123, -0.0456, 0.0789, -0.0321, 0.0, 0.0654, -0.0789}  // rad/s
```

The stored rows also carry the inputs, so a replay can check its formula.

**S19 (NaN), behaviour of 4bb8828, measured with the real code on right_arm_4
(delay 7 / ff delay 5), not stored as a vector:**
- A NaN target gives one NaN torque 7 ticks later (when it reaches the P term),
  also with fbg 0, because 0 × NaN is NaN. The next command replaces it.
- A NaN ff gives one NaN torque 5 ticks later.
- A NaN q gives NaN torque in that tick (P term) and the next (velocity
  difference), longer with W > 1.
- The plant would apply NaN effort. Core should reject non-finite inputs and
  fault instead (P2 scope).

## Not verified

- The dtype Isaac 6.2 `get_max_efforts()` returns; the harness assumes float32.
- numpy `tanh` inside the Isaac image and on arm64; arm64 goldens were not run.
- Core compiler flags (FMA contraction) on amd64 and arm64 (P2.12, P2.27).
