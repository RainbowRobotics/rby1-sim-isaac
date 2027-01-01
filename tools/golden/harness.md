# P0 golden harness

`harness.sh` runs a pinned 0.12.0 simulator image and its Core in one container,
records the plant <-> Core UDP traffic as raw bytes, and replays a recording into
a fresh plant. It is the P0.01–P0.03 tooling of the simulator redesign. It does
not change the simulator: the sources are an extracted snapshot of 4bb8828, and
the recorder wraps them from outside.

| File | Task | What it does |
|---|---|---|
| `harness.sh` | P0.01 | Starts, records, replays and stops harness containers |
| `record_entry.py` | P0.02 | Plant entry point: runs `simulation.py` with recording hooks |
| `replay_core.py` | P0.02 | Mock Core: sends recorded commands back to a plant, one per state |
| `replay_config.py` | P0.02 | Gives a replay the master's simulator settings and checks the replay plant ran with them |
| `rbylog.py` | P0.02 | `.rbylog` format: writer, reader, `info` / `field` / `compress` / `decompress` |
| `decode.py` | P0.03 | Validates logs with the public codec and writes `.npz` |
| `sdk_probe.py` | P0.01 | Checks the joint count from `get_robot_info()` (read-only) |
| `scenarios/` | P0.06 | Closed-loop scenarios G1–G8: catalog, rby1-sdk session, host runner, in-container helpers |
| `record_closed_loop.py` | P0.06 | Records the scenario × model × device × start-mode matrix and writes its `MANIFEST.json` |
| `cmd_to_torque.py` | P0.10 | Extracts the command → torque stream T (the L4 input) from strict-start masters |
| `replay_determinism.py` | P0.07 | Replays each master N times (one plant process each), measures the spread, writes the L2 gates |
| `replay_compare.py` | P0.07 | L2: compares a fresh replay with the canonical one `S_ref` under the gate of its master |

## Isolation

Core hard-codes gRPC 50051 and UDP 5005/5006, and the gripper bridge uses
5007/5008. Other sessions on the same host use those ports. So the harness puts
the plant and Core in one container on a private bridge network (`rby1-p0`)
and publishes only gRPC, on loopback:

| Model | Image tag (pinned by digest in `harness.sh`) | Host gRPC |
|---|---|---|
| `a` | `0.12.0-a_v1.2-isaac6.2.0` | `127.0.0.1:50651` |
| `m` | `0.12.0-m_v1.2-isaac6.2.0` | `127.0.0.1:50652` |
| `m_v1.3` | `0.12.0-m_v1.3-isaac6.2.0` | `127.0.0.1:50653` |

`--port` picks another port in 50651–50659 (DEC-18). Before the container
starts, the harness takes an atomic port lock
(`$RBY1_SIM_PORT_LOCK_DIR`, default `${XDG_RUNTIME_DIR:-/tmp}/rby1-sim/port-locks/<port>`)
and then checks `ss` for both TCP and UDP. A busy port stops it with exit 3.
The lock holds the same `owner` record as the locks of `rby1-sim run`
(DEC-18), so the harness and the sessions see each other's locks as held.
`replay` publishes no port at all.

Other properties:

- No host networking, and no `sudo`.
- The Isaac caches (shader cache and the rest) live in named volumes
  `rby1-p0-cache-{main,compute,kit,data}` (prefix `P0_CACHE_PREFIX`). The first
  start fills them, which can take several minutes.
- Images are used by digest with `--pull never`. Pull them yourself first.
- The harness refuses to start with less than `P0_MIN_FREE_GB` (default 8) free
  under the Docker root.
- The NVIDIA EULA needs explicit consent (DEC-45): pass `--accept-nvidia-eula`
  or set `P0_ACCEPT_NVIDIA_EULA=1`. Privacy (telemetry) consent is separate:
  the container gets `PRIVACY_CONSENT=N` and
  `OMNI_TELEMETRY_DISABLE_ANONYMOUS_DATA=1` (the one Kit obeys, DEC-88) unless
  you pass `--privacy-consent`. `P0_PRIVACY_CONSENT` is no consent any more
  (DEC-88: no environment variable is); the harness says so when it is set.
- Exception to DEC-45 for this developer harness: EULA consent is not stored in a
  user config, so it is asked on every call. The stored one-time consent is the
  P1.10 design and applies to the user-facing tools, not to P0.

## Commands

```bash
# If your shell started before you joined the docker group, wrap each call: sg docker -c "..."
H=tools/golden/harness.sh

$H up a --device cpu --accept-nvidia-eula   # prints name=<container> port=50651
$H status
$H down <container>                          # or: $H down --all

# Record 2 s of lockstep traffic (the strict-start window starts at tick 0)
$H record a --seconds 2 --strict-start --gripper --out logs/a_cpu_strict.rbylog --device cpu --accept-nvidia-eula

# Replay it into a fresh plant: the master's device and settings, RBY1_REALTIME=0, no Core, no published port
$H replay logs/a_cpu_strict.rbylog --out logs/a_cpu_strict.replay.rbylog --accept-nvidia-eula

python tools/golden/decode.py logs/*.rbylog --out-dir logs/npz
$H host-ports                                # host sockets on 50051 and 5005-5008
```

Options shared by `up`, `record` and `replay`:

| Option | Default | Meaning |
|---|---|---|
| `--device cpu\|gpu` | `gpu` (`replay`: the master's) | PhysX pipeline |
| `--port N` | per model | Host gRPC port, 50651–50659 |
| `--name NAME` | `rby1-p0-<model>-<random>` | Container name |
| `--gripper`, `--gripper-name NAME` | off, `rb_gripper` | Load the gripper (A, M v1.2: asset; M v1.3: integrated) and its sim bridge |
| `--strict-start` | off | See below |
| `--realtime 0\|1` | `1` (`replay`: `0`) | `RBY1_REALTIME` |
| `--no-core` | Core starts | `up` only |
| `--seconds S`, `--ticks N` | — | `record` window |
| `--scenario G1..G8` | — | `record` only: drive Core with a closed-loop scenario (see below); the window ends with it |
| `--env RBY1_X=value` | — | Extra simulator setting (only `RBY1_*` names); not for `replay` |
| `--physx-profile master\|l2` | `master` | `record` and `replay` only. `l2`: PhysX enhanced determinism and 4 CPU worker threads (P0.07, required for L2) |
| `--physx-threads N`, `--physx-enhanced-determinism` | — | The two knobs of a profile one by one (`--physx-threads` after `--physx-profile` overrides its count) |
| `--allow-plant-change` | off | `replay` only: the plant (`P0_SRC_DIR`) may differ from the master's in image, sources, assets, codec and versions; the check lists the differences instead of failing (P1/P3) |
| `--accept-nvidia-eula` | — | Required: NVIDIA EULA consent (or `P0_ACCEPT_NVIDIA_EULA=1`) |
| `--privacy-consent` | off | Let Isaac Sim send usage data to NVIDIA for this call |

Environment: `P0_WORK` (work directory, default `~/.cache/rby1-sim/p0`;
holds the source snapshot), `P0_SRC_DIR` (use another snapshot),
`P0_SRC_COMMIT` (the commit that snapshot was taken from, for the header's `source_commit`;
`unknown` when `P0_SRC_DIR` is set without it),
`P0_START_TIMEOUT` (default 900 s), `P0_CORE_TIMEOUT` (120 s),
`P0_NETWORK` (`rby1-p0`), `P0_CACHE_PREFIX` (`rby1-p0-cache`), `P0_PYTHON` (host Python, `python3`),
`P0_SDK_PYTHON` (host Python with `rby1-sdk` for `--scenario`, default `P0_PYTHON`),
`P0_SCENARIO_TIMEOUT` (300 s).

Exit codes follow DEC-08: 2 usage, 3 environment (port busy, disk, image
missing, no consent), 4 mismatch (joint count, unusable master, replay
configuration differs), 5 the plant or
Core did not come up or stopped, 70 internal error.

## Recording

Recording and replay capture the legacy UDP link, so they serve 4bb8828 and P1 plants (`P0_SRC_DIR` of such a
tree). The plant of this checkout speaks plant protocol v1 in torque mode since P3.03 and has no legacy link:
`harness.sh up` runs it with a Core of plant protocol v1, but `record` and `replay` capture nothing from it.

`record_entry.py` is the plant entry point instead of the image's
`entrypoint.sh`. It puts the app directory on `sys.path`, wraps the
`rby1_udp_bridge` module globals `build_robot_state_packet` and
`parse_robot_command_packet` (the bridge looks them up on every call), wraps the
gripper server the task creates, and runs `simulation.py` with
`runpy.run_path(..., run_name="__main__")`. The same hooks work on the `src/rby1_sim`
package layout (P1.01): there the flat names are shims that alias the package modules
themselves, so `P0_SRC_DIR` can point at a checkout of that layout
(`tests/golden/harness/test_package_layout_hooks.py`). Every datagram is kept as raw bytes,
with its direction, plant tick and `time.monotonic_ns()`. The gripper target the
plant applies is recorded every tick, also when there is none (empty payload).

`--strict-start` emulates the P1 ready handshake (DEC-07): after the first state
the plant does not step until a command arrives, and it resends that state every
20 ms meanwhile. Strict-start recordings are lockstep from tick 0 and are the
only ones `replay` accepts. Without it, the plant free-runs until Core answers,
and the window starts at the first state Core answers (`prestart_ticks` in the
header).

A plant with the handshake built in (P1.07, `P0_SRC_DIR` pointing at such a
checkout) behaves the same way on its own: the emulation is not reached after
tick 0, the plant's own resends (with backoff, `RBY1UdpBridge.resend_state`) are
recorded as direction `3`, and `up` waits for its
`[RBY1UdpBridge] waiting for rby1 core` line instead of the step-rate line, which
it prints only once Core answers. Such a plant exits by itself 10 s after Core
stops answering (exit 5), for example after a replay's last command.

A plant that resets headless (P1.08: the reset marker `/tmp/rby1-sim/reset`) is
noted in the header as `resets` (rbylog 1.2): per reset, the tick of the first
state of the new world and the record time when the reset began. State time
restarts at that tick and the plant holds there until Core answers again.

The window holds the requested number of ticks. Records stay in memory, so the
plant tick does no file I/O, and the file is written when the next state would
leave the window. The image has no zstd, so the container writes the log
uncompressed and `harness.sh` compresses it on the host.

## Log format (`.rbylog`)

See the `rbylog.py` docstring for the byte layout and the tick rules. Directions:
`1` state, `2` command accepted by the plant, `3` state resend, `4` gripper
target (float64 LE, empty = none), `5` command rejected by the plant (raw bytes
kept).

The header is uncompressed JSON. It holds the image reference and digest, the
source commit, git blob SHAs of every `src/*.py` and every asset file, the
sha256 of the codec module the plant used (the module that defines the bridge's
command parser: the image's private `udp_protocol` at 4bb8828, `rt_protocol`
since P1.03), the model, device, gripper, window
settings, the observed DoF, record counts, Python/numpy/Isaac Sim versions, and
an **allowlist** of environment variables (`record_entry.ENV_ALLOWLIST`, only
simulator settings). Nothing else from the environment is stored.

## Replay

`replay` starts a plant under `record_entry.py --strict-start` with no Core,
then runs `replay_core.py` in the same container. The mock Core binds the
container's 5005 and answers the k-th new state with the command the plant
applied at tick k of the master (the last accepted command of that tick). It
ignores identical datagrams (resends), unlike Core 0.12.0, which answers each one, so a
replay cannot show the shift after a Core pause that README.md lists as a known
limitation. The plant replays the master's gripper
targets instead of asking the gripper server. Two logs come out: the mock
Core's view (`--out`) and the plant's own recording (`<out>.plant.rbylog`).

A replay is only comparable with its master when the plant is the same, so
`replay` reproduces the master's configuration and checks it:

- Before the start it refuses (exit 4) a master from another image digest or
  source commit than the pinned ones. `--env` is not accepted.
- The replay plant gets every `RBY1_*` setting of the master header
  (`replay_config.py env`), except `RBY1_REALTIME` (always 0) and
  `RBY1_HEADLESS` (always 1).
- The physics device is the master's. `--device` with another value is a
  cross-device replay; the plant header records it as
  `cross_device_replay: {"master": ..., "replay": ...}`.
- After the window, `replay_config.py check` compares the replay plant header
  with the master: model, dt, gripper, image digest, source commit, source and
  asset blob SHAs, codec sha256, versions, the environment allowlist (except
  `RBY1_REALTIME`), the device (unless declared cross-device), the PhysX
  profile (unless declared, see below) and `replay_of`. A non-default PhysX
  profile must also have been read back from the engine (`physx_applied`
  equal to `physx`); a plant whose World the recorder could not wrap fails.
  Any difference fails with exit 4; the logs are kept for diagnosis.
  With `--allow-plant-change` the image digest, source commit, source and
  asset blob SHAs, codec sha256 and versions may differ; they are printed as
  allowed plant changes, and everything else is still checked.

PhysX profile. `--physx-profile l2` raises the scene flag
`physxScene:enableEnhancedDeterminism` and pins the CPU worker count
(`/persistent/physics/numThreads`, the carb key Isaac's own
`worker_thread_count` writes) before the first play creates the PhysX scene.
`record_entry.py` sets both from outside by wrapping `SimulationApp` and
`World`, so the sources stay byte-identical. The plant header keeps what was
asked (`physx`) and what the scene prim and the carb setting read back
afterwards (`physx_applied`). The P0.06 masters were recorded without a
profile (their headers have no `physx`, which means the engine defaults), so an
`l2` replay of one declares `physx_override: {"master": ..., "replay": ...}`, as
a cross-device replay does. Kit runs SimulationApp with
`settings.persistent = false`, so the pinned count is not saved into the cache
volumes and cannot leak into a later run.

Enhanced determinism changes the arithmetic of the solver: an `l2` replay is
not bitwise equal to its master (on Model A from the first state, by about
1e-13 rad; on Model M from tick 12), while a `master`-profile replay is. L2 therefore compares `l2` replays
with an `l2` replay (`S_ref`), never with the master.

## Decoding

`decode.py` checks every datagram with the public codec (P1.02): start and end
markers, `len`, `N` against the model's DoF (24 for `a`, 26 for `m` and
`m_v1.3`), size and CRC. It also checks that state ticks are contiguous, state
time strictly increases and record time never goes back. Any failure counts as
an error, and the exit code is 4. It also reports whether the log is lockstep
(each state answered by exactly one applied command), the fraction of state
intervals above 3 ms (`late_fraction`) and the longest interval
(`max_interval_ms`). When the plant resent its first state (strict start), the
interval after it is the hold while Core starts; it is reported as
`start_hold_ms` and left out of the other two. The mock Core's replay log has no
such hold. At a tick listed in the header's `resets`, state time may restart; the
interval across it (the Core reset, the settle time and the new start hold) is
reported as `reset_hold_ms` and left out of the timing too. The `.npz` keys are listed in its docstring.

## Acceptance procedure (P0.01–P0.03)

```bash
$H host-ports > before.txt
for m in a m m_v1.3; do
  $H up $m --device cpu --accept-nvidia-eula            # note name= and port=
  python tools/golden/sdk_probe.py --address 127.0.0.1:<port> --model $m   # 24 / 26 / 26 joints
  $H down <name>
done
$H record a --seconds 2 --strict-start --gripper --device cpu --out a.rbylog --accept-nvidia-eula
$H record a --ticks 1 --strict-start --device cpu --out a_dry.rbylog --accept-nvidia-eula
$H replay a.rbylog --out a.replay.rbylog --accept-nvidia-eula
python tools/golden/decode.py a.rbylog a_dry.rbylog a.replay.rbylog a.replay.plant.rbylog --no-npz
$H host-ports > after.txt && diff before.txt after.txt
```

`sdk_probe.py` needs `rby1-sdk` (tested with 0.10.2) on the host.

## Closed-loop recordings (P0.06)

`harness.sh record --scenario GN` records while a real Core is driven through
`rby1-sdk` from the host (`scenarios/run_scenario.py`, connected to
`127.0.0.1:5065x` only). The recorder gets `--stop-on-signal`: when the
scenario returns, the harness sends `SIGUSR1` and the window ends at the next
state (`window_end: "signal"`). `--seconds` then is only a cap (default: the
scenario's `cap_seconds`); a scenario that reaches the cap fails with exit 4.
G7 also starts `scenarios/gripper_cycle.py` in the container (the gripper
Dynamixel bus of the sim bridge) and always loads the gripper. G8 resets the
simulator through the reset marker (`docker exec` into the harness container as
the plant's user, `run_scenario.py --container`), so it needs `P0_SRC_DIR` on a
P1.08 checkout (exit 2 otherwise) and is left out of `record_closed_loop.py`'s
default matrix: name it with `--scenarios G8`.

| Scenario | Models | What Core is asked to do |
|---|---|---|
| G1 | all | Power on, servo on, enable the control manager, hold 5 s |
| G2 | all | Real-time joint steps per group (torso 0.5°, arms and head 1°; the left arm mirrors), 1 Hz and 3 Hz sines |
| G3 | all | Joint impedance steps of `right_arm_3` and `right_arm_6` (stiffness 500 / 1000) through the command stream |
| G4 | all | Real-time stream with arm feedback gains 3–10 and gravity feedforward, one `right_arm_3` step |
| G5 | all | SE(2) base velocity: forward, turn, sideways (M); see the torso_0 note under Known limits |
| G6 | all | Power cycle with 2 s off |
| G7 | `a` | Gripper open/closed/open from the sim bridge while the body holds |
| G8 | all | Simulator reset halfway through a 2 s joint move (`right_arm_1` −20°, `right_arm_3` −80°, mirrored): the plant cancels the move, and Core ends with the control manager `Idle` (a fault fails G8) and the power off, the robot is back at zero; after bring-up it holds within 0.01 rad for 5 s |

G2–G4 first move the arms to a ready posture (`right_arm_1` −10°, `right_arm_3`
−60°, mirrored on the left), so every step stays inside the joint limits Core
enforces. The scenario script writes its timestamped events to
`<out>.scenario.json`; the `.rbylog` header (schema 1.1) adds `window_end`,
`stop_on_signal` and `scenario` (`name`, `sha256` of the catalog files); 1.2 adds
`resets` (see Recording).

```bash
# one cell
$H record a --scenario G2 --strict-start --device cpu --out a_cpu_strict_G2.rbylog --accept-nvidia-eula

# the matrix: A v1.2, M v1.2, M v1.3 × cpu/gpu × normal/strict-start × G1–G7 (G7 on A only) = 76 recordings
# (G8: add P0_SRC_DIR=<P1.08 snapshot> P0_SRC_COMMIT=<its commit> and --scenarios G8)
python tools/golden/record_closed_loop.py record --out-dir <private dir> --lock <flock file> \
    --sdk-python <python with rby1-sdk> --accept-nvidia-eula   # --skip-existing resumes, --max-attempts N retries
python tools/golden/record_closed_loop.py manifest --out-dir <private dir>
python tools/golden/record_closed_loop.py verify --out-dir <private dir>
```

The recordings come from a pinned private image and stay out of the
repository (DEC-28): `record_closed_loop.py` refuses an output directory inside
it. Each recording keeps its side files: `.core.log`, `.scenario.json`,
`.plant.log` (the plant's console, with its real-time factor every 500 steps;
`--env RBY1_TIMING_LOG=1` adds the per-step split) and, for G7, `.helper.log`.

`MANIFEST.json` (schema `rby1.sim.closed_loop_manifest` 1.1) lists every
recording with its sha256, size, scenario, device, start mode, decode result and
timing: the share of state intervals over 3 ms (`late_fraction`), the mean and
largest interval, and per attempt the host load average before and after and
the CPU split while it ran (`cpu.busy_mean`, `cpu.steal_mean`, and the
largest one-second shares, from `/proc/stat`). `verify` rechecks every sha256.

The P0.06 gate (`decode.timing_gate_failures`): no decode errors, lockstep, and
fewer than 1 % late intervals. A recording that misses it is not a master: it is
listed with `provisional: true` and its `gate_failures`, and the MANIFEST itself
says `provisional: true` while any recording does. The plan's rule for such a
recording is to discard and re-record it; P0.07 and P0.09 adopt only recordings
with `provisional: false`. With `--max-attempts N` a cell is recorded up to N
times: a passing attempt always wins over a failing one, then the fewest late
intervals. `record` exits 4 when a cell is missing or fails the gate.

## Torque stream T (P0.10)

```bash
python tools/golden/cmd_to_torque.py <dir>/*_strict*.rbylog --src <4bb8828 src> --out-dir <private dir>
python tools/golden/cmd_to_torque.py <dir>/*_strict*.rbylog --src <4bb8828 src> --check-only --summary s.json
```

For each strict-start master, the recorded positions and the commands the plant
applied go through the real servo code (`servo_harness.ServoRig`) in the
plant's order, and the drive torque it computes must equal the `torque` of
every recorded state bit for bit. Each master runs in its own process with
exactly the master's `RBY1_*` settings. The wheels' multi-turn positions are
passed as recorded after the first observation, since their raw angles cannot
be recovered exactly.

T is a DEC-19 container (`<stem>.torque.json` + `.torque.f64`, schema
`rby1.sim.torque_stream` 1.0, read with `cmd_to_torque.read_stream`). Besides
the DEC-19 keys (`scenario` = G1..G7, `variant` = physics device,
`servo_model` = `v1`, `friction_model` as the servo config resolved it,
`generator`), the header names the master (file, sha256, scenario, image digest,
settings), the checks and whether the stream is `provisional`. Columns: `tick`,
`tau_drive` (what the state reports), `tau_out` (the effort handed to the
engine) and, with a gripper, `gripper_target` (NaN where the plant applied
none). Row j is the step that produced state j; row 0 is the step before state
0, before any command.

`friction_model` decides what `tau_out` means. Every P0.06 master runs the
default `engine` (legacy `RBY1_FRICTION_MODEL=physx`): PhysX joint friction acts
inside the engine, so `tau_out` equals `tau_drive` and the friction is not in T.
A torque-only plant (L4) fed this T must keep the PhysX joint friction. Only
with `torque` does `tau_out` differ (`tau_drive` plus the servo friction torque).

The position check covers body joints and rows 0 .. rows−2 only (wheels are fed
as recorded, the last state answers no step); the row alignment is proven by the
`tau_drive` check and, offline, by a test with a hand-computed feedforward
torque. A master that misses the P0.06 gate still gives a stream, marked
`provisional: true` with its reasons. T is as private as its master: the tool
refuses an output directory inside the repository, and `--check-only` writes
nothing next to the masters. Exit codes: 0 all bitwise, 3 unusable master or
source, 4 mismatch.

## Replay determinism and the L2 gate (P0.07)

```bash
# 5 replays of every strict-start master, one new plant process (container) each, under the shared GPU lock
python tools/golden/replay_determinism.py run <masters dir>/*_strict_G[1-7].rbylog --out-dir <private dir> \
    --runs 5 --lock <flock file> --accept-nvidia-eula            # --skip-existing resumes
# spread per master, S_ref = run 1, the public gate table and the spread table rows
python tools/golden/replay_determinism.py analyze --out-dir <private dir> --masters-dir <masters dir> \
    --gates tests/golden/udp/l2_gates.json --table <rows.md>
# L2: a fresh replay against S_ref
$H replay <master> --out new.rbylog --physx-profile l2 --accept-nvidia-eula
python tools/golden/replay_compare.py <private dir>/<master stem>/run1.plant.rbylog new.plant.rbylog
# L2 of a changed plant (P1.01/P1.03/P1.07): its src/ and assets/ snapshot, the same master, the same S_ref
P0_SRC_DIR=<snapshot dir> $H replay <master> --out p1.rbylog --physx-profile l2 --allow-plant-change \
    --accept-nvidia-eula
python tools/golden/replay_compare.py <private dir>/<master stem>/run1.plant.rbylog p1.plant.rbylog \
    --allow-plant-change
```

`replay_determinism.py run` defaults to `--physx-profile l2` and holds the lock
per replay (`--parallel N` runs N at once inside one hold; on the 2026-12 host
three at once took as long as three in a row, because the Kit starts contend).
`analyze` refuses a master with fewer than `--min-runs` runs (default 5, the
plan's minimum) or with a NaN or inf state, takes run 1 as `S_ref`, measures
the largest `max |Δ|` of position,
velocity, current and torque over every pair of runs (max-based), the first
tick where any two runs differ and how far `S_ref` is from the master, and
writes the private `determinism.json` (with the `S_ref` paths and sha256).
The public `tests/golden/udp/l2_gates.json` holds one gate per master sha256:
`bitwise` (CPU, spread 0), `tolerance` (CPU, `max(10 × spread, 1e-9)` per
field) or `metric_only` (GPU), with the horizon and the PhysX profile it was
measured with. `replay_compare.py` refuses (exit 4):

- two runs that are not the same experiment: another master, model, dt,
  gripper, device, simulator setting or PhysX profile, or a non-default
  profile that the engine did not read back (`physx_applied`);
- a changed plant (image, sources, assets, codec, versions) unless
  `--allow-plant-change` is given; with it the differences are listed in the
  result (`plant_changes`);
- a CPU master without a gate, a gate measured on another device than the
  replays ran on (a cross-device replay has no L2 gate), a `bitwise` or
  `tolerance` gate that rests on fewer than 5 runs, and runs made with another
  PhysX profile than the gate's.

A `tolerance` gate fails when either run holds NaN or inf. A GPU master
without a gate (P0.07 replayed only G2 and G5 on GPU) is compared as
`metric_only`: the numbers are reported, the result says that no gate was
measured, and it passes. The measured spreads are in
`tests/golden/udp/TOLERANCES.md`.

Changed plants. `P0_SRC_DIR` runs another `src/` and `assets/` snapshot in the
master's pinned 0.12.0 image (P1.01 package layout, P1.03 public codec, P1.07
handshake). Its replay differs from the master in provenance by design, so
`replay` and `replay_compare.py` need `--allow-plant-change`; the master, the
gate and `S_ref` stay those of P0.07. The header's `source_commit` is then
`P0_SRC_COMMIT` (`unknown` without it), and the blob SHAs in `sources` name the
code that ran. Without `--allow-plant-change`, `replay` runs a master only on
the sources it was recorded from: a master made with `P0_SRC_DIR` (a P1.08 G8
recording, for example) needs the same `P0_SRC_DIR` and `P0_SRC_COMMIT`. A torque-only plant (P3.16 a, L4, P5.11) or another image is not
covered: `replay` runs the pinned image and feeds the plant the master's joint
commands over the 0.12.0 UDP protocol, so a plant that takes torques over the
plant protocol needs its own replay runner before it can use these gates.

## Known limits

- In free-running (normal) recordings the first command's tick is the latest
  state sent when it arrived, which may be later than the state Core answered.
  From the second command on, the plant waits for each command, so ticks are
  exact. Use `--strict-start` for anything that is replayed.
- The SIGTERM handler that writes a partial log on `docker stop` is best effort.
- Reset is not reachable headless at 4bb8828; G8 needs a P1.08 snapshot (`P0_SRC_DIR`).
- The robot baseline (P0.08) and the golden manifest (P0.09) build on this
  harness and are not part of it.
- The late-interval gate measures the whole lockstep loop: plant compute, the
  Core round trip and host scheduling. The 2026-12 recordings missed it by more
  on Model M than on Model A, and their late share did not follow the host load
  average. A CPU-physics G1 control run with `RBY1_TIMING_LOG=1` (CPU steal
  about 1 %) showed why on that host: one Model M step (PhysX step, servo and
  the Core round trip) took about 2.2 ms, so the loop cannot hold the 2 ms tick
  and the real-time factor stayed near 0.85; Model A took about 1.8 ms, and the
  small margin left about 4 % late intervals. The gate then depends on the
  host's single-thread speed, not only on its load. Read the `.plant.log` split
  and the per-attempt CPU split before blaming the host.
- On Model M (v1.2 and v1.3, CPU and GPU), the G5 turn and sideways segments
  make `torso_0` hold its position against a body vibration that grows with
  wheel speed: its torque swings around an unchanged mean at about 5–8 Hz and
  peaks near 550 N·m (two thirds of its limit) for a position error of a few
  milliradians. It is not the torque the turn needs: forward driving at a similar
  wheel speed stays below 65 N·m. Model A peaks below 100 N·m. Replays of G5
  through Core protection (P2/P3) must expect this peak, or G5 must slow down
  first. Most of it came from the rollers: their collision spheres did not touch
  one circle, so the base moved up and down by 2.3 mm, and their joints carried
  too much added inertia and could not turn fast enough. Since DEC-95, DEC-96
  and DEC-98 the peak is about 200 N·m on Model M v1.3, in the turn; what
  remains is not explained. The recordings here are older and
  keep the high peak.
