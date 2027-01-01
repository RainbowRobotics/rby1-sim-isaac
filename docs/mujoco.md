# MuJoCo plant (preview)

A second plant next to Isaac Sim: rby1 Core runs the joint servo and sends joint torques, the Python MuJoCo plant
applies them. It needs no GPU and no NVIDIA license. The shortest way to run it is one `rby1-sim` session with the
MuJoCo engine image ([Sessions](#sessions-rby1-sim-run---engine-mujoco)); the plant also runs on its own from the
command line ([Running the plant](#running-the-plant)), with an optional window ([Viewer](#viewer)) and the RB
gripper ([RB gripper](#rb-gripper)).

## Sessions: `rby1-sim run --engine mujoco`

```bash
python -m rby1_sim.image build --engine mujoco --model m_v1.3 --core-image <rby1-sim Core image>   # once
rby1-sim run --engine mujoco --model m_v1.3 --image rby1-sim-mujoco-local:<core>-m_v1.3 --headless --gripper
```

The build makes the MuJoCo engine image on a Core image ([image.md](image.md#mujoco-engine-image)); release.toml
pins no MuJoCo image yet, so `run` needs `--image` (without it, and for `rby1-sim pull --engine mujoco`, it exits 4
with the build command). The session is the one of [cli.md](cli.md#run): one container on its own bridge network
holds Core, started with `app_main isaac --headless --plant-protocol torque` (with `LD_LIBRARY_PATH` set for Core's
process only, see [MuJoCo version](#mujoco-version)), and the plant, which is the image's entry point; the SDK
endpoint (and the gripper command port with `--gripper`) is published on 127.0.0.1 only (`--sdk-host` moves the SDK one), and `ready.json` appears
once Core answers. Unlike an Isaac Sim session it asks for no GPU, no shared memory, no
license consent and no cache volumes.

`rby1-sim run` turns the resolved settings into the plant's flags: the robot, `--realtime`, `--core-restart-ok`,
control overrides (Core gets the merged control JSON), `--viewer --render-hz` for a session with a window,
`--gripper` and the session's DEC-18 gripper ports. A FAULT holds the world until `rby1-sim reset` (as in an Isaac Sim
session); `--fault-hold-s SECONDS` bounds the hold instead, and when the plant then ends the session the session
exits with the plant's code, 5. What the MuJoCo plant cannot do exits 4:
`--plant-protocol legacy`, a gripper other than `rb_gripper`, `--gripper-dir` (user grippers are Isaac Sim assets).
Isaac Sim plant settings (`engine.physics_device`, `engine.kit_args`, `link.inline_recv`, `debug.timing_log`) are
named once as having no effect. The reset's Core settings reach the plant as flags: `core.reset_settle_s` as
`--core-reset-settle-s` and `core.allow_shared_host = true` as `--core-allow-shared-host`; `core.grpc_address` is
pinned to Core in the session container, as for Isaac Sim.

`rby1-sim reset --session NAME` resets a MuJoCo session the way it resets an Isaac Sim one ([World reset](#world-reset)):
Core is powered off and on, its joint driver starts over, and the world is back at its start pose. The image carries
the rby1-sdk wheel of the release pin for this (`com.rainbow-robotics.rby1.sdk.version`).

## Robot models

The plant loads the MJCF that Core installs next to `app_main`, so the plant and Core's built-in MuJoCo simulate the
same file:

```text
<root>/models/rby1<robot>/mujoco/model_v<version>.xml      (UB: model.xml)
```

| Where | `<root>` |
|---|---|
| Engine image | `/opt/rby1/core/app` (Core's `<exe_dir>`, see [decisions.md](decisions.md#install-paths)) |
| Host | An rby1-sdk checkout at the release pin |

The plant runs Model A v1.2, Model M v1.2 and Model M v1.3 (`rby1_sim.models.registry`). The MJCF registry,
`rby1_sim.mujoco.mjcf`, also lists the other variants Core builds (A v1.0 and v1.1, M v1.0 and v1.1, UB), so the
physics mapping below can be checked on all of them.

The rby1-sdk Python wheel ships no MJCF. On a host, fetch the model directories once:

```bash
python -m rby1_sim.mujoco.sdk_models               # into ~/.cache/rby1-sim/rby1-sdk/<commit>; prints the path
python -m rby1_sim.mujoco.sdk_models --dest DIR    # into DIR
```

It checks out only `models/*/mujoco/` (about 250 MB) of the commit that `release.toml` pins. It needs git.

- A new or empty directory receives a new checkout. The fetch runs in a sibling directory that is renamed into
  place when it is complete, so a failed fetch (no network, a proxy) leaves nothing behind; run the command again.
- A checkout this command made is reused at the pinned commit and moved to it otherwise. Such a checkout carries
  the local git config entry `rby1-sim.sdk-models = true`.
- Any other non-empty directory is refused, and so is every git repository the command did not make, an rby1-sdk
  clone of your own included: the command never changes your files, sparse-checkout settings or `HEAD`.

Exit 3 when git is missing, the fetch fails or the directory is refused; exit 4 when the checkout ends on another
commit.

### Joint binding

Each Core joint, in Core's joint order, binds to the actuator Core names for it (`link1_act` drives `torso_0`,
`right_arm_7_act` drives `right_arm_6`). That actuator must be a `<motor>` on the joint (gear 1, no activation
dynamics, gain 1, no bias), and the joint it drives must carry the Core joint name. A missing or mismatched name
exits 4; nothing is skipped. Core commands the wheels by velocity and every other joint by position.

The plant checks in Core's order, so a model with several defects exits with Core's code: the actuators (exit 4),
the step options below (exit 3), then the joint names (exit 4).

`load_model(..., keep_sdk_hands=False)` removes the hands built into the SDK MJCF of a modular wrist (A v1.2,
M v1.2), where the RB gripper is mounted instead. Model M v1.3 keeps its built-in end effector.

## Joint physics

The plant writes the control JSON's joint physics ([control-json.md](control-json.md)) into the model as Core's
built-in MuJoCo does, before the first step:

| `mjModel` field | Value |
|---|---|
| `dof_armature` | `physics.armature` |
| `dof_frictionloss` | `physics.dynamic_friction` with friction model `engine`, else 0 |
| `dof_damping` | `physics.viscous_friction` with friction model `engine`, else 0 |
| `actuator_ctrllimited`, `actuator_forcelimited`, `jnt_actfrclimited` | off: Core clips the torque, the plant applies it unclipped |

Then `mj_setConst` and `mj_resetData`. MuJoCo has no separate static friction term, so `static_friction` is not
used. The timestep must equal the control JSON's `dt` (0.002 s) and the integrator must not be RK4 (exit 3).

`PlantModel.physics_dump()` reads the result back as Core's `app_main sim --dump-physics` document (contract
`rby1.sim.physics` 1.0). CI compares the two documents for every Core variant, with the control JSON, with friction
model `torque` and without a control JSON, and for A v1.2 and M v1.3 also with a joint whose static and dynamic
friction differ. Every number must match bit for bit.

## MuJoCo version

The plant uses the MuJoCo version built into Core, `mujoco==3.2.0` (DEC-11), from the `mujoco` extra:

```bash
pip install "rby1-sim[mujoco]"      # Python 3.10 to 3.12: mujoco 3.2.0 has no wheels for 3.13
```

Core and the plant upgrade MuJoCo together, in one release. `rby1_sim.mujoco.version.check_plant_mujoco()` compares
the installed `mujoco` with the Core in `<exe_dir>` and exits 4 when they differ. It reads Core's version from
`build_info.json` key `mujoco_version` (`rby1.core.build_info` 1.1: the version of the library `app_main` loads, so
a renamed library cannot hide another version). A 1.0 document has no such key and a 1.1 one may hold null; then the
check uses the version in the name of Core's `libmujoco.so.<version>`.

Same version, two binaries: Core links the `libmujoco.so.3.2.0` of MuJoCo's C release, stripped of symbols, which it
installs next to `app_main`; the plant runs the one in its `mujoco` wheel. The engine image therefore sets no
`LD_LIBRARY_PATH`; Core needs one (`app_main` has no RUNPATH), so it is set for Core's process only, by the image's
supervisor and by `rby1-sim run`.

With that variable in the plant's environment the binding would load Core's library under the same name.
`rby1_sim.mujoco.version.check_plant_mujoco_library()` reads the process's memory map and exits 4 unless the
library comes from the `mujoco` package; the image build and its CI smoke run it.

## Running the plant

Start rby1 Core in isaac torque mode, then the plant, on the same host or in the same network namespace:

```bash
app_main isaac --headless --plant-protocol torque          # rby1 Core, gRPC 50051, UDP 5005/5006
python -m rby1_sim.mujoco --model m_1.3 --output run.json   # the MuJoCo plant
```

| Option | Default | Meaning |
|---|---|---|
| `--model` | the image's (`ROBOT_MODEL_NAME`, `ROBOT_MODEL_VERSION`), else `m_1.2` | `a_1.2`, `m_1.2`, `m_1.3` (also `a`, `m`, `m_v1.3`); another model than the image's exits 4 |
| `--core-dir` | `/opt/rby1/core/app` | Core's `<exe_dir>`: `models/`, `sim/control/`, `libmujoco.so.<version>` |
| `--control-json`, `--control-override` | Core's control JSON | use the same effective document as Core; a different sha256 is a warning with both digests in both logs, a different friction model exits 4 |
| `--state-host`, `--state-port`, `--cmd-port`, `--cmd-bind` | `127.0.0.1`, 5005, 5006, loopback | the plant protocol endpoints |
| `--realtime` / `--no-realtime` | on | one step per 2 ms of wall-clock time, or as fast as Core answers |
| `--core-restart-ok` / `--no-core-restart-ok` | on | wait for a restarted Core without limit, or exit 5 after 10 s |
| `--steps` | 0 | stop after this many steps; 0 runs until SIGINT or SIGTERM |
| `--fault-hold-s` | none | after a FAULT, hold at most this long, then stop with exit 5; none (or `none`) holds until a reset or a stop |
| `--reset-marker` | `/tmp/rby1-sim/reset` | the file whose creation resets the world ([World reset](#world-reset)) |
| `--core-grpc-address` | `127.0.0.1:50051` | Core's SDK endpoint that a reset powers off; the plant's own Core in the same network namespace |
| `--core-reset-settle-s` | 0.5 | after Core took the reset's power-off, wait this long (0-60 s) before the world resets; `rby1-sim run` passes `core.reset_settle_s` when a profile sets it |
| `--core-allow-shared-host` | off | let a reset call Core at that address outside an isolated network namespace (a host run with a Core of its own); `rby1-sim run` passes it for `core.allow_shared_host = true` |
| `--fifo-priority` | 0 (off) | run the loop on `SCHED_FIFO` at this priority, 1 to 99 ([what was measured](#real-time-priority)); Linux only, exit 3 elsewhere or without permission (`ulimit -r`) |
| `--output` | none | write the run report (JSON): steps, simulated and wall time, real-time factor (whole run and lowest per-second window), pacer restarts, relinks, fault |
| `--control-work-dir` | `/tmp/rby1-sim/control` | where the plant writes the effective control JSON when `--control-override` is given; start Core with the `--control-json` it prints |
| `--viewer` / `--no-viewer` | off | open the MuJoCo passive viewer ([Viewer](#viewer)) |
| `--render-hz` | 60 | viewer refresh rate |
| `--gripper` / `--no-gripper` | off | load and drive the RB gripper ([RB gripper](#rb-gripper)) |
| `--gripper-bridge` / `--no-gripper-bridge` | on | with `--gripper`: take `rb_gripper` commands over UDP; off holds the fingers where they are |
| `--gripper-cmd-bind`, `--gripper-cmd-port` | `0.0.0.0`, 5007 | the gripper command socket |
| `--gripper-state-ip`, `--gripper-state-port` | `127.0.0.1`, 5008 | where gripper state goes (a client may ask for replies to its own address instead) |

Each control tick (2 ms) the plant sends state k, waits for Core's command k and applies its torques for one step:

```text
mj_step1 -> qfrc_applied[dof of each Core joint] = tau (unclipped) -> mj_step2
```

This is the same physics as Core's built-in MuJoCo, which writes the torque to `ctrl` of the joint's gear-1 motor
between the same two calls; the tests compare both paths bit for bit for every model. The plant never clips: Core
clips the torque. No physics step runs without a command, so a lost or restarted Core freezes the world until the
link is back. The state it sends is the joint position, the raw one-step difference of the position as velocity
(the plant protocol's rule; Core filters it) and the torque applied in the step. A physics step makes no numpy
array after start (a test holds every step to the allocations of an empty call); Python, the MuJoCo binding and the
link's sockets keep their own small overhead, and the loop prints one rate line per simulated second.

A torque beyond the plant protocol's safety bound (torque limit plus Coulomb and 1.5 times the viscous friction at
the URDF velocity limit) puts the plant into FAULT: it applies no torque, reports the joints and keeps sending the
faulted state until a world reset ends the FAULT ([World reset](#world-reset)), or a stop. With `--fault-hold-s` the
hold ends after that long and the plant stops with exit 5 (physics no longer steps, so a `--steps` limit would never
be reached). A joint without a URDF velocity limit (the Model M wheels) is bounded by the torque limit plus
Coulomb friction, since Core adds no viscous friction for it; a control JSON that asks Core to add viscous friction
on such a joint exits 3.

With `--realtime` the plant paces one step per 2 ms, which caps the real-time factor at 1.0. The report measures
it over the same interval for simulated and wall time (from the end of the first step to the end of the last), so
a plant that keeps up reads 1.0 and a stall lowers it; `pacer_restarts` counts the stalls longer than 50 ms.

#### Real-time priority

`--fifo-priority` is off by default and optional here. It is not recommended for the physics thread of Isaac Sim,
which can starve the PhysX worker it waits for ([cli.md](cli.md#real-time-priority-of-the-physics-thread), DEC-92).
That cause is absent in this plant: MuJoCo computes the step in the calling thread (the plant gives it no thread
pool), so the loop waits for no worker of its own process.

What was measured [시뮬]: every stored run report of the plant with `--realtime` against Core, with arm motions, headless
and without the gripper, 10 to 60 s each, on 2026-12-20 on a shared host. The load average was noted for a few of them
only (15 to 22). A run passes at a real-time factor of 0.999 or more without a pacer restart:

| Scheduler | Runs | Passed | The failed runs |
|---|---:|---:|---|
| normal | 7 | 5 | 60 s: factor 0.9966, 4 pacer restarts; 20 s: factor 0.9943, 2 pacer restarts |
| `--fifo-priority 10` | 4 | 3 | 20 s: factor 0.9975, one stall of 71 ms, cause not found |

Not counted: a run that Core never joined, and one with `--no-realtime`.

These few runs show no difference between the two, and the runs were not paired at an equal load. Nothing was
measured with the viewer or the gripper, whose own threads stay on the normal scheduler. Leave the option off unless
your own runs show that it helps. `rby1-sim run --engine mujoco` does not take the option (exit 2); it is for a plant
started directly.

Exit codes of the plant (DEC-08); [docker.md](docker.md#how-an-engine-image-ends) has those of a container with Core:

| Code | When |
|---|---|
| 0 | after `--steps`, SIGINT or SIGTERM |
| 2 | usage: unknown flag or value |
| 3 | configuration: command port in use, an address that does not resolve, invalid control JSON or override, `--fifo-priority` not allowed |
| 4 | mismatch: model vs the image, MuJoCo version vs Core's, Core's friction model vs the plant's, Core's HELLO REJECT |
| 5 | the run ended in FAULT without a reset (the report says `"status": "fault"`), or Core lost with `--no-core-restart-ok` |
| 70 | internal error (a bug; the traceback is printed) |
| 130 | Ctrl-C before the physics loop starts |

### World reset

The plant resets its world when its reset marker (`--reset-marker`, default `/tmp/rby1-sim/reset`) appears, as the
Isaac Sim plant does (P1.08, P3.10); `rby1-sim reset` creates it in the session container and finishes the power
cycle. The plant polls the marker at 30 Hz, removes it, and then:

1. resets Core first, on a worker thread while physics keeps stepping (Core needs the state stream to answer):
   with rby1-sdk at `--core-grpc-address` it checks that the Core there runs the plant's robot, cancels Core's
   command and disables the control manager. If the manager is not Idle within 1.5 s (for example in FAULT,
   where physics does not step), it powers off anyway, so the robot is off before the world jumps back, and Core
   reports a control manager fault, which the power-on step of `rby1-sim reset` clears. Otherwise it powers off
   with the manager Idle. Only a Core the plant can show is its own is touched; `--core-allow-shared-host` waives
   that check, for a Core in another container that is this plant's;
2. pauses the link (PAUSE, so Core does not take the next steps for a lost plant) and, when Core took the
   power-off, waits `--core-reset-settle-s` (default 0.5 s, the profile's `core.reset_settle_s`) for Core to take
   it, as the Isaac Sim plant does: the PAUSE is resent every second through the wait, and `rby1-sim run` raises
   Core's `--lockstep-timeout-ms` by a settle above the default ([docs/cli.md](cli.md#reset));
3. resets the world to the start pose (`mj_resetData`), holds the RB gripper where it is then, ends a FAULT, and
   links again with epoch + 1, which makes Core start its joint driver over (delay line, previous position, wheel
   target; DEC-06). The run report counts `resets` and `faults`.

Without rby1-sdk the plant still resets its world and says so as a warning; Core then keeps its power state. A stop
while the Core reset runs ends the run normally: the worker makes no further Core call. The marker left from an
earlier run is removed at start, so it cannot reset the new one.

### Viewer

`--viewer` opens MuJoCo's passive viewer on the plant's live data and refreshes it at `--render-hz` from the physics
loop, after each state went to Core; closing the window stops the plant like SIGTERM (exit 0, or 5 after a FAULT).
During the FAULT hold the window keeps being refreshed and closing it ends the hold. While the plant waits for Core
(before Core acknowledges the link, or when Core stops answering) the loop does not run: the window is not refreshed
and closing it takes effect once Core answers; stop the plant with Ctrl-C or SIGTERM meanwhile. The viewer does not change the physics: the plant
resets the world after the window opens, so the first step is the one Core expects.

- Linux: needs `DISPLAY`; without it the plant exits 3. In a session, `rby1-sim run` without `--headless` hands the
  container one X11 cookie (no `xhost`), as for Isaac Sim, and the image renders with Mesa on the CPU.
- macOS: MuJoCo's passive viewer runs only under `mjpython` (installed with the `mujoco` package): `mjpython -m
  rby1_sim.mujoco --viewer ...`. Under plain `python` the plant exits 3 and says so.
- Windows: not tested.

### RB gripper

`--gripper` loads the robot with its RB gripper fingers driven by position actuators, with the drive of the gripper
assets the Isaac Sim plant uses (stiffness 100 N/m, damping 1 N·s/m, force limit 75 N per finger; the second finger
follows through the model's equality constraint). The modular gripper of Model A v1.2 and Model M v1.2 uses the
right-hand finger frames on both hands: the left hand of the SDK model has its two finger frames swapped. Model M v1.3
keeps its built-in hands. The finger joints are not Core joints, so Core's joint list, the control JSON physics and
the torque path stay as they are.

With the bridge on, the plant serves the `rb_gripper` UDP protocol of the Isaac Sim plant (closeness 0 open to 1
closed, state with rate and force): the fingers hold where they are until a client sends a command with the homed
flag, then follow its targets. `rby1-sim run --gripper` publishes the command port on the session's DEC-18 port.
The bridge runs after each state went to Core and on every pass of the FAULT hold; like the window, it pauses while
the plant waits for Core. Per step it makes no array and takes no lock; its one system call is the state datagram.

The force in the state is the finger drive's force (`actuator_force`), which carries the grip load at a steady grasp.
The Isaac Sim plant reports PhysX's measured joint effort instead, so the two engines may differ in transients and
where a constraint acts on the finger (its travel limit, the follower finger's coupling); this was not measured. The
solver's constraint force on the finger is not added: it is the contact force, which opposes the drive and cancels
it at a steady grasp.

### Check against Core

`tools/mujoco_plant/core_bridge.sh` runs Core, the plant and an rby1-sdk client in one container on an internal
Docker network, with no published port, from a Core image with the simulator image labels:

```bash
tools/mujoco_plant/core_bridge.sh CORE_IMAGE OUT_DIR                     # 60 s at real time, one arm motion
tools/mujoco_plant/core_bridge.sh CORE_IMAGE OUT_DIR --seconds 10 --plant-args=--no-realtime
tools/mujoco_plant/core_bridge.sh CORE_IMAGE OUT_DIR --pytest tests/mujoco_plant
```

The check moves `right_arm_3` by -0.3 rad and back with joint position commands. It passes when the plant ran every
step without a relink, kept up with real time (real-time factor at least 0.999 and no pacer restart; pacing caps the
factor at 1.0) and both motions finished within 0.01 rad. It writes
`summary.json`, `plant.json`, `plant.log` and `core.log` to `OUT_DIR`.

## Tests

```bash
pip install -e ".[dev,mujoco]"
python -m rby1_sim.mujoco.sdk_models --dest _deps/rby1-sdk
RBY1_SIM_REQUIRE_MUJOCO=1 python -m pytest tests/mujoco_plant
```

The runner tests drive the plant with a mock Core on loopback ports chosen by the operating system; they never
use Core's default ports.

Without the `mujoco` package or the checkout (`RBY1_SIM_SDK_DIR`, default `_deps/rby1-sdk`), the tests that need
them skip; `RBY1_SIM_REQUIRE_MUJOCO=1` turns those skips into failures. `tests/mujoco_plant/fixtures/core` holds
Core's control JSON files and Core's physics dumps, pinned by sha256 in `provenance.json`. The directory is not
named `tests/mujoco`: pytest puts `tests/` on `sys.path`, where such a directory would import as the `mujoco`
package when MuJoCo is not installed.
