# rby1-sim-isaac

Rainbow Robotics **RBY1** robot simulator powered by **NVIDIA Isaac Sim** (the images of this checkout use Isaac
Sim 6.2.0, see [Supported images](#supported-images)).

<img width="2267" height="1275" alt="RBY1 robot in Isaac Sim" src="docs/Isaac_sim_scene.png?v=3" />

> **Coming from `v0.12.0-isaac6.2.0` or older?** The simulator is started, stopped and checked by one command now,
> [`rby1-sim`](docs/cli.md). In short:
>
> - `docker/run.sh` and `docker/run_sdk.sh` are deprecated (removed in rby1-sim 2.0.0). They start `rby1-sim run` and
>   print its command line.
> - An image holds the simulator as well as rby1 core. The images published so far hold rby1 core only; they need
>   their own repository tag, and this checkout refuses them.
> - The simulator runs on its own network: only the SDK port is reachable, on `127.0.0.1` unless you open it
>   ([Ports](#ports)).
> - The joint servo runs in rby1 core. The servo variables (`RBY1_SERVO_PROFILE`, ...) are errors that name what
>   replaces them.
> - Accept the NVIDIA license once with `--accept-nvidia-eula`; nothing accepts it for you any more.
> - Unknown flags and invalid values are errors, and every entry point uses the same [exit codes](#exit-codes).
>
> [docs/migration_p3.md](docs/migration_p3.md) explains what to do, [docs/migration_p1.md](docs/migration_p1.md) has
> the changes of the profile, the exit codes and the Python modules, and [CHANGELOG.md](CHANGELOG.md) lists them all.

## Requirements

* [Docker](https://docs.docker.com/engine/install/)
* for Isaac Sim: Linux with an NVIDIA GPU, its driver and
  [nvidia-container-toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html)
* Python 3.10 or newer for rby1-sdk, the examples and the `rby1-sim` command (Ubuntu 22.04 or newer has it)

### Minimal install check (Isaac Sim)

```bash
nvidia-smi
docker --version
dpkg -l | grep -E 'nvidia-container-toolkit|nvidia-container-runtime'
```

If `nvidia-smi` prints the GPU table and the last command lists an NVIDIA
container package, the NVIDIA driver, Docker, and NVIDIA Container Toolkit are
installed.

## Quick start

### With a published image

The published images belong to earlier releases (see [Supported images](#supported-images)). Check out the
repository tag of your image and follow the README there. The scripts of that tag accept the
[NVIDIA license](https://www.nvidia.com/en-us/agreements/enterprise-software/isaac-sim-additional-software-and-materials-license/)
of Isaac Sim for you, so read it first.

```bash
git clone https://github.com/RainbowRobotics/rby1-sim-isaac.git
cd rby1-sim-isaac
git checkout v0.12.0-isaac6.2.0
./docker/run_sdk.sh --image 0.12.0-a_v1.2-isaac6.2.0
```

### With this checkout

No image for this version is published yet. An engine image is built from an rby1 core image that has plant protocol v1
([docs/image.md](docs/image.md)), and that one is not published either: without access to it, use a published image
([above](#with-a-published-image)) until the next release. There are two ways to start an engine image.

**`docker run`**, for SDK programs, servers and CI. The image is a whole simulator, and a client needs rby1-sdk only:

```bash
docker run --rm --name rby1 -p 127.0.0.1:50051:50051 <MuJoCo engine image>    # no GPU, no NVIDIA license
docker exec rby1 rby1-reset                                                  # reset the robot and the world
docker stop rby1
```

[docs/docker.md](docs/docker.md) has the command for Isaac Sim, the options, the ports and the exit codes.

**`rby1-sim run`**, for an Isaac Sim window, several sessions at a time and restarts of rby1 core alone:

```bash
pip install -e .                                    # the rby1-sim command
python -m rby1_sim.image build --model m_v1.3 --core-image <rby1 core image>
rby1-sim run --model m_v1.3 --image rby1-sim-isaac-local:0.12.0-m_v1.3-isaac6.2.0 --accept-nvidia-eula
```

`rby1-sim run` prints `ready: SDK 127.0.0.1:50051 ...` when the robot can be used, and stays in the foreground;
Ctrl-C stops it. In another terminal:

```bash
python3 examples/demo_trajectory.py --model m_1.3   # needs rby1-sdk: pip install -e ".[sdk]"
rby1-sim status                                     # the sessions of this host
rby1-sim reset                                      # reset the robot and the world
rby1-sim stop
rby1-sim doctor --model m_v1.3                      # what is missing when a session does not start
```

Useful flags of `run` ([all of them](docs/cli.md#run)):

| Flag | Meaning |
|---|---|
| `--headless` | No window and no rendering. Recommended for SDK runs: drawing can slow the simulation far below real time. |
| `--model NAME` | `a_v1.2`, `m_v1.2` or `m_v1.3`; default: the robot of the default image. |
| `--gripper` | Load the gripper (`rb_gripper`, or `--gripper-name`). |
| `--sdk-port PORT` | Host port of the SDK, default 50051. |
| `--sdk-host ADDRESS` | Address of this host the SDK port is published on, default `127.0.0.1`. Read [Ports](#ports) first: there is no authentication. |
| `--session NAME` | Name of the session, for more than one at a time (with its own `--sdk-port`, 50681-50690). |
| `--engine mujoco` | The MuJoCo plant instead of Isaac Sim: no GPU and no NVIDIA license ([docs/mujoco.md](docs/mujoco.md)). |

Isaac Sim starts only after you accept the
[NVIDIA Isaac Sim Additional Software and Materials License](https://www.nvidia.com/en-us/agreements/enterprise-software/isaac-sim-additional-software-and-materials-license/).
If you accept it, add `--accept-nvidia-eula` to your first run; the acceptance is stored in
`${XDG_CONFIG_HOME:-~/.config}/rby1-sim/consent.toml`, so later runs need no flag (delete its
`nvidia_isaac_sim_eula_accepted` lines to withdraw it). `ACCEPT_EULA` in your environment is not taken as consent here (with
plain `docker run` you type it into the command instead, [docs/docker.md](docs/docker.md#the-nvidia-license));
automation with a throw-away home passes `--accept-nvidia-eula` on every run. NVIDIA's anonymous usage data
collection stays off unless you add `--privacy-consent` to a run; it is never stored, and `PRIVACY_CONSENT` in your
environment is not taken as consent.

### The old launch scripts

`docker/run_sdk.sh` and `docker/run.sh` still take their old flags and environment variables, start the same session
as `rby1-sim run` and print its command line. They are deprecated and will be removed in rby1-sim 2.0.0.
`./docker/run_sdk.sh --help` lists what became of each flag and variable, and
[docs/migration_p3.md](docs/migration_p3.md#the-launch-scripts) explains it. `docker/run.sh` without `--udp`, the
former standalone mode, also plays the [demo trajectory](#demo-trajectory).

### First start with empty caches

On its first start Isaac Sim compiles GPU code for your GPU and driver in the background: CUDA kernels (into
`~/.nv/ComputeCache`) and then shaders (into Kit's cache, `/isaac-sim/kit/cache` in the image). While it compiles,
a physics step can take hundreds of milliseconds, and on a machine with few CPUs the compile also takes the CPUs
the simulator and the rby1 core need. The rby1 core runs in lockstep with the simulator, so the robot state the SDK
sees would keep its timestamp that long. The simulator therefore links with the rby1 core only once that background
work is done, and says so:

```text
[Simulation] Isaac Sim is still compiling GPU code in the background (...)
[Simulation] still compiling GPU code: waited 31 s; since the start Kit's cache grew 14 MB, the CUDA JIT cache 100 MB
[Simulation] GPU compile done; waited 401.3 s
```

How long the first start takes depends on the CPUs the container may use. Measured with an RTX 5090 (Model M
v1.3, default settings, headless):

| CPUs | Wait | Simulator ready after (container start) |
|------|------|-----------------------------------------|
| 16 or more | about 2 min | about 2.7 min |
| 8 | about 3.2 min | about 4 min |
| 4 | about 6.7 min | about 7.5 min |

The wait is conservative: it covers the whole shader compile and 15 s after Kit's last shader write. On large
machines only the CUDA kernel part (about 15 s) was seen to stall lockstep steps; on 4 CPUs the shader compile did
too, by taking all CPUs.

The wait happens once: `rby1-sim run` keeps the caches in Docker volumes that all sessions of the host share
([docs/cli.md](docs/cli.md#shared-compile-caches)), so later starts link at once. Deleting those volumes, a new GPU, a
new driver or a new Isaac Sim version starts over.

While the lines above show progress, `rby1-sim run` waits longer than its `--ready-timeout` (900 s), at most 25 min in
all. The simulator links with the rby1 core before the compile is done, with a `WARNING`, only when 240 s have passed
since it started and nothing new was compiled for 90 s, or after 20 min. Until the compile ends, the robot state may
then still keep its timestamp for a while (up to about 0.2 s at a time with 4 CPUs). What was compiled stays in the
caches.

### How a session runs

A session is one container with rby1 core and the simulator (the plant). They run in lockstep: physics takes one 2 ms
step for each command of rby1 core, over plant protocol v1.

- **Start.** The simulator holds physics until rby1 core has answered, and prints `[RBY1UdpBridge] waiting for rby1
  core ...` meanwhile. `rby1-sim run` starts rby1 core and reports the session as ready once both have linked and the
  SDK port answers.
- **No command.** Physics never steps without a new command. rby1 core that pauses holds the simulation.
- **Core or simulator lost.** The session ends, and `rby1-sim run` exits with the code of the side that ended it
  ([docs/cli.md](docs/cli.md#exit-codes)). `rby1-sim core restart` restarts rby1 core on purpose: the simulator waits
  and links to the new one.
- **Protection.** rby1 core reproduces the protection of the joint boards; a trip stops the motion with a control
  manager fault, as on the robot. `rby1-sim reset` clears it. `--no-protection` turns the protection off for a session.
- **Reset.** `rby1-sim reset` cancels a running command, disables the control manager, powers the robot off, puts it
  back at its start pose, and powers it on again; then servo on and enable the control manager from your rby1-sdk
  client. Backspace in the GUI resets as well, without the power-on. A session with a window stays paused after a
  reset until you press Play. A reset reaches only the session's own rby1 core ([docs/cli.md](docs/cli.md#reset)).

An engine image started with plain `docker run` starts rby1 core itself and follows the same rules; the container ends
with the side that ended ([docs/docker.md](docs/docker.md#how-an-engine-image-ends)). A plant that is started alone
(`src/simulation.py --udp`, or an image with `-e RBY1_SIM_CORE=external`) needs an rby1 core that you start. It waits for
one without a limit, also after it lost one (`--no-core-restart-ok` exits 5 then).

### Demo trajectory

[`examples/demo_trajectory.py`](examples/demo_trajectory.py) holds the body and head at the zero pose while the wheels
ramp up to the model's reference speed over 20 s. It was the simulator's standalone mode, which was removed (DEC-22):
the joint servo runs in rby1 core, so every motion is an rby1-sdk client now.

```bash
rby1-sim run --model m_v1.3 --image <engine image> --headless
python3 examples/demo_trajectory.py --model m_1.3 --check
```

The wheels move for `--duration` seconds (default 30, the 20 s ramp included) and then stop within 2 s; the
whole profile is one rby1 core command, so the stop does not depend on a second command. The demo prints how
far the body and head joints got from their pose and from rby1 core's reference, how far each wheel got from
Core's reference (Core drives the wheels in velocity mode, so this is the integral of measured minus target
velocity, ramp and stop included) and the wheel speed after the ramp. `--check` exits 1 when one of these
deviations exceeds 0.05 rad, when the wheel speed after the ramp misses its target by more than 5 %, or when the
wheels have not stopped at the end; a command that rby1 core refuses or does not finish exits 5. The gripper part of
the old trajectory is [`examples/gripper_example.py`](examples/gripper_example.py). The demo refuses a
non-loopback address unless `--allow-remote` is given, because it drives the wheels.

### Model M v1.3

`--model m_v1.3` loads `assets/robots/m/1.3/isaac/interface.usda` (WY/WP/WR wrist modules, built
from the v1.2 asset and rby1-sdk `models/rby1m/urdf/model_v1.3.urdf`). Its end
effector is not detachable: the gripper bodies and finger joints are part of the
robot USD, so `--gripper` drives them directly instead of mounting an
`assets/grippers/` asset. The v1.3 finger joints open at +0.05 m (v1.2: -0.05 m);
the `rb_gripper` server handles the sign per model (`gripper.json` records both
signs: `open_sign` and `integrated_in`). As on the robot, where the
v1.3 gripper is driven by the UPC and not by the rby1 core, the simulated gripper
is commanded through the sim-gripper bridge (see [Gripper bridge](#gripper-bridge)), not through
`app_main`.

Every engine image runs only the model its rby1 core is built for. `rby1-sim run` checks the image's labels against
`--model` and exits 4 when they differ (M v1.2 and M v1.3 have the same DoF, so nothing later would notice).

```bash
rby1-sim run --model m_v1.3 --gripper --image <engine image>
```

The v1.3 wrist modules have not been identified on a robot. The WR roll is a
100:1 drive (v1.2: 200:1), so the identified v1.2 wrist-roll values do not apply;
until a v1.3 robot is measured, all three wrist joints use the v1.2 wrist (arm_4)
motor model, servo gains, command delays and drive limit (70 N·m)
(the `m_1.3` control JSON of the Core image).

### Settings

Settings come from flags, from environment variables (deprecated) or from a typed profile
([below](#profile-and-flags)). The ones most often changed:

| Flag of `rby1-sim run` | Variable (deprecated) | Default | Meaning |
|---|---|---|---|
| `--headless` | `HEADLESS=1` (scripts only) | off | No GUI window and no rendering. `--render-hz` renders anyway. |
| `--physics-device` | `RBY1_PHYSICS_DEVICE` | `gpu` | USD readback of the physics state: `cpu` keeps it, `gpu` turns it off. The PhysX dynamics run on the CPU with both, with the same results bit for bit; the simulator prints the device it uses. The default changes to `cpu` in rby1-sim 2.0.0, which a `FutureWarning` announces while `gpu` is in effect. |
| `--realtime`, `--no-realtime` | `RBY1_REALTIME` | on | Pace the physics steps to wall-clock time (one step per 2 ms); a late step does not wait, so the loop catches up. Off runs as fast as possible. |
| `--no-protection` | `PROTECTION=0` (scripts only) | on | Turn the simulated joint protection off. |
| `--control-override JSON` | - | - | Change servo gains, delays, friction, ... of the control JSON ([docs/control-json.md](docs/control-json.md)). |
| `--cpuset-cpus CPUS` | `CPUSET` (scripts only) | - | Pin the session to CPU cores; give it 16+ cores, Kit runs a task thread per core. |
| `--gripper-cmd-port`, `--gripper-state-port` | `RBY1_SIM_GRIPPER_CMD_PORT`, `RBY1_SIM_GRIPPER_STATE_PORT` | from the SDK port | Gripper bridge ports on the host. |
| profile `debug.timing_log` | `RBY1_TIMING_LOG=1` | off | Print the time per lockstep step by part (physics, UDP wait, state, effort, render) every 500 steps. |
| profile `core.reset_settle_s` | `RBY1_GRPC_RESET_SETTLE_SECONDS` | `0.5` | Time [s] the simulator waits after a reset has powered rby1 core off. |

[docs/migration_p3.md](docs/migration_p3.md#environment-variables) lists every variable of the launch scripts.

The servo variables of the removed Python servo stop a run with exit code 3, whatever their
value; the message names the control JSON key that replaces each (P3.03, see
[Joint servo model](#joint-servo-model)). Where one override carries the old meaning it gives a
`--control-override` example. The old defaults (`RBY1_SERVO_PROFILE=delayed`, `RBY1_FF_DELAY=fitted`) need no
override, because the control JSON installed with rby1 core already describes that servo. The per-joint values
(`no_delay`, `equal`, `measured`) apply to every joint, so the message says which key to set for each joint:

| Removed variable | Control JSON key |
|---|---|
| `RBY1_SERVO_PROFILE` | `joints.<joint>.servo.command_delay_ticks`, `feedforward_delay_ticks` (0 for `no_delay`) |
| `RBY1_FF_DELAY` | `joints.<joint>.servo.feedforward_delay_ticks` |
| `RBY1_PD_VELOCITY_WINDOW` | `pd_velocity_window` |
| `RBY1_FRICTION_MODEL` | `friction.model` (`engine`, `torque`, `none`; `physx` was `engine`) |
| `RBY1_FRICTION_VELOCITY_EPS` | `friction.velocity_eps` |

### Exit codes

`rby1-sim`, the launch scripts and the simulator use the same codes
([docs/cli.md](docs/cli.md#exit-codes) has the cases of each command):

| Exit | Meaning |
|---|---|
| 0 | Normal end, `--help`, a dry run |
| 2 | Usage error: unknown or abbreviated flag, unknown `--model` |
| 3 | Environment or configuration error: invalid value or profile, port in use, no license consent, Docker missing |
| 4 | Version or model mismatch: an image of an earlier release, an image that fails the label check |
| 5 | rby1 core or the simulator is lost, or the session was not ready in time |
| 70 | Internal error (the traceback is printed) |
| 130, 143 | Stopped by Ctrl-C; by `kill` or `rby1-sim stop` |

### Profile and flags

Run settings can also come from a typed profile, a TOML file
([docs/profile-schema.md](docs/profile-schema.md), example in
[examples/profiles/headless_sdk.toml](examples/profiles/headless_sdk.toml)):

```bash
rby1-sim run --profile examples/profiles/headless_sdk.toml
rby1-sim run --profile examples/profiles/headless_sdk.toml --dry-run   # what a run would use, as JSON
```

- Precedence, lowest first: built-in defaults, the profile, the `RBY1_*` variables, flags. `--dry-run` shows each
  value with its source.
- A bare `--profile NAME` (no `/`, no `.toml`) reads `${XDG_CONFIG_HOME:-~/.config}/rby1-sim/profiles/NAME.toml`.
- `--kit-args '<args>'` passes arguments to Isaac Sim (Kit), split with shell rules (profile:
  `engine.kit_args`). The argument after `--kit-args` is always its value, also when it starts with `--`:
  `--kit-args --/app/window/width=1280`, `--kit-args --no-window` and
  `--kit-args '--/app/window/width=1280 --/app/window/height=720'` all work, and so does `--kit-args=VALUE`.
- `src/simulation.py --print-config` prints the settings of the simulator alone as a profile.
- Unknown and abbreviated flags exit 2, and an invalid value exits 3; earlier releases ignored the first and replaced
  the second by a default ([docs/migration_p1.md](docs/migration_p1.md#4-strict-command-line-environment-and-typed-profile)).

The Isaac Sim 5.1 images (`0.10.7-*_v1.2`) crash in the RTX renderer (`librtx.scenedb`) at startup on an RTX 5090
with driver 615.71, also headless; use the Isaac Sim 6.x images there.

### Python package and host tools

The simulator is the Python package `rby1_sim` in `src/rby1_sim/`, which the engine images carry. The host command
`rby1-sim`, the release check and your own scripts use it from the checkout:

```bash
pip install -e .           # Python 3.10 or newer
pip install -e ".[sdk]"    # adds the rby1-sdk client that a simulation reset uses to reach the rby1 core
```

The modules of earlier releases (`rby1_task`, `config`, `rby1_udp_bridge`, `sim_gripper_bridge`, ...) are aliases
of the package modules until rby1-sim 2.0.0. `motor_profiles` and `rby1_controller`, the Python servo, were
removed in P3.03: until 2.0.0 importing them fails with an error that names the replacement, as does a servo
constant of `config` such as `config.PD_CONTROL_DT`. Each alias prints one `FutureWarning` that names the new
module and rby1-sim 2.0.0. The table in [docs/migration_p1.md](docs/migration_p1.md#1-package-layout) names the new
module of each, and [docs/deprecations.md](docs/deprecations.md) lists everything deprecated.

### Joint servo model

The joint servo runs in rby1 core (servo model `v1`, DEC-29): its virtual joint driver takes the gains, delays and
joint physics from the control JSON of the Core image, and the simulator applies the joint torque Core computes
(plant protocol v1, torque mode). Until P3.03 the simulator ran this servo in Python; that code is kept, frozen and
test-only, as the v1 reference of the servo goldens (`tools/golden/reference_servo.py`, `tests/golden/servo`).
Servo model `v1` reproduces the drivers
identified on an RB-Y1 Model A v1.2: stiffness `kp` as measured (about 2x the motor-datasheet values used before),
a per-group delay of the command (target, feedback gain and feedforward torque) and a D term on the undelayed joint
velocity. The previous D term used a 10-sample moving-average velocity (~9 ms lag), which excited the elbow and
wrist at the identified gains. Joint physics (armature, friction; `joints.<joint>.physics` of the control JSON) and drive effort limits in the USD
(shoulder 136.5, elbow 78, wrist roll 21.8 Nm = measured driver saturation) come from the same measurements.
The arm_6 values (`arm_wrist2`) are converted to the real arm_6 torque constant 0.0414 N·m/A; the core used
0.0837 when they were identified, so its reported arm_6 torque was twice the real one.

Checked through the rby1 core in SDK mode with the Python servo of that release (`0.11.0-a_v1.2-isaac6.2.0` image, rb_gripper mounted; the `-isaac6.1.0-r1` image gives the same numbers) against the same experiments on
the robot:

| Experiment | Robot | Simulation |
|---|---|---|
| Position step 0.5/1 deg, overshoot / 90 % rise: shoulder | 11.5 % / 31 ms | 11.2 % / 34 ms |
| elbow | 12.3 % / 29 ms | 12.9 % / 31 ms |
| wrist | 24.2 % / 28 ms | 26.7 % / 31 ms |
| wrist roll | 55.2 % / 26 ms | 57.6 % / 30 ms |
| Position step 0.2 deg, lower / upper torso overshoot | 4.6 % / 4.0 % | 3.8 % / 5.2 % |
| Chirp 0.3 deg 0.2-15 Hz, amplitude ratio 1-10 Hz (shoulder, elbow) | 0.99-1.04 | 0.97-1.02 |
| Joint impedance step, overshoot / 50 % delay: shoulder K 900 | 7.8 % / 27.7 ms | 7.7 % / 23 ms |
| elbow K 500 | 14.5 % / 31.7 ms | 12 % / 20 ms |
| wrist K 500, right_arm_4 / right_arm_5 | 30 % / 36 %, 21.5 ms | 29 % / 25 %, 18-20 ms |
| wrist roll K 1000 | 25 % / 58 ms | 25 % / 41 ms |

The robot's structural resonances (torso ~2.5 Hz, arm ~10-12 Hz) are not modeled (rigid links). In joint impedance
mode the robot follows the reference later than the simulation (elbow 31.7 vs 20 ms to 50 %, wrist roll 58 vs 41 ms)
with similar overshoot; a longer torque delay does not close that gap (it only raises the overshoot), so it is
left open.

### Custom gripper assets

The simulator loads gripper assets by folder name, so a different hand can be
attached without modifying the base RBY1 USD. A gripper folder holds the hand USD
files and `gripper.json` (schema 1.0, P5.06), the layout of the shipped
`assets/grippers/rb_gripper/`:

<img width="1280" height="900" alt="RBY1 custom gripper attachment structure" src="docs/gripper_attachment_overview.svg?v=2" />

```text
<gripper-name>/
├── gripper.json
├── isaac/
│   ├── <gripper-name>_left.usd
│   └── <gripper-name>_right.usd
└── mujoco/            reserved for the MuJoCo engines ("mujoco": null until then)
```

`gripper.json` names the files and defines which prim in each hand is fixed to which robot link:

```json
{
  "schema_version": "1.0",
  "name": "my_hand",
  "joints": ["my_hand_finger_l", "my_hand_finger_r"],
  "open_sign": 1,
  "left": {
    "parent_link": "link_left_arm_6",
    "body": "link_mount_left",
    "mount_pos": [0.0, 0.0, -0.1261],
    "mount_rot": [0.0, 0.70710678, -0.70710678, 0.0]
  },
  "right": {
    "parent_link": "link_right_arm_6",
    "body": "link_mount_right",
    "mount_pos": [0.0, 0.0, -0.1261],
    "mount_rot": [0.0, 0.70710678, 0.70710678, 0.0]
  },
  "isaac": {"left": "isaac/my_hand_left.usd", "right": "isaac/my_hand_right.usd"},
  "mujoco": null
}
```

- `joints`: the finger joints; `open_sign`: the sign of the first finger's travel that opens the hand
  (`rb_gripper`: -1). In schema 1.0 both (and `integrated_in`) are informational: the gripper's command server
  (built-in, or your plugin's `server`) decides which joints it drives and with which sign. The plant prints a
  `WARNING` when the server drives other joints than `joints`.
- `mount_rot` is a quaternion `w, x, y, z`; `isaac` paths are relative and stay inside the folder.
- `integrated_in` (optional): robot models whose own USD already carries this gripper, with their opening sign
  (`rb_gripper`: `{"m_1.3": {"open_sign": 1}}`). Such a robot mounts no gripper USD.
- Unknown keys or wrong types exit 3, a newer `schema_version` exits 4. A folder of the earlier layout (no
  `schema_version`: only `left`/`right` mounts, `<gripper-name>_left.usd` and `<gripper-name>_right.usd` next to
  `gripper.json`, mounted on `link_<side>_arm_6`) still loads.

The hand's USD brings its own colliders: the simulator adds none, and a hand without any passes through objects. The
shipped `rb_gripper` has boxes on its body and fingers (DEC-95): `isaac/rb_gripper_<side>.usd`, written by
`tools/build_collision_layer.py` ([below](#robot-model-data-and-the-rby1-core)), adds them to the unchanged crate
`isaac/rb_gripper_<side>_base.usd`. A hand that starts as a copy of `rb_gripper` needs both `_base.usd` files too, under
their original names: they hold its bodies, and the start-up check looks only for the files that `gripper.json` names.
Friction between fingers and objects is the engine's default unless the USD or the object sets one.

The folder must be self-contained (USD references outside it do not reach a session container) and readable by
other users (`chmod -R o+rX`): the session's plant runs as another user (uid 1234).

The simulator finds a gripper folder by its name, first match wins (P3.12b):

1. `--gripper-dir DIR` (profile `gripper.dir`): `DIR/<gripper-name>/`;
2. an installed plugin: an entry point named `<gripper-name>` in the group `rby1_sim.devices`;
3. `assets/grippers/<gripper-name>/` next to the `rby1_sim` package: the shipped `rb_gripper` (P5.06), and a
   gripper you copy there in a checkout (`rby1-sim run` mounts it; engine images carry only the shipped ones);
4. `assets/gripper/<gripper-name>/`, the layout before P5.06: a user gripper copied there as before P3.12b. That
   fallback still works but is deprecated (removal in rby1-sim 2.0.0, [docs/deprecations.md](docs/deprecations.md)):
   it prints a `DEPRECATED:` line naming the `--gripper-dir` to use. `assets/gripper/rb_gripper/` only forwards to
   the new folder.

```bash
# A folder of your own grippers (my_hand/ inside it holds gripper.json, my_hand_left.usd, my_hand_right.usd)
rby1-sim run --model a_v1.2 --gripper --gripper-name my_hand --gripper-dir ~/rby1-grippers --image <engine image>
```

`rby1-sim run` mounts the folder it found on the host read-only into the session container; the dry run shows it
under `session.gripper_asset`. A plugin package declares its gripper like this:

```toml
# pyproject.toml of the plugin
[project.entry-points."rby1_sim.devices"]
my_hand = "my_hand_plugin:device"
```

```python
# my_hand_plugin.py
from pathlib import Path

from rby1_sim.devices.gripper_catalog import GripperDevice


def device() -> GripperDevice:
    # server: optional, a callable that builds a rby1_sim.devices.gripper_servers.BaseGripperServer
    return GripperDevice(asset_dir=Path(__file__).parent / "my_hand")
```

A gripper without a server of its own is attached and takes no commands. A plugin's `server` runs where the plugin
is installed in the plant's Python (a checkout started with `src/simulation.py`, or an image you build); a session
container mounts only the asset folder and says so. `src/rby1_sim/devices/gripper_servers/custom_gripper.py` is the
adapter skeleton to start from. User-provided USD files are not included in this repository.

### Gripper bridge

`SimDynamixelBus` (`rby1_sim.devices.sim_dynamixel_bus`) stands in for `rby1_sdk.DynamixelBus` in a script, so the
same gripper code drives the robot and the simulator ([`examples/gripper_example.py`](examples/gripper_example.py)):

```python
from rby1_sim.devices.sim_dynamixel_bus import SimDynamixelBus

bus = SimDynamixelBus("sim")                    # a session on the default SDK port 50051: 127.0.0.1:5007
bus = SimDynamixelBus.for_session("lab")        # a rby1-sim run --session lab: the ports of its ready.json
bus = SimDynamixelBus("sim", cmd_port=55007)    # explicit
```

The plant answers each command at the address it came from (P3.12), so the bus needs no free state port and
several sessions never cross. Only loopback, the configured `--gripper-state-ip` and the container's default
gateway (the host, under `rby1-sim run`) may move the state stream; a command from any other address is applied,
but the state keeps going where it went, so a stray datagram on a host-network plant cannot point the stream at a
third machine. `get_motor_states` reports what the robot's bus reports (DEC-37): position [rad], velocity [rad/s]
and current [A] at the resolution of the Dynamixel registers, with current = motor torque / torque constant
(`set_torque_constant`) and the motor torque from the simulated finger force; `torque` stays 0.0 because rby1_sdk
does not fill it either. The simulated finger force is the solver's joint force (drive and contact): a finger
moving or resting without an object carries almost none, so current reads about 0 A apart from short peaks while a
finger starts or stops; it rises only when a finger presses on something. The motor angle is a fixed simulated
calibration (±0.785 rad over the 0.05 m finger travel), not the robot's encoder range. The Model M v1.3 simulation
uses the v1.2 Dynamixel gripper interface.

## Supported images

The images published so far hold only the rby1 core (`app_main`), the UDP protocol module and the `rby1_sdk` wheel;
the `docker/` scripts of their release mount `src/` and `assets/` from the checkout. Image and checkout must be of the
same release, so check out the repository tag of your image (`git checkout <repository tag>`) and use the scripts and
the README there. `rby1-sim run` and the scripts of this checkout refuse these images with exit 4 and name the tag.

An engine image of this version ([docs/image.md](docs/image.md)) holds the simulator and the assets as well, so it
starts from any checkout of `rby1-sim` whose image check it passes. None is published yet.

The images marked unsupported are listed so that their tags can be recognized; no repository tag matches them.

<!-- BEGIN GENERATED from release.toml by `python -m rby1_sim.release --write`; do not edit -->
| Tag | Repository tag | Model | Isaac Sim | rby1 core (`feature/isaac-sim`) |
|-----|----------------|-------|-----------|------------|
| `0.12.0-a_v1.2-isaac6.2.0` | `v0.12.0-isaac6.2.0` (default image) | Model A v1.2 | 6.2.0 | b76a5ce: 0.12.0 core (rby1-sdk 0.10.2: measured link masses, wider `torso_5`, `*_arm_6` and head ranges); needs the v0.10.2 assets, see below |
| `0.12.0-m_v1.2-isaac6.2.0` | `v0.12.0-isaac6.2.0` | Model M v1.2 | 6.2.0 | b76a5ce |
| `0.12.0-m_v1.3-isaac6.2.0` | `v0.12.0-isaac6.2.0` | Model M v1.3 (built-in gripper) | 6.2.0 | b76a5ce |
| `0.11.0-a_v1.2-isaac6.2.0` | `v0.11.0-isaac6.2.0` | Model A v1.2 | 6.2.0 | 70b17cc: 0.11.0 core (torso_3/4 coupled limit, friction compensation parameter, rby1-sdk 0.10.1) on the Isaac lockstep changes |
| `0.11.0-m_v1.2-isaac6.2.0` | `v0.11.0-isaac6.2.0` | Model M v1.2 | 6.2.0 | 70b17cc |
| `0.11.0-m_v1.3-isaac6.2.0` | `v0.11.0-isaac6.2.0` (known issue below) | Model M v1.3 (built-in gripper) | 6.2.0 | 70b17cc |
| `0.10.7-a_v1.2-isaac6.1.0-r1` | `v0.10.7-isaac6.1.0-r1` | Model A v1.2 | 6.1.0 | df9d04d: hardware velocity estimation, `RBY1_HEADLESS`, lockstep without the core's period wait |
| `0.10.7-m_v1.2-isaac6.1.0-r1` | `v0.10.7-isaac6.1.0-r1` | Model M v1.2 | 6.1.0 | df9d04d |
| `0.10.7-a_v1.2-isaac6.1.0` | unsupported: use the `-r1` image (same release; `src/` is fitted to `-r1`, see below) | Model A v1.2 | 6.1.0 | ad75916 |
| `0.10.7-m_v1.2-isaac6.1.0` | unsupported: use the `-r1` image | Model M v1.2 | 6.1.0 | ad75916 |
| `0.10.7-a_v1.2` | unsupported: no repository tag; Isaac Sim 5.1 crashes at startup on an RTX 5090 (see "Run options"); use a 6.x image | Model A v1.2 | 5.1.0 | ad75916 |
| `0.10.7-m_v1.2` | unsupported: use a 6.x image | Model M v1.2 | 5.1.0 | ad75916 |

This checkout pins these images by digest (`release.toml`); `rby1-sim run` refuses them (see above).
rby1 core 0.12.0, rby1-sdk 0.10.2, Isaac Sim 6.2.0.

| Image | Digest |
|---|---|
| `0.12.0-a_v1.2-isaac6.2.0` | `sha256:cefc623416196be6489da91f47bc0090859a890eb2a64b9061027822b20b6625` |
| `0.12.0-m_v1.2-isaac6.2.0` | `sha256:4ff2c72bc7d7a326d048838071c994f5baee0e1bd72d25dbe1c700cc89fc2775` |
| `0.12.0-m_v1.3-isaac6.2.0` | `sha256:d39ce2244b60c7d694f52353118d51c8ecb4ff5018cfc38e7cd6af5fa95438b1` |
<!-- END GENERATED from release.toml -->

The joint servo model of `src/` (torque command delays, real-time pacing) is fitted with the `-r1` images. With the
older images the rby1 core phase-locks the lockstep loop to its own 2 ms clock, SDK clients see stretched state
intervals under load, and joint impedance steps of the wrist and wrist roll overshoot more than on the robot.

The `rby1_sdk` wheel in the image is rby1-sdk 0.10.2 in the 0.12.0 images, 0.10.1 in the 0.11.0 images and 0.10.0
in the 0.10.7 images; an rby1-sdk client on the host is safest with the same release.

Known issue of `v0.11.0-isaac6.2.0`: on Model M v1.3 the simulator creates its rby1-sdk client with the model name
`m_v1.3`, which rby1-sdk rejects (`Unknown model name: m_v1.3`), so a simulator reset does not disable the rby1
core's control manager or power it off. From `v0.12.0-isaac6.2.0` on, the client is created with the base model
name (`m`). In these releases the reset reaches the rby1 core only if the simulator connected to it once at
startup; from this checkout on it connects at the reset itself (see "Reset" above).

### Robot model data and the rby1 core

From `v0.12.0-isaac6.2.0` on, the mass, center of mass, inertia and joint range of every link and joint in
`assets/` are those of the rby1-sdk URDF, written by `tools/sync_urdf_to_usd.py`; the older assets were set by hand
(see the table).

Each robot model is a layered USD in `assets/robots/<robot>/<version>/isaac/` (P5.04):

| Layer | Holds | Written by |
|---|---|---|
| `interface.usda` | Only the stage settings (units, time codes, saved camera and render settings), which USD reads from the opened layer; it composes the four below. Open or reference this one. | `tools/freeze_usd_base.py` |
| `urdf.usda` | Mass, center of mass, inertia and joint limits of the bodies and joints the rby1-sdk URDF describes | `tools/sync_urdf_to_usd.py` only |
| `physics.usda` | Engine tuning: drives (stiffness and damping 0, `maxForce`), joint speed limits, solver iterations, collision offsets, physics materials | hand, reviewed |
| `collision.usda` | Collision shapes that replace or extend those of the base (DEC-95): boxes and capsules of the torso, the head, the arms, the base of Model A and the built-in gripper of Model M v1.3, and the radii of the mecanum roller spheres of Model M | `tools/build_collision_layer.py` only |
| `robot.usd` | Frozen base: geometry, colliders, visuals, mecanum rollers, joint frames | never (frozen from the earlier assets) |

Armature and joint friction are in no layer: the simulator applies them from the control JSON at run time, the
same file rby1 core runs its servo with. A layer may author only what it owns (`tools/usd_layers.py`), and
`tools/sync_urdf_to_usd.py --check` fails otherwise. Only `collision.usda` overrides values of the base, the radii of
the roller spheres. The flat files `assets/model_v_1_2_a.usd`,
`model_v_1_2_m.usd` and `model_v_1_3_m.usd` are deprecated: they only forward to `interface.usda`
([docs/deprecations.md](docs/deprecations.md)). The rby1 core computes gravity compensation and joint
limits from the URDF of the rby1-sdk release it is built with, so the assets and the image must be of the same
release:

| `assets/` | rby1-sdk URDF | rby1 core in the image |
|-----------|---------------|------------------------|
| `v0.12.0-isaac6.2.0` and newer | v0.10.2 (measured link masses, wider `torso_5`, `*_arm_6`, `head_0`, `head_1` ranges) | 0.12.0 or newer |
| `v0.11.0-isaac6.2.0`, `v0.10.7-isaac6.1.0-r1` | v0.10.1 link masses, centers of mass and inertias; joint ranges set by hand (`torso_2` -150/90 deg, URDF -140/80 deg), the rby1 core applies its own URDF limits | 0.11.0 and older (the `0.11.0-*` and `0.10.7-*-r1` images) |

Mixing them shows as a steady position error and as faults at the joint limits. Measured in SDK mode on Model A
v1.2 with the rb_gripper, holding torso (0, 30, -60, 30, 0, 0) deg and both arms raised 60 deg, as servo gain
times position error (friction model `torque`, then `RBY1_FRICTION_MODEL=torque`, so that static friction does not hide it):

| core | assets | `torso_1` | `torso_3` | `right_arm_0` | largest joint |
|------|--------|-----------|-----------|---------------|---------------|
| 0.11.0 | v0.10.1 | -0.06 N·m | -0.05 N·m | -0.03 N·m | 0.06 N·m |
| 0.11.0 | v0.10.2 | -6.77 N·m | -5.48 N·m | -2.61 N·m | 6.77 N·m |
| 0.12.0 | v0.10.1 | 6.64 N·m | 5.38 N·m | 2.56 N·m | 6.64 N·m |
| 0.12.0 | v0.10.2 | -0.07 N·m | -0.05 N·m | -0.03 N·m | 0.07 N·m |

With the 0.12.0 core and the older assets a command to `torso_5` 165 deg stops at the asset's 135 deg and the
control manager faults; with the v0.10.2 assets it is reached.

The `0.11.0-m_v1.3-isaac6.2.0` image needs `v0.11.0-isaac6.2.0` itself: commit `b4547a7` (the earlier `main`) has
the same v0.10.1 assets but no Model M v1.3 USD, so it simulates the v1.2 Model M while the core runs the v1.3 URDF.

After an rby1-sdk URDF update, set `SDK_COMMIT` in the tool and run it (needs `usd-core` and `numpy`, not Isaac
Sim):

```bash
python tools/sync_urdf_to_usd.py --check   # list the links and joints that differ and layer problems, exit 1 if any
python tools/sync_urdf_to_usd.py           # write the URDF values into each robot's urdf.usda
```

Of the USD layers it writes only `urdf.usda`; the gripper USDs are checked but not rewritten (their values are in the
crates `rb_gripper_left_base.usd` and `rb_gripper_right_base.usd`), so a gripper difference keeps the exit status at 1
until it is fixed by hand. It also keeps `assets/robots/urdf_names.json`, the URDF links and joints the tests use
offline to check which layer may author what (`--check` fails when it no longer matches the URDFs). Commit the changed
layers and that file together with the layers' new sha256 in `release.toml` `[assets]`
(`python -m rby1_sim.release --check` lists them).

The collision shapes of the USD assets have one source, the table `assets/robots/collision_shapes.json` (the MuJoCo
engine uses those of its MJCF). They decide what the robot touches in Isaac Sim: objects and the ground, not itself,
because self-collision is off (links without a joint between them overlap). Their friction is the engine's default;
only the wheels and the casters have a friction of their own. After an edit of the table, write the layers and update
their sha256 in `release.toml` as above:

```bash
python tools/build_collision_layer.py --check   # exit 1 if a collision layer is not what the table says
python tools/build_collision_layer.py           # write collision.usda of each robot and rb_gripper_{left,right}.usd
```

`tools/sync_urdf_to_usd.py` does not copy the URDF `effort`: `drive:*:physics:maxForce` in `physics.usda` is the
measured servo saturation (841 / 369 / 136.5 / 78 / 70 / 21.8 N·m for torso_0-2 / torso_3-5 / arm_0-2 / arm_3 /
arm_4-5 / arm_6; Model M v1.3 arm_6 70 N·m, see above), while the URDF value is the gear's momentary rating (647 /
232.3 / 110 / 54 / 31 / 31 N·m). Joint speed limits, drive gains, colliders and meshes are not touched either. The
torque plant does not use this value: it sets `maxForce` to the safety bound of the control JSON after each reset
([docs/control-json.md](docs/control-json.md#torque-plant)).

## Docker image tag convention

```
rainbowroboticsofficial/rby1-sim-isaac:<version>-<model>_v<model_version>[-isaac<isaac_version>][-r<rebuild>]

e.g.) rainbowroboticsofficial/rby1-sim-isaac:0.12.0-a_v1.2-isaac6.2.0      # Model A v1.2, Isaac Sim 6.2.0
      rainbowroboticsofficial/rby1-sim-isaac:0.12.0-m_v1.3-isaac6.2.0      # Model M v1.3, Isaac Sim 6.2.0
      rainbowroboticsofficial/rby1-sim-isaac:0.10.7-a_v1.2-isaac6.1.0-r1   # Model A v1.2, Isaac Sim 6.1.0, rebuild 1
      rainbowroboticsofficial/rby1-sim-isaac:0.10.7-a_v1.2-isaac6.1.0      # Model A v1.2, Isaac Sim 6.1.0
      rainbowroboticsofficial/rby1-sim-isaac:0.10.7-a_v1.2                 # Model A v1.2, Isaac Sim 5.1.0

-r<rebuild>: same release and Isaac Sim version, rebuilt with a newer rby1 core of the feature/isaac-sim branch.
```

The repository tag of an image set is its image tag without `-<model>_v<model_version>`:
`v<version>[-isaac<isaac_version>][-r<rebuild>]`, e.g. `0.11.0-m_v1.3-isaac6.2.0` -> `v0.11.0-isaac6.2.0`. It marks
the commit whose `src/` and `assets/` belong to every model of that image set. A new image set gets a new
repository tag; an existing tag is not moved.

## Ports

A session publishes its ports on `127.0.0.1` of the host only. From another machine, forward the SDK port:
`ssh -L 50051:127.0.0.1:50051 SIMULATOR_HOST`. On a network you trust, `rby1-sim run --sdk-host ADDRESS` opens the SDK
port on an address of this host instead, IPv4 or IPv6; the gripper port stays on `127.0.0.1`. gRPC has no
authentication, so anyone who reaches that address can command the simulator
([docs/cli.md](docs/cli.md#a-client-on-another-pc)).

| Host port | Direction | Description |
|------|-----------|-------------|
| `50051/tcp` (`--sdk-port`) | rby1-sdk → rby1 core | gRPC API |
| `5007/udp` (`--gripper-cmd-port`) | User code → simulator | Gripper command, with `--gripper` |
| `5008/udp` (`--gripper-state-port`) | Simulator → user code | Gripper state, for a client that does not ask for it at its own port |

The link between the simulator and rby1 core (UDP `5005`, `5006`) stays inside the container. A second session needs
its own `--session` and an `--sdk-port` of 50681-50690; its gripper ports follow from that
([docs/cli.md](docs/cli.md#sessions)). A port in use exits 3 before anything starts.

## Gripper example

In a session started with `--gripper`, you can control the gripper from the host.

```bash
cd examples
pip install numpy          # dependency

# In a session on the default SDK port; --session NAME for another one
python3 gripper_example.py --sim

# Real robot
python3 gripper_example.py
```

The `SimDynamixelBus` class (`rby1_sim.devices.sim_dynamixel_bus`, formerly `sim_gripper_bridge.py`) provides the same interface as `rby1_sdk.DynamixelBus`. By changing just one line (`--sim`), you can control both the real robot and simulation with the same code.

## Documentation

| Document | Contents |
|---|---|
| [CHANGELOG.md](CHANGELOG.md) | Every change, per release |
| [docs/migration_p3.md](docs/migration_p3.md) | From the launch scripts of `v0.12.0-isaac6.2.0` to `rby1-sim`: every flag, variable and image |
| [docs/migration_p1.md](docs/migration_p1.md) | Earlier behaviour changes since `v0.12.0-isaac6.2.0`: exit codes, profile, package layout, reset |
| [docs/deprecations.md](docs/deprecations.md) | Deprecated items, their replacements and removal versions |
| [docs/profile-schema.md](docs/profile-schema.md) | The typed profile: keys, precedence, legacy environment variables, flags |
| [docs/docker.md](docs/docker.md) | The simulator with `docker run` and rby1-sdk: commands, ports, license, exit codes |
| [docs/cli.md](docs/cli.md) | The `rby1-sim` command: commands, flags, exit codes, dry-run JSON |
| [docs/RELEASING.md](docs/RELEASING.md) | Versioning, deprecation rules and the release procedure |
| [docs/ROLLBACK.md](docs/ROLLBACK.md) | Going back to a previous release |
| [docs/decisions.md](docs/decisions.md) | Decision register: exit codes, ports, install paths, contract versions |
| [docs/control-json.md](docs/control-json.md) | The control JSON in the plant: checks, overrides, the effective hash Core logs, the vendored snapshot |
| [docs/image.md](docs/image.md) | The Isaac Sim engine image: layout, local and CI build, labels and the image check |
| [docs/isaac-pip.md](docs/isaac-pip.md) | Experimental: the plant from an Isaac Sim pip install on a Linux host, rby1 Core in a container |
| [docs/provenance/build-repo.md](docs/provenance/build-repo.md) | What replaced each file of the former image build repository |
| [docs/contracts/pose-stream.md](docs/contracts/pose-stream.md) | The pose stream (`RB61`, version 1): the body poses of each physics step for renderers and viewers |
| [tools/golden/harness.md](tools/golden/harness.md) | Developer harness: isolated runs, recordings and replays |

## License

The code and the assets of this repository are licensed under the [Apache License 2.0](LICENSE). Portions derive
from NVIDIA Isaac Sim examples; [NOTICE](NOTICE) lists those files.
