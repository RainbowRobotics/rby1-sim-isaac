# rby1-sim-isaac

Rainbow Robotics **RBY1** robot simulator powered by **NVIDIA Isaac Sim 5.1.0**.

<img width="2267" height="1275" alt="RBY1 robot in Isaac Sim" src="docs/Isaac_sim_scene.png?v=3" />

## Requirements

* NVIDIA GPU + driver
* [Docker](https://docs.docker.com/engine/install/)
* [nvidia-container-toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html)

### Minimal install check

```bash
nvidia-smi
docker --version
dpkg -l | grep -E 'nvidia-container-toolkit|nvidia-container-runtime'
```

If `nvidia-smi` prints the GPU table and the last command lists an NVIDIA
container package, the NVIDIA driver, Docker, and NVIDIA Container Toolkit are
installed.

## Quick start

### 1. Clone the repository

```bash
git clone https://github.com/RainbowRobotics/rby1-sim-isaac.git
cd rby1-sim-isaac
# git checkout v0.11.0-isaac6.2.0   # only for an older image: the repository tag of your image, see "Supported images"
```

### 2. Run

| Script | Robot control | Robot UDP bridge | `app_main isaac` |
|--------|---------------|------------------|------------------|
| `docker/run.sh` | Built-in standalone PD trajectory | Disabled by default | Not started |
| `docker/run_sdk.sh` | rby1-sdk / rby1 core commands | Enabled via `--udp` | Started automatically |

#### rby1-sdk UDP integration mode

Connects rby1-sdk with the Isaac Sim container to enable robot control via rby1 core.

```bash
./docker/run_sdk.sh --image 0.12.0-a_v1.2-isaac6.2.0   # Model A v1.2
./docker/run_sdk.sh --image 0.12.0-m_v1.2-isaac6.2.0   # Model M v1.2
./docker/run_sdk.sh --image 0.12.0-a_v1.2-isaac6.2.0 --gripper --gripper-name rb_gripper
HEADLESS=1 ./docker/run_sdk.sh --image 0.12.0-a_v1.2-isaac6.2.0   # no GUI window (faster lockstep)
```

#### Standalone mode

Runs Isaac Sim only. The robot is controlled by the built-in PD trajectory in `RBY1Task`; no `app_main` process is started and the robot command/state UDP bridge is disabled.

```bash
./docker/run.sh --image 0.12.0-a_v1.2-isaac6.2.0   # Model A v1.2
./docker/run.sh --image 0.12.0-m_v1.2-isaac6.2.0   # Model M v1.2
GRIPPER_NAME=rb_gripper ./docker/run.sh --image 0.12.0-m_v1.2-isaac6.2.0
```

The default launch uses the no-gripper base USD. Additional arguments after
`--image` are forwarded to `simulation.py`, including `--gripper`,
`--gripper-name <name>`, and `--no-sim-gripper`. A gripper can also be selected
and enabled with the `GRIPPER_NAME` environment variable.

#### Model M v1.3

`--model m_v1.3` loads `assets/model_v_1_3_m.usd` (WY/WP/WR wrist modules, built
from the v1.2 asset and rby1-sdk `models/rby1m/urdf/model_v1.3.urdf`). Its end
effector is not detachable: the gripper bodies and finger joints are part of the
robot USD, so `--gripper` drives them directly instead of mounting an
`assets/gripper/` asset. The v1.3 finger joints open at +0.05 m (v1.2: -0.05 m);
the `rb_gripper` server handles the sign per model. As on the robot, where the
v1.3 gripper is driven by the UPC and not by the rby1 core, the simulated gripper
is commanded through the sim-gripper bridge (ports 5007/5008), not through
`app_main`.

The `0.12.0-m_v1.3-isaac6.2.0` image builds the rby1 core for M v1.3 and selects
this model by default (`ROBOT_MODEL_NAME`/`ROBOT_MODEL_VERSION` of the image), so
`--model m_v1.3` is only needed with another image:

```bash
./docker/run_sdk.sh --image 0.12.0-m_v1.3-isaac6.2.0 --gripper
./docker/run.sh --image 0.12.0-m_v1.3-isaac6.2.0 --gripper
```

The v1.3 wrist modules have not been identified on a robot. The WR roll is a
100:1 drive (v1.2: 200:1), so the identified v1.2 wrist-roll values do not apply;
until a v1.3 robot is measured, all three wrist joints use the v1.2 wrist (arm_4)
motor model, servo gains, command delays and drive limit (70 N·m)
(`RBY1_MODEL_CONFIGS["m_v1.3"].motor_group_overrides` in `src/rby1_task.py`).

### Run options

| Environment / argument | Default | Meaning |
|---|---|---|
| `HEADLESS=1` (`--headless`) | off | No GUI windows (Isaac Sim with `--headless`, rby1 core with `RBY1_HEADLESS=1`) and no rendering. Recommended for SDK/lockstep runs: drawing the window can slow the lockstep loop far below real time (seen at 1/40 on a VM X server). `--render-hz` renders anyway. |
| `RBY1_SERVO_PROFILE` | `delayed` | Joint servo model. `delayed`: per-group equivalent command delay (0-16 ms) matched to the robot's step response. `no_delay`: same gains without delay (arm steps ~10 ms faster than the robot). |
| `RBY1_FF_DELAY` | `fitted` | Delay of torque commands (feedforward torque, feedback gain): `fitted` per group from joint impedance steps, `equal` = the target delay, `measured` = the drivers' 14-17 ms (over-delays). |
| `RBY1_UDP_INLINE_RECV` | `1` | Read UDP commands in the simulation thread (no receive-thread handoff per 2 ms tick). `0` = background thread. |
| `RBY1_PHYSICS_DEVICE` (`--physics-device`) | `gpu` | PhysX pipeline, `gpu` or `cpu` (no measured speed difference for this single articulation). |
| `RBY1_FRICTION_MODEL` | `physx` | `physx`: PhysX joint-axis friction. `torque`: the same Coulomb/viscous values as an explicit torque in the PD loop. |
| `RBY1_TIMING_LOG=1` | off | Print the time per lockstep step by part (physics, UDP wait, state, effort, render) every 500 steps. |
| `RBY1_REALTIME` | on with `--udp`, off standalone | Pace the physics steps to wall-clock time (one step per 2 ms); a late step does not wait, so the loop catches up. `0` runs as fast as possible, `1` paces standalone runs too. |
| `CPUSET` | - | Pin the container to CPU cores (`--cpuset-cpus`); give it 16+ cores, Kit runs a task thread per core. |
| `IMAGE_CHECK=0` | on | `run.sh` (also through `run_sdk.sh`) warns when the image is of another release than the checkout (its tag without `-<model>_v<model_version>` differs from the repository tag of the checkout, see "Supported images"); `0` turns the warning off. The run goes on either way. Skipped, with a note, when `RBY1_ISAAC_DIR` mounts another checkout than the one of the script. |
| `CACHE_CHOWN=1` | off | `run.sh` grants the container user (uid 1234) access to cache folders owned by the invoking user with an ACL (`setfacl`, no sudo); set this to chown them to 1234 with sudo instead. |

The Isaac Sim 5.1 images (`0.10.7-*_v1.2`) crash in the RTX renderer (`librtx.scenedb`) at startup on an RTX 5090
with driver 615.71, also headless; use the Isaac Sim 6.x images there.

### Joint servo model

The simulated joint servo (`src/rby1_task.py`, `src/rby1_controller.py`, `src/config.py`) reproduces the drivers
identified on an RB-Y1 Model A v1.2: stiffness `kp` as measured (about 2x the motor-datasheet values used before),
a per-group delay of the command (target, feedback gain and feedforward torque) and a D term on the undelayed joint
velocity. The previous D term used a 10-sample moving-average velocity (~9 ms lag), which excited the elbow and
wrist at the identified gains. Motor profiles (`src/motor_profiles.py`) and drive effort limits in the USD
(shoulder 136.5, elbow 78, wrist roll 21.8 Nm = measured driver saturation) come from the same measurements.
The arm_6 values (`arm_wrist2`) are converted to the real arm_6 torque constant 0.0414 N·m/A; the core used
0.0837 when they were identified, so its reported arm_6 torque was twice the real one.

Checked through the rby1 core in SDK mode (`0.11.0-a_v1.2-isaac6.2.0` image, rb_gripper mounted; the `-isaac6.1.0-r1` image gives the same numbers) against the same experiments on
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
attached without modifying the base RBY1 USD. Place the hand USD files and mount
configuration under `assets/gripper/<gripper-name>/`:

<img width="1280" height="900" alt="RBY1 custom gripper attachment structure" src="docs/gripper_attachment_overview.svg?v=2" />

```text
assets/gripper/<gripper-name>/
├── <gripper-name>_left.usd
├── <gripper-name>_right.usd
└── gripper.json
```

`gripper.json` defines which prim in each hand is fixed to the robot wrist:

```json
{
  "left": {
    "body": "link_mount_left",
    "mount_pos": [0.0, 0.0, -0.1261],
    "mount_rot": [0.0, 0.70710678, -0.70710678, 0.0]
  },
  "right": {
    "body": "link_mount_right",
    "mount_pos": [0.0, 0.0, -0.1261],
    "mount_rot": [0.0, 0.70710678, 0.70710678, 0.0]
  }
}
```

For example, a user-provided hand can be tested by placing USD files under
`assets/gripper/custom_gripper/` and launching:

```bash
./docker/run.sh --image 0.12.0-a_v1.2-isaac6.2.0 --gripper --gripper-name custom_gripper
```

User-provided USD files are not included in this repository; only the attachment
pattern and `gripper_servers/custom_gripper.py` adapter skeleton are provided.

## Supported images

An image holds only the rby1 core (`app_main`), the UDP protocol module and the `rby1_sdk` wheel; `src/` and
`assets/` are mounted from your checkout of this repository. The two must be of the same release, so check out the
repository tag of your image (`git checkout <repository tag>`); `docker/run.sh` of `v0.12.0-isaac6.2.0` and newer
warns when they differ (the older tags do not have the check). Each image
loads the USD asset matching its model (via the `ROBOT_MODEL_NAME` env var), so no extra flag is required.

The images marked unsupported are listed so that their tags can be recognized; no repository tag matches them.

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

The joint servo model of `src/` (torque command delays, real-time pacing) is fitted with the `-r1` images. With the
older images the rby1 core phase-locks the lockstep loop to its own 2 ms clock, SDK clients see stretched state
intervals under load, and joint impedance steps of the wrist and wrist roll overshoot more than on the robot.

The `rby1_sdk` wheel in the image is rby1-sdk 0.10.2 in the 0.12.0 images, 0.10.1 in the 0.11.0 images and 0.10.0
in the 0.10.7 images; an rby1-sdk client on the host is safest with the same release.

Known issue of `v0.11.0-isaac6.2.0`: on Model M v1.3 the simulator creates its rby1-sdk client with the model name
`m_v1.3`, which rby1-sdk rejects (`Unknown model name: m_v1.3`), so a simulator reset does not disable the rby1
core's control manager or power it off. From `v0.12.0-isaac6.2.0` on, the client is created with the base model
name (`m`). On every model the reset reaches the rby1 core only if the simulator connected to it once at startup.

### Robot model data and the rby1 core

From `v0.12.0-isaac6.2.0` on, the mass, center of mass, inertia and joint range of every link and joint in
`assets/` are those of the rby1-sdk URDF, written by `tools/sync_urdf_to_usd.py`; the older assets were set by hand
(see the table). The rby1 core computes gravity compensation and joint
limits from the URDF of the rby1-sdk release it is built with, so the assets and the image must be of the same
release:

| `assets/` | rby1-sdk URDF | rby1 core in the image |
|-----------|---------------|------------------------|
| `v0.12.0-isaac6.2.0` and newer | v0.10.2 (measured link masses, wider `torso_5`, `*_arm_6`, `head_0`, `head_1` ranges) | 0.12.0 or newer |
| `v0.11.0-isaac6.2.0`, `v0.10.7-isaac6.1.0-r1` | v0.10.1 link masses, centers of mass and inertias; joint ranges set by hand (`torso_2` -150/90 deg, URDF -140/80 deg), the rby1 core applies its own URDF limits | 0.11.0 and older (the `0.11.0-*` and `0.10.7-*-r1` images) |

Mixing them shows as a steady position error and as faults at the joint limits. Measured in SDK mode on Model A
v1.2 with the rb_gripper, holding torso (0, 30, -60, 30, 0, 0) deg and both arms raised 60 deg, as servo gain
times position error (`RBY1_FRICTION_MODEL=torque`, so that static friction does not hide it):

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
python tools/sync_urdf_to_usd.py --check   # list the links and joints that differ, exit 1 if any
python tools/sync_urdf_to_usd.py           # write the URDF values into assets/
```

The tool does not copy the URDF `effort`: `drive:*:physics:maxForce` in the assets is the measured servo
saturation, which the simulation uses as its torque clip (841 / 369 / 136.5 / 78 / 70 / 21.8 N·m for torso_0-2 /
torso_3-5 / arm_0-2 / arm_3 / arm_4-5 / arm_6; Model M v1.3 arm_6 70 N·m, see above), while the URDF value is the gear's momentary rating (647 / 232.3 /
110 / 54 / 31 / 31 N·m). Joint speed limits, drive gains, colliders and meshes are not touched either.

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

## UDP ports

Since `--network=host` is used, the host and container share the same network namespace.
Ports `5005/5006` are used by rby1-sdk integration mode; ports `5007/5008` are used by the sim gripper bridge.

| Port | Direction | Description |
|------|-----------|-------------|
| `5005/udp` | Isaac Sim → rby1-sdk | RobotState (`ControlState`) |
| `5006/udp` | rby1-sdk → Isaac Sim | RobotCommand (`ControlInput`) |
| `5007/udp` | User code → Isaac Sim | Gripper command |
| `5008/udp` | Isaac Sim → User code | Gripper state |

## Gripper example

When Isaac Sim is running (with `--sim-gripper` enabled by default), you can directly control the gripper from the host.

```bash
cd examples
pip install numpy          # dependency

# In IsaacSim
python3 gripper_example.py --sim

# Real robot
python3 gripper_example.py
```

The `SimDynamixelBus` class in `sim_gripper_bridge.py` provides the same interface as `rby1_sdk.DynamixelBus`. By changing just one line (`--sim`), you can control both the real robot and simulation with the same code.

## License

Source files containing the NVIDIA SPDX header are licensed under Apache-2.0.
