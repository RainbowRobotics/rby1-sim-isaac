# Migrating from `v0.12.0-isaac6.2.0` to the P1 simulator

> **The launch scripts have changed again since.** With phase P3, `docker/run.sh` and `docker/run_sdk.sh` became
> deprecated wrappers over `rby1-sim run`, which starts engine images on a network of its own. What this page says
> about the scripts, their image check, their ports and host networking (sections 2, 7 and 8, the lockstep with
> Core 0.12.0 in section 5, and the servo) describes the sources between the two phases; read
> [migration_p3.md](migration_p3.md) for those. The rest still holds: the package layout, the exit codes, the
> profile and the strict command line, and the reset that touches only its own Core.

This page lists every behaviour change between the repository tag `v0.12.0-isaac6.2.0` (commit 4bb8828) and the
current `dev` branch, and what to do about each. The changes come from phase P1 of the simulator redesign. They
ship with the first `sim-vX.Y.Z` release ([docs/RELEASING.md](RELEASING.md)); until then they are on `dev` only.

The images do not change: this checkout runs the same three `0.12.0-*-isaac6.2.0` images as `v0.12.0-isaac6.2.0`,
pinned by digest in [release.toml](../release.toml). Every change below is in `src/`, `docker/` and the
documentation. [CHANGELOG.md](../CHANGELOG.md) has the full list; task IDs (`P1.07`) and decision IDs (`DEC-08`)
refer to the [decision register](decisions.md).

## What does not change

- The rby1-sdk gRPC API, the real-time UDP packets, the ports (gRPC `50051`, UDP `5005`/`5006`, gripper
  `5007`/`5008`) and host networking (`--network=host`) of `docker/run.sh` and `docker/run_sdk.sh`.
- The default image (`0.12.0-a_v1.2-isaac6.2.0`) and the image tags.
- `app_main isaac` and its start by `docker/run_sdk.sh`; an rby1-sdk client still connects to `127.0.0.1:50051`.
- `--model a|m|m_v1.3` and every flag and environment variable of `v0.12.0-isaac6.2.0`. Some are now checked
  strictly (section 4), some print a deprecation line (section 4, [deprecations](deprecations.md)).
- The joint servo model: the servo golden vectors of 4bb8828 replay bit for bit.
- `src/simulation.py`, the path the images run.

## Checklist

| If you ... | Then | Section |
|---|---|---|
| start the simulator with `docker/run.sh` or `docker/run_sdk.sh` | Use `rby1-sim run`. Add `--accept-nvidia-eula` once, if you accept the NVIDIA license. | [migration_p3.md](migration_p3.md) |
| run an image of an older release | Check out the repository tag of the image. | [migration_p3.md](migration_p3.md#images-of-earlier-releases) |
| mount an older checkout with `RBY1_ISAAC_DIR` (`v0.12.0-isaac6.2.0` or older) | Start it with that checkout's own `docker/run.sh`. | [migration_p3.md](migration_p3.md#environment-variables) |
| pass Isaac Sim (Kit) arguments on the simulator's command line | Pass them with `--kit-args`. | [4](#4-strict-command-line-environment-and-typed-profile) |
| set `RBY1_REALTIME`, `RBY1_PHYSICS_DEVICE`, `RBY1_TIMING_LOG` or other `RBY1_*` variables | Check the values are valid; move them into a profile. | [4](#4-strict-command-line-environment-and-typed-profile) |
| set `HEADLESS=true` | It now means headless (it used to mean off). | [4](#4-strict-command-line-environment-and-typed-profile) |
| start the simulator before Core and expect it to move on its own | It now waits for Core. | [5](#5-start-handshake-and-the-core-lost-exit) |
| check the exit status of the simulator or the scripts | Use the codes of the table in section 3. | [3](#3-model-registry-and-exit-codes) |
| reset the simulation during a motion, or with Core outside the simulator's container | Call `reset_fault_control_manager()` after a mid-motion reset; set `core.allow_shared_host` for a Core outside the container. | [6](#6-simulator-reset-only-its-own-core) |
| import `config`, `rby1_task`, `rby1_udp_bridge` or other modules from `src/` | Import from `rby1_sim` instead (the old names still work; Python hides their warning in most cases, see section 1). | [1](#1-package-layout) |
| leave a container named `rby1-sim-isaac` behind | Remove it, or set `CONTAINER_NAME`. | [7](#7-launch-scripts-and-nvidia-license-consent) |

## 1. Package layout

P1.01, P1.09, P1.11.

The simulator modules moved from flat files in `src/` into the package `rby1_sim` (`src/rby1_sim/`). The flat
files could only be imported with `src/` on `sys.path`, and `config` collided with a module of the same name that
Isaac Sim bundles.

| Old module (`src/`) | New module |
|---|---|
| `simulation` (imported; the script itself stays the entry point) | `rby1_sim.isaac.app` |
| `rby1_task` | `rby1_sim.isaac.task` |
| `rby1_robot` | `rby1_sim.isaac.robot` |
| `config` | `rby1_sim.servo_legacy.constants`; since P3.03 `rby1_sim.common.constants` (ports and physics rate only) |
| `motor_profiles` | `rby1_sim.servo_legacy.motor_profiles`; removed in P3.03 with the Python servo (the import fails and names the control JSON) |
| `rby1_controller` | `rby1_sim.servo_legacy.controller`; removed in P3.03, the import fails and names the replacement (frozen copy for tests: `tools/golden/reference_servo.py`) |
| `rby1_udp_bridge` | `rby1_sim.common.udp_link` |
| `sim_gripper_bridge` | `rby1_sim.devices.sim_dynamixel_bus` |
| `gripper_servers` (and its submodules) | `rby1_sim.devices.gripper_servers` |

- **The old names keep working** until rby1-sim 2.0.0 ([deprecations](deprecations.md)). Each old file puts the
  package module itself into `sys.modules` under the old name, so both names are one module object: a value
  patched through `rby1_task.X = ...` is what `rby1_sim.isaac.task` sees, and the reverse. Loading an old file
  by path (`importlib.util.spec_from_file_location`) works too. Each old name emits one `FutureWarning` per
  process that names the new module and the release that removes the old one. Python shows it by default, also
  when the import is in a module that is itself imported; `python -W ignore::FutureWarning` hides it.
- To import the package without putting `src/` on `sys.path`, install the checkout: `pip install -e .`
  (Python 3.10 or newer). The extra `sdk` adds the rby1-sdk client the simulator reset uses
  (`pip install -e ".[sdk]"`, section 6); `dev` adds the test tools.
- Removed from `config` (`rby1_sim.servo_legacy.constants`): `CPP_JOINT_NAMES`, `N_CTRL`, `JOINT_KP_BASE` and
  `JOINT_KD_BASE`. Nothing in the simulator read them; they held the Model A joint order and gains from before
  the servo identification. The joint order of each model is `cpp_joint_names` in `rby1_sim.models.registry`;
  the identified gains stayed in `rby1_sim.servo_legacy.constants` until P3.03 moved the servo into rby1 core.
- The `"head"` rows of the servo delay and gain tables are never looked up (`head_0` and `head_1` use the wrist
  rows); they stay, with a comment, because tools set values by group name.
- Packages for later phases (`rby1_sim.cli`, `rby1_sim.mujoco`) were empty in P1; P3 filled `rby1_sim.cli` (the
  `rby1-sim` command) and P4 `rby1_sim.mujoco` (the MuJoCo plant, [mujoco.md](mujoco.md)).

## 2. `release.toml` and the image check

P1.04, P1.10.

[release.toml](../release.toml) (contract `release.toml` 1.0 in P1.04, 1.1 since P3.07) is the one file that
pins what a checkout is written for: the rby1 core and rby1-sdk versions and commits, the Isaac Sim version, every
image by digest, and the sha256 of every USD file under `assets/`. Two files are generated from it:
`docker/release.env`, which the launch scripts read, and the "Supported images" table of the README.

- **`docker/run.sh` starts the default image by digest**, `rainbowroboticsofficial/rby1-sim-isaac@sha256:...`,
  instead of by tag. `--image` and `IMAGE_NAME` are used as given.
- **An image this checkout does not pin is refused (exit 4).** `v0.12.0-isaac6.2.0` only warned. Refused are an
  image of another release (the message prints the `git checkout` command for its repository tag), a pinned tag
  given with another digest (`tag@sha256:...`), and a tag without a release (a local build). A reference given by
  tag only is accepted when the tag is pinned, in any repository (a registry mirror keeps the tag); `run.sh` does
  not look up the digest a tag points to. `IMAGE_CHECK=0` starts the image anyway.
- **A checkout mounted with `RBY1_ISAAC_DIR` needs its own image pins.** When `RBY1_ISAAC_DIR` mounts another
  checkout, that checkout's `docker/release.env` is the reference. A checkout without one, which is every
  repository tag up to and including `v0.12.0-isaac6.2.0`, is refused with exit 4; `v0.12.0-isaac6.2.0` skipped
  the image check for another checkout with a `NOTE` and went on. Start such a checkout with its own
  `docker/run.sh`, or set `IMAGE_CHECK=0`.
- Maintainers: after editing `release.toml`, run `python -m rby1_sim.release --write` and commit the generated
  files with it. `python -m rby1_sim.release --check` exits 3 when a generated file or an asset hash is out of
  date; the `release-consistency` CI job runs it.

## 3. Model registry and exit codes

P1.05, DEC-08.

`rby1_sim.models.registry` holds the supported models, keyed by robot and version. `--model` accepts the old
names `a`, `m`, `m_v1.3` and the canonical names `a_1.2`, `m_1.2`, `m_1.3` (also with a `v`, in any case).

- **`--model` naming another model than the image is built for exits 4** before Isaac Sim starts. The M v1.2 and
  M v1.3 images have the same DoF, so `v0.12.0-isaac6.2.0` started a v1.3 plant against a v1.2 core without a
  word.
- **An image built for a model this checkout does not simulate exits 4.** `v0.12.0-isaac6.2.0` fell back to the
  unversioned model.
- An unknown `--model` name is a usage error (exit 2).

Every entry point now uses one set of exit codes ([decisions.md](decisions.md#exit-codes)):

| Code | Meaning | Examples in this release |
|---|---|---|
| 0 | Success | Normal shutdown, `--help`, `--print-config` |
| 2 | Usage error | Unknown or abbreviated flag, unknown `--model`, `--image` without a tag |
| 3 | Environment or configuration error | Invalid environment value or profile, unknown servo mode, port in use, no license consent, container name in use, `docker run` or `docker pull` failed |
| 4 | Version, model or protocol mismatch | Image model ≠ `--model`, image of a model this checkout does not simulate, image this checkout does not pin, command with another joint count, profile key of a later release |
| 5 | Peer lost | No command from Core (section 5); `docker/run_sdk.sh`: the simulator never got ready |
| 70 | Internal error | Unexpected exception (traceback printed) |
| 130, 143 | Stopped by INT or TERM | Ctrl-C or `kill` of a launch script |

`v0.12.0-isaac6.2.0` exited 1 for most failures, and Isaac Sim 6.2 exited 0 for an error inside the simulation
loop. The published images still report every non-zero code as 1, because their entry point runs Isaac Sim's
`python.sh`; `docker/run.sh` and `docker/run_sdk.sh` recover the simulator's own code (section 7).

## 4. Strict command line, environment and typed profile

P1.06, P1.09.

Settings can come from a typed profile, a TOML file ([profile-schema.md](profile-schema.md), example in
[examples/profiles/headless_sdk.toml](../examples/profiles/headless_sdk.toml)). Precedence, lowest first: built-in
defaults, the profile, the `RBY1_*` variables, flags. `--print-config` prints the effective settings as a profile,
each value with its source, and exits 0 without starting Isaac Sim.

```bash
python src/simulation.py --udp --profile examples/profiles/headless_sdk.toml --print-config
PROFILE=examples/profiles/headless_sdk.toml ./docker/run_sdk.sh   # the scripts mount the file read-only
```

Behaviour changes:

- **Unknown and abbreviated flags exit 2.** The parser used to ignore them, and Isaac Sim received every argument.
  Isaac Sim now receives only the `--kit-args` value: `--kit-args '--/app/window/width=1280'`, or
  `engine.kit_args` in a profile.
- **Invalid environment values exit 3** instead of being read loosely or replaced by a default:

  | Variable | Accepted now | `v0.12.0-isaac6.2.0` |
  |---|---|---|
  | `RBY1_REALTIME`, `RBY1_TIMING_LOG`, `RBY1_UDP_INLINE_RECV` | `0`, `1`, `true`, `false` in any case | `FALSE` turned `RBY1_REALTIME` on; `false` turned `RBY1_TIMING_LOG` on and left `RBY1_UDP_INLINE_RECV` on |
  | `RBY1_PHYSICS_DEVICE` | `gpu`, `cpu` in any case | `GPU` gave GPU device settings without the GPU pipeline |
  | `RBY1_GRPC_RESET_SETTLE_SECONDS` | 0–60 | any number |
  | `RBY1_SERVO_PROFILE`, `RBY1_FF_DELAY`, `RBY1_FRICTION_MODEL` | the documented values | a misspelled `RBY1_FRICTION_MODEL` turned joint friction off; a misspelled `RBY1_FF_DELAY` used `fitted` |
  | `RBY1_PD_VELOCITY_WINDOW` | an integer ≥ 1 | |
  | `RBY1_FRICTION_VELOCITY_EPS` | a finite number > 0 | |
  | ports | 1–65535 | |
  | `HEADLESS`, `SIM_GRIPPER`, `IMAGE_CHECK` (launch scripts) | `0`, `1`, `true`, `false` in any case | only `1` (`HEADLESS`) or `0` (`SIM_GRIPPER`, `IMAGE_CHECK`) counted: `HEADLESS=true` meant off, `SIM_GRIPPER=false` kept the gripper bridge on, `IMAGE_CHECK=false` kept the check on |

  An empty value counts as unset.
- **Eight `RBY1_*` variables are deprecated.** They still work and each prints one line that names its
  replacement; they are removed in rby1-sim 2.0.0 ([deprecations](deprecations.md)):

  | Variable | Replacement |
  |---|---|
  | `RBY1_PHYSICS_DEVICE` | `engine.physics_device` (or `--physics-device`) |
  | `RBY1_REALTIME` | `engine.realtime` (or `--realtime` / `--no-realtime`) |
  | `RBY1_UDP_INLINE_RECV` | `link.inline_recv` |
  | `RBY1_TIMING_LOG` | `debug.timing_log` |
  | `RBY1_GRPC_RESET_SETTLE_SECONDS` | `core.reset_settle_s` |
  | `RBY1_SIM_GRIPPER_CMD_PORT` | `gripper.cmd_port` (or `--gripper-cmd-port`) |
  | `RBY1_SIM_GRIPPER_STATE_PORT` | `gripper.state_port` (or `--gripper-state-port`) |
  | `RBY1_SIM_GRIPPER_HOST` | none for `rby1-sim run`: the gripper state goes back to the program that sent the command (P3.12). `--gripper-state-ip` of the simulator's own entry point |

  The servo variables (`RBY1_SERVO_PROFILE`, `RBY1_FF_DELAY`, `RBY1_PD_VELOCITY_WINDOW`, `RBY1_FRICTION_MODEL`,
  `RBY1_FRICTION_VELOCITY_EPS`) are not profile settings and print nothing, except `RBY1_FRICTION_MODEL=physx`,
  which prints that it means friction model `engine`. A later major release turns the servo variables into
  errors that name their replacement (announced in advance, DEC-64).
- **`simulation.py --gripper` serves gripper commands by default** (`gripper.bridge = true`), as `docker/run.sh`
  always did; `--no-sim-gripper` turns it off. The scripts behave as before (`SIM_GRIPPER=0` passes
  `--no-sim-gripper`).
- `--state-port` and `--cmd-port` must differ, and so must the two gripper ports. `--gripper-name` must be a
  plain name (letters, digits, `_`, `.`, `-`).
- Profile keys of later releases (`core.sdk_port`, `[protection]`, `[control_override]`, ...) are accepted only at
  their default; any other value exits 4 and names the release that adds them.
- Through the launch scripts, give a profile as `PROFILE=<file or name>`. A bare name (no `/`, no `.toml`) is
  read from `${XDG_CONFIG_HOME:-~/.config}/rby1-sim/profiles/NAME.toml`.

## 5. Start handshake and the Core-lost exit

P1.03, P1.07, DEC-07.

The simulator and Core run in lockstep: one 2 ms physics step per command from Core.

| | `v0.12.0-isaac6.2.0` | Now |
|---|---|---|
| Before Core's first command | Physics ran on its own (holding the start pose) for as many steps as Core took to start | The simulator steps once, sends state 0 and holds physics until Core answers. It resends state 0 unchanged (first after 20 ms, then less often, at most every 0.32 s) and prints `[RBY1UdpBridge] waiting for rby1 core ...` every 5 s. |
| Core stops sending | The simulator waited forever | It resends its last state (first after 20 ms). After 10 s without a command, or 300 s without the first one, it exits 5 and names the cause. |
| Command for another joint count | Reached the controller | Exit 4 |
| Malformed datagram | Could end the receive thread, or was dropped without a word | Skipped and counted; the counts by reason are printed at shutdown, and with `RBY1_TIMING_LOG` after each timing line |

- A paused GUI never times out: the limits count only while the simulator waits for Core.
- A Core built for another robot model ignores the simulator's states, so a model mismatch also ends with exit 5.
- Start order no longer matters for what the robot does: started first, the simulator waits; started second,
  it answers a running Core.
- **Known limitation after a pause.** Core answers every state it receives, the resent copies included, and a
  command does not say which state it answers. If Core pauses for longer than 20 ms, the simulator can stay one
  step (2 ms) behind Core afterwards, or more if Core is slower than the simulator. A later protocol version tags
  each command with the state it answers and removes this.
- For tools that drive the link: `rby1_sim.common.udp_link` uses the public codec `rby1_sim.common.rt_protocol`
  instead of the image's private module, so it runs without an image. Its ports and bind address are arguments
  (port 0 binds an ephemeral port). A command keeps the seven fields of `v0.12.0-isaac6.2.0`; `kp` and `kd` are
  always `None` and go away with the flat module names.

## 6. Simulator reset: only its own Core

P1.08.

A reset (Backspace in the GUI) used to send `disable_control_manager` and `power_off` to whatever answered on
`127.0.0.1:50051`, through a client created when the simulator started. Core usually starts after the simulator,
so that client was often not connected and the reset did not reach Core; on a host shared through host networking,
the Core that did answer could be another user's.

Now:

1. The simulator connects to Core when the reset runs (connect at most 2 s, the whole Core reset at most 6 s), at
   `core.grpc_address` (default `127.0.0.1:50051`).
2. It resets only its own Core: a loopback address served by a process in the simulator's container, reporting
   the simulated robot model, version and DoF. Any other Core is left untouched, and the log prints a warning.
   Set `core.allow_shared_host = true` only for a Core that runs outside the simulator's container on purpose;
   the model check still applies.
3. It cancels a running command, waits until no command runs (at most 1.5 s), disables the control manager and
   powers the robot off. Physics keeps stepping meanwhile, because Core winds a cancelled command down only as
   the simulation advances.
4. It waits `core.reset_settle_s` (default 0.5 s), puts the robot back at its start pose and runs the start
   handshake again (section 5).

After a reset, power the robot on and enable the control manager again from your rby1-sdk client. If the control
manager did not become idle in time (for example, the GUI was paused during a motion) or was already in a fault,
the simulator still powers the robot off and prints a warning; Core then reports a control manager fault, so call
`reset_fault_control_manager()` before `enable_control_manager()`. `v0.12.0-isaac6.2.0` left Core in a fault
after every reset during a motion.

Headless runs gain a reset trigger: `touch /tmp/rby1-sim/reset` inside the container. The simulator prints the
path at start, removes a stale marker, and removes the marker when it reads it. A headless simulator goes on by
itself after the reset; the GUI pauses until you press Play, as before. Simulators that run outside a container
on one host share the path, so one `touch` resets whichever of them sees it first; a simulator that may not write
the directory turns marker resets off and says so at start.

The images ship the rby1-sdk client. A simulator run from a plain checkout needs it for the Core reset:
`pip install -e ".[sdk]"`.

## 7. Launch scripts and NVIDIA license consent

P1.10, DEC-45.

- **The scripts no longer accept the NVIDIA license for you.** `v0.12.0-isaac6.2.0` set `ACCEPT_EULA=Y` and
  `PRIVACY_CONSENT=Y` in every container. If you accept the
  [NVIDIA Isaac Sim Additional Software and Materials License](https://www.nvidia.com/en-us/agreements/enterprise-software/isaac-sim-additional-software-and-materials-license/),
  add `--accept-nvidia-eula` to one run; the scripts store the acceptance in
  `${XDG_CONFIG_HOME:-~/.config}/rby1-sim/consent.toml` (delete its `nvidia_isaac_sim_eula_accepted` lines to
  withdraw it). Without it they exit 3 and name the license. `ACCEPT_EULA` in your environment is not taken as
  consent. Automation with a throw-away home directory passes `--accept-nvidia-eula` on every run.
- **NVIDIA's anonymous usage data collection is off** unless you add `--privacy-consent` to a run. It is never
  stored. `PRIVACY_CONSENT` in your environment is not taken as consent
  ([migration_p3.md](migration_p3.md#nvidia-usage-data)).
- **Preflight before anything is created.** The scripts exit 3 when a host port the containers would bind is in
  use, naming the process when `ss` can see it, and when a container named `CONTAINER_NAME` (default
  `rby1-sim-isaac`) exists. `v0.12.0-isaac6.2.0` stopped any container of that name. The ports checked:
  - `run.sh`: the command port with `--udp` (`5006/udp` by default) and, with the gripper bridge, the gripper
    command port (`5007/udp` by default).
  - `run_sdk.sh`: `50051/tcp` and `5005/udp` for Core, then, through `run.sh`, `5006/udp` and, with the gripper
    bridge, the gripper command port.
  - A port that only `PROFILE` sets is not known to the scripts: when `PROFILE` is given and no flag or
    environment variable names the port, `run.sh` skips that port and prints a `NOTE`. A port in use is then
    found only when the simulator binds it at start: it stops with the socket error (`Address already in use`)
    and a traceback, not with exit 3. `run_sdk.sh` always passes `--cmd-port 5006`, so that port is checked.
- **Readiness.** `run_sdk.sh` starts `app_main isaac` once the simulator prints its `waiting for rby1 core` line,
  instead of once any socket on host port 5006 appeared. No line within `READY_TIMEOUT` (default 300 s, counted
  from the container start, so a first pull is not counted) exits 5. While a first start still compiles GPU code
  and makes progress, the script waits longer, at most 1500 s.
- **Exit codes.** `run_sdk.sh` exits with the code of the side that ended the session, the simulator or
  `app_main`, and stops the other. `run.sh` exits with the simulator's code, recovered from inside the container
  (the published images report every failure as 1). `docker run` failing to create the container (its code 125,
  for example without the NVIDIA runtime) and a failed pull exit 3. Ctrl-C or `kill` removes the containers of the
  launch, also during a pull, and exits 130 or 143. `run_sdk.sh` stops only the container it started.
- An image that is not on the host is pulled before the container is created.
- The scripts still run under bash 3.2 (macOS `/bin/bash`).

## 8. Isolated runs

The launch scripts keep host networking, so two simulators on one host collide on the ports above, and the
preflight refuses the second. This release has no opt-in bridge-network mode in the scripts. For an isolated
run, for example in CI, the developer harness [tools/golden/harness.sh](../tools/golden/harness.sh) runs an
image and its Core in one container on a private bridge network and publishes only gRPC on `127.0.0.1`
([tools/golden/harness.md](../tools/golden/harness.md)). It runs the `v0.12.0-isaac6.2.0` sources by default;
`P0_SRC_DIR` selects other sources, such as a snapshot of this checkout. Sessions with their own ports come with
the `rby1-sim` command in a later release.

## Deprecations

[deprecations.md](deprecations.md) lists every deprecated item, its replacement and the release that removes it.
Deprecated items keep working for at least one more release and 90 days ([RELEASING.md](RELEASING.md#deprecation)).

## Going back

Check out the previous repository tag; it works with the same images:

```bash
git checkout v0.12.0-isaac6.2.0
./docker/run_sdk.sh --image 0.12.0-a_v1.2-isaac6.2.0
```

The scripts of that tag accept the NVIDIA license and the usage data collection for you (section 7).

[ROLLBACK.md](ROLLBACK.md) has the full procedure.
