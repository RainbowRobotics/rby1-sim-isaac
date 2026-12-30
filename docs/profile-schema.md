# Typed profile schema

Status: draft (S0.08), 2026-12-17. Normative once merged to dev.

A profile is a TOML file that holds the settings of one simulator run: robot,
engine, plant–Core link, Core, gripper, diagnostics, joint protection and
control JSON overrides. It replaces the scattered `RBY1_*` environment
variables and wrapper flags with one typed, strictly checked file.

- Contract: typed profile `rby1.sim.profile`, version 1.1 (1.1 added `core.sdk_host`), owned by this
  repository ([contract index](decisions.md#contract-index)).
- Machine-readable schema: [`schemas/profile.schema.json`](schemas/profile.schema.json)
  (JSON Schema 2020-12).
- Fixtures: [`schemas/fixtures/`](schemas/fixtures/).
- Tasks: S0.08 (this design), P1.06 (first implementation), P3.08 (`rby1-sim`
  CLI), P3.13 (wrapper mapping).

## Design rules

1. **Designed in its P3 shape now.** The keys are the ones the P3 `rby1-sim`
   CLI needs. P1 implements a subset, and the remaining keys are reserved with
   their final meaning (see [Availability](#availability)). This way the public
   format breaks at most once, at P1, instead of again at P3.
2. **Strict.** Unknown keys are errors at every level. So are wrong types and
   unknown enum values. Nothing is ignored or silently replaced by a default.
3. **Public settings only.** The profile has no servo section and no
   protection thresholds. The servo is configured in the Core image's control
   JSON; the old servo environment variables are errors since P3.03
   ([Servo selection](#servo-selection-removed-in-p303)).
   Protection is on/off only ([DEC-33](decisions.md#servo-observation-and-protection)).
   A profile is therefore safe to share.
4. **Minimal.** Adding a key later is a minor version. Removing one needs a
   major version ([DEC-20](decisions.md#contract-version-policy)). So 1.0
   leaves out settings that only describe how a container is launched, and
   developer overrides.

## File format and location

- TOML 1.0, UTF-8. Validation works on the TOML document converted to the
  equivalent JSON value.
- `--profile PATH` selects the file. (S0 proposal) A bare name with no `/` and
  no `.toml` suffix resolves to
  `${XDG_CONFIG_HOME:-$HOME/.config}/rby1-sim/profiles/<name>.toml`
  (the user config directory in [install paths](decisions.md#install-paths)).
- No profile is loaded automatically. Without `--profile`, every key has its
  default value.
- (S0 proposal) Relative paths inside a profile (`gripper.dir`) resolve
  against the directory of the profile file. A leading `~` is expanded.
- Editors that support a `#:schema` comment (for example Taplo) can validate
  while you type. The fixtures show the form.

## Precedence

Lowest to highest (P1.06):

1. Built-in defaults (the tables below).
2. The profile.
3. Legacy environment variables. Each one prints a single deprecation line that
   names its profile key and the release that removes it ([DEC-16](decisions.md#process-release-and-versioning)).
4. Command-line flags.

(S0 proposal) Control JSON settings merge in this order, each layer as an
RFC 7386 merge patch over the previous one:

1. The control JSON in the Core image (`<exe_dir>/sim/control/`).
2. Profile `[control_override]`, then profile `[protection]`.
3. `PROTECTION` from the wrappers (P3.13).
4. Each `--control-override` flag, in command-line order.
5. `--no-protection`.

Combining `--no-protection` with a `--control-override` that sets
`protection.enabled = true` is a usage error (exit 2).

## Keys

Every key is optional except `schema_version`. "Needs" refers to
[Availability](#availability).

### Top level

| Key | Type | Default | Meaning |
|---|---|---|---|
| `schema_version` | string | required | `"1.0"` or `"1.1"`; a file that sets a key 1.1 added must say `"1.1"` (exit 3 otherwise), so that an older release says it is too old instead of calling the key unknown. Checked before anything else ([Versioning](#versioning)). |

### `[robot]`

| Key | Type | Default | Needs | Meaning |
|---|---|---|---|---|
| `model` | `"a"`, `"m"`, `"ub"` | see below | P1 | Robot model. |
| `version` | `"1.0"`, `"1.1"`, `"1.2"`, `"1.3"` | see below | P1 | Hardware version, as a string. Requires `model`. |

- Default: with an image of P1 or earlier, the model and version the image was
  built for. With `rby1-sim run` (P3), the default entry of `release.toml`.
  (S0 proposal)
- A robot that differs from the image exits 4 (P1.05).
- Whether a (model, version, engine) combination is supported comes from the
  registry (P1.05) and the support matrix ([DEC-58](decisions.md#engines-images-and-platforms)),
  not from this schema. An unsupported combination exits 4.

### `[engine]`

| Key | Type | Default | Needs | Meaning |
|---|---|---|---|---|
| `name` | `"isaac"`, `"mujoco"`, `"core_mujoco"` | `"isaac"` | P1 (`isaac`), P4 (others, S0 proposal; `rby1-sim run` honours `mujoco` since P4.05, `core_mujoco` not yet) | Plant host: Isaac Sim, the Python MuJoCo plant, or the MuJoCo built into Core. (S0 proposal: value names) |
| `physics_device` | `"gpu"`, `"cpu"` | `"gpu"` | P1 | USD readback of the physics state: `"cpu"` keeps it, `"gpu"` turns it off. Isaac only. The PhysX dynamics run on the CPU with both values, and the physics is the same bit for bit ([DEC-23](decisions.md#engines-images-and-platforms), [P5.09](acceptance/p5.09.md#finding-1-gpu-does-not-reach-physx)); the simulator prints the device its scene uses. The default changes to `"cpu"` in rby1-sim 2.0.0; until then `"gpu"`, also as the default, prints a `FutureWarning` ([deprecations](deprecations.md#announced-breaking-changes)). |
| `headless` | bool | `false` | P1 | No GUI windows. Rendering is off unless `render_hz` asks for it. |
| `render_hz` | number, 0–500 | 30 with GUI, 0 headless | P1 | Render rate. 0 never renders. (S0 proposal: upper bound = physics rate) |
| `realtime` | bool | `true` (P1 standalone runs had `false`; standalone mode was removed in P3.04) | P1 | Pace physics steps to wall-clock time. |
| `kit_args` | array of strings | `[]` | P1 | Extra arguments passed unchanged to the Isaac Sim application. Isaac only. Needed because unknown command-line flags are errors (P1.06). |

`physics_device` and `kit_args` are rejected when `name` is `mujoco` or
`core_mujoco`.

On a non-Linux host, `rby1-sim run` forces `engine.headless = true` and prints
a notice (P3.08).

### `[link]`

The real-time UDP link between the plant and Core. The SDK real-time packet
format does not change.

| Key | Type | Default | Needs | Meaning |
|---|---|---|---|---|
| `state_port` | port | 5005 | P1 | Core receives state on this port (plant → Core). |
| `cmd_port` | port | 5006 | P1 | The plant receives commands on this port (Core → plant). |
| `inline_recv` | bool | `true` | P1 | Read commands in the simulation thread, not in a receive thread. |
| `plant_protocol` | `"auto"`, `"legacy"`, `"torque"` | `"auto"` | P3 | `torque`: the plant speaks plant protocol v1 and Core runs the servo; this needs a Core image with plant protocol v1 (P2 or later). Until Core answers, the plant sends only HELLO and prints why it waits; an older Core never answers. `auto` means `torque` since P3.03, which removed the legacy link and the servo from the plant: `legacy` exits 4 in the plant (roll back to a repository tag before the torque plant, [ROLLBACK.md](ROLLBACK.md)). In a session it is also passed to Core as `--plant-protocol` ([DEC-05](decisions.md#runtime-contracts)). |
| `core_restart_ok` | bool | `true` | P3 | Torque mode: when Core is lost, hold physics and wait for a new handshake with the next epoch (P3.01, [DEC-06](decisions.md#runtime-contracts)). `false` exits 5 instead. The legacy link always exits 5 (P1.07). |

In a P3 session, Core and the plant share a container network namespace, so
these ports never reach the host ([port allocation](decisions.md#port-allocation)).
Outside a container they are host ports.

### `[core]`

| Key | Type | Default | Needs | Meaning |
|---|---|---|---|---|
| `sdk_port` | port | 50051 | P3 | Host port of the SDK gRPC endpoint, published on `sdk_host`. If it is taken, startup fails and suggests another port ([DEC-09](decisions.md#runtime-contracts)). Keep 50051 for ROS 2, which recognizes the simulator by this address. |
| `sdk_host` (1.1) | IPv4 or IPv6 literal, no brackets | `"127.0.0.1"` | P3 | Address of the host the SDK port is published on. The default is reachable from this host only. gRPC has no authentication: whoever reaches another address can command the simulator ([cli.md](cli.md#a-client-on-another-pc), [DEC-87](decisions.md#runtime-contracts)). Link-local, IPv4-mapped, multicast and broadcast addresses exit 3. Only the SDK port follows it. |
| `grpc_address` | string `host:port` (IPv6 in brackets) | `"127.0.0.1:50051"` | P1 | Where the plant reaches Core's SDK gRPC server, seen from the plant (inside its container). A simulator reset uses it to disable Core's control manager and power off (P1.08). Not `sdk_port`, which is the host side. |
| `reset_settle_s` | number, 0–60 s | 0.5 | P1 | Wait after a Core reset before physics resumes (P1.08). (S0 proposal: upper bound) |
| `allow_shared_host` | bool | `false` | P1 | Let a reset power off a Core the plant cannot show is its own. See [Reset and Core ownership](#reset-and-core-ownership). |

#### Reset and Core ownership

A simulator reset (Backspace, or the marker file `/tmp/rby1-sim/reset` in
headless runs) first resets Core over `grpc_address`: cancel a running
command, disable the control manager once no command runs, power off, wait
`reset_settle_s`. With host networking the Core that
answers may be another session's, so the plant sends these calls only to a
Core it can show is its own (P1.08):

1. **Address.** `grpc_address` is a loopback address, the plant runs in a
   container, and every socket listening on that port belongs to a process
   of the plant's own container (the image starts Core there with
   `docker exec`). Another container's or the host's Core is not visible in
   the container's PID namespace, so it fails this check, also with
   `--network=host`. The plant does not even connect to it.
2. **Identity.** Core's `get_robot_info()` reports the model, version and
   DoF of the simulated robot.

If a check fails, or no Core answers within 2 s, the plant prints a warning,
leaves Core as it is and still resets its own world. `allow_shared_host =
true` skips check 1 (never check 2), for a Core the plant cannot see by
design: another container or another machine. Outside a container, or in one
started with `--pid host`, check 1 cannot tell two sessions apart: it fails
outside a container and cannot detect `--pid host`.

### `[gripper]`

| Key | Type | Default | Needs | Meaning |
|---|---|---|---|---|
| `enabled` | bool | `false` | P1 | Load a gripper. |
| `name` | string | `"rb_gripper"` | P1 | A bundled gripper, an installed `rby1_sim.devices` entry point, or a folder under `dir`. (S0 proposal) Letters, digits, `_`, `.`, `-`, starting with a letter or digit; at most 64 characters. |
| `bridge` | bool | `true` | P1 | Serve gripper commands from the SDK (`SimDynamixelBus`). Applies only when `enabled`. (S0 proposal: `true` is the `docker/run.sh` default today, so direct entry-point runs change.) |
| `cmd_port` | port | P1: 5007. P3: allocated per session | P1 | Host UDP port for gripper commands. A value pins the port. |
| `state_port` | port | P1: 5008. P3: allocated per session | P1 | Host UDP port for gripper state. |
| `dir` | path | none | P3.12b | Extra directory with user gripper folders (old `assets/gripper/<name>/` layout). |

P3 sessions allocate gripper ports as 55007/55008, then +10 per session
([port allocation](decisions.md#port-allocation)). The P3 plant sends gripper
state back to the sender of the request (P3.12), so the profile has no state
host key.

### `[debug]`

| Key | Type | Default | Needs | Meaning |
|---|---|---|---|---|
| `timing_log` | bool | `false` | P1 | Print the time per lockstep step by part every 500 steps. |

### `[protection]`

Simulated joint protection ([DEC-31](decisions.md#servo-observation-and-protection)
to [DEC-33](decisions.md#servo-observation-and-protection), [DEC-50](decisions.md#servo-observation-and-protection)).
The profile switches it on or off. It never carries thresholds or timings:
those are compiled into Core and are not public.

| Key | Type | Default | Needs | Meaning |
|---|---|---|---|---|
| `enabled` | bool | `true` | P3, Core | Master switch. `false` turns protection off on every joint. |
| `joints` | table of joint name → bool | `{}` | P3, Core | Per-joint on/off. Joints not listed keep their default. |

Example:

```toml
[protection]
enabled = true

[protection.joints]
right_arm_6 = false
left_arm_6 = false
```

Rules:

- A joint is protected when `enabled` is `true` and its entry in `joints`
  (or its default) is `true`. With `enabled = false`, no entry can switch a
  joint back on.
- Defaults per joint come from Core: on for every joint except Dynamixel heads
  ([DEC-32](decisions.md#servo-observation-and-protection)). Wheels are on but
  have no trip conditions ([DEC-50](decisions.md#servo-observation-and-protection)).
- Joint names use the robot's real names (`torso_1`, `right_arm_6`,
  `wheel_fr`). The schema lists the names of all supported models. A name that
  the selected robot does not have exits 3.
- `true` for a joint that has no protection (a Dynamixel head) exits 3.
- The control JSON (P2.07, schema `rby1.sim.control.v1`) keeps only the
  master switch under `protection` and the per-joint switch under each joint,
  so the profile maps onto it as `enabled` → `protection.enabled` and
  `joints.<joint>` → `joints.<joint>.protection.enabled`.
- Recovery after a trip is the same as on the robot: PowerOff → PowerOn →
  ServoOn → ResetFault (DEC-31).

### `[control_override]`

A merge patch (RFC 7386) over the image's control JSON, written as TOML
tables. Example (P3.16 runs its comparisons this way):

```toml
[control_override.observation]
current = "ideal"
```

- Only keys that the control JSON schema marks public are allowed
  ([DEC-40](decisions.md#servo-observation-and-protection)). The content is
  validated against the control JSON schema vendored from the Core image
  (P3.05). Unknown or non-public keys exit 3.
- `protection` is not allowed here. Use `[protection]`, so each setting has
  one spelling in a profile.
- TOML has no null, so a profile cannot delete control JSON keys.
- The public control JSON has no threshold keys (DEC-33), so overrides cannot
  set thresholds either.

## Availability

The schema describes the final format of its version. A release may not implement every
key yet, and some keys need a newer Core image. (S0 proposal) Two rules decide:

1. **Release.** A key or value that this `rby1_sim` release does not implement
   yet is accepted only at its default value. Any other value exits 4, and the
   message names the first release that supports it.
2. **Core.** `[protection]` and `[control_override]` need a Core image with
   control JSON and plant protocol v1 (P2). With an older Core (0.12.0 or
   earlier), either of them present exits 4 and names the minimum Core image.
   An old Core has no protection to switch and no control JSON to patch.
   `link.plant_protocol = "torque"` cannot be checked before Core answers: the
   plant waits for an ACK and prints that an older Core never sends one
   ([plant protocol](../src/rby1_sim/vendor/plant_protocol/PLANT_PROTOCOL.md)).

| Needs | Meaning |
|---|---|
| P1 | First release with profile support (P1.06) |
| P3 | Torque plant, `rby1-sim` CLI and sessions (P3.01, P3.08, P3.09) |
| P3.12b | User gripper directories |
| P4 | Python MuJoCo plant and the Core MuJoCo engine through the CLI |
| Core | Core image with control JSON and plant protocol v1 (P2 rc or later) |

## Validation and errors

(S0 proposal) A reader checks in this order and reports every error of a step,
not only the first. Exit codes follow [DEC-08](decisions.md#exit-codes).

| Step | Check | Exit |
|---|---|---|
| 1 | TOML parse | 3 |
| 2 | `schema_version` present | 3 |
| 2 | Major ≠ 1, or minor newer than the reader | 4 |
| 3 | JSON Schema (unknown keys, types, enums, ranges) | 3 |
| 4 | Rules the schema cannot express (below) | 3 |
| 5 | Legacy environment values | 3 |
| 6 | Command-line flags | 2 |
| 7 | Availability (release, Core) | 4 |
| 8 | Robot vs image, (model, version, engine) support | 4 |
| 9 | `[control_override]` against the vendored control JSON schema | 3 |

Rules outside the schema (step 4):

- Ports are TOML integers. `5005.0` is rejected.
- `nan` and infinite floats are rejected.
- `link.state_port` ≠ `link.cmd_port`, and `gripper.cmd_port` ≠
  `gripper.state_port`.
- Joint names in `protection.joints` exist on the selected robot, and `true`
  is set only on joints that have protection.

(S0 proposal) Messages name the file, the dotted key and the reason, and
suggest a close key name when there is one:

```text
profile.toml: engine.physics_devcie: unknown key (did you mean "physics_device"?)
```

(S0 proposal) The host install of `rby1-sim` uses only the standard library
and `tomli` (Python 3.10 has no `tomllib`), so the runtime validator is hand-written. The JSON Schema
is the contract for CI and editors. CI validates the fixtures against the
schema, and a test checks that the runtime validator gives the same verdict on
every fixture.

## Legacy environment variables

Each variable below maps to a profile key and prints one deprecation line
(precedence step 3), unless its row says otherwise. (S0 proposal) Boolean
variables accept `0`, `1`, `true` and `false`, case-insensitive. An empty value
counts as unset. Any other value exits 3.
This is a P1 behaviour change: `RBY1_REALTIME`, `RBY1_TIMING_LOG`,
`RBY1_UDP_INLINE_RECV`, `HEADLESS` and `SIM_GRIPPER` used to accept any value, and
an invalid or negative `RBY1_GRPC_RESET_SETTLE_SECONDS` used to fall back to 0.5
or 0 ([DEC-64](decisions.md#process-release-and-versioning)).

| Variable | Profile key | Notes |
|---|---|---|
| `HEADLESS` (wrappers) | `engine.headless` | |
| `RBY1_PHYSICS_DEVICE` | `engine.physics_device` | |
| `RBY1_REALTIME` | `engine.realtime` | |
| `RBY1_UDP_INLINE_RECV` | `link.inline_recv` | |
| `RBY1_TIMING_LOG` | `debug.timing_log` | |
| `RBY1_GRPC_RESET_SETTLE_SECONDS` | `core.reset_settle_s` | |
| `RBY1_SIM_GRIPPER_CMD_PORT` | `gripper.cmd_port` | |
| `RBY1_SIM_GRIPPER_STATE_PORT` | `gripper.state_port` | |
| `RBY1_SIM_GRIPPER_HOST` | none | Since P3.12 the plant replies to the sender. The wrappers exit 3 for another host than this one. |
| `GRIPPER_NAME` (wrappers) | `gripper.name`, and `gripper.enabled = true` | |
| `SIM_GRIPPER` (wrappers) | `gripper.bridge` | |
| `PROTECTION` (wrappers, P3.13) | `protection.enabled` | `0` turns protection off. |
| `PROFILE` (wrappers) | `--profile` | |

Not profile keys (S0 proposal):

- `ROBOT_MODEL_NAME`, `ROBOT_MODEL_VERSION`: set by the image. The reader
  compares them with `[robot]` (P1.05).
- `RBY1_USD_PATH`: developer override of the robot USD file, unchanged.
- `IMAGE_NAME` / `--image`, `IMAGE_CHECK`, `CONTAINER_NAME`, `CPUSET`,
  `ISAAC_HOST_DIR`, `CACHE_CHOWN`, `DOCKER_TTY`, `RBY1_ISAAC_DIR`: they
  describe how the container is launched, not the simulation.
- NVIDIA EULA consent: stored once in the user config by
  `--accept-nvidia-eula` ([DEC-45](decisions.md#licensing-and-publishing)).

### Servo selection (removed in P3.03)

The profile has no `[servo_legacy]` section, and writing one is an unknown-key
error. Up to P3.02 these environment variables selected the plant's Python
servo, as in 4bb8828. P3.03 removed that servo (rby1 core runs it), and setting
any of them now exits 3 before Isaac Sim starts. The message names the control
JSON key that replaces the variable; an empty value counts as unset. Where one
override carries the old meaning, the message gives a `--control-override`
example. For the old defaults (`RBY1_SERVO_PROFILE=delayed`,
`RBY1_FF_DELAY=fitted`) it says that no override is needed: the control JSON
installed with rby1 core already describes that servo. The per-joint values
(`no_delay`, `equal`, `measured`) applied to every joint, so the message says
which key to set for each joint; the `no_delay` example shows `right_arm_6`
only.

| Variable (removed) | Control JSON key |
|---|---|
| `RBY1_SERVO_PROFILE` | `joints.<joint>.servo.command_delay_ticks`, `feedforward_delay_ticks` (0 for `no_delay`) |
| `RBY1_FF_DELAY` | `joints.<joint>.servo.feedforward_delay_ticks` |
| `RBY1_PD_VELOCITY_WINDOW` | `pd_velocity_window` |
| `RBY1_FRICTION_MODEL` | `friction.model`; `physx` was `engine` ([friction enum](decisions.md#friction-model)) |
| `RBY1_FRICTION_VELOCITY_EPS` | `friction.velocity_eps` |

- `--print-config` no longer reports them; with one set it exits 3 too.
- The frozen v1 servo used by the golden regression (P1.13) is
  `tools/golden/reference_servo.py`, outside the package.

## Command-line flags

The same flags work on the P1 entry point and on `rby1-sim run` where the key
is available. (S0 proposal) For each boolean pair, the last flag wins, except
`--no-sim-gripper`, which wins over `--sim-gripper` in any order, as in
4bb8828.

| Key | Flag |
|---|---|
| `robot.model`, `robot.version` | `--model <model>[_v<version>]`, for example `a`, `m_v1.3`, `a_v1.2`. (S0 proposal: extends the existing `a`, `m`, `m_v1.3` form, which keeps working) |
| `engine.name` | `--engine` |
| `engine.physics_device` | `--physics-device` |
| `engine.headless` | `--headless`, `--no-headless` |
| `engine.render_hz` | `--render-hz` |
| `engine.realtime` | `--realtime`, `--no-realtime` |
| `engine.kit_args` | `--kit-args '<args>'` (one string, split with shell rules; the next argument is always its value, also when it starts with `--`, for example `--kit-args --no-window`) |
| `link.state_port`, `link.cmd_port` | `--state-port`, `--cmd-port` |
| `link.plant_protocol` | `--plant-protocol` |
| `link.core_restart_ok` | `--core-restart-ok`, `--no-core-restart-ok` |
| `core.sdk_port` | `--sdk-port` |
| `core.sdk_host` | `--sdk-host` |
| `gripper.enabled` | `--gripper`, `--no-gripper` |
| `gripper.name` | `--gripper-name` |
| `gripper.bridge` | `--sim-gripper`, `--no-sim-gripper` |
| `gripper.cmd_port`, `gripper.state_port` | `--gripper-cmd-port`, `--gripper-state-port` |
| `gripper.dir` | `--gripper-dir` |
| `protection.enabled = false` | `--no-protection` |
| `[control_override]` | `--control-override '<json>'`, repeatable |

- (S0 proposal) `link.inline_recv`, `core.reset_settle_s`, `debug.timing_log`
  and `protection.joints` have no flag. Set them in a profile.
- `core.grpc_address` and `core.allow_shared_host` (P1.08) have no flag
  either: letting a reset power off a Core is a deliberate profile setting.
- Flags that are not profile keys: `--profile`, `--print-config`, and on the
  P1 entry point `--udp` (removed with standalone mode, [DEC-22](decisions.md#runtime-contracts)),
  `--state-ip` (P1 host mode only) and `--gripper-state-ip` (accepted in P1,
  like `RBY1_SIM_GRIPPER_HOST`; from P3.12 the plant replies to the sender and
  the flag exits 2).
- Flags of the plant entry point for a plant outside the engine image (P5.07,
  experimental, [isaac-pip.md](isaac-pip.md#the-plants-host-options)):
  `--cmd-bind`, `--core-dir` and `--run-dir`. They are not profile keys, and
  `rby1-sim run` does not take them.
- Unknown flags and invalid flag values exit 2 (P1.06). An invalid
  `--control-override` exits 3 (DEC-08). Unlike `[control_override]`,
  `--control-override` may set keys that are not public, as Core's own
  `--control-override` does (system-identification overrides, P6.03).

## `--print-config`

`--print-config` resolves defaults, profile, environment and flags, prints the
result as TOML on stdout and exits 0 without starting anything. Errors use the
exit codes above.

(S0 proposal)

- The output is itself a valid profile. Run with `--profile` on it, it
  reproduces the same settings.
- Each value carries a comment with its source: `# default`, `# profile`,
  `# env RBY1_REALTIME` or `# cli --headless`.
- Keys that this release or Core cannot honour are left out, so the output
  passes the [availability](#availability) rules.
- A key whose value is a derived default (`engine.render_hz`, `engine.realtime`,
  and `[robot]` taken from the image) is written as a comment with its rule,
  for example `# render_hz = 30.0  # default: 30 with the GUI, 0 headless`.
  As a value it would stop following the rule when the output is reused: a
  later headless run would render at 30 Hz, and a later `--udp` run would not
  pace to real time. Set explicitly, these keys are written as values.

## Examples

Smallest profile: every key keeps its default
([`valid_minimal.toml`](schemas/fixtures/valid_minimal.toml)).

```toml
schema_version = "1.0"
```

A headless Model A v1.2 run with a gripper on a second SDK port, with
protection off on both wrists:

```toml
schema_version = "1.0"

[robot]
model = "a"
version = "1.2"

[engine]
headless = true

[core]
sdk_port = 50681

[gripper]
enabled = true

[protection.joints]
right_arm_6 = false
left_arm_6 = false
```

[`valid_full.toml`](schemas/fixtures/valid_full.toml) sets every key once.

## Schema and fixtures

| File | Expected result |
|---|---|
| [`schemas/profile.schema.json`](schemas/profile.schema.json) | Schema, JSON Schema 2020-12 |
| [`schemas/fixtures/valid_minimal.toml`](schemas/fixtures/valid_minimal.toml) | Valid |
| [`schemas/fixtures/valid_full.toml`](schemas/fixtures/valid_full.toml) | Valid (every key set) |
| [`schemas/fixtures/invalid_unknown_key.toml`](schemas/fixtures/invalid_unknown_key.toml) | Invalid: misspelled key in `[engine]` |
| [`schemas/fixtures/invalid_protection_number.toml`](schemas/fixtures/invalid_protection_number.toml) | Invalid: number instead of on/off in `[protection.joints]` |

To check a profile by hand (Python 3.11 or later with `jsonschema` 4.x):

```bash
python3 -c 'import json, sys, tomllib; from jsonschema import Draft202012Validator as V; V(json.load(open(sys.argv[1]))).validate(tomllib.load(open(sys.argv[2], "rb")))' \
    docs/schemas/profile.schema.json my_profile.toml
```

No output means the profile is valid against the schema. The rules outside
the schema and the availability rules are checked only by the reader.

## Implementation status (P1.06)

The first reader is `rby1_sim.config` (`schema.py` validator and availability, `legacy_env.py`,
`flags.py`, `profile.py` resolver and `--print-config`). It runs in `src/simulation.py` before
Isaac Sim starts.

- Implemented: steps 1 to 8 of [Validation and errors](#validation-and-errors), every flag of the
  table, `--print-config`, bare profile names. The port pairs of step 4 are checked on the document
  (both ports set in the profile) and again on the merged values of all layers.
  `schema_version` must be spelled as the schema's enum lists it (`"1.0"`, not `"1.00"`).
- The servo variables exit 3 with their control JSON key (Servo selection, P3.03).
- Step 9 (P3.05) is implemented: the resolver turns profile `[control_override]` and `[protection]`,
  `--control-override` and `--no-protection` into control JSON merge patches in precedence order
  (`ResolvedConfig.control_overrides`) and checks each against the control JSON schema (the image's, else the
  vendored snapshot; [control-json.md](control-json.md)). In this release step 7 still exits 4 for these keys, so
  step 9 only runs once the torque plant honours them (P3.02, P3.08). `--control-override` is parsed by Core's
  strict JSON rules (duplicate keys and `NaN` exit 3).
- The robot-specific checks of `[protection.joints]` (step 4) are not made: `[protection]` exits 4
  at step 7 in this release. Joint names are checked against the union in the schema.
- The wrapper variables (`HEADLESS`, `GRIPPER_NAME`, `SIM_GRIPPER`, `PROTECTION`, `PROFILE`) are
  read by `docker/run.sh` and `docker/run_sdk.sh`, which turn them into flags of `rby1-sim run` (P3.13,
  [migration_p3.md](migration_p3.md#environment-variables)). They print no line of their own: the scripts
  themselves are deprecated, and their warning names the command that replaces the whole start.
- Messages for keys of later releases name the plan stage that brings them (P3, P3.12b, P4, P2
  Core image); release numbers replace them once those releases are numbered.
- An invalid flag exits 2 before the profile is read, because the profile path is itself a flag.
- Isaac Sim 6.2's `SimulationApp` forwards every argument in `sys.argv` to Kit. The entry point
  hides its own flags while `SimulationApp` starts, so Kit gets exactly `engine.kit_args`
  (`extra_args`), and after them, without the usage data opt-in, one argument that keeps the data off (DEC-88). At 4bb8828 Kit got every simulator flag (`--udp`, `--headless`,
  `--physics-device cpu`, ...) this way, also when nothing was meant for Kit. This is a change of
  what Kit receives on every run, outside the offline 4bb8828 comparison (which replaces
  `SimulationApp`). A strict-start replay of a 4bb8828 master (Model A v1.2, CPU, gripper) and of
  a package-layout master (Model M v1.3, GPU) into this entry point gave 1000 of 1000 states, and
  every gripper target, byte-identical to the masters (P0 harness, 0.12.0 Isaac Sim 6.2 images).

## Implementation status (P3.08)

`rby1-sim run` ([cli.md](cli.md)) uses the same reader with a wider availability: it honours the P3 key
`core.sdk_port`, and the Core keys (`[protection]`, `[control_override]`) when the started image's Core labels name
a control JSON (`control.sha256`), or, for an image without Core labels, when the Core that `release.toml` pins is
newer than 0.12.0 ([cli.md](cli.md)). The resolver keeps the control JSON layers in merge order (profile
`[control_override]`, profile `[protection]` in the control JSON shape above, each `--control-override`,
`--no-protection`) and checks them at step 9; the plant merges them over the image's control JSON (P3.05).
The wrappers' `PROTECTION` is the first `--control-override` of the command line (P3.13). The image entry point honours the P1 keys, which include
`link.plant_protocol` and `link.core_restart_ok` since P3.01, and the Core keys when the Core installed beside it
names a control JSON in its `build_info.json` (the layers `rby1-sim run` passes as `--control-override`).

## Versioning

[DEC-20](decisions.md#contract-version-policy) applies.

- Adding an optional key or an enum value is a minor version (1.1). A reader
  that is older than the document's minor refuses it with exit 4 and names the
  minimum release.
- Removing or renaming a key, or changing a meaning, unit or default, is a
  major version.
- (S0 proposal) `profile.schema.json` always describes the newest minor of
  major 1, and `schema_version` lists every accepted minor.
- Changes go through [How to change a decision](decisions.md#how-to-change-a-decision),
  in the same change as the schema, fixtures and code.
