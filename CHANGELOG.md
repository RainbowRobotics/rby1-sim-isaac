# Changelog

All notable changes to this repository are recorded here. The format follows
[Keep a Changelog 1.1.0](https://keepachangelog.com/en/1.1.0/), with an extra `Compatibility` section per release,
and the `rby1_sim` package follows [Semantic Versioning](https://semver.org/) ([docs/RELEASING.md](docs/RELEASING.md)).
Task IDs (`P1.07`) and decision IDs (`DEC-08`) refer to the [decision register](docs/decisions.md).

## [Unreleased]

Phases P1 and P3 of the simulator redesign. The joint servo runs in rby1 core, the simulator applies its torques, and
one command, `rby1-sim`, starts, checks and stops both in one container on a network of its own.
[docs/migration_p3.md](docs/migration_p3.md) says what to do when you come from the launch scripts of
`v0.12.0-isaac6.2.0`; [docs/migration_p1.md](docs/migration_p1.md) explains the changes of the exit codes, the profile
and the Python package.

### Changed

Behaviour changes (DEC-64):

- **`docker/run.sh` and `docker/run_sdk.sh` start `rby1-sim run`** (P3.13) and are deprecated. They keep their flags
  and environment variables, print the `rby1-sim` command line they become, and exit with its code; `--help` lists the
  mapping, and `docs/migration_p3.md` explains it. New for them: every flag of `rby1-sim run`, and `PROTECTION=0`.
  What a session does differently from the scripts of `v0.12.0-isaac6.2.0`:
  - No host networking: the SDK port is published on `127.0.0.1` unless `--sdk-host` says otherwise, and UDP
    5005/5006 stay in the container.
  - `run.sh` without `--udp`, the former standalone mode, starts rby1 core too and plays
    `examples/demo_trajectory.py` once the session is ready. `run.sh --udp` starts rby1 core as well.
  - No checkout is mounted: the engine image holds the simulator. `RBY1_ISAAC_DIR` of another checkout and another
    `APP_MAIN_IN_CONTAINER` exit 3.
  - Images of earlier releases, which hold rby1 core only, exit 4 with the repository tag whose scripts start them,
    also with `IMAGE_CHECK=0`.
  - The caches are Docker volumes, so nothing needs `sudo`, an ACL or `xhost`; `ISAAC_HOST_DIR` and `CACHE_CHOWN` have
    no effect.
  - A port or a container name in use exits 3, where `run_sdk.sh` stopped any container named `rby1-sim-isaac`.
  - They need Python 3.11 or newer on the host, or 3.10 with `tomli`.
- **The simulator holds physics until Core answers** (P1.07, DEC-07). It steps once, sends state 0 and waits;
  it resends the unchanged state (first after 20 ms, then at most every 0.32 s) and prints a `waiting for rby1
  core` line every 5 s. It used to run on its own until Core started. Physics never steps without a new command.
- **A lost Core ends the run with exit 5** (P1.07): 10 s without a command, or 300 s without the first one. The
  limits count only while the simulator waits, so a paused GUI never times out. The simulator used to wait
  forever. A command for another joint count exits 4.
- **One set of exit codes** in every entry point (DEC-08): 2 usage, 3 environment or configuration, 4 version,
  model or protocol mismatch, 5 peer lost, 70 internal error. Most failures used to exit 1, and an error inside
  the simulation loop exited 0 under Isaac Sim 6.2. Engine images keep the
  simulator's code, where the earlier images reported every failure as 1.
- **Unknown and abbreviated flags exit 2** (P1.06). Isaac Sim (Kit) arguments go through `--kit-args`; Kit no
  longer receives the simulator's own flags.
- **Invalid environment values exit 3** (P1.06, P1.09) instead of being read loosely or replaced by a default:
  `RBY1_REALTIME=FALSE` turned real-time pacing on, `RBY1_TIMING_LOG=false` turned the log on,
  `RBY1_PHYSICS_DEVICE=GPU` gave a mixed setup, a misspelled `RBY1_FRICTION_MODEL` turned joint friction off, a
  misspelled `RBY1_FF_DELAY` used `fitted`, `HEADLESS=true` meant off, `SIM_GRIPPER=false` kept the gripper
  bridge on and `IMAGE_CHECK=false` kept the image check on.
- **`--model` must name the image's model** (P1.05): another model exits 4 before Isaac Sim starts, and so does an
  image built for a model this checkout does not simulate (it used to fall back to the unversioned model).
- **The simulator reset acts only on its own Core** (P1.08): a loopback Core served from the simulator's
  container that reports the simulated model, version and DoF. It connects when the reset runs, cancels a running
  command, disables the control manager once no command runs and powers the robot off. Another Core is left
  untouched with a warning; `core.allow_shared_host = true` allows a Core outside the container.
- **The NVIDIA license needs your explicit consent** (P1.10, DEC-45): `--accept-nvidia-eula` once, stored in
  `${XDG_CONFIG_HOME:-~/.config}/rby1-sim/consent.toml`.
- **NVIDIA usage data is sent only after `--privacy-consent`** (DEC-88), given for one run. `PRIVACY_CONSENT` in the
  environment, which `docker/run.sh` and `docker/run_sdk.sh` took as consent, has no effect and prints a notice. Until
  now Isaac Sim could send its anonymous usage data without any consent: its app files turn it on, and
  `PRIVACY_CONSENT=N` does not reach it under Isaac Sim's `python.sh`. Sessions, the engine image, the P0 harness and
  the pip path now set `OMNI_TELEMETRY_DISABLE_ANONYMOUS_DATA=1` without the opt-in, and so do the plant and the
  renderer when they are started by hand; consents in `~/.nvidia-omniverse/config/privacy.toml` do not count. The
  P0 harness no longer takes `P0_PRIVACY_CONSENT` ([docs/migration_p3.md](docs/migration_p3.md#nvidia-usage-data)).
- `simulation.py --gripper` serves gripper commands by default (`gripper.bridge = true`), as the launch scripts
  always did (P1.06).
- `--state-port` and `--cmd-port` must differ, and so must the two gripper ports; `--gripper-name` must be a plain
  name (P1.06).
- The simulator modules moved into the `rby1_sim` package (P1.01); the old module names are deprecated aliases
  (see Deprecated).
- The UDP link runs on the public codec `rby1_sim.common.rt_protocol` instead of the image's private module; a
  malformed datagram is skipped and counted, and the counts are printed (P1.02, P1.03).
- **The plant is torque-only** (P3.03): it always speaks plant protocol v1 in torque mode, so it needs a Core image
  with plant protocol v1 and the control JSON (P2 or later); `--plant-protocol auto` means torque. Real-time
  pacing is always on by default (`engine.realtime = false` turns it off). `RBY1_UDP_INLINE_RECV` /
  `link.inline_recv` have no effect any more (they chose the legacy link's receive thread).
- **Sessions share the compiled GPU code of Isaac Sim** (`rby1-sim run`, P3.09): the CUDA kernels and shaders are in
  volumes per Isaac Sim version (`rby1-isaac-cache-VERSION-*`) instead of per session name, so a new session starts
  warm once one has filled them. Settings, logs and downloads stay per session. Volumes of earlier sessions are not
  deleted; `--session-caches` uses them ([docs/cli.md](docs/cli.md#shared-compile-caches)).
- **The simulator says where PhysX runs** (DEC-23): the dynamics have always run on the CPU, also with
  `engine.physics_device = "gpu"`, which only turns off the USD readback. The log, `ready.json` 1.3, `rby1-sim
  status` (JSON 1.2) and `physics.json` now name the device the physics scene uses. Existing settings load and run
  exactly as before.
- **The gripper state goes back to the sender of the command** (P3.12): to its source port when the command asks
  for it (new flag bit 3, which `SimDynamixelBus` sets), otherwise to the command's source address at the gripper
  state port. It used to go to the configured `--gripper-state-ip` (default 127.0.0.1) whoever sent the command;
  that address is now used only until the first command. A client that sends commands from one host and expects
  the state on another needs a relay. Only loopback, the configured state address and the default gateway of the
  plant's network namespace (the host, in a `rby1-sim run` container) move the stream; commands from any other
  address are applied as before but leave the state where it goes, so on a host-network plant a datagram from the
  LAN cannot point the 500 Hz stream at a third machine.
- **`SimDynamixelBus.get_motor_states` reports simulated present values in the robot's format** (P3.12, DEC-37):
  velocity [rad/s] and current [A] from the simulated finger motion and force (they used to be 0 and the goal
  current), position, velocity and current at the resolution of the Dynamixel registers, and `torque` = 0.0 as
  rby1_sdk's `DynamixelBus` leaves it (it used to be the goal torque). `read_encoder` and
  `group_fast_sync_read_encoder` are quantized the same way, and `group_fast_sync_read` returns the raw present
  current, velocity, position, torque enable, operating mode and temperature registers (it returned 0).
- `create_gripper_server` gives a gripper name without a built-in server a server that applies no commands, so a
  user gripper asset loads (it raised ValueError for any name but `rb_gripper` and `custom_gripper`) (P3.12b).
- **Robot USDs are layered** (P5.04): each model is `assets/robots/<robot>/<version>/isaac/` with a frozen base
  `robot.usd`, `urdf.usda` (mass properties and joint limits of the rby1-sdk URDF), `physics.usda` (engine tuning)
  and `interface.usda`, which composes them and is what the plant loads. The composed robot is the old one except:
  the drive stiffness and damping of the control JSON joints are 0, the articulation solver iterations are stored
  (4 position, 1 velocity, as the plant sets them), and armature and joint friction are not stored (the plant
  applies them from the control JSON at run time). Neither difference changes a run: the plant set all of them at
  scene setup already. `RBY1_USD_PATH` takes a directory of either layout. A model config without
  `usd_relative_path` and a tool that replaced `rby1_task._resolve_usd_path` still find the robot by its flat file
  name.
- **`tools/sync_urdf_to_usd.py` writes only `urdf.usda`** (P5.05) and `--check` also fails when any other layer
  authors a URDF value or `urdf.usda` authors anything else; CI checks that an injected mass turns it red. The
  gripper USDs are checked but no longer rewritten in place. Write mode exits 1 when something it may not fix
  remains. It also writes `assets/robots/urdf_names.json`, the URDF names the offline layer tests use, and `--check`
  fails when that record no longer matches the URDFs.
- **The mecanum wheels of Model M roll on one radius in Isaac Sim** (DEC-95): over a revolution the height of a
  wheel's axis varies by 0.16 mm instead of 2.30 mm, because every collision sphere of a roller now touches the
  wheel's 76 mm circle (the two outer pairs have a radius of 13.419 and 10.971 mm instead of 12.126 and 7.016 mm).
  The largest rolling radius, and with it the height the robot stands at, is unchanged, and so are the joints, masses
  and sphere positions. A bitwise replay of a Model M recording made with the old rollers
  ([tests/golden/udp/TOLERANCES.md](tests/golden/udp/TOLERANCES.md)) no longer matches: run it with the assets and the
  simulator the recording was made with.
- **Model M drives closer to its command in Isaac Sim** (DEC-95, DEC-96, DEC-98): besides the new spheres, the roller
  joints may turn at 20000 instead of 1000 deg/s, and each has less added inertia (3e-4 instead of 5e-3 kg·m²). The
  former speed limit kept the base from moving sideways faster than about 0.18 m/s. Simulated on Model M v1.3, at
  0.2 m/s and 0.5 rad/s for 5 s:

  | | before | now |
  |---|---:|---:|
  | Height variation of the base while driving forward | 2.3 mm | 0.16 mm |
  | Distance, forward | -1.0 % | -0.2 % |
  | Angle, turning in place | -2.0 % | -1.3 % |
  | Distance, sideways | -20 % | -4 % |
  | Largest `torso_0` torque, turning / sideways | 337 / 332 N·m | 128 / 105 N·m |

  At 0.4 m/s sideways the base now covers 93 % of the commanded distance.
- **Model A turns in place in Isaac Sim** (DEC-97): at 0.5 rad/s for 5 s the base turns by 92 % of the commanded angle;
  it used to turn by 16 %, because its casters, which can neither roll nor swivel, dragged over the ground. They have no
  friction now. Driving straight stays within 0.2 % of the command. Recordings of a turning Model A made before no
  longer match.
- **In Isaac Sim the robots collide with the shapes they show** (DEC-95). New colliders: the base of Model A (a box
  from 42 to 172 mm above the ground), `link_head_1`, `link_*_arm_6` and the built-in gripper of Model M v1.3 with its
  fingers. New shapes, closer to the meshes: `link_torso_4`, `link_torso_5` and `link_*_arm_1` to `link_*_arm_5`. The
  capsules of `link_torso_0` and `link_*_arm_0` are a few mm larger and now cover their meshes. On average over the
  links, the share of the visible surface more than 20 mm outside every collider falls from 3.8 to 0.2 % (Model A
  v1.2), from 0.8 to below 0.1 % (M v1.2) and from 4.3 to below 0.1 % (M v1.3). The largest gap left is the raised
  front of Model A's base, above its box. What this changes in a run:
  - objects that used to pass through the base of Model A, through parts of the head, or through parts of the wrist and
    the built-in gripper of Model M v1.3 are now touched and pushed;
  - objects can now come closer to the torso, the arms and the wrists: the former capsule of `link_*_arm_1`, for
    example, stood out of its mesh by up to 158 mm, the new one by up to 33 mm;
  - the friction of these colliders is the engine's default, so a grasp is not guaranteed to hold;
  - self-collision stays off: links still pass through each other;
  - masses, centers of mass and inertias are authored and do not follow the colliders.
- **In Isaac Sim the `rb_gripper` touches objects** (DEC-95): its body and its two fingers per side have box colliders.
  They used to have none, so the fingers closed through an object. The friction is the engine's default, so a grasp is
  not guaranteed to hold. `assets/grippers/rb_gripper/isaac/rb_gripper_{left,right}.usd` are now text layers that add
  the boxes to the former files of that name, renamed `rb_gripper_{left,right}_base.usd`; copy all four when you copy
  the gripper by hand. `gripper.json` and the deprecated paths stay. A user gripper does not change: its USD brings its
  own colliders ([README](README.md#custom-gripper-assets)).
- **Each robot has a fifth USD layer, `collision.usda`** (DEC-95): the collision shapes that replace or extend those of
  the frozen base. Their source is the table `assets/robots/collision_shapes.json`; `tools/build_collision_layer.py`
  writes the layers and `--check` (CI) compares them. `interface.usda` composes the layer, so a tool that copies the
  layers of a robot one by one must copy this one too. The MuJoCo engine uses no USD: its collision shapes, those of
  the MJCF, do not change.
- **The shipped gripper moved to `assets/grippers/rb_gripper/`** (P5.06): `gripper.json` schema 1.0 and
  `isaac/rb_gripper_{left,right}.usd`, re-saved without the authoring machine's paths in their metadata (the
  composed prims did not change with it). `assets/gripper/rb_gripper/` keeps text layers that only forward to the new
  files, and its legacy `gripper.json`. The engine images carry only the new folder.

- **An Isaac Sim step costs less, most of all with `--gripper`** (P5.01): about 0.3 ms less with the gripper in both
  loops, and about 0.15 ms less without it on the physics thread (one pair of runs; the default loop was not timed
  without the gripper). The plant reads and writes joints through the PhysX tensor view instead of Isaac Sim's
  articulation wrapper, reads the finger positions together with the robot's, and writes a finger target only when it
  changes. States and gripper packets are bit-identical in replays
  ([docs/acceptance/p5.md](docs/acceptance/p5.md#p501-cost-of-the-gripper)).

### Added

- **Engine images name the third-party software of Core** (P2.25b): with a Core after 0.12.0 they carry
  `/opt/rby1/core/app/licenses/THIRD_PARTY_NOTICES.md`, the license texts and an SPDX 2.3 SBOM, which the Core image
  build writes; `/opt/rby1/sim/licenses/NOTICE.md` points there. `python -m rby1_sim.image build` prints a note when
  the Core image has none ([docs/image.md](docs/image.md)).
- **An engine image is a whole simulator with one `docker run`** (DEC-93): it starts rby1 core beside the plant, prints
  `[rby1-sim] ready: ...`, and ends with one exit code when either of the two ends. A client needs rby1-sdk only.
  `docker exec CONTAINER rby1-reset` resets the robot and the world. [docs/docker.md](docs/docker.md) has the commands.
  `rby1-sim run` works as before: it passes `RBY1_SIM_CORE=external`, and an image started that way runs the plant alone.
  A `dev` checkout from before this change cannot start such an image (exit 3, `Address already in use`): update it.
- An Isaac Sim start that fails ends with the code of its error; Kit's exit hook used to turn it into 0.
- The engine images have a `HEALTHCHECK` that succeeds when a client can use the simulator. The Isaac Sim image
  inherited one that could never succeed.
- The Isaac Sim image exits 3 without `-e ACCEPT_EULA=Y` (DEC-94), and its output is no longer held back for minutes.
- `rby1_sim` Python package with `pyproject.toml` (Python 3.10 or newer): `pip install -e .`; extras `sdk`
  (rby1-sdk client for the simulator reset) and `dev` (P1.01).
- `release.toml` (contract 1.0): the only place that pins the rby1 core, rby1-sdk and Isaac Sim versions, the
  images by digest and the asset hashes. `python -m rby1_sim.release --write` generates `docker/release.env` and
  the README "Supported images" table, `--check` verifies them (P1.04).
- Model registry `rby1_sim.models.registry`; `--model` also accepts `a_1.2`, `m_1.2`, `m_1.3` (P1.05).
- Typed profile 1.0 (`docs/profile-schema.md`): `--profile FILE|NAME`, `--print-config`, `--kit-args`;
  example `examples/profiles/headless_sdk.toml` (P1.06).
- Profile keys `core.grpc_address` and `core.allow_shared_host` (P1.08).
- Headless reset trigger: `touch /tmp/rby1-sim/reset` in the container (P1.08).
- `rby1-sim run --cpuset-cpus CPUS` pins the containers of a session to these CPUs, as `CPUSET` did (P3.13).
- Public real-time protocol codec `rby1_sim.common.rt_protocol`, bit-exact with the rby1-sdk C++ codec (P1.02).
- CPU CI: lint, unit tests on Python 3.10 and 3.12, codec cross-check, assets against the rby1-sdk URDF,
  release consistency (including the links of every Markdown file and this changelog), public boundary, license
  headers (P1.12, P1.13, P1.15).
- Developer harness `tools/golden/` that records and replays a pinned image on a private bridge network, with
  servo and closed-loop golden recordings (P0).
- Documentation: `docs/migration_p3.md`, `docs/migration_p1.md`, `docs/deprecations.md`, `docs/RELEASING.md`, `docs/ROLLBACK.md`,
  `docs/decisions.md`, `docs/profile-schema.md` (S0, P1.15).
- **Torque mode** (P3.01): `--plant-protocol torque` (profile `link.plant_protocol = "torque"`) speaks plant
  protocol v1 with a Core image that has it (P2 or later). Core runs the servo; the plant applies the joint torque
  Core sends. Until Core answers, the plant sends only HELLO and prints why it waits (an older Core never
  answers); a refusal (REJECT) exits 4 and names the mismatch. The plant keeps Core informed while the GUI is
  paused, also between a world reset and Play, and a lost or restarted Core is linked again with the next epoch
  (`--no-core-restart-ok` exits 5 instead). A world reset links again with the next epoch and never exits 5. Since P3.03 it is the only mode. Python API: `rby1_sim.common.core_link.CoreLink`.
- **Torque plant** (P3.02): in torque mode the plant applies the feedforward of each command as the joint effort
  unchanged (no PD, no friction torque of its own), takes armature and engine friction from the image's control
  JSON (DEC-03), and raises the engine effort limit to at least the safety bound of spec 11, whose velocity limits
  come from the URDF installed with Core (the asset's for joints the URDF gives none; a warning names joints where
  the asset's speed limit differs). A torque over the bound or not finite puts the link in FAULT (no physics step
  until Core resets it; a `World.step` in FAULT raises). HELLO carries the effective control JSON sha256; an ACK
  with another friction model exits 4. State velocity is the raw one-step difference. Python API:
  `rby1_sim.models.torque_plant`; measurement tool `tools/torque_plant/measure_effort_clamp.py`
  ([docs/control-json.md](docs/control-json.md#torque-plant)).
- Vendored plant protocol v1 snapshot `rby1_sim.vendor.plant_protocol` (spec, test vectors, reference codec),
  byte-identical with Core and pinned by sha256; `tools/ci/plant_protocol_snapshot.py` checks it in CI and
  compares it with a Core image or checkout before a release (P3.01, DEC-67).
- Control JSON reader `rby1_sim.models.control` (P3.05): reads the image's `<exe_dir>/sim/control/` file with
  Core's loader rules and a built-in schema validator, merges the profile and command-line overrides, and
  computes the effective sha256 that Core logs; joint physics for the plant. Profile reader step 9 checks
  `[control_override]` (public keys only) and `--control-override` (any schema key, as in Core) against the
  control JSON schema. The schema and Core's fixtures are a vendored snapshot
  checked in CI (`tools/ci/control_snapshot.py`, `docs/control-json.md`).
- `examples/demo_trajectory.py` (P3.04, DEC-22): the former standalone trajectory (body and head held at the zero
  pose, wheels ramped to the model's reference speed over 20 s) as an rby1-sdk client of rby1 core. The wheels
  move for `--duration` seconds, ramp included, and then stop within 2 s, all in one Core command. `--check`
  exits 1 when a body or head joint leaves its pose, or any joint leaves Core's reference (for the wheels, the
  integral of their velocity error), by more than 0.05 rad, when the wheels miss their speed after the ramp by
  more than 5 %, or when they have not stopped at the end. A command that Core refuses or does not finish exits 5.
- `tools/golden/reference_servo.py`: the Python servo of 4bb8828, frozen at servo model `v1` and test-only, which
  replays the servo goldens (P3.03).
- `rby1-sim` command, preview (P3.08, `docs/cli.md`): `run --dry-run` prints the resolved session as JSON
  (`rby1.sim.session-plan` 0.1, provisional) and `pull` pulls the pinned image by digest; of a profile, `pull`
  uses only the robot and the engine. Unknown flags and misspelled commands exit 2 with the
  closest name. On a host other than Linux the command forces headless mode. CI runs it on hosted macOS and
  Windows.
- `docker/isaac.Dockerfile`: the Isaac Sim engine image built from a Core image, with Core at `/opt/rby1/core`
  (the old `/opt/rby1-sim-isaac/sdk` path links there), the `rby1_sim` package and the rby1-sdk wheel inside, NVIDIA
  and third-party notices, labels that describe its Core, and an entry point that keeps the plant's exit code.
  `python -m rby1_sim.image build` builds it locally, as an alternative to pulling it ([docs/image.md](docs/image.md),
  P3.06). This image runs its own package: a `src/` mounted at the old path, or the old entry point, exits 4 with
  what to use instead.
- `release.toml` 1.1: `core_image` and `control_sha256` for images with labels; `python -m rby1_sim.image verify`
  checks an image's digest, labels and `build_info.json` against `release.toml` and refuses a mismatch with exit 4
  (`--allow-mismatch` for developers). Files of schema 1.0 are still read (P3.07).
- `python -m rby1_sim.isaac` runs the plant, as `src/simulation.py` does (P3.06).
- `rby1-sim run` starts an isolated session (P3.09, [docs/cli.md](docs/cli.md#sessions)): Core and the plant in one
  container `rby1-sim-NAME` on its own bridge network `rby1-sim-NAME`, only the SDK endpoint published on
  `127.0.0.1:<sdk-port>` (default 50051, a taken port exits 3 and suggests a free session port of 50681-50690,
  DEC-09) and the gripper command port when the gripper bridge runs, with gripper ports per session from the DEC-18
  allocation (55007/55008 for SDK port 50681, +10 for each next port); named volumes for the Isaac Sim caches (no `sudo`, `chown` or ACL); a
  GUI session gets one X11 cookie through a read-only mount (no `xhost`); `ready.json` (`rby1.sim.ready` 1.0) in
  `${XDG_STATE_HOME:-~/.local/state}/rby1-sim/NAME/` while the session is ready. Ports are locked per DEC-18, with
  the P0 harness's owner record (`tools/golden/harness.sh` now also treats a lock it cannot judge as held). The
  session runs in the foreground; Ctrl-C, TERM or HUP stops it and removes the container and the network. It starts engine
  images with the plant inside (`docker/isaac.Dockerfile`); the pinned 0.12.0 images exit 4, so until a P3 image is
  pinned, `--image` names a local build. New `run` flags: `--image`, `--allow-mismatch`, `--accept-nvidia-eula`,
  `--privacy-consent`, `--ready-timeout`. The dry-run document is `rby1.sim.session-plan` 1.0 with the session
  fields (network, published ports, volumes, X11, the docker command lines).
- `rby1-sim run --sdk-host ADDRESS` (profile `core.sdk_host`, DEC-87) publishes the SDK port on another address of
  the host than `127.0.0.1`, IPv4 or IPv6, for a client on another PC; `docker/run.sh` and `docker/run_sdk.sh` pass it
  on. gRPC has no authentication: `run` and `doctor` warn when other machines can reach the address. Nothing else is
  opened ([docs/cli.md](docs/cli.md#a-client-on-another-pc)). The profile contract is 1.1 (1.0 profiles load as
  before), the dry-run document 1.4, and `rby1.sim.status` 1.3 adds `published`.
- `rby1-sim status`, `stop` and `reset` (P3.10, [docs/cli.md](docs/cli.md#status)). `status [--json]` lists the
  sessions of the host from their labelled containers and networks and their session directories, as `ready`,
  `starting`, `stopping`, `orphaned` (left by a killed run) or `stale` (files only, which it removes); the JSON
  document is `rby1.sim.status` 1.0. `stop` asks the session's `rby1-sim run` to stop with a
  `stop.request` file it polls (no signal, so a Windows run also gets its cleanup) and waits for its cleanup, or removes the container, the network, the session files and the port locks itself when the run is
  gone. `reset` triggers the plant's reset (Core reset and power off, world reset, link with epoch + 1), waits
  for the new epoch in `ready.json`, then powers the robot on again and resets a control manager fault in the
  session's own container, so protection latches clear as after a power cycle of the robot (`--no-power-on`
  leaves it off and changes nothing on Core). It exits 5 when a fault is left. `ready.json` is `rby1.sim.ready` 1.1: new field `headless`,
  and `epoch` follows every new link; the session directory holds `runner.pid` (PID, session and process start time, so a reused PID is not taken
  for the run) while the run lives.
- `rby1-sim core restart [--control-override JSON|FILE ...]` (P3.10, [docs/cli.md](docs/cli.md#core-restart)):
  restarts only the session's Core, through a `core-restart.request` file its `rby1-sim run` answers; the plant
  links to the new Core with epoch + 1 and Isaac Sim keeps running. Overrides are merged over the image's control
  JSON in the session container by the image's own `rby1_sim` (an invalid one exits 3 or 4 before Core is
  touched) and replace every layer the session started with (`--control-override`, the profile's
  `[control_override]` and `[protection]`, `--no-protection`); without one Core keeps its document. The plant keeps
  the document it started with, so an override that changes what the plant applies (friction model, armature,
  engine friction) or raises a term of its safety bound (`torque_limit`, `dynamic_friction`, `viscous_friction`)
  exits 4. A second restart while one waits for the plant's link exits 3. The command prints the new Core's
  `[App] Control JSON: ... (effective sha256 ...)` line on stdout and exits 4 when the hash is not the override's
  (P6.03 sweeps).
- Sessions left by a killed `rby1-sim run` (P3.10): the container carries `...session.launcher.pid` and
  `...launcher.started` labels, so `status` shows it as `orphaned` also without its session directory, and a
  watchdog (`docker exec -i` with a stdin only the run holds) stops the container's entry point once the run is
  gone, even after SIGKILL, so an orphan no longer holds the GPU. `rby1-sim stop` removes what is left.
- Plant thread dump (P3.10): SIGUSR1 writes the Python stack of every plant thread to `plant.log`; the plant
  prints its PID for it at start. `reset` and `core restart` request one before they give up on a plant that
  does not link again, using only the PID the current run's plant printed (`rby1-sim run` starts its part of
  `plant.log` with a `[rby1-sim] session run started` line).
- `rby1-sim doctor [--json]` (P3.11, [docs/cli.md](docs/cli.md#doctor)), adapted from the reference release's
  `tools/doctor.py`: Python and platform, Docker (reachable without sudo, version), the NVIDIA driver and Container
  Toolkit and the GPU inside the engine image, free disk at Docker's data root, the image and its P3.07 labels,
  SCHED_FIFO with `--fifo`, the X display of a GUI session, the session's ports and DEC-18 locks, the stored
  license consent and gripper folders in the old layout. It takes the flags of `run` and checks the session they
  describe; every failure and warning names its fix. Exit 3 when a check fails; `rby1.sim.doctor` 1.0 with
  `--json`.
- Gripper bridge over the session network (P3.12): `SimDynamixelBus` takes its endpoint from a session's
  `ready.json` (`SimDynamixelBus.for_session(NAME)`, or `session=` / `ready_file=`), explicit
  `sim_host`/`cmd_port`/`state_port` winning; it receives the plant's answers on its own socket, so the gripper
  state port need not be free on the host. `rby1_sim.devices.gripper_endpoint.GripperEndpoint` is the endpoint
  type. The state packet gains revision 1 (32 bytes: closeness rate and closing force per finger appended,
  `rby1_sim.devices.rb_gripper_protocol`, contract `rb_gripper` 1.1); readers of the 16-byte revision 0 read it
  unchanged, and a state without dynamics (`RbGripperServer.set_present`) still goes out as revision 0. Gripper servers
  get `publish_joint_state(GripperJointState)` with position, velocity and the solver's joint force; a server that
  overrides only `publish_state` keeps working. `examples/gripper_example.py` gains `--session`,
  `--print-states` and `--no-interactive`.
- User grippers (P3.12b, [README](README.md#custom-gripper-assets)): `--gripper-dir DIR` (profile `gripper.dir`)
  and entry points in the group `rby1_sim.devices` (`rby1_sim.devices.gripper_catalog.GripperDevice`, optionally
  with its own server), searched before `assets/gripper/<name>/`. `rby1-sim run` mounts a user gripper folder
  read-only into the session (`session.gripper_asset` in the dry run, `rby1.sim.session-plan` 1.1, which also
  adds `settings.gripper.dir`); the plant entry point honours `gripper.dir` too.
- Image CI (`.github/workflows/images.yml`, P3.15): every pinned Isaac Sim image is built for amd64 and, as an
  experiment (DEC-47), arm64 on hosted runners, without loading it and without downloading the Isaac Sim base, and
  its content is checked (`tools/ci/image_build.py`, [docs/image.md](docs/image.md#building-it-in-ci)). Nothing is
  pushed. The MuJoCo image job builds the whole MuJoCo image natively on amd64 and (experimental) arm64, checks its
  file system and smoke-tests it without network, against the repository's mock Core when the Core is real (P4.05).
- `python -m rby1_sim.image build` imports `rby1_sdk` and `rby1_sim` with the image's own Python before it names
  the image, when the target platform is that of the Docker host; a cross build skips the import with a note
  (P3.15). The Dockerfile's builder stages now start from a small Python image instead of Isaac Sim; the image
  content is the same.
- [docs/provenance/build-repo.md](docs/provenance/build-repo.md): what replaced each file of the former image build
  repository (P3.14).
- MuJoCo torque plant, preview ([docs/mujoco.md](docs/mujoco.md)):
  - `rby1_sim.mujoco.mjcf` (P4.01): the MJCF of every Core variant, read from Core's `<exe_dir>/models` in an
    engine image or from an rby1-sdk checkout on a host, Model M v1.3 included. Joints bind by Core's actuator and
    joint names; a missing or mismatched name exits 4.
  - `python -m rby1_sim.mujoco.sdk_models` (P4.01): sparse-fetches rby1-sdk's `models/*/mujoco/` at the release
    pin into the user cache (the rby1-sdk wheel ships no MJCF). It changes only checkouts it made itself, refuses
    any other non-empty `--dest` (git repositories included) with exit 3, and leaves nothing behind when a fetch
    fails.
  - `rby1_sim.mujoco.physics` (P4.02): writes the control JSON's joint physics into `mjModel` exactly as Core's
    built-in MuJoCo does, and reads it back as Core's `--dump-physics` document (`rby1.sim.physics` 1.0). CI
    compares it with Core's own dumps of all eight variants, bit for bit.
  - `rby1_sim.mujoco.version` and the `mujoco` extra (P4.06, DEC-11): `mujoco==3.2.0`, the version built into
    Core; a plant with another version than its Core exits 4. mujoco 3.2.0 has wheels for Python 3.10 to 3.12
    only; on Python 3.13 the extra installs no mujoco and the plant says so.
  - `python -m rby1_sim.mujoco` (P4.03): runs the plant against rby1 Core in isaac torque mode over plant protocol
    v1. Each tick applies Core's torques unclipped through `qfrc_applied`, the same physics as Core's built-in
    MuJoCo; no step runs without a command. A torque beyond the protocol's safety bound puts the plant into FAULT;
    it holds the faulted state until a world reset (below) or a stop; `--fault-hold-s` bounds the hold, after which
    it exits 5.
    `--fifo-priority` runs the loop on `SCHED_FIFO` (Linux only, exit 3 elsewhere). DEC-08 codes throughout: a
    command port in use exits 3, an unexpected exception 70, Ctrl-C before the loop 130. The run report's
    real-time factor covers matching intervals (pacing caps it at 1.0) and adds the lowest per-second factor.
  - `tools/mujoco_plant/core_bridge.sh` (P4.03): a developer check that runs Core, the plant and an rby1-sdk client
    in one container on an internal Docker network, without published ports.
  - Tests ported from the 2026-12-14 release (P4.10): its step and friction tests now check that Core's torque is
    applied unchanged. Its other MuJoCo and device tests are ported where this design has the behaviour, and stay
    in the suite as expected failures that say why where it does not;
    [tests/mujoco_plant/PORTING.md](tests/mujoco_plant/PORTING.md) maps all 63: 43 ported or partly, 3 covered,
    2 superseded, 15 not ported by decision (DEC-83). The Core owner tests are MuJoCo session tests,
    and the SDK reset test is `tools/acceptance/mujoco_reset.py`, a simulation-run check against a session.
  - Viewer and RB gripper (P4.04): `--viewer` opens MuJoCo's passive viewer (exit 3 without `DISPLAY`; on macOS
    run `mjpython`), closing it stops the plant (also during the FAULT hold; not while the plant waits for Core);
    `--gripper` drives the RB gripper fingers with the gripper assets' drive and serves the `rb_gripper` UDP protocol,
    after each state went to Core; the force it reports is the finger drive's. The modular gripper uses the right-hand finger frames on both
    hands, fixing the swapped left-hand frames of the SDK model.
  - MuJoCo engine image `docker/mujoco.Dockerfile` (P4.05, [docs/image.md](docs/image.md#mujoco-engine-image)):
    Ubuntu 22.04, Core's MuJoCo, the Core of a Core image and the plant, no GPU, under 2 GB. `python -m
    rby1_sim.image build|verify --engine mujoco` builds and checks it locally; label
    `com.rainbow-robotics.rby1.mujoco.version`. The image sets no `LD_LIBRARY_PATH`, so the plant runs its wheel's
    `libmujoco` and Core, which gets the variable through `docker exec --env`, its own.
  - `rby1-sim run --engine mujoco --image REF` (P4.05): one session with Core in torque mode and the MuJoCo plant,
    without GPU, license consent or cache volumes; `--fault-hold-s` is passed to the plant and its exit 5 ends the
    session with 5. `rby1-sim pull --engine mujoco` and `run` without `--image` exit 4 with the build command
    (release.toml pins no MuJoCo image).
  - World reset for MuJoCo (P3.10, [docs/mujoco.md](docs/mujoco.md#world-reset)): `rby1-sim reset` works on a MuJoCo
    session as on an Isaac Sim one (it used to exit 4). On its reset marker the plant powers its own Core off
    through rby1-sdk while physics steps, pauses the link, waits `--core-reset-settle-s` after the power-off (as the
    Isaac Sim plant waits `core.reset_settle_s`), resets the world, ends a FAULT and links again with epoch + 1; the
    command then powers Core on with the image's Python. A MuJoCo session passes `core.reset_settle_s` (when a
    profile sets it) and `core.allow_shared_host = true` to the plant as flags, so `core.reset_settle_s` is no
    longer named as having no effect. The MuJoCo image carries the rby1-sdk wheel of the release
    pin (label `com.rainbow-robotics.rby1.sdk.version`). The run report adds `resets` and `faults`.
    `rby1-sim core restart --control-override` on a MuJoCo session now runs its helper on the MuJoCo image's
    Python too (it used the Isaac Sim one, which that image does not have).
  - Three-plant SIL (P4.07, [tools/sil/README.md](tools/sil/README.md)): `tools/sil/three_plant.py` drives Core sim
    mode (a), the MuJoCo plant (b) and, manually, Isaac Sim (c) through the same rby1-sdk scenarios (frictionless
    holds at five poses, per-group steps, a small chirp, an impedance hold). It gates the gravity torque at
    0.05 N·m against the URDF term of Core's model, after a fitted base tilt (itself bounded) is taken out, and
    between plants; and the trajectories against the declared `tools/sil/tolerances.toml`, whose cross-engine
    limits carry a friction term from the control JSON. Plant c keeps its friction, so its gravity checks are
    advisory. CI job `sil` in the image workflow runs a and b and uploads their records once release.toml pins a
    Core image; until then it skips with a notice.
- `.github/workflows/core-image-bump.yml` (P3.15b): once a day, looks for a newer rby1 Core image on Docker Hub
  and, when every pinned model has one, pushes a `bump/rby1-sim-<core>` branch that pins the new Core images and
  starts the CPU CI on it, with no secret ([docs/image.md](docs/image.md#following-new-core-images)). The format,
  image-check and bump tests read frozen pins (`tests/fixtures/release-1.0.toml`), so that CI passes on the bumped
  `release.toml`.
- Acceptance rules the project owner adopted on 2026-12-22 ([docs/decisions.md](docs/decisions.md#decisions-of-2026-12-22)),
  in the tools that apply them:
  - `tools/acceptance/reset_torque.py` (P3.10, DEC-74): judges on a Core servo trace whether a reset is as gentle as
    a fresh session ([docs/acceptance/p3.10.md](docs/acceptance/p3.10.md));
  - `tools/acceptance/physics_stall.py` (P5.01, DEC-77): the stall gate without the gaps across resets;
  - `tools/acceptance/timing_rule.py` (P1.14, P3.16 d, DEC-91, adopted 2026-12-27): which timing metrics of a run
    may be judged. Rise time and impedance delay need `--physics-thread`, a plant real-time factor of 0.99 or more
    and, where the run uses it, a real-time command loop on time; overshoot and chirp up to 3 Hz do not. Command
    latency that grew within a record, or was not measured, is a caution on the rise time. It also reads the plant's real-time
    factor from `physics.json`, from the plant's log or from a recording, takes JSON on stdin for other tools, and
    `closed_loop.py record` gains `--physics-thread` and stores that factor
    ([docs/acceptance/timing-rule.md](docs/acceptance/timing-rule.md));
  - `closed_loop.py band` (P3.16 c, DEC-75): its two floors are the rule now, and torque is reported and not gated;
  - `tools/torque_plant/measure_effort_clamp.py` (P3.02, DEC-70): judges its trials and exits 4 when the acceptance
    fails; `--judge REPORT` judges a saved report again without Isaac Sim.
- Acceptance tools that compare versions of the robot USDs with one engine image
  ([docs/acceptance/p3.md](docs/acceptance/p3.md#comparing-asset-versions)): `traced_session.py` and
  `closed_loop.py record` take `--assets DIR`, which mounts the robot USD and the RB gripper of a checkout over the
  image's, and `--mount SRC:DST` for diagnostics; the run's summary names every mounted file with its sha256.
  `record` now removes an earlier run's files under the same name before it starts.
  `tools/acceptance/base_motion.py` records the base's poses from the pose stream while it drives, and reports and
  compares height ripple, tilt, travel against the command, drift, joint torque, position error and step rate.
- `LICENSE` (Apache License 2.0) and `NOTICE` (S0.05, DEC-12, DEC-62). The files that derive from NVIDIA Isaac Sim
  examples name both copyright holders, and both engine images carry the two files in the plant's dist-info and in
  `/opt/rby1/sim/licenses/`, whose `NOTICE.md` now lists Core's Roboto fonts.
- The license check also requires the SPDX header in Dockerfiles and GitHub workflows (P6.08). Two review memos:
  [docs/license-review.md](docs/license-review.md), what S0.05 added and what stays open, and
  [docs/isaac-core-api.md](docs/isaac-core-api.md), the plant's use of the Isaac Sim Core API that 6.0 deprecated
  and what moving to `isaacsim.core.experimental` costs (P5.10).
- Pose stream contract 1 (P5.02, [docs/contracts/pose-stream.md](docs/contracts/pose-stream.md)): the `RB61` frame
  with a version byte that carries every body pose of one physics step to renderers and viewers; codec
  `rby1_sim.common.pose_stream` and test vectors for decoders in other languages. A receiver's frame order
  belongs to one layout and resets when it accepts a new one (`FrameOrder`), so a restarted sender is not dropped.
- **Experimental physics thread** (P5.01): `rby1-sim run --physics-thread` (and the plant's `--physics-thread`)
  steps physics in a dedicated 2 ms owner thread instead of Kit's main loop; the main thread keeps rendering and
  resets. The thread steps through `PhysicsStepInterface`, an adapter around Isaac Sim's private
  `_physics_sim_interface` that refuses Isaac Sim versions it was not checked against (exit 4); it freezes and
  disables the garbage collector (the main thread collects the young generations once a second, a full collection
  runs before each epoch) and publishes
  each step's body poses as pose stream contract 1 frames to `127.0.0.1:5010` inside the container
  (`--pose-stream HOST:PORT|off` on the plant), with the frame layout in `/tmp/rby1-sim/pose_layout.json` and
  step time statistics in `/tmp/rby1-sim/physics.json` (the layout's 0.1 draft became 1.0 in P5.03): stalls
  within an epoch, the step gap across each reset apart, resident memory, and a once-a-second check that a sent
  frame equals a blocking re-read of its step. `phases` in `epoch_stats` and `total_stats` splits the steps into
  `prepare`, `step_async`, `simulate`, `post` and `publish`.
  `--fifo-priority N` asks for SCHED_FIFO (`rby1-sim run` adds `--ulimit rtprio=N` to that container, no
  capability); a refusal prints a warning and the thread runs on the normal scheduler. It is not recommended: the
  thread can starve the PhysX worker it waits for (DEC-92, [docs/cli.md](docs/cli.md#real-time-priority-of-the-physics-thread)).
  Headless M v1.3 keeps 500 steps/s over 10 minutes without the gripper, and 467-470 with it, measured before
  the step cost was reduced (see Changed). The external-force panel is off in this mode. The default loop is unchanged.
- **Experimental renderer container** (P5.03, [docs/cli.md](docs/cli.md#renderer-container)): `rby1-sim run
  --split-renderer` draws the scene in a second container of the session, `rby1-sim-NAME-renderer`
  (`python -m rby1_sim.isaac renderer`), apart from the physics thread it implies. It joins the session
  container's network namespace (`--network container:`, derived from the session name: no Core or container
  name to configure), reads the pose stream there and the frame layout from a memory-backed run volume both
  containers mount at `/tmp/rby1-sim`, and has its own cache volumes. A GUI session's window is the renderer's
  (the plant runs headless); a headless session's renderer draws off screen. Closing the window ends the session
  as before; `--keep-running-without-viewer` keeps physics and Core running instead. `ready.json` 1.2 and the
  dry-run plan 1.2 add `renderer`. The frame layout goes from the 0.1 draft to `rby1.sim.pose-layout` 1.0 with
  `scene` (the references to draw): a major step, so new readers read 0.x and 1.x files but the P5.01 reader
  refuses 1.0 (acceptable, since 0.1 was declared a draft). `rby1_sim.common.pose_receiver` is its reference
  receiver. The renderer has no
  external-force panel and no Play button. The single-process window is unchanged.
- `gripper.json` schema 1.0 (P5.06, contract `rby1.sim.gripper` 1.0, `rby1_sim.devices.gripper_manifest`): the
  robot links each side mounts on, the USD files per engine, and, informational in 1.0, the finger joints, the
  opening sign and the robots whose USD carries the gripper itself (`integrated_in`, the M v1.3 built-in gripper
  and its opposite sign): the command server decides what it drives, and the plant warns when it drives other
  joints than `joints`. Strict like the profile: unknown keys exit 3, a newer version exits 4. A gripper folder of
  the earlier layout (no `schema_version`) still loads and is read as before (numbers through `float()`, other
  keys, `parent_link` included, ignored). A user gripper may also sit in `assets/grippers/<name>/` of a checkout.
- `tools/freeze_usd_base.py`, which split the 4bb8828 robot crates into the layered assets, and
  `tools/usd_layers.py`, the layer ownership rules and checks (P5.04).
- **Experimental Isaac Sim pip path** (P5.07, [docs/isaac-pip.md](docs/isaac-pip.md)): `python -m
  rby1_sim.isaac_pip run` runs the plant on a Linux host from an Isaac Sim 6.2 pip install (extra `isaac`, Python
  3.12 only, `--extra-index-url https://pypi.nvidia.com`) and rby1 Core in a container of a Core image on a bridge
  network of its own: no host networking, only the SDK port published on 127.0.0.1 (default 50691), the link on
  56005/56006 between the host and the container's bridge address. `link-check` measures that link with an
  engine-less plant before Isaac Sim is installed (step period p50/p99/max, missed deadlines, round trip;
  `rby1.sim.link-probe` 0.1, draft); `plan` prints the session (`rby1.sim.pip-plan` 0.1, draft);
  `stop` removes what a killed run left. The NVIDIA Omniverse License Agreement needs its own stored consent
  (`--accept-nvidia-eula`, key `nvidia_omniverse_eula_accepted` in `consent.toml`, DEC-45).
  The extra installs `isaacsim[all,extscache]` (about 25 GB, and about 37 GB free while installing): without
  `extscache` Kit does not start, so `run` stops with exit 3 when it is missing. A new session deletes the previous
  one's `physics.json` and `link-probe.json`. Headless M v1.3 keeps 500 steps/s with `--physics-thread`
  (gate: 495, DEC-89), measured with a reduced install.
- The plant entry point's host options (P5.07): `--cmd-bind`, `--core-dir` and `--run-dir` for a plant outside
  the engine image. Without them nothing changes.

### Deprecated

Removal in rby1-sim 2.0.0, not before 90 days after the first release ([docs/deprecations.md](docs/deprecations.md)):

- `docker/run.sh` and `docker/run_sdk.sh` with their environment variables; use `rby1-sim run` (P3.13). Each start
  prints a `FutureWarning` with the command line to use.
- The flat module names in `src/` (`rby1_task`, `rby1_robot`, `config`, `motor_profiles`, `rby1_controller`,
  `rby1_udp_bridge`, `sim_gripper_bridge`, `gripper_servers`, and `simulation` as an import); use the `rby1_sim`
  modules (P1.01). Each prints a `FutureWarning` with the removal version, which Python shows by default.
  The `kp` and `kd` fields of a link command go with them (P1.03).
- `RBY1_PHYSICS_DEVICE`, `RBY1_REALTIME`, `RBY1_UDP_INLINE_RECV`, `RBY1_TIMING_LOG`,
  `RBY1_GRPC_RESET_SETTLE_SECONDS`, `RBY1_SIM_GRIPPER_CMD_PORT`, `RBY1_SIM_GRIPPER_STATE_PORT` and
  `RBY1_SIM_GRIPPER_HOST`; use profile keys or flags (P1.06). `RBY1_SIM_GRIPPER_HOST` needs no replacement under
  `rby1-sim run`: the gripper state goes back to the program that sent the command.
- User grippers in `assets/gripper/<name>/` next to the package (the layout before P3.12b, any name but the
  shipped `rb_gripper`); use `--gripper-dir` or an entry point. They load with a `DEPRECATED:` line (P3.12b).
- The flat robot USD paths `assets/model_v_1_2_a.usd`, `model_v_1_2_m.usd` and `model_v_1_3_m.usd`: they are now
  text layers that only forward to `assets/robots/<robot>/<version>/isaac/interface.usda`; reference that (P5.04).
- The old gripper USD paths `assets/gripper/rb_gripper/rb_gripper_{left,right}.usd`: text layers that only forward
  to `assets/grippers/rb_gripper/isaac/`; reference those (P5.06).

Announced for rby1-sim 2.0.0, a changed default (DEC-64):

- The default of `engine.physics_device` changes from `"gpu"` to `"cpu"` in rby1-sim 2.0.0 (DEC-23). The physics does
  not change: both values run the dynamics on the CPU, with the same results bit for bit, and `"cpu"` keeps the USD
  readback on. Until then a run with `"gpu"`, set or by default, prints a `FutureWarning`; set `"cpu"` to use the new
  default now.

### Removed

Announced breaking changes (DEC-64), done in P3.03 and P3.04:

- **The Python servo** (P3.03): `rby1_sim.servo_legacy`, the PD loop and the legacy UDP link of the plant. The joint
  servo runs in rby1 core (servo model `v1`); the frozen v1 reference stays in `tools/golden` for the goldens. The
  modules behind the flat names `motor_profiles` and `rby1_controller` are gone with it: until 2.0.0 importing
  either raises ModuleNotFoundError naming the control JSON and the frozen reference. `config` is now an alias of
  `rby1_sim.common.constants` (ports and the physics rate only); a removed servo constant such as
  `config.PD_CONTROL_DT` raises AttributeError naming its control JSON key. `RBY1Task` takes `core_link` and `control`
  instead of `udp_bridge`, and `RBY1Robot` takes `engine_physics` instead of `motor_group_overrides`.
- **The servo environment variables are errors** (P3.03): `RBY1_SERVO_PROFILE`, `RBY1_FF_DELAY`,
  `RBY1_PD_VELOCITY_WINDOW`, `RBY1_FRICTION_MODEL` and `RBY1_FRICTION_VELOCITY_EPS` exit 3 with the control JSON
  key that replaces each and, where one override carries the old meaning, a `--control-override` example
  (`RBY1_FRICTION_MODEL=physx` is friction model `engine`). The old defaults `delayed` and `fitted` need no
  override; for `no_delay`, `equal` and `measured` the message says which key to set for every joint.
  `--print-config` no longer reports them.
- **`--plant-protocol legacy` in the plant** (P3.03): exit 4 (DEC-05); roll back to a repository tag before the
  torque plant instead ([docs/ROLLBACK.md](docs/ROLLBACK.md)). Core's own `--plant-protocol legacy` serves those
  older plants.
  The torque plant needs an rby1 core with plant protocol v1 (P2 or later). The images that `release.toml` pins
  carry Core 0.12.0, so until a P2+ image is published and pinned (P3.06) this checkout runs only with an engine
  image you build ([docs/image.md](docs/image.md)).
- **Standalone mode** (P3.04, DEC-22): `simulation.py` without `--udp` exits 2 and names
  `examples/demo_trajectory.py`, which drives the same trajectory through rby1 core.

- The launch scripts no longer set `ACCEPT_EULA=Y` and `PRIVACY_CONSENT=Y` for you (P1.10, DEC-45).
- `tools/build_rby1m_v13_usd.py`: it rebuilt the old Model M v1.3 crate only on its author's machine; the frozen
  base `assets/robots/m/1.3/isaac/robot.usd` replaces its output (P5.04).
- `config.CPP_JOINT_NAMES`, `N_CTRL`, `JOINT_KP_BASE` and `JOINT_KD_BASE`, unused since the identified servo
  model (P1.09).

### Fixed

- A first start with empty Isaac Sim caches no longer freezes the robot state the SDK sees for up to about 0.6 s
  at a time: Isaac Sim compiles GPU code in the background after it is up (CUDA kernels, then shaders), and a
  physics step that waits for that compile, or on a machine with few CPUs for the CPUs it takes, held up Core's
  lockstep tick. The simulator now links with Core once the background compile is done (it watches the CUDA JIT
  cache, Kit's cache and its own CPU time outside the main thread, against a threshold scaled to the CPUs it may
  use) and prints how long it waits, with a progress line every 30 s; with filled caches it links after a 0.5 s
  look. The wait is conservative: it covers the whole shader compile, about 2 min with 16 or more CPUs and 3.2 min
  with 8, of which only the first, CUDA part was seen to stall steps on large machines.
- A first start on a machine with few CPUs (6.6 min of compile measured with 4) no longer links before the compile
  is done: while the simulator reports progress, `rby1-sim run` and the pip launcher wait
  longer than their ready timeout, at most 1500 s in all, and the simulator links when the compile ends. It links
  with a `WARNING` when 240 s have passed and nothing new was compiled for 90 s, or after 1200 s. A script of your
  own that waits a fixed time for the simulator should look for the line `still compiling GPU code`.
- Mitigation for resets on fresh Isaac Sim caches that ended the session with exit 5 (P3.10): the world reset can
  block the plant for several seconds while Isaac Sim compiles, and Core, which had not been told the plant
  pauses, may count that as a lost plant. The plant now pauses Core's link before the settle and before the world
  reset. The cause of the stalls is not confirmed yet (known issue in [docs/cli.md](docs/cli.md#reset)); a plant
  that hangs instead of being slow is no longer ended by Core.
- The MuJoCo version guard (P4.06) reads Core's `build_info.json` 1.1 key `mujoco_version`, which names the library
  `app_main` loads; the `libmujoco.so.<version>` file name remains the fallback for 1.0 documents and a null value.
- A reset with a long `core.reset_settle_s` (up to 60 s) no longer rests on a single PAUSE datagram (P3.10). Since
  the pause before the settle (above), Core already stops its plant-lost limit for the whole settle; the exit 5
  seen with a 15 s settle came from engine images older than that. The plant now keeps that PAUSE alive through
  the settle, resent every second, where it slept after the one datagram, and `rby1-sim run` starts Core with
  `--lockstep-timeout-ms` raised by the settle above the default 0.5 s (10000 + the extra milliseconds; 69500 for
  60 s), the fallback Core documents for a PAUSE that never arrives. The default settle keeps Core's command line
  ([docs/cli.md](docs/cli.md#reset)). The MuJoCo plant's reset settle (`--core-reset-settle-s`) does the same.
- The simulator reset now reaches Core: its client was created at startup, before Core usually ran, and stayed
  unconnected (P1.08).
- A reset during a motion no longer leaves Core in a fault: the running command is cancelled before the control
  manager is disabled (P1.08).
- `RBY1_GRPC_RESET_SETTLE_SECONDS`, `RBY1_SIM_GRIPPER_CMD_PORT` and `RBY1_SIM_GRIPPER_STATE_PORT` reach the simulator
  through the launch scripts, which dropped them (P1.09).
- `examples/demo_trajectory.py --help` ended with a traceback instead of the help text (P3.13).
- A malformed command datagram no longer ends the receive thread, and a valid datagram above 4096 bytes is no
  longer cut (P1.03).
- The flat module `config` no longer collides with the `config` module Isaac Sim bundles (P1.01).
- `examples/gripper_example.py --cmd-port/--state-port` took no effect (they set attributes the bus does not read)
  (P3.12).
- `rby1-sim run --no-protection` and `--control-override` (and the profile's `[protection]` and
  `[control_override]`) work with engine images of a P2 Core that still reports version 0.12.0 (F1 of P3.16):
  `run`, `--dry-run` and `doctor` judge the Core keys by the started image's Core labels (`control.sha256`,
  derived from Core's `build_info.json`), with a notice when that overrules `release.toml`, and fall back to the
  `release.toml` Core version only for an image without Core labels; an image that is not on the host yet is
  judged after the pull. The plant in the image honours `--control-override` when its Core's `build_info.json`
  names a control JSON.
- The renderer container of a `--split-renderer` session has its own session watchdog and the launcher labels: a
  killed `rby1-sim run` no longer leaves it holding the GPU until its stream watchdog fires, `status` shows a
  renderer left alone as `orphaned`, and `stop` removes it (P3.10b, P5.03). `rby1.sim.status` 1.1 (`status
  --json`) adds `renderer` (`name`, `state`) to each session, and a failed `stop` names each leftover by its own
  container name.
- P3.16 tools: `torque_replay_plant.py` (and `split_torque_replay.py`) exit 3 when the replay cannot be written
  and 70 after an error while stepping (130 after Ctrl-C, which also still writes the states recorded so far and
  closes Kit), instead of 0 through Kit's close; the output is written whole under
  exactly the given name. `plant_replay.sh` exits 3 when a run that exited 0 left no output. `compare-states`
  requires the engine's PhysX read-back (`physx_applied`) also for the default profile, which the replay now
  records.
- `rby1-sim doctor --fifo` checks SCHED_FIFO the way `--fifo-priority` asks for it, with the rtprio limit only
  (the `--cap-add SYS_NICE` it added gave the image's user nothing).
- The Isaac plant ends on INT and TERM through its own close path (P5.01): the physics thread is stopped, its total
  line and the final `physics.json` are written, the link and Kit are closed, and the exit code is 128 + signal.
  Kit's immediate shutdown used to skip all of it. A close that hangs ends after 15 s with the same code, a second
  signal at once.
- Ctrl-C keeps its exit code 130, and the output so far, in every tool that starts Kit itself, and in the renderer
  container: Kit's `SimulationApp` installs a SIGINT handler that ends the process with 0 at once, leaving no
  output. `record_entry.py` (P0 harness) exits 130 (143 on TERM, which now reaches it) and writes its log with
  `complete: false` for the 0.12.0 plant sources of the P0 masters; P1 and later sources (`P0_SRC_DIR`,
  `--allow-plant-change`) end through their own close path with the same codes but write no log;
  `measure_effort_clamp.py` keeps the whole trials so far and exits 130, and after an error, in the setup too,
  writes its report, closes Kit and exits 70 (3 or 4 for the control JSON or model) instead of 0 or 1; the renderer
  ends INT and TERM through its close path with 130 and 143, as the plant does. The replays' Ctrl-C helper moved
  to `tools/golden/kit_signals.py`, shared by all of them.
- Tools that run a script of their own in an engine image keep its exit code: Isaac Sim's `python.sh` turns every
  non-zero exit into 1. The new `docker/isaac/kit_python.sh` (`/opt/rby1/sim/bin/kit_python.sh` in images built
  from now on) sources `python.sh` for its environment and replaces itself with Kit's Python. `plant_replay.sh`
  and `tools/golden/harness.sh` run the replay, the recorder, the SDK probe, the scenario helpers and the Core
  replay under it (mounted from the checkout, so the 0.12.0 images too): a FAULT exits 4 and Ctrl-C 130 instead
  of 1, and the harness's probe and replay cases see the codes they test for. `plant_replay.sh` takes the GPU lock
  (`P3A_GPU_LOCK`) on its own descriptor instead of through a `flock` process, which a terminal's Ctrl-C ended
  at once while the container still wrote its states; like `flock`, it needs only read access to the lock file,
  and one it cannot open is exit 3.
- The image checks read Core's `build_info.json` 1.1 (`mujoco_version`) as well as 1.0: a MuJoCo image whose
  `mujoco.version` label is not the MuJoCo Core is built with is refused (DEC-11); a 1.0 document, or a null
  `mujoco_version`, leaves that to the plant's runtime guard, as before.
- `compare-states` copies the replay's whole meta into its report (`replay_meta`): `physics_readback`,
  `gpu_dynamics_requested`, `error` and the split-loop keys read as null before.

### Compatibility

- Images: engine images (`docker/isaac.Dockerfile`) with an rby1 core that has plant protocol v1; none is published
  yet. `release.toml` still pins the three `0.12.0-*-isaac6.2.0` images, which this version does not start: they, and
  the images of older releases, need their own repository tag (README "Supported images").
- Plant protocol: v1 in torque mode only ([compatibility matrix](docs/decisions.md#compatibility-matrix)).
- Support matrix (DEC-58): Model A v1.2 `identified`; Model M v1.2 and v1.3 `assumed` (their servo values reuse
  Model A v1.2).

## Releases before this changelog

The images published before this file have legacy repository tags whose `src/` and `assets/` belong to them
(DEC-13): `v0.12.0-isaac6.2.0`, `v0.11.0-isaac6.2.0` and `v0.10.7-isaac6.1.0-r1`. The README "Supported images"
table maps each image to its tag. New releases are tagged `sim-vX.Y.Z`.

[Unreleased]: https://github.com/RainbowRobotics/rby1-sim-isaac/compare/v0.12.0-isaac6.2.0...dev
