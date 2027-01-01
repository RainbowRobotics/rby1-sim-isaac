# The `rby1-sim` command

Status: preview (P3.11), 2026-12-21. `run` starts isolated sessions; `run
--dry-run`, `pull`, `status`, `stop`, `reset`, `core restart` (P3.10) and
`doctor` (P3.11) act.

`rby1-sim` is the host command that starts, checks and stops simulator
sessions: rby1 Core and an engine in one container per session
([Sessions](#sessions)). It starts the engine images that carry the plant
([image.md](image.md)); the 0.12.0 images that `release.toml` pins today are
older and start only with the scripts of their own repository tag
(`v0.12.0-isaac6.2.0`). `docker/run.sh` and `docker/run_sdk.sh` are deprecated
wrappers over `rby1-sim run`: [migration_p3.md](migration_p3.md#the-launch-scripts)
maps their flags and variables.

```bash
pip install -e .                         # from a checkout; Python 3.10 or newer
rby1-sim run --dry-run                   # the session `run` would start, as JSON
rby1-sim run --dry-run --model m_v1.3 --gripper --sdk-port 50681
rby1-sim pull --model m_v1.3             # docker pull of the pinned image, by digest
# a session of a locally built engine image (python -m rby1_sim.image build), first run with the license consent
rby1-sim run --model m_v1.3 --headless --image rby1-sim-isaac-local:0.12.0-m_v1.3-isaac6.2.0 --accept-nvidia-eula
# in another terminal
rby1-sim status                          # every session of this host
rby1-sim reset                           # power-cycle the session's Core and reset its world
rby1-sim stop                            # stop it from anywhere
rby1-sim doctor --model m_v1.3 --headless --image rby1-sim-isaac-local:0.12.0-m_v1.3-isaac6.2.0
```

`python -m rby1_sim.cli` is the same command without the console script.

The command reads `release.toml` of the checkout it is installed from, so
install it with `pip install -e`. A wheel install has no pins yet and exits 3.

## Commands

| Command | Does | Status |
|---|---|---|
| `run` | Start a session in the foreground. `--dry-run` prints the resolved session and exits. | Works (P3.09) with engine images that carry the plant; the pinned 0.12.0 images exit 4. |
| `pull` | `docker pull` of the engine image that `release.toml` pins for the robot, by digest. | Works. `--build-local` needs P3.06: exit 4. Label and `build_info.json` checks come with P3.07. |
| `doctor` | Check the host for the session `run` would start with the same flags: Docker, NVIDIA toolkit, disk, X, ports, image and labels, EULA, old gripper folders. | Works (P3.11). |
| `stop` | Stop a session and remove its container and network. | Works (P3.10). |
| `reset` | Power-cycle the session's own Core and reset the world. | Works (P3.10). |
| `status` | Show the sessions of the host: state, endpoint, epoch, images. | Works (P3.10). |
| `core restart` | Restart the session's Core, optionally with `--control-override`; the engine links to the new one without a restart. | Works (P3.10). |

`rby1-sim --version` prints the package version. `rby1-sim COMMAND --help`
lists the flags of a command.

## Arguments

Parsing is strict: an unknown or abbreviated flag, a misspelled command or an
invalid value exits 2, with the closest name when there is one.

```text
$ rby1-sim run --headles
rby1-sim run: error: unrecognized arguments: --headles (did you mean "--headless"?)
```

### `run`

- Every profile flag of [profile-schema.md](profile-schema.md#command-line-flags):
  `--profile`, `--model`, `--engine`, `--headless`, `--sdk-port`, `--sdk-host`,
  `--no-protection`, `--control-override`, and so on. The precedence is the
  same: defaults, then the profile, then the legacy `RBY1_*` environment
  variables (each prints a deprecation line), then the flags.
- `--session NAME`: the session name, `default` when not given. Letters,
  digits, `_`, `.` and `-`, starting with a letter or digit, at most 48
  characters. The container is `rby1-sim-NAME`. `run` and `doctor` refuse
  names that end in `-renderer` or `-run` (exit 2): a `--split-renderer`
  session derives its renderer container, cache volumes and run volume with
  those suffixes, so such a name would take another session's
  ([Renderer container](#renderer-container)). `stop`, `reset` and `status`
  still accept them.
- `--sdk-host ADDRESS`: publish the SDK port on this address of the host
  instead of `127.0.0.1`, for a client on another PC
  ([below](#a-client-on-another-pc)).
- `--dry-run`: print the session as JSON (below) and exit 0 without starting
  anything.
- `--image REF`: start this local engine image instead of the one
  `release.toml` pins, for example a build of `python -m rby1_sim.image build`.
  It must be built for the robot and pass the label check of
  [image.md](image.md#what-is-checked) without release pins (`verify --built`).
- `--allow-mismatch`: start the image even when the label check finds
  problems; they are printed as warnings. For developers.
- `--accept-nvidia-eula`: accept the NVIDIA Isaac Sim license and store that
  in `${XDG_CONFIG_HOME:-~/.config}/rby1-sim/consent.toml` (DEC-45). Without a stored
  consent, `run` exits 3 and says where to read the license; `ACCEPT_EULA` in
  the shell is not consent.
- `--privacy-consent`: opt in to NVIDIA's anonymous usage data collection for
  this run; off by default and never stored. `PRIVACY_CONSENT` in the shell is
  not consent, and `run` says so when it is set (DEC-88). Without the flag the
  container gets `OMNI_TELEMETRY_DISABLE_ANONYMOUS_DATA=1`.
- `--ready-timeout SECONDS`: how long the session may take to get ready
  (default 900). While the plant reports that a first start still compiles GPU
  code and makes progress, the session gets longer, at most 1500 s in all (or
  the given time, if that is more); a plant that stops making progress still
  times out. With `--split-renderer` the renderer waits for the first pose as
  long as the session may take at most.
- `--session-caches`: keep Isaac Sim's compiled GPU code in volumes of this
  session instead of the ones all sessions share
  ([Shared compile caches](#shared-compile-caches)).
- `--cpuset-cpus CPUS`: pin the containers of the session to these CPUs, as
  `docker run --cpuset-cpus` does (`0-15`, `0,2,4`). Isaac Sim runs a task
  thread per CPU: with 8 CPUs it was measured slower than unpinned, so give it
  16 or more.
- `--fault-hold-s SECONDS` (`--engine mujoco` only, exit 2 otherwise): how
  long the MuJoCo plant holds the robot after a FAULT before it ends the
  session with exit 5. Without it the FAULT holds until `rby1-sim reset`, as
  in an Isaac Sim session.
- `--physics-thread` (experimental, P5.01): the plant steps physics in its own
  2 ms thread and Kit's main thread only renders and resets. The thread
  publishes the pose stream ([contract](contracts/pose-stream.md)) to
  `127.0.0.1:5010` inside the session container and writes step time
  statistics (p50/p99/max, stalls over 50 ms, load average) to
  `/tmp/rby1-sim/physics.json` there every 10 s, and once more when the plant
  ends through its own exit path (an error raised in its loop, or the app
  closing). TERM and INT (`rby1-sim stop`, Ctrl-C, the session watchdog, and
  the stop of a session whose Core exits) also end through that close path:
  the physics thread and the link close, the last write happens, and the plant
  exits 128 + the signal number within 15 s. Only a hard exit (a second signal,
  or a close that misses the 15 s deadline) or SIGKILL skips that last write:
  the 10 s snapshot is then the last record. A stall there is
  a gap between two steps of one epoch (`"stall_scope": "within-epoch"`); the
  gap across each reset is counted apart under `reset_gaps`. `phases` in
  `epoch_stats` and `total_stats` splits the steps into `prepare` (waiting for
  Core's command and checking it), `step_async` (applying it, with the gripper),
  `simulate` (PhysX), `post` (reading and sending the state) and `publish` (the
  pose stream), each with mean, p50, p99 and max; it leaves out the first step
  after a start, a reset or a pause, as the period does. The file also
  holds the process's resident memory, the garbage collector's work and a
  check of the pose stream (`pose_stream.check`: once a second a sent frame is
  compared with a blocking re-read of the same step; `mismatches` must stay 0).
  The external-force panel is off in this mode.
- `--fifo-priority N` (with `--physics-thread`): **not recommended**
  ([DEC-92](decisions.md#engines-images-and-platforms)), see
  [Real-time priority](#real-time-priority-of-the-physics-thread). Ask for SCHED_FIFO priority
  N (1-99) for the physics thread. The container gets `--ulimit rtprio=N`,
  which is all a non-root process needs for SCHED_FIFO up to N; no capability
  is added. When the host still refuses (rootless Docker), the plant prints a
  warning and the thread runs on the normal scheduler. Without
  `--physics-thread` it exits 2.
- `--split-renderer` (experimental, P5.03): the scene is drawn by a renderer
  container of the session, apart from physics; implies `--physics-thread`.
  See [Renderer container](#renderer-container). With `--headless` the
  renderer draws off screen.
- `--keep-running-without-viewer` (with `--split-renderer`): when the renderer
  ends (its window is closed, or it fails), physics and Core keep running and
  the session stays until `rby1-sim stop` or Ctrl-C. Without it the session
  ends with the renderer, as it ends today when the plant's window is closed.
  Without `--split-renderer` it exits 2.

`--engine mujoco` starts the MuJoCo plant instead of Isaac Sim: no GPU, no
license consent, no cache volumes, Core with `--plant-protocol torque`.
`release.toml` pins no MuJoCo image yet, so it needs `--image` with a local
build (`python -m rby1_sim.image build --engine mujoco`); without it, `run`
and `pull` exit 4 with that command. `rby1-sim reset` works on a MuJoCo session
as on an Isaac Sim one. [mujoco.md](mujoco.md#sessions-rby1-sim-run---engine-mujoco) lists
what the session passes to the plant and what it refuses; the Isaac plant's
`--physics-thread`, `--fifo-priority`, `--split-renderer` and
`--keep-running-without-viewer` exit 2 with it.

#### Real-time priority of the physics thread

Leave `--fifo-priority` off for an Isaac Sim session. With SCHED_FIFO the
physics thread can stop itself:

- Inside `simulate()` the thread waits for PhysX's worker threads and keeps its
  CPU busy while it waits. The workers run on the normal scheduler. When the
  kernel has put the worker it waits for on the same CPU, SCHED_FIFO never lets
  that worker run, and the step lasts until the worker gets a CPU.
- Measured [시뮬] with priority 80, four runs of 10 minutes on a shared host
  with 64 CPU threads: 13 gaps of 12 ms or more in three of the runs, the longest
  282 ms, all of them inside `simulate()`; in every thread snapshot taken during a gap a runnable
  worker sat on the physics thread's CPU. The fourth run had none, so one clean
  run does not show that a host is safe.

What works:

- `--physics-thread` on the normal scheduler. In the same conditions it kept
  500.0 steps/s without the gripper and had no gap of 50 ms or more in any run,
  with or without the gripper ([p5.md](acceptance/p5.md#p501-the-physics-thread)).
  The gripper costs step time, and SCHED_FIFO does not make up for it: it brought
  the rate closer to 500 steps/s and the gaps with it.
- A CPU for the physics thread alone, with every other thread of the plant kept
  off it, had no gap of 12 ms or more in two SCHED_FIFO runs (22 minutes). That
  was a test hook; no option does it. `--cpuset-cpus` does not: it moves the
  whole container.

The MuJoCo plant is another case ([mujoco.md](mujoco.md#real-time-priority)).

Differences from the image entry point `src/simulation.py`:

- Without `--model` or `[robot]`, the robot is the one of the default image in
  `release.toml`. `ROBOT_MODEL_NAME` and `ROBOT_MODEL_VERSION` are set inside
  the images and are ignored on the host: here the robot selects the image.
- `--udp`, `--state-ip` and `--gripper-state-ip` do not exist: a session always
  runs with Core, so `engine.realtime` defaults to on.
- `--print-config` exits 2 and points to `--dry-run`, which shows every value
  with its source.
- `core.sdk_port` (`--sdk-port`) and `core.sdk_host` (`--sdk-host`) are accepted here. `gripper.dir` (`--gripper-dir`,
  P3.12b) is accepted here and by the plant. `engine.name = "mujoco"` (P4) is
  accepted here; `"core_mujoco"` has no session and exits 4.
- `[protection]`, `[control_override]`, `--no-protection` and
  `--control-override` need a Core image with control JSON and plant protocol
  v1, as in [Availability](profile-schema.md#availability). The Core of the
  image the session starts decides: when that image is on the host and carries
  the Core labels, a non-empty `com.rainbow-robotics.rby1.control.sha256`
  (Core derives it from its `build_info.json`) means the keys are honoured,
  whatever the Core version string says; a notice names the label when it
  overrules `release.toml`. Without Core labels the Core version that
  `release.toml` pins decides (0.12.0: exit 4). `run` with an image that is
  not on the host yet judges the keys again after the image check has pulled
  it, so the exit 4 can come after the pull. `link.plant_protocol` and
  `link.core_restart_ok` are plant keys since P3.01 and accepted everywhere.
- On a host other than Linux, `engine.headless` is forced to `true`, with a
  notice on stderr: the engine window reaches only a Linux X server.
  `render_hz` follows its headless default (0) unless it is set.

`--no-protection` is the same as `--control-override '{"protection":{"enabled":false}}'`
given last ([DEC-31](decisions.md#servo-observation-and-protection)). Combining
it with an override that sets `protection.enabled = true` exits 2.

## Sessions

`rby1-sim run` (P3.09) starts one session and stays in the foreground until it
ends. Ctrl-C (or TERM) stops it. The images also run without it, with plain
`docker run` ([docker.md](docker.md)); `status`, `stop` and `reset` do not see
such containers.

| Part | Per session `NAME` (`--session`, default `default`) |
|---|---|
| Container | `rby1-sim-NAME`: the engine image's entry point (the plant), and Core (`app_main isaac --headless`) started in the same container once the plant waits for it (`RBY1_SIM_CORE=external`: the image does not start its own). Core and the plant share the container's network namespace, so Core's fixed gRPC 50051 and UDP 5005/5006 never reach the host. |
| Network | `rby1-sim-NAME`, a bridge of its own. No host networking. |
| Published ports | `<core.sdk_host>:<core.sdk_port>` (default `127.0.0.1:50051`) → Core's gRPC 50051, nothing else; with the gripper bridge also `127.0.0.1:<gripper cmd port>/udp` → the plant's 5007/udp, and the plant sends gripper state back to the sender of each command (P3.12): to its source port when the client asks for it (`SimDynamixelBus` does), otherwise to its source address (the bridge gateway, which is the host) at the gripper state port; before the first command to `host.docker.internal:<gripper state port>` (Docker's host gateway). |
| Gripper ports | Per [DEC-18](decisions.md#port-allocation), from the SDK port: 50681 → 55007/55008, 50682 → 55017/55018, … up to 50690 → 55097/55098; the default SDK port 50051 → 5007/5008. `--gripper-cmd-port` and `--gripper-state-port` (or the profile) set them instead; with any other SDK port both are required (exit 3 otherwise). The state port is locked as well, so no other session sends state to it. |
| Link settings | `link.state_port`, `link.cmd_port` and `core.grpc_address` address Core inside the container, so the plant's profile pins them to Core's own 5005, 5006 and `127.0.0.1:50051`. Another value has no effect under `run`, and a notice says so. |
| Caches | Named volumes at the image's Isaac Sim cache directories: `rby1-sim-NAME-{cache,ov-data,ov-pkg,logs,config}` of the session, and `rby1-isaac-cache-VERSION-{compute-cache,kit-cache}`, the compiled GPU code, shared by the sessions of this host that run that Isaac Sim version ([below](#shared-compile-caches)). The image creates the directories for its user, so the volumes need no `sudo`, `chown` or ACL. They stay after the session, so the next start is warm; `docker volume rm` removes them. |
| X11 (GUI only) | The cookie of `DISPLAY`, copied with `xauth` (wildcard family, so it also matches the container's host name) into `display.xauth` in the session directory, mounted read-only with `/tmp/.X11-unix`. No `xhost`: the display stays closed to everyone else. A GUI session shares the host IPC namespace for X11 shared memory; a headless one does not. A TCP or SSH display, or no `DISPLAY`, exits 3. |
| Session directory | `${XDG_STATE_HOME:-~/.local/state}/rby1-sim/NAME/`, mode 0700: `profile.toml` (the settings resolved on the host, which the plant reads), `display.xauth`, `runner.pid` (the `rby1-sim run` that owns the session, while it runs: `pid`, `session` and the process's start time, so a PID the system reuses later is not taken for it), `stop.request` (written by `rby1-sim stop`), `core-restart.request` and `core-restart.state` (written by `rby1-sim core restart` and the run that answers it), `ready.json`, `plant.log`, `core.log`. |
| Labels | Container, network and the session's volumes carry `com.rainbow-robotics.rby1.session=NAME` (a shared cache volume carries `com.rainbow-robotics.rby1.shared_cache` instead); the container also `com.rainbow-robotics.rby1.session.sdk_port`, and `com.rainbow-robotics.rby1.session.launcher.pid` and `.launcher.started` (the `rby1-sim run` that started it, as in `runner.pid`), so `status` and `stop` tell from the container alone that its run is gone. |
| Watchdog | `rby1-sim run` keeps a `docker exec -i` in the container whose stdin only it holds open. When the run ends without its cleanup (SIGKILL, a crash), that stdin reaches end-of-file and the watchdog sends TERM to the entry point: the plant shuts Isaac Sim down and the container exits, so it no longer holds the GPU. Its line `[rby1-sim] watchdog: rby1-sim run is gone; stopping the session` is in `docker logs`. The exited container and the network stay until `rby1-sim stop` removes them (`status` shows the session as `orphaned`). |
| User gripper (P3.12b) | A modular gripper that is not shipped in the image is looked up on the host (`--gripper-dir`, the `rby1_sim.devices` entry points, `assets/grippers/<name>/`, then the deprecated `assets/gripper/<name>/` next to the package; [README](../README.md#custom-gripper-assets)) and its folder mounted read-only at `/run/rby1-sim/grippers/<name>`; the plant gets `--gripper-dir /run/rby1-sim/grippers`. A missing folder, a missing file in it, or a file the container user (uid 1234) cannot read exits 3. A plugin's own command server is not in the image: a notice says the gripper takes no commands. |

Before it creates anything, `run` refuses with exit 3: no license consent; a
running session of the same name; a network of the name that another session
or program owns; a host port of the session that is locked or bound (the SDK
port defaults to 50051, DEC-09: the message suggests the first free session
port of 50681-50690). Ports are locked per
[DEC-18](decisions.md#port-allocation) (a directory per port under
`$RBY1_SIM_PORT_LOCK_DIR`, default `${XDG_RUNTIME_DIR:-/tmp}/rby1-sim/port-locks`,
with the same owner record as the P0 harness) and the published ones are
checked in the kernel's socket tables, as `ss -tlnu` shows them. A lock and
that check cover a port number on every address of the host, whatever
`core.sdk_host` is. An `--sdk-host` that is not an address of this host is
refused as well. A gripper
state port that is already bound only gets a message, since the client that
receives the state binds it. Then the
image check: the pinned image is pulled by digest when missing and checked
against `release.toml`; an image pinned before the engine images carried the
plant exits 4 and names the repository tag whose scripts start it, since a
session never mounts a checkout.

The session is ready when Core has acknowledged the plant (plant protocol v1)
and Core's gRPC port accepts connections. `run` then writes `ready.json`
(`rby1.sim.ready` 1.3) and prints the endpoint:

| Field | Content |
|---|---|
| `format`, `format_version` | `"rby1.sim.ready"`, `"1.3"` (1.1 added `headless`, 1.2 `renderer`, 1.3 `physics_dynamics`) |
| `session`, `container`, `network` | Names |
| `endpoint` | Where a client on this host connects the SDK: `<sdk_host>:<sdk_port>`, an IPv6 address in brackets. `127.0.0.1` for `sdk_host` `0.0.0.0` and `[::1]` for `::`, which are no addresses to connect to |
| `published` | Each published port: `purpose` (`sdk`, `gripper_cmd`), `host`, `container` |
| `gripper` | With the gripper bridge `cmd` (`127.0.0.1:<cmd port>`, where to send commands), `state_port` (the host port the state goes to when the client does not ask for answers at its own port) and `state_host` (`host.docker.internal`, where the state goes before the first command), else `null`. `SimDynamixelBus.for_session(NAME)` reads it and refuses another major `format_version` with exit 4 (DEC-20). |
| `robot` | `model`, `version` |
| `physics_dynamics` | Where PhysX runs the dynamics, `cpu` or `gpu`, read by the plant from its physics scene. `cpu` with either value of `engine.physics_device` ([DEC-23](profile-schema.md#engine)). `null` when the plant did not say (an older image, the MuJoCo engine) |
| `headless` | Whether the session has no window (a GUI session waits for Play after a reset) |
| `renderer` | With `--split-renderer`: `container`, `network` (`container:rby1-sim-NAME`), `mode` (`window` or `offscreen`), `render_hz`, `keep_running_without_viewer`; else `null` |
| `image` | `ref`, `id`, and the image labels `core_version`, `core_commit`, `control_sha256`, `sim_version`, `sim_commit` |
| `pid` | The `rby1-sim run` process |
| `epoch` | The plant link's current epoch: `run` rewrites ready.json on every new link (a reset, a Core restart) |
| `core_version` | The version Core reported to the plant |
| `started_at` | UTC time the session got ready |
| `logs` | `plant`, `core`: the log files in the session directory |

On the way out `run` removes `ready.json` first, stops the container (TERM to
the plant, 30 s), removes it and the network, and releases the port locks.

Exit codes of a session that started: the plant's own code when the plant
ended it (0 after a ready session, 5 when it ended with 0 before the session
was ready); Core's code when Core ended it (5 when Core ended with 0); 5 when
the session was not ready within `--ready-timeout`; 130, 143 or 129 after INT,
TERM or HUP (a closed terminal or a dropped SSH connection stops the session
the same way); 143 also after `rby1-sim stop`. A failure of `docker run` itself (no GPU runtime, a port Docker
cannot publish) exits 3. With `--split-renderer` and without
`--keep-running-without-viewer`, the renderer's code when it ended the session:
0 when its window was closed, also before the session was ready, and 143 when
its container got TERM (`docker stop`), the same code as a TERM to `rby1-sim
run` itself.

### A client on another PC

gRPC on the SDK port has no authentication and no encryption, so by default
only this host reaches it. From another PC, forward the port:

```bash
ssh -L 50051:127.0.0.1:50051 SIMULATOR_HOST     # then connect to 127.0.0.1:50051
```

`--sdk-host ADDRESS` (profile `core.sdk_host`) opens it instead, on a network
you trust ([DEC-87](decisions.md#runtime-contracts)):

```bash
rby1-sim run --headless --sdk-host 192.0.2.10   # an address of this host
rby1-sim run --headless --sdk-host 0.0.0.0      # every IPv4 address of this host
```

- **Anyone who reaches the address can command the simulator**, change its
  settings and power it off. `run` prints one warning that says so, once it has
  checked the address and taken the port (`--dry-run` prints it too, and does
  not check whether this host has the address). Docker adds
  its own firewall rules for a published port, so a host firewall such as `ufw`
  may not block it.
- The value is an IPv4 or IPv6 literal without brackets. A name, a link-local
  or a multicast address exits 2 (3 in a profile). An address the host does not
  have, or the broadcast address of one of its networks, exits 3.
- With one address of the host, `127.0.0.1` no longer reaches the session:
  clients on this host use the address too, as `ready.json` and `status` name
  it.
- Only the SDK port moves. The gripper command port stays on `127.0.0.1`, and
  the plant's UDP ports stay in the container.
- A program that tells the simulator from a robot by the address
  `127.0.0.1:50051`, such as the ROS 2 driver, takes a simulator on another
  address for a robot. The `ssh` tunnel keeps the address.
- `rby1-sim status` and `ready.json` (`published`) show the address, and
  `doctor` checks it. For the two IP versions at once, use the tunnel.

### Shared compile caches

On its first start Isaac Sim compiles GPU code for minutes and stores over 1 GB
of it (README, "First start with empty caches"). Sessions share that code, so a
new session name starts warm once any session has filled the caches:

| Volume | Holds | Two sessions at once |
|---|---|---|
| `rby1-isaac-cache-VERSION-compute-cache` | CUDA kernels | The driver locks the cache's index while it reads or writes it. |
| `rby1-isaac-cache-VERSION-kit-cache` | Shaders and Kit's derived data | The GPU driver keeps one shader file per concurrent process, locked until the process ends. Kit locks the derived data for one process, gives any other a layer of its own and merges the layers at a later start. |

- The shader files are per concurrent process, so the first time *two*
  sessions run at once, the second one still compiles its shaders; from then on
  two sessions at once start warm. The same goes for a third one.
- The renderers of `--split-renderer` sessions share
  `rby1-isaac-cache-VERSION-renderer-*` among themselves, not with the plants,
  so that each always finds the shaders of its own kind.
- Everything else stays per session: settings (`ov-data`, `config`), logs,
  downloaded extensions (`ov-pkg`) and `cache`, whose Warp kernel builds are
  told apart by process ID, which two containers can have in common.
- `--session-caches` keeps the compiled code in `rby1-sim-NAME-compute-cache`
  and `rby1-sim-NAME-kit-cache`, the volumes of earlier versions. Such volumes
  are never deleted; the first start that creates the shared ones says when a
  session has them.
- To start over (or to free the space), stop every session and remove the
  shared volumes: `docker volume rm $(docker volume ls -q --filter
  label=com.rainbow-robotics.rby1.shared_cache)`.

NVIDIA documents neither that these directories may be shared nor that they may
not. The table is what was measured on Isaac Sim 6.2 with driver 615 on one
Linux host (the lock tables of the kernel and Kit's log, with two and three
sessions at once). The file locks need a local disk: do not put Docker's volumes
on a network file system without them.

### Renderer container

`rby1-sim run --split-renderer` (P5.03) starts a second container next to the
session container, from the same image:

| Part | Per session `NAME` |
|---|---|
| Container | `rby1-sim-NAME-renderer`: the image's entry point with `renderer` as its first argument (`python -m rby1_sim.isaac renderer`). Labelled like the session container (the launcher labels included), plus `com.rainbow-robotics.rby1.session.role=renderer`. |
| Watchdog | Its own `docker exec -i`, the same as the session container's: when the run ends without its cleanup, the renderer gets TERM too, so it does not hold the GPU until its stream watchdog fires. `status` shows a renderer that outlived its run as `orphaned` (also when the session container is gone), and `stop` removes it. |
| Network | `--network container:rby1-sim-NAME`: the session container's namespace, derived from the session name (no container name to configure). The plant's physics thread sends the pose stream ([contract](contracts/pose-stream.md)) to `127.0.0.1:5010` there, where the renderer listens. It publishes no port and reserves none. |
| Run directory | A memory-backed volume `rby1-sim-NAME-run` (tmpfs, owned by the image's user) mounted at `/tmp/rby1-sim` in both containers: the plant writes `pose_layout.json` (bodies and the scene to draw) and `physics.json` there, the renderer `renderer.json`. Removed with the session. |
| Caches | `rby1-sim-NAME-renderer-{cache,ov-data,ov-pkg,logs,config}`, and `rby1-isaac-cache-VERSION-renderer-{compute-cache,kit-cache}`, shared with the renderers of other sessions ([Shared compile caches](#shared-compile-caches)). The first start compiles the renderer's shaders. |
| Window | A GUI session (no `--headless`) gives the renderer the X11 cookie and socket and the host IPC namespace; the plant then runs headless (`engine.headless = true`, `render_hz = 0` in its profile) and opens no window. A headless session's renderer draws off screen at `engine.render_hz`, or 30 Hz when that is 0. |
| Log | `renderer.log` in the session directory. |

The renderer only draws: it composes the references the plant's stage was built
from (the robot, its grippers, the ground), switches their physics off, and
moves every body to the newest pose of the stream at its frame rate. Closing its
window, a slow frame or a crash there leaves the physics thread and Core alone;
whether the session then ends is `--keep-running-without-viewer`'s choice. It
exits 5 when the stream it was drawing stops for 10 s plus the session's
`core.reset_settle_s` (a reset stops the stream for that settle and the world
reset), or when no pose arrives within 1500 s of its start (`--ready-timeout`,
if that is longer); the
dry run shows both as `--watchdog-s` and `--wait-s` of `docker.renderer`.
The external-force panel and the Play/Pause buttons
of the single-process window are not in the renderer; a reset is
`rby1-sim reset`.

`renderer.json` (`rby1.sim.renderer-status` 1.0, rewritten every second)
counts rendered frames, applied poses, their age (mean and maximum, from the
step's end to the frame that drew it) and the stream's received, stale and
rejected datagrams, and the pictures requested, written and given up. Touching
`/tmp/rby1-sim/renderer.capture` asks for one picture of the viewport in
`/tmp/rby1-sim/renderer.png` (renamed into place whole, a few frames later), for example
`docker exec rby1-sim-NAME touch /tmp/rby1-sim/renderer.capture`.

### `pull`

`--profile`, `--model`, `--engine`: what selects the image. The profile is
read and validated as for `run` (an invalid profile exits 3), but only
`[robot]` and `engine.name` matter: a key that `run` would refuse with this
release, such as `[protection]` with Core 0.12.0, does not stop a pull. A robot
or engine that `release.toml` pins no image for exits 4. The legacy environment
variables are not read. `--dry-run` prints the image and the `docker` command
line. `--build-local` builds the image locally instead (P3.06).

### `status`

Lists every session of the host, or the one `--session NAME` names, from the
three places a session lives: its labelled container and network, and its
session directory (`runner.pid`, `ready.json`). `--json` prints the status
document (below). Exit 0.

| State | Meaning |
|---|---|
| `ready` | Its `rby1-sim run` is alive, the container runs, `ready.json` is written |
| `starting` | Its `rby1-sim run` is alive and the session is not ready yet |
| `stopping` | Its `rby1-sim run` is alive and removing the session |
| `orphaned` | A container or network of the session without a live `rby1-sim run` (it was killed): `rby1-sim stop` removes them |
| `stale` | Only files of a session that has ended: `status` removes them (`cleaned`) |
| `stopped` | Nothing of the session exists (only for `--session`) |

A container whose run was killed shows as `orphaned` also when its session
directory is gone or belongs to another `HOME`: the container's launcher labels
name the run. `status` removes only stale files; it never stops or removes a
container or network. `rby1.sim.status` 1.3: `format`, `format_version`, `sessions`, each
with `name`, `state`, `container` (`name`, `state`: docker's state or `null`),
`network` (`name`, `exists`), `renderer` (`name`, `state`: the `--split-renderer`
container's docker state or `null`; added in 1.1), `runner` (`pid`, `alive`), the `ready.json`
fields `endpoint`, `published` (added in 1.3), `epoch`, `robot`, `image`, `headless`, `physics_dynamics` (added in 1.2), `started_at` (or
`null`), `state_dir`, `cleaned` (stale files removed) and `hint`.

### `stop`

`--session NAME` (default `default`). When the session's `rby1-sim run` is
alive, `stop` writes `stop.request` in the session directory and waits up to
60 s for the run's own cleanup. The run checks for the file five times a
second and ends as on TERM (exit 143). `stop` sends no signal, on any host: on
Windows a signal to another process terminates it without its cleanup. A run
is alive when its PID runs and started when `runner.pid` says. When the run is
gone, or does not end in time, `stop` removes the session's container
(`docker stop`, then `docker rm`) and network itself,
and, without a live run, the session files and the DEC-18 port locks that name
the container. Only objects with the session's label are touched. A session
that does not exist is not an error (exit 0); a container or network that
cannot be removed exits 3.

### `reset`

`--session NAME` (default `default`), on a `ready` session (exit 3 otherwise):

1. `docker exec` creates the plant's reset marker `/tmp/rby1-sim/reset` in the
   session container. The plant (Isaac Sim or MuJoCo) then resets its own Core as P1.08 does
   (cancel the running command, disable the control manager, power off; the
   plant's lines about it are repeated on stderr), resets the world and links
   again with epoch + 1, which resets Core's joint driver (delay line, previous
   q, inactive hold, wheel target; DEC-06).
2. `reset` waits until `ready.json` shows the new epoch (`--timeout SECONDS`,
   default 120). An Isaac Sim GUI session holds the reset world paused until
   you press Play; `reset` says so and waits. A MuJoCo session needs no Play.
3. In the session container, the image's Python powers the robot on again
   (`power_on(".*")`), which clears the simulated boards' protection latches as
   a power cycle of the robot does (DEC-31), and resets a control manager
   fault, as a power-cycled robot starts with a new, Idle control manager.
   `--no-power-on` leaves the robot powered off (the plant's reset alone):
   nothing is changed on Core after the plant's reset, so a control manager
   fault stays and `reset` exits 5.

Every Core call goes to `127.0.0.1:50051` inside the session's own network
namespace, so a reset never reaches the host's Core or another session's.
After the reset the robot is powered (unless `--no-power-on`), servo off, with
an Idle control manager: servo on and enable the control manager to move
again. Exit 0 when Core reports no fault (control manager not in a fault, no
protection latch on any joint); 5 when a fault is left (the joints are named),
when Core does not answer, or when the plant does not link again in time.

Known issue, fresh cache volumes (the first session on a host, or after
`docker volume rm`): a world reset can take longer there, and some resets
stalled until Core's 10 s plant-lost limit ended the session (`reset` and
`rby1-sim run` exit 5; seen in 2 of 5 resets on fresh caches, none of 43 on
warm ones). The cause is not confirmed. As a mitigation, engine images from
P3.10 on pause Core's link (PAUSE, plant protocol 10.2) before the world reset
starts, so a slow reset no longer trips that limit. A plant that hangs instead
of being slow is then no longer ended by Core: `reset` still exits 5 after
`--timeout`, but a reset from the GUI (Backspace) waits until you stop the
session. When the plant does not link again within `--timeout`, `reset` asks it
for a thread dump first ([Thread dump](#thread-dump)); please attach that dump
to a report.

Long settles (`core.reset_settle_s` up to 60 s): the plant sends no state to
Core while it waits, so it keeps the PAUSE alive for the whole settle (resent
every second) and Core's plant-lost limit stays stopped. A settle above the
default 0.5 s also raises that limit by as much, as a fallback for a PAUSE
that never arrives: `rby1-sim run` starts Core with `--lockstep-timeout-ms`
10000 plus the extra settle in milliseconds (24500 for 15 s, 69500 for 60 s),
which `--dry-run` shows in `docker.core`; `rby1-sim core restart` passes the
same. The raised limit holds for the whole session, not only for resets: Core
then also takes that long to end a session whose plant hangs while stepping.
The default settle keeps Core's own limit and command line. Engine images older
than the mitigation above paused Core's link only after the world reset: with
them, a settle of about 10 s or more ends the session with exit 5. A `reset` with
a long settle needs a `--timeout` above the settle plus the world reset; the
default 120 s covers 60 s.

### `core restart`

`--session NAME` (default `default`), on a `ready` session (exit 3 otherwise).
Restarts only the session's Core; Isaac Sim keeps running. Core is a child of
the session's `rby1-sim run`, so the command asks that run, through
`core-restart.request` in the session directory (as `stop` does), and the run
answers in `core-restart.state`:

1. With `--control-override JSON|FILE` (repeatable; a value that starts with
   `{` is JSON, anything else names a file that holds a JSON object): the
   patches are checked on the host, then merged over the image's control JSON
   in the session container by the image's own `rby1_sim` and written to
   `/tmp/rby1-sim/control/core-restart/<id>.json` there. A patch that fails a
   check exits 3 (4 for a document of another contract or robot), and Core is
   not touched. The given patches replace every layer the session started
   with: `run --control-override`, the profile's `[control_override]` and
   `[protection]`, and `--no-protection`; they apply to the image's control
   JSON. Without `--control-override` the new Core runs the control JSON the
   old one ran (the session's start document, or the one of an earlier
   restart); `--control-override '{}'` returns to the image's own.

   Only Core restarts, so the plant keeps the control JSON it started with.
   It applies some of its values itself: each joint's `physics.armature`,
   with friction model `engine` the joint friction values, and a safety bound
   on Core's torques made of `servo.torque_limit`, `physics.dynamic_friction`
   and `physics.viscous_friction` (it also sets the engine's effort limits to
   that bound). A document that changes `friction.model`, an armature, an
   engine-applied friction value, or raises a bound term is refused with exit
   4, before Core is touched: Core and the plant would run different physics,
   or the plant could fault on Core's larger torques. Restart the session with
   `rby1-sim run --control-override` for those. A lowered bound term is
   accepted with a note on stderr: the plant keeps its larger bound, which
   still passes every torque the new Core can send. Everything else is
   Core's alone: servo gains and delays, protection, observation, and with
   friction model `torque` or `none` the static friction and lowered dynamic
   and viscous friction. The check is conservative: with `none` a raised
   dynamic or viscous friction is refused too, although Core adds no
   friction then.
2. The run sends INT to Core (`app_main`) in the container (as Ctrl-C: Core
   flushes its log before it exits), KILL after 10 s,
   notes the restart in `core.log` and starts Core again. The plant notices
   the silence within 1 s, holds physics, and links to the new Core with
   epoch + 1 (plant protocol v1); `ready.json` follows.
3. `core restart` waits for the new epoch (`--timeout SECONDS`, default 120;
   a GUI session that is paused links once you press Play), relaying the
   plant's link lines on stderr, then prints the new Core's
   `[App] Control JSON: ... (effective sha256 ...)` line on stdout (a sweep
   tool reads which document runs from it) and checks that Core's gRPC port
   answers. With `--control-override` the hash
   must be the one step 1 computed (exit 4 otherwise). The command writes no
   other `effective sha256` text, so the last one in its output is Core's.

The restart stays open until the plant has linked to the new Core: its
`core-restart.request` is kept until then, and the run writes phase `linked`
to `core-restart.state`. Another `core restart` meanwhile exits 3. A command
that gives up (`--timeout`) withdraws its request, so a new restart may follow;
the session's end removes it too.

The new Core starts like a fresh one: powered off, servo off, Idle control
manager. Power on, servo on and enable the control manager to move again. Exit
0 when the new Core linked and answers; 3 the session is not ready, another
restart is in progress, or an invalid override; 4 an override of another
contract or robot, one the running plant cannot follow, or a Core that runs
another hash; 5 the run could not restart Core (it did not end; it is left
running), the session ended (a new Core that refuses its document exits, which
ends the session), or no new link in time (after a thread dump, as `reset`
does).

```text
$ rby1-sim core restart --session sweep --control-override '{"protection": {"enabled": false}}'
[App] Control JSON: /tmp/rby1-sim/control/core-restart/3f0c....json (effective sha256 87ec...)
```

### Thread dump

The plant prints `[Simulation] thread dump on request: SIGUSR1 to pid N` at
start. SIGUSR1 then writes the Python stack of every plant thread to its
stderr, which the run copies to `plant.log`, and the plant keeps running.
`reset` and `core restart` send it themselves when the plant does not link
again in time, and only to a plant that printed that line in the current run
(`plant.log` keeps earlier runs of the name, which start with
`[rby1-sim] session run started`; an older plant would end on SIGUSR1). By hand:

```bash
docker exec rby1-sim-NAME kill -USR1 N       # N from the line in plant.log
```

The dump shows Python frames only; for native frames (Kit, PhysX, the shader
compiler) run `py-spy dump --native --pid <host PID of the plant's python3>` on
the host with the rights to trace it, or `gdb -p` there.

### `doctor`

Takes the flags of `run` (and `--session`, `--image`) and checks what the
session `run` would start with them needs: settings resolve exactly as for
`run`, so an invalid profile exits 3 the same way. Adapted from the reference
release's `tools/doctor.py`.

| Section | Check | Fails when |
|---|---|---|
| host | Python, platform | Python older than 3.10 (other platforms than Linux x86_64 warn) |
| docker | `docker info` | Docker missing, not reachable without sudo (the fix names the `docker` group or rootless Docker), older than 20.10 |
| gpu | `nvidia-smi`, NVIDIA Container Toolkit, the GPU in a container of the image (`--gpus all`, `--network none`, never pulled) | Isaac sessions only: no GPU, no toolkit, no GPU in the container |
| disk | Free space at Docker's data root | Less than 40 GB while the pinned image still has to be pulled (a local `--image` is never pulled; less than 10 GB otherwise warns) |
| image | The image `run` would start: present, and the P3.07 label check (`--image`: `verify --built`) | A local `--image` that is missing, or a failed label check. A missing pinned image only warns (`run` pulls it); so does a pinned image older than the engine images |
| realtime | SCHED_FIFO in a container, asked for as `--fifo-priority` asks for it (`--ulimit rtprio=N`, no capability, the image's user) | Only with `--fifo`: sessions do not ask for real-time priority unless `--fifo-priority` is given, which is [not recommended](#real-time-priority-of-the-physics-thread) for Isaac Sim |
| display | `DISPLAY`, its socket in `/tmp/.X11-unix`, an X11 cookie (`xauth nlist`) | GUI sessions only (skipped headless and on hosts other than Linux) |
| ports | The SDK port and, with the gripper bridge, the gripper ports; with `--sdk-host`, that address | Bound on the host, or locked by a running session or harness (DEC-18); an address the host does not have or a broadcast address (one other machines can reach warns) |
| license | The stored NVIDIA Isaac Sim license consent | Never: no consent warns (`run` refuses until `--accept-nvidia-eula`) |
| gripper | User gripper folders in the checkout's old `assets/gripper/<name>/` layout, `gripper.name` | A `gripper.name` the engine image does not carry (old folders warn: user grippers move with P3.12b) |

Every failure and warning names its fix. `--json` prints `rby1.sim.doctor`
1.0: `format`, `format_version`, `rby1_sim_version`, `host` (`platform`),
`session` (`name`, `robot`, `engine`, `image_ref`, `headless`, `ports`),
`checks` (each `section`, `name`, `status`: `ok`, `warn`, `fail`, `skip` or
`info`, `detail`, `fix`), `summary` (count per status) and `ok`. Exit 0 when
no check failed, 3 otherwise.

## Exit codes

The [DEC-08](decisions.md#exit-codes) codes:

| Code | When |
|---|---|
| 0 | Success, `--help`, `--version`, a dry run |
| 2 | Unknown or abbreviated flag, misspelled command, invalid flag value, contradicting flags |
| 3 | Invalid profile or environment value, invalid `--control-override` JSON, `release.toml` missing, `docker` missing, `docker pull` failed; for `run`: no license consent, a session of the name running, a host port taken or locked, an `--sdk-host` this host does not have, no usable X display for the GUI, `docker run` failed; `doctor`: a failed check; `reset`, `core restart`: the session is not ready; `core restart`: an invalid `--control-override`, another restart in progress; `stop`: something of the session could not be removed |
| 4 | A key `run` or the started image's Core cannot honour (its Core labels; `release.toml`'s Core for an image without them; judged after the pull for an image not yet on the host), a robot or engine with no pinned image, a command or option of a later plan stage; for `run`: an image that fails the label check, or a pinned image older than the engine images with the plant; `core restart`: an override of another control contract, or a new Core that runs another document than the override's |
| 5 | `run`: the session was not ready in time, or the plant or Core ended it (their own code passes through otherwise); `reset`: a fault left after the reset, Core not answering, or no new link in time; `core restart`: Core not restarted, the session ended, no new link or no gRPC answer in time |
| 130, 143 | `run`: stopped by INT (Ctrl-C) or TERM. A session ended by `rby1-sim stop` also makes `run` exit 143, the same code as a TERM to it, while `stop` itself exits 0; with `--split-renderer`, a renderer that got TERM ends the session with 143 too |
| 70 | Internal error (a bug): the traceback goes to stderr |

A command of a later plan stage exits 4 for the same reason as a profile key of
a later stage: this release cannot honour it, and a newer one will. This use of
exit 4 is a proposal in the DEC-08 rules that awaits owner approval. The
message names the stage:

```text
$ rby1-sim pull --build-local
[rby1-sim] ERROR: rby1-sim pull --build-local is not in this release yet (plan stage P3.06, local overlay build); pull the published image instead
```

`run` resolves every setting before it refuses, so an invalid profile still
reports its own code.

## Dry-run document

`rby1-sim run --dry-run` prints one JSON object on stdout, format
`rby1.sim.session-plan` version 1.4 (P3.09 added the session fields to the
provisional 0.1, P3.12b the gripper folder fields, P5.03 the renderer). Notices and deprecation lines go to stderr.
[DEC-20](decisions.md#contract-version-policy) applies: a new field is a minor
version, a changed or removed one a major version.

| Field | Content |
|---|---|
| `format`, `format_version` | `"rby1.sim.session-plan"`, `"1.4"` (1.1 since P3.12b: `settings.gripper.dir`, `session.gripper_asset`; 1.2 since P5.03: `session.renderer`, `session.docker.renderer`; 1.3: `shared` of each volume; 1.4: `settings.core.sdk_host`) |
| `command` | `"run"` |
| `rby1_sim_version` | Package version |
| `host.platform` | Python's `sys.platform` (`linux`, `darwin`, `win32`) |
| `session` | `name`, `container` (`rby1-sim-NAME`), `sdk_endpoint` (as `endpoint` in `ready.json`); for `run` also `network`, `image_ref` (what `docker run` starts), `state_dir`, `ready_file`, `published`, `gripper` (`cmd_port`, `state_port` and their `source`, or `null` without the gripper bridge), `gripper_asset` (the user gripper folder mounted for the plant: `name`, `origin`, `host_dir`, `container_dir`, or `null` for a shipped, built-in or absent gripper), `volumes`, `x11` (`display`, `cookie`, `socket_dir`, or `null` headless), `privacy_consent`, `renderer` (as in `ready.json`, plus `volumes` and `run_volume`; `null` without `--split-renderer`), `docker` (`network`, `run`, `core`, `renderer`: the command lines without the `docker` executable; `renderer` is `null` without `--split-renderer`) and `nvidia_eula` (`accepted`, `consent_file`) |
| `robot` | `model`, `version`, `display_name` |
| `image` | `engine`, `ref`, `digest`, `pinned_ref` (`ref@digest`), `repo_tag`, and the `core_version`, `core_commit`, `sdk_version`, `isaac_version` of `release.toml` |
| `profile` | The profile file that was read, or `null`: a path as given with `~` expanded, a bare name as `${XDG_CONFIG_HOME:-$HOME/.config}/rby1-sim/profiles/NAME.toml` |
| `settings` | The resolved profile keys by section (`engine`, `link`, `core`, `gripper`, `debug`), except `[protection]` and `[control_override]`, which appear under `control_overrides`. `gripper.dir` is `null` when unset. |
| `control_overrides` | The control JSON merge patches in merge order, each with its `source` (`PROFILE: [control_override]`, `PROFILE: [protection]`, `--control-override`, `--control-override #N` when given more than once, `--no-protection`; the same text the plant's messages use) and `patch`, in the shape of the Core control JSON v1 schema: profile `[protection] enabled` becomes `protection.enabled`, and `[protection.joints] NAME` becomes `joints.NAME.protection.enabled`. Only with a Core image that reads control JSON. |
| `sources` | Dotted key → where its value came from: `default`, `default (release.toml)`, `profile`, `env RBY1_…`, `cli --flag`, `forced by the host darwin` |
| `notices` | The notices printed on stderr, such as the forced headless mode |

`rby1-sim pull --dry-run` prints the same format with `command = "pull"` and
the fields `robot` (`model`, `version`), `image` and `docker` (the command line
it would run).

The snapshots in `tests/cli/snapshots/` show complete documents.
