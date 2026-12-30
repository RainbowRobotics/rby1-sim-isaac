# Isaac Sim from pip (experimental)

Status: experimental (P5.07; its rate gate passed on 2026-12-22 with a reduced install), 2026-12-27. Linux only. Nothing here is a release
gate, and the command line and its JSON may change without notice.

The engine images carry Isaac Sim, the plant and rby1 Core in one container
([image.md](image.md), [cli.md](cli.md)). The pip path runs the plant on the
host instead, from an Isaac Sim pip install in a Python venv, and keeps rby1
Core in a container of a Core image. Use it to develop the plant against the
Isaac Sim of your own venv without building an engine image.

## How it is wired

```text
host                                         bridge rby1-sim-pip-NAME (gateway G on the host, Core at C)
plant  python -m rby1_sim.isaac
  state, HELLO -> C:56005 ---------------->  Core  app_main isaac --plant-bind 0.0.0.0 --state-port 56005
  commands     <- G:56006 <----------------  Core  --plant-host G --cmd-port 56006
  reset (gRPC) -> 127.0.0.1:50691 -------->  C:50051 (published on 127.0.0.1 only)
SDK clients    -> 127.0.0.1:50691
```

- No host networking. Core gets a bridge network of its own; only its gRPC
  port is published, on 127.0.0.1.
- The 2 ms link does not go through a published port. On a Linux host, the
  host reaches a container of a local bridge at its address, and the container
  reaches the host at the bridge gateway. So the link needs no docker-proxy and
  no NAT.
- The plant binds its command port on the gateway address only (`--cmd-bind`),
  not on every address. Core binds every address of its own network namespace
  (`--plant-bind 0.0.0.0`, [DEC-57](decisions.md#runtime-contracts)). That
  namespace holds only the bridge and its loopback.
- The host's shared ports stay untouched: gRPC 50051 and UDP 5005-5008. The
  defaults are the "P5 pip path" row of the
  [port allocation](decisions.md#port-allocation): 50691 for the SDK, 56005
  for state and 56006 for commands. Each port is locked as DEC-18 describes.
- Docker Desktop (macOS, Windows) runs containers in a VM that the host cannot
  route to, so this layout does not work there.

Note: the plant binds the bridge gateway address, not 127.0.0.1. Linux accepts
a datagram for any local address on any interface. So another machine that
routes the bridge subnet to this host could reach the command port. This
setup is for a developer machine on a trusted network.

## Requirements

| What | Why |
|---|---|
| Linux x86_64 with glibc 2.35 or newer (Ubuntu 22.04 or newer) | `isaacsim` 6.2.0.0 ships `cp312` wheels tagged `manylinux_2_35_x86_64`, `manylinux_2_35_aarch64` and `win_amd64` only ([sources](#sources)). This path was tried on x86_64 only. |
| Python 3.12 | `isaacsim` 6.2.0.0 declares `Requires-Python ==3.12.*`. |
| An NVIDIA GPU and driver that Isaac Sim 6.2 supports | As for the engine images. |
| Docker Engine on the same Linux host | It runs Core and its network. |
| A Core image with plant protocol v1 in torque mode (P2 or newer), built by Core's simulator image recipe and labelled with its robot | The published 0.12.0 Core images stop with exit 4 (`not implemented in this Core build (0.12.0): --plant-protocol torque`). |
| Disk: about 37 GB free during the install, about 25 GB of it for the venv | `isaacsim[all]==6.2.0.0` with its dependencies took 8.7 GB (4.1 GB to download, 168 packages; measured 2026-12-22). The three `extscache` wheels unpack to 15.1 GB (7.4 GB to download; read from the wheels' file lists). The first start adds about 0.9 GB of compiled shaders and CUDA kernels. The 11.5 GB of wheels come on top while installing: pip keeps every wheel in its temporary directory until it ends, also with `--no-cache-dir`. Without that option pip stores them a second time, in its cache. The peak is added up from these sizes, not measured. |
| Internet on the first start | Kit looks up an extension it does not find installed in NVIDIA's registry, and downloads it. |

[P5.07 measurements](#p507-isaac-plant-from-pip-headless) list what was installed for the runs below: less than this, for lack of disk.

## Install

In a checkout, in a Python 3.12 venv:

```bash
python3.12 -m venv ~/venvs/rby1-isaac && . ~/venvs/rby1-isaac/bin/activate
pip install --no-cache-dir -e ".[isaac]" --extra-index-url https://pypi.nvidia.com
# with uv: uv pip install -e ".[isaac]" --extra-index-url https://pypi.nvidia.com --index-strategy unsafe-best-match
```

- pip downloads to `TMPDIR` (default `/tmp`). If that is small, for example a
  tmpfs, point it at a disk with 12 GB free: `TMPDIR=~/tmp pip install ...`
  (the directory must exist). uv downloads to its own cache instead; its peak was not
  measured.
- The extra `isaac` installs `isaacsim[all,extscache]==6.2.0.0` and the `sdk`
  extra. The plant uses `rby1-sdk` to reset Core.
- `extscache` is needed. With `isaacsim[all]` alone Kit ends during
  startup: `No versions of isaacsim.anim.robot.schema that satisfies:
  isaacsim.exp.base-6.2.0`. NVIDIA's registry does not have that extension; the
  `isaacsim-extscache-kit` wheel does. `run` checks that the three `extscache`
  packages are installed and stops with exit 3 and the install command if one is
  missing.
- `extscache` stores each versioned library three times as full copies (for
  example `libnvrtc.so`, `.so.12` and `.so.12.8.61`). A tool that hardlinks
  identical files saved 3.4 GB here.
- Some dependencies of `isaacsim-core` exist only on NVIDIA's index. One is the
  pre-release `opencv-python-headless-noffmpeg==4.14.0.94rc3`. Without
  `--extra-index-url` the install fails.
- `isaacsim[all]` pulls MuJoCo 3.12, while the `mujoco` extra pins 3.2.0 to
  match Core (DEC-11). Keep the MuJoCo plant in a venv of its own.
- Install from a checkout (`-e`). The robot and gripper assets are read from
  the checkout's `assets/`, and a wheel does not carry them.

## License (DEC-45)

Kit checks its license on first use (`isaacsim/kit/kit_app.py`). It reads
`OMNI_KIT_ACCEPT_EULA`; without it, Kit asks on the terminal. A supervised
plant has no terminal, so `run` handles consent itself:

1. Read the NVIDIA Omniverse License Agreement. It is `LICENSE.txt` in the
   installed `isaacsim` package, and online at
   <https://docs.omniverse.nvidia.com/dev-guide/latest/common/NVIDIA_Omniverse_License_Agreement.html>.
   Also read the NVIDIA Isaac Sim Additional Software and Materials License that
   the engine images use:
   <https://www.nvidia.com/en-us/agreements/enterprise-software/isaac-sim-additional-software-and-materials-license/>.
2. If you accept them, run once with `--accept-nvidia-eula`. This stores
   `nvidia_omniverse_eula_accepted = true` and the time in
   `${XDG_CONFIG_HOME:-~/.config}/rby1-sim/consent.toml`. That is the file of
   the images' consent, but the key is a separate one: consent for the images
   does not cover the pip path.
3. After that, `run` sets `OMNI_KIT_ACCEPT_EULA=YES` for the plant process
   only. `OMNI_KIT_ACCEPT_EULA` in your shell does not count as consent here.
   Without the stored consent, `run` stops with exit 3.

NVIDIA's anonymous usage data is off unless you add `--privacy-consent` to a
`run` ([DEC-88](decisions.md#licensing-and-publishing)); the flag is not stored. The
pip build of Isaac Sim has it on by default (`isaacsim/apps/isaacsim.exp.base.kit`,
`[settings.telemetry]`: `enableAnonymousData = true`), so without the flag `run` sets
`OMNI_TELEMETRY_DISABLE_ANONYMOUS_DATA=1` for the plant, whatever your shell has.
With the flag it sets the variable to `0`, unless your shell has it: an opt-out
of your own stays. `PRIVACY_CONSENT` is
not consent: it is a switch of NVIDIA's container scripts, a text search of the
installed package did not find it, and `run` says so when it is set.

Consents that other Omniverse software stored in
`~/.nvidia-omniverse/config/privacy.toml` do not count either. Without the flag the
plant also starts Kit with
`--/structuredLog/privacySettingsFile=<rby1_sim>/common/usage_data_off.toml`: Kit reads
that file after the one in your home, and it wins. Your file is not changed. Tried in
an engine image without a network, with a file in the home that consents to everything
and a user ID: Kit followed it when its anonymous data setting was off
(`--/telemetry/enableAnonymousData=false`), and all three consents were false, without
a user ID, once the plant's argument was there. With the app's own setting and the
variable they were false in both cases. Kit's transmitter did not start in these runs,
so what it makes of such a file was not seen; Kit's documentation says that it gets the
same argument. A pip run with such a file was not tried.

With the variable set by hand, and with no `privacy.toml`, Kit still started its transmitter with
`--/telemetry/enableAnonymousData=true` on the command line, but the transmitter
stopped at once with `consent was disabled for all categories - exiting`
(`isaacsim/kit/logs/omni.telemetry.transmitter.log`, which each run overwrites; the
last run's was read). All runs below used the variable. What a start without it
sends was not tried, and `run` has not been started since it sets the variable
itself.

## Use

```bash
python -m rby1_sim.isaac_pip plan --core-image rby1-sim:<version>-m_v1.3        # what run would start (JSON)
python -m rby1_sim.isaac_pip link-check --core-image rby1-sim:<version>-m_v1.3  # the link, without Isaac Sim
python -m rby1_sim.isaac_pip run --core-image rby1-sim:<version>-m_v1.3 --headless --accept-nvidia-eula
python -m rby1_sim.isaac_pip stop                                                # what a killed run left
```

- `plan` prints the session as JSON (`rby1.sim.pip-plan` 0.1, a draft): the
  Core container, the plant command line, the ports and the files. It starts
  nothing.
- `link-check` starts Core and an engine-less plant for `--duration-s`
  seconds (default 60). The plant speaks plant protocol v1 exactly as the
  Isaac plant does. It reports the step period (p50/p99/max), the steps that
  missed their deadline (a period over 1.5 physics periods, 3 ms), the link
  round trip (p50/p99) and the load average, and writes the same numbers to
  `run/link-probe.json`. Judge the link by those. The plant paces itself at
  500 steps/s and a late step catches up, so its steps per second read 500
  whenever the mean step fits in 2 ms, even with stalls: they are paced, not a
  throughput. It needs numpy, not Isaac Sim, so you can check a host before
  the 25 GB install.
- `run` starts Core and the Isaac plant and stays in the foreground. Ctrl-C,
  TERM or HUP stop the plant first (Kit's shutdown, 30 s), then Core. The
  session is ready when the plant has linked to Core and Core's gRPC port
  accepts connections; after the link, the port is checked once a second, as
  `rby1-sim run` does. `run` then prints the SDK endpoint, `127.0.0.1:50691`.
  - `--headless` runs without a window. Without it, Kit opens a window on
    `DISPLAY` directly, since the plant runs on the host. That was not tried.
  - `--physics-thread` turns on the P5.01 physics thread. Its pose stream is
    off on the host. Its status file is `run/physics.json` in the session
    directory.
  - Arguments after `--` go to the plant unchanged, for example
    `-- --physics-device cpu` or `-- --kit-args "..."`. Gripper flags
    (`--gripper`, `--sim-gripper`, `--gripper-name`, `--gripper-dir`,
    `--gripper-cmd-port`, `--gripper-state-port`) are refused with exit 2: on
    the host a gripper bridge would use the shared ports 5007/5008.
  - To reset the world, run `touch <session directory>/run/reset`.
- `stop` removes what a run left behind when it was killed: Core's container,
  the network and the port locks. It also stops the plant if it still runs. A
  killed `run` takes its plant down too (the plant gets TERM when the run
  dies). Core's container stays until `stop`.
- `--session NAME` (default `pip`) runs several sessions, each with its own
  `--sdk-port`, `--state-port` and `--cmd-port`.

The session directory is `${XDG_STATE_HOME:-~/.local/state}/rby1-sim/_pip/NAME/`.
`rby1-sim status` skips it. It holds:

- `profile.toml`: the plant's settings.
- `core/`: a copy of the control JSON and URDF out of the Core image, so the
  plant and Core read the same documents.
- `run/`: the reset marker, `physics.json` and `link-probe.json`. The next `run`
  or `link-check` of the session deletes the last two when it starts.
- `plant.log`, `core.log` and `plant.pid`.

Exit codes follow DEC-08, as `rby1-sim run` reports them:

- The plant's own code when the plant ended the session. If the plant ended
  with 0 before the session was ready, the code is 5.
- Core's code when Core ended the session. If Core ended with 0, the code is 5.
- 5 when the session was not ready within `--ready-timeout`, which a first
  start that still compiles GPU code extends while it makes progress (at most
  1500 s in all).
- 130, 143 or 129 after INT, TERM or HUP.
- 3 for a busy port, a held lock, a missing Docker object, missing consent, or an
  `isaacsim` or `extscache` package that is not installed.
- 4 for an image that is not a labelled Core image, or an `isaacsim` or
  `extscache` version other than 6.2.0.0.

### The plant's host options

The plant entry point (`python -m rby1_sim.isaac`) has three options for a
plant outside the engine image. `run` passes them; inside an image nobody needs
them, and without them nothing changes:

| Option | Default | Meaning |
|---|---|---|
| `--cmd-bind IP` | 127.0.0.1 when `--state-ip` is a loopback address, else 0.0.0.0 | Address the command port binds. |
| `--core-dir DIR` | `/opt/rby1/core/app` (the image's) | Core's install to read `sim/control/` and the URDF from. |
| `--run-dir DIR` | `/tmp/rby1-sim` | Where the plant writes the reset marker, `physics.json` and the pose layout. |

## Not in this path

- `rby1-sim status`, `reset`, `core restart` and `ready.json`.
- The gripper bridge and user grippers. The session profile sets
  `[gripper] enabled = false` and `bridge = false`.
- `--control-override` and `[protection]`.
- `--split-renderer`.
- SCHED_FIFO: the host's `ulimit -r` decides it. It is often 0, and then the
  physics thread warns and runs on the normal scheduler. Nothing is lost:
  `--fifo-priority` is
  [not recommended](cli.md#real-time-priority-of-the-physics-thread).

## Checked

| Check | Result | Tag |
|---|---|---|
| `link-check`, M v1.3, Core image from the P2 integration branch, 30 s and 120 s | Period p50 2.00 ms. Period p99 2.7 ms (30 s) and 3.7 ms (120 s). Period max 4.1 ms and 13.0 ms. Round trip p50 0.44 ms, p99 1.7 ms and 3.3 ms. No step of 50 ms or more. Load average 26 and 31 on a shared host, so provisional. Missed deadlines were not counted yet. | [시뮬] |
| `link-check`, as above, 60 s, with the missed-deadline count | Period p50 2.00 ms, p99 2.27 ms, max 6.8 ms. 60 of 30000 steps (0.2 %) over 3 ms. No step of 50 ms or more. Round trip p50 0.51 ms, p99 1.61 ms. Load average 21.5, so provisional. The paced rate was 500.0 steps/s. | [시뮬] |
| Host sockets during `link-check` (`ss`) | Only `udp <gateway>:56006` and `tcp 127.0.0.1:50691`. Nothing on 5005-5008 or 50051. | [시뮬] |
| SDK through the published port during `link-check` | `rby1_sdk` connects to 127.0.0.1:50691 and reads the robot info (M, 26 joints) and the state. | [시뮬] |
| Stopping | INT removes the container, network and locks. After SIGKILL of the run, the plant ends by itself, and `stop` removes the rest. | [시뮬] |
| A Core 0.12.0 image | Stops at startup with Core's exit 4 and its message. | [시뮬] |
| `run --headless` with the Isaac plant, M v1.3 | Starts, links to Core and runs. **The rate gate passes**, 3 of 3 runs: 500.0 steps/s with `--physics-thread` (DEC-89: 495 or more) at load average 22-32, with a reduced install; [details](#p507-isaac-plant-from-pip-headless). Earlier runs the same day: 450 steps/s in the default loop, 498 with `--physics-thread`, at load average 31-42. | [시뮬] |
| SDK through 127.0.0.1:50691 during those runs | 26 joints, power and servo on, a `right_arm_6` move of 0.2 rad settled within 4.1e-4 rad, 10 s of state at 100 Hz: 1000 states, largest gap 16 ms, no repeated stamp. | [시뮬] |
| Host sockets during those runs, on the session's and the shared ports only | `udp <gateway>:56006` and `tcp 127.0.0.1:50691`. Nothing on 5005-5008 or 50051. Other ports were not checked, so this does not show what else Kit opens. | [시뮬] |
| Session plan, runner, consent, link probe against a mock Core, host options | Unit tests. | [오프] |

### P5.07: Isaac plant from pip, headless

**Passed** [시뮬]: 3 of 3 runs at 500.0 steps/s with `--physics-thread`, against 495 or more
([DEC-89](decisions.md#acceptance-rules)). Measured 2026-12-22, M v1.3, `--headless`, normal
scheduler, no gripper, 120 s per run, with the servo on and the torso and both arms moving the
whole time. An engine image session was timed next to each pip run in the same way.

| Run | Steps/s | Period p50 | p99 | max | Steps of 50 ms or more | Load average (mean) |
|---|---:|---:|---:|---:|---:|---:|
| pip 1 | 500.0 | 1.94 ms | 3.68 ms | 16.6 ms | 0 | 32 |
| pip 2 | 500.0 | 1.94 ms | 3.64 ms | 15.3 ms | 0 | 26 |
| pip 3 | 500.0 | 1.94 ms | 3.67 ms | 8.4 ms | 0 | 22 |
| engine image, 3 runs | 500.0 each | 1.93-1.94 ms | 3.59-3.60 ms | 6.6-7.3 ms | 0 | 26-28 |

The periods count from the start of the session, the rate over the 120 s.

- The load was higher than the little other load the gate assumes, so the runs passed under
  harder conditions.
- **The install was reduced again**: a venv of 10.3 GB with 259 extensions of
  `isaacsim-extscache-kit`, a CPU build of `torch`, and no ROS 2, UCX, Pink or CAD converter
  extensions. Every extension that was started came up. The full install (about 37 GB free
  while installing) did not fit and is not measured.
- The pass is for this configuration only: another model, the gripper (which this path does not
  carry) and a window were not measured.

#### Earlier runs

These came first, and the threshold was set after them. They were measured 2026-12-22 on one
RTX 5090 and 64 CPU threads, shared with other work.
M v1.3, plant protocol v1 torque, a local Core 0.12.0 image of the P2 integration
branch, `--headless`, no rendering, normal scheduler (`ulimit -r` is 0). No step
took 50 ms or more in any run.

The SDK client was active for about the first 14 s of its two runs: power and servo
on, the move, 10 s of state. It then powered the robot off and left, and the rest of
the run was measured without a client. The other two runs had no client at all.

| Run | Steps/s | Period p50 | p99 | max | Over 3 ms | Load average |
|---|---:|---:|---:|---:|---:|---|
| First start, default loop, 40 s, no client | 445 | 2.07 ms | 5.14 ms | 12.9 ms | 2017 of 17970 | 46-52 |
| Default loop, 59 s, client for the first 14 s | 450 | 2.03 ms | 4.86 ms | 12.4 ms | 3203 of 26453 | 31-42 |
| `--physics-thread`, 74 s, client for the first 14 s | 498 | 1.93 ms | 4.15 ms | 10.2 ms | not counted | 36-39 |
| Default loop, `-- --no-realtime`, 30 s, no client | 491 | 1.88 ms | 4.43 ms | 10.0 ms | 1030 of 14845 | 38-39 |

- The 498 steps/s were measured at load average 36-39, with the reduced install below and with the servo on for the
  first 14 s only, so they were no pass. The three runs above are.
- The unpaced run reached 491 steps/s, so the default loop had little headroom at
  this load. The cost of a step in that same loop also varied between runs: mean
  2.16 ms in the paced run and 2.01 ms in the unpaced one. The runs followed one
  another on a shared host, one per configuration and with different clients, so
  they cannot rank the default loop, the physics thread and the unpaced loop.
- With the physics thread the step itself took p50 1.34 ms and p99 3.05 ms; the rest
  of the period is the lockstep exchange with Core and the pacing wait.
- The engine image fell short in the same way on this host under load (P5.09: real-time
  factor 0.84-0.89 for M v1.3, [p5.09.md](acceptance/p5.09.md)), in the default loop. The runs above compare the
  two with the physics thread.
- **Start:** ready 138 s after the first `run`, of which 95 s waiting for the
  background GPU compile, and 30-35 s with filled caches.
- The compile gate reads Kit's cache next to `CARB_APP_PATH`, which a pip start does
  not set. It reported 0 MB of growth while `isaacsim/kit/cache` grew to about
  0.8 GB, and relied on CPU time and the CUDA JIT cache alone.
- The periods of the default loop come from a measurement hook outside this repository
  that timed every step; those of the physics thread from `run/physics.json`.

**The install of these earlier runs was not the documented one either.** The shared disk had no room for 25 GB, so
the venv held only 219 of the 465 extensions of `isaacsim-extscache-kit` (what
`isaacsim.exp.base.python` depends on), a CPU build of `torch` 2.11.0 instead of
the CUDA one, and none of the ROS 2, UCX, Pink and CAD converter extensions. In
addition `isaacsim.core.experimental.primdata` was missing by mistake: Isaac Sim
enables it from code, not as a dependency. 14 extensions that build on it
(experimental prims, motion generation, sensors, replicator) failed to start. The
plant uses none of them, and the SDK move worked, but a repeat should use the full
install.

To repeat it, on a host with little other load:

```bash
python -m rby1_sim.isaac_pip run --core-image rby1-sim:<version>-m_v1.3 --headless --physics-thread
# in another terminal: steps, stalls and period p50/p99/max, updated every 10 s and once more at the end
python -m json.tool "${XDG_STATE_HOME:-$HOME/.local/state}/rby1-sim/_pip/pip/run/physics.json"
```

- `physics.json` is always of the current or the last run: a new session deletes the
  old file. It appears when the physics loop starts, and only with `--physics-thread`;
  the default loop writes none.
- Keep the servo on and a motion running for the whole measured time.
- List every socket of the plant and its child processes (`ss -tulpn`, by the PID in
  `plant.pid`), not only the ports named here.

## Sources

Checked 2026-12-21 and 2026-12-22:

- <https://pypi.org/pypi/isaacsim/6.2.0.0/json>: `requires_python ==3.12.*`,
  wheel files and tags, the extras (`all`, `extscache`, ...).
- <https://pypi.nvidia.com/isaacsim-extscache-kit/>: the
  `isaacsim_extscache_kit-6.2.0.0-cp312-none-manylinux_2_35_x86_64.whl` wheel,
  5 498 171 418 bytes. The `kit-sdk` wheel is 1 637 838 920 bytes and the
  `physics` wheel 258 641 318 bytes.
- The installed package: `isaacsim/kit/kit_app.py` (`check_eula`,
  `OMNI_KIT_ACCEPT_EULA`), `isaacsim/LICENSE.txt` (NVIDIA Omniverse License
  Agreement) and `isaacsim/VERSION`. VERSION reads
  `6.2.0-rc.14+release.52805.02189a84.gl`, the same as `/isaac-sim/VERSION` of
  the engine images.
