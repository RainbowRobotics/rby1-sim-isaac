# Migrating to `rby1-sim` sessions

This page is for users of `v0.12.0-isaac6.2.0` and older repository tags, and of a `dev` checkout from before the
torque plant. It says what changed with phase P3 of the simulator redesign, what became of the flags and variables of
`docker/run.sh` and `docker/run_sdk.sh`, and how to go back. The changes ship with the first `sim-vX.Y.Z` release
([RELEASING.md](RELEASING.md)). [migration_p1.md](migration_p1.md) has the changes of phase P1 (exit codes, profile,
package layout, reset), which still hold where this page says nothing else.

## In short

| | Before | Now |
|---|---|---|
| Start | `./docker/run_sdk.sh` | `rby1-sim run` ([cli.md](cli.md)). The scripts still work until rby1-sim 2.0.0 and start the same thing. |
| Image | Holds rby1 core; the scripts mounted `src/` and `assets/` of the checkout | An engine image holds rby1 core, the simulator and the assets. Nothing is mounted. |
| Joint servo | In the simulator (Python) | In rby1 core; the simulator applies the joint torque it gets ([control-json.md](control-json.md)) |
| Network | The host's (`--network=host`) | One private network per session; the SDK port is published on `127.0.0.1` unless `--sdk-host` says otherwise |
| `docker/run.sh` alone | Moved the robot without rby1 core | Starts rby1 core too and plays the same motion as an SDK example |
| Caches | `~/docker/isaac-sim`, with `sudo` or an ACL | Docker volumes |

> **No published image works with this version yet.** The `0.12.0`, `0.11.0` and `0.10.7` images hold no simulator,
> so `rby1-sim` and the scripts of this checkout refuse them with exit 4. Use them with their own repository tag
> ([Going back](#going-back)), or build an engine image from an rby1 core image that has plant protocol v1
> ([image.md](image.md)); no such core image is published yet.

## Checklist

| If you ... | Then |
|---|---|
| use a published image | Stay on its repository tag for now: `git checkout v0.12.0-isaac6.2.0`. |
| start the simulator from a script of your own | Replace `docker/run_sdk.sh` by `rby1-sim run`. The script prints the command it runs. |
| start it in CI or on a server without a window | With the next release, `docker run` of an engine image does it without this repository ([docker.md](docker.md)). |
| connect from another machine | The SDK port is on `127.0.0.1` only. Forward it: `ssh -L 50051:127.0.0.1:50051 SIMULATOR_HOST`. On a network you trust, `--sdk-host ADDRESS` opens it instead; it has no authentication ([cli.md](cli.md#a-client-on-another-pc)). |
| start `app_main isaac` yourself next to `docker/run.sh --udp` | Do not: a session starts the rby1 core of its image. To run another one, build an engine image from it. |
| edit `src/` or `assets/` and restart | Rebuild the image (`python -m rby1_sim.image build`); a session does not see the checkout. |
| set `RBY1_SERVO_PROFILE`, `RBY1_FF_DELAY`, `RBY1_FRICTION_MODEL` or another servo variable | Use `--control-override`; the error names the key ([below](#environment-variables)). |
| watch UDP 5005 or 5006 on the host | They are inside the container now. Wait for `ready.json` instead ([cli.md](cli.md#sessions)). |
| set `PRIVACY_CONSENT=Y` | It is not consent any more. Add `--privacy-consent` to each run ([below](#nvidia-usage-data)). |
| run several simulators on one host | Give each a name and a port: `rby1-sim run --session lab --sdk-port 50681`. |
| parse the exit code of the scripts | See [exit codes](#exit-codes). |

## The launch scripts

`docker/run.sh` and `docker/run_sdk.sh` are deprecated and will be removed in rby1-sim 2.0.0
([deprecations.md](deprecations.md)). Until then they translate their arguments and start `rby1-sim run`. Each start
prints a `FutureWarning` with the exact `rby1-sim` command; `./docker/run_sdk.sh --help` prints the tables below, and
`--dry-run` shows the session without starting it.

```console
$ HEADLESS=1 ./docker/run_sdk.sh --image rby1-sim-isaac-local:0.12.0-m_v1.3-isaac6.2.0
docker/run_sdk.sh:0: FutureWarning: docker/run_sdk.sh is deprecated and will be removed in rby1-sim 2.0.0; use
rby1-sim run instead (docs/migration_p3.md). This run is: rby1-sim run --headless --session isaac --image ...
```

They need Python 3.11 or newer on the host, or Python 3.10 with the package `tomli`; `pip install -e .` in the
checkout brings `tomli` and the `rby1-sim` command. They need neither `sudo` nor `xhost`.

- The session is called `isaac`, so that its container keeps the name `rby1-sim-isaac`. Commands in another terminal
  name it: `rby1-sim stop --session isaac`.
- `run_sdk.sh` is `rby1-sim run`: the simulator and rby1 core.
- `run.sh --udp` is the same. It used to start the simulator alone and wait for an rby1 core that you started.
- `run.sh` without `--udp` starts the session and then plays
  [examples/demo_trajectory.py](../examples/demo_trajectory.py) in it once: the body and head hold the zero pose
  while the wheels ramp up for 20 s, run for 10 s and stop. The session stays up afterwards. The gripper part of the
  old motion is [examples/gripper_example.py](../examples/gripper_example.py).

### Flags

| Flag | Becomes |
|---|---|
| `--image TAG` | For an image `release.toml` pins: `--model` of its robot, so that it is pulled and checked by digest; a `--model` or a profile that names another robot exits 4. For another engine image on this host: `--image` and `--model`. An image of an earlier release is refused ([below](#images-of-earlier-releases)). |
| `--udp` | Dropped: a session always runs with rby1 core. |
| `--state-ip`, `--gripper-state-ip` | Dropped for this host (`127.0.0.1`); another address exits 2. The gripper state goes back to the program that sent the command. |
| `--state-port`, `--cmd-port` | Accepted without effect, with a notice: the link is inside the container. |
| `--gripper-name NAME` | Also adds `--gripper`, as before. |
| every other flag | Passed on. All flags of `rby1-sim run` work, for example `--sdk-port`, `--sdk-host` and `--session`. |

### Environment variables

A flag wins over its variable, and an empty variable counts as unset, as before.

| Variable | Becomes |
|---|---|
| `IMAGE_NAME` | `--image` |
| `HEADLESS=1` | `--headless` |
| `PROFILE` | `--profile` |
| `GRIPPER_NAME` | `--gripper --gripper-name NAME` |
| `SIM_GRIPPER` | `1`: `--sim-gripper`, `0`: `--no-sim-gripper`; both win over the profile. Unset, `gripper.bridge` of the profile counts (default: on); the old scripts turned the bridge on with `--gripper`. |
| `PROTECTION=0` | `--control-override '{"protection":{"enabled":false}}'`. A `--control-override` flag comes after it and wins. New in this version. |
| `CONTAINER_NAME` | `--session NAME`. The container is called `rby1-sim-NAME`; a name that starts with `rby1-sim-` stays as it is. |
| `CPUSET` | `--cpuset-cpus` |
| `READY_TIMEOUT` | `--ready-timeout`. Without it a session has 900 s instead of 300 s. |
| `PRIVACY_CONSENT` | No effect, with a notice: it is not consent. Add `--privacy-consent` to a run to send usage data to NVIDIA ([below](#nvidia-usage-data)). |
| `IMAGE_CHECK=0` | `--allow-mismatch`: start an engine image that fails the label check. It does not start an image without a simulator. |
| `RBY1_PHYSICS_DEVICE`, `RBY1_REALTIME`, `RBY1_TIMING_LOG`, `RBY1_UDP_INLINE_RECV`, `RBY1_GRPC_RESET_SETTLE_SECONDS`, `RBY1_SIM_GRIPPER_CMD_PORT`, `RBY1_SIM_GRIPPER_STATE_PORT` | Read by `rby1-sim run` as before, deprecated as before ([deprecations.md](deprecations.md)). |
| `RBY1_SIM_GRIPPER_HOST` | No replacement needed: the gripper state goes back to the program that sent the command. For this host it has no effect and prints a line that says to unset it; another address exits 3. |
| `ISAAC_HOST_DIR`, `CACHE_CHOWN` | No effect, with a notice: the caches are Docker volumes. |
| `DOCKER_TTY` | No effect: a session needs no terminal. |
| `RBY1_ISAAC_DIR` | Exits 3 for another checkout than the script's own: a session mounts none. |
| `APP_MAIN_IN_CONTAINER` | Exits 3 for another path than the image's own `app_main`. |
| `RBY1_SERVO_PROFILE`, `RBY1_FF_DELAY`, `RBY1_PD_VELOCITY_WINDOW`, `RBY1_FRICTION_MODEL`, `RBY1_FRICTION_VELOCITY_EPS` | Exit 3. The servo runs in rby1 core; the message names the control JSON key and, where one override is enough, the `--control-override` to use. |

`ACCEPT_EULA` in the environment is still not a consent: add `--accept-nvidia-eula` once, if you accept the NVIDIA
license. A consent that the scripts stored earlier is the one `rby1-sim` reads.

### NVIDIA usage data

Isaac Sim can send usage data to NVIDIA. Started by this repository's commands, it does so only in a run with
`--privacy-consent` (DEC-88):

- `PRIVACY_CONSENT=Y` in your environment used to be enough for the scripts. It has no effect now, and `rby1-sim run`
  prints a notice when the variable is set. If you want to send the data, add the flag to each run; it is not stored.
- Isaac Sim's app files turn the collection on, and `PRIVACY_CONSENT=N` in a container does not turn it off when the
  simulator runs under Isaac Sim's `python.sh`, as it always has here. **Earlier containers of this repository could
  therefore send anonymous usage data also with `PRIVACY_CONSENT=N`.** Sessions now set
  `OMNI_TELEMETRY_DISABLE_ANONYMOUS_DATA=1`, and so does the engine image itself.
- A plant or renderer that you start yourself (`src/simulation.py --udp`, `python -m rby1_sim.isaac`) keeps the data
  off as well. These have no `--privacy-consent`; `OMNI_TELEMETRY_DISABLE_ANONYMOUS_DATA=0`, Kit's own switch, is what
  the commands with the flag give them.
- Consents that other Omniverse software stored in `~/.nvidia-omniverse/config/privacy.toml` do not count: the plant
  and the renderer override them without the opt-in, and leave the file as it is.
- Not covered: images of an earlier release, and the development tools of `tools/` that start Isaac Sim themselves
  outside an engine image or their own wrapper script. Give those `OMNI_TELEMETRY_DISABLE_ANONYMOUS_DATA=1` in the
  environment (`docker run -e`) to keep the data off.
- The pip path ([isaac-pip.md](isaac-pip.md#license-dec-45)) follows the same rule.

### Exit codes

The scripts exit with the code of `rby1-sim run` ([cli.md](cli.md#exit-codes)). The codes are those of
[migration_p1.md](migration_p1.md#3-model-registry-and-exit-codes); the cases that are new or moved:

| Code | When |
|---|---|
| 2 | A flag `rby1-sim run` does not have, `--state-ip` of another host |
| 3 | A removed variable, no usable Python, no license consent, a port or session name in use, no X display without `--headless`, `docker run` failed (Docker's 125) |
| 4 | An image of an earlier release, or one that fails the label check |
| 5 | The session was not ready in time or the simulator ended with 0 before it was ready; rby1 core or the simulator is lost |
| 130, 143 | Ctrl-C; `kill`, and `rby1-sim stop` from another terminal |

## Images of earlier releases

Up to `0.12.0` an image holds rby1 core only, and the simulator came from the checkout. A session has no checkout to
mount, so these images are refused with exit 4 (`IMAGE_CHECK=0` does not change that). The message names the
repository tag whose scripts start the image:

| Image tag | Repository tag |
|---|---|
| `0.12.0-*-isaac6.2.0` | `v0.12.0-isaac6.2.0` |
| `0.11.0-*-isaac6.2.0` | `v0.11.0-isaac6.2.0` |
| `0.10.7-*-isaac6.1.0-r1` | `v0.10.7-isaac6.1.0-r1` |
| `0.10.7-*-isaac6.1.0`, `0.10.7-*` | None; see "Supported images" in the [README](../README.md#supported-images) |

## What changes for an SDK client

- The endpoint stays `127.0.0.1:50051`, and the rby1-sdk API is the same. If the port is taken, `rby1-sim run` exits 3
  and suggests a free one.
- The servo of rby1 core simulates the protection of the joint boards (jam, current, position error, input), so a
  motion that would trip a robot trips here too. `rby1-sim reset` clears a trip; `--no-protection` turns the
  protection off for a session.
- `rby1-sim reset` powers the robot on again after the reset; servo on and enable the control manager as after a
  start. Backspace in the GUI resets as before.
- `rby1-sim core restart` restarts rby1 core alone, with other servo settings if you give them.
- The gripper bridge answers the program that sent a command. For a session with another SDK port than 50051 use
  `SimDynamixelBus.for_session(NAME)`, which reads the session's gripper port.

## Caches and disk space

The first session of a host fills new Docker volumes, so its start takes minutes, as after a new installation
([README](../README.md#first-start-with-empty-caches)). The directory `~/docker/isaac-sim` (or your
`ISAAC_HOST_DIR`) is not used any more; delete it when you no longer run an older release. Its files belong to uid
1234, so this can need `sudo`. `docker volume ls --filter label=com.rainbow-robotics.rby1.shared_cache` lists the
volumes sessions share.

## Going back

```bash
git fetch --tags
git checkout v0.12.0-isaac6.2.0
./docker/run_sdk.sh --image 0.12.0-a_v1.2-isaac6.2.0
```

The scripts of that tag use host networking and accept the NVIDIA license and the usage data collection for you.
[ROLLBACK.md](ROLLBACK.md) has the full procedure.
