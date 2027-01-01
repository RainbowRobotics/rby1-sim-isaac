# The simulator with `docker run` and rby1-sdk

An engine image is a whole simulator: one `docker run` starts the plant (MuJoCo or Isaac Sim) and rby1 core beside it,
and a client needs rby1-sdk and nothing else of this repository. Decisions: [DEC-93 and
DEC-94](decisions.md#engines-images-and-platforms).

**Not published yet.** No engine image of this version is on Docker Hub. Until one is, `IMAGE` below is an image you
built yourself ([image.md](image.md)). The published `0.12.0` images do not work this way; the
[README](../README.md#with-a-published-image) says how to start them.

## Which image

| Image | Use it for | Needs |
|---|---|---|
| Core image, `rby1-sim` | first try, SDK development, CI: the robot alone, in the MuJoCo built into rby1 core | Docker |
| MuJoCo engine image, `rby1-sim-mujoco` | the gripper bridge, faster than real time, the plant of this repository | Docker |
| Isaac Sim engine image, `rby1-sim-isaac` | Isaac Sim's physics, rendering and assets | Docker, an NVIDIA GPU, its driver and the [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html) |

Each image holds one robot: Model A v1.2, M v1.2 or M v1.3, named in its tag.

Use [`rby1-sim run`](cli.md) instead when you want an Isaac Sim window, several sessions that are kept apart and
checked for you, or a restart of rby1 core alone.

## Start

```bash
# MuJoCo
docker run --rm --name rby1 -p 127.0.0.1:50051:50051 IMAGE

# Isaac Sim, without a window. Read the NVIDIA license first: ACCEPT_EULA=Y is your acceptance of it (see below)
docker run --rm --name rby1 --gpus all --shm-size 2g --stop-timeout 30 -e ACCEPT_EULA=Y \
  -p 127.0.0.1:50051:50051 \
  -v rby1-isaac-cache-6.2.0-compute-cache:/isaac-sim/.nv/ComputeCache \
  -v rby1-isaac-cache-6.2.0-kit-cache:/isaac-sim/kit/cache \
  IMAGE

# The Core image: the command follows the image name. Images before this version do not know --headless
docker run --rm --name rby1 -p 127.0.0.1:50051:50051 IMAGE ./app_main sim --headless
```

The simulator can be used when it prints

```text
[rby1-sim] ready: SDK on port 50051 of this container (rby1 core 0.12.0, epoch 1); ...
```

Then, in another terminal:

```bash
pip install rby1-sdk
python3 -c "
import rby1_sdk
robot = rby1_sdk.create_robot('127.0.0.1:50051', 'm')  # 'a' for Model A
print(robot.connect(), robot.get_robot_info().robot_model_name)"
```

The first start of Isaac Sim compiles GPU code for minutes ([README](../README.md#first-start-with-empty-caches)). The two
named volumes keep the result; `rby1-sim run` uses the same ones. Use named volumes, not host directories: a new
volume takes the owner the image expects (uid 1234).

## Use

| Task | Command |
|---|---|
| Reset the robot and the world | `docker exec rby1 rby1-reset`, then servo on and enable the control manager |
| Stop | `docker stop rby1`, or Ctrl-C |
| Restart the simulator and rby1 core | `docker restart rby1` |
| In the background, for CI | add `-d`; wait until `docker inspect -f '{{.State.Health.Status}}' rby1` prints `healthy`, with a time limit of your own |
| A second simulator | another `--name` and another host port: `-p 127.0.0.1:50681:50051` |
| Options of the simulator | after the image name: `--gripper`, `--control-override '{"protection":{"enabled":false}}'`, `--no-realtime` (MuJoCo); `IMAGE --help` lists them |
| A host without internet | `docker save IMAGE \| gzip > image.tar.gz`, and there `docker load < image.tar.gz` |

`rby1-reset` cancels a running command, powers the robot off, resets the world and powers the robot on again. It exits 0
when no fault is left, 3 when there is no simulator to reset, and 5 when the simulator did not come back or a fault is
left.

`healthy` means that a client can use the simulator: the plant is linked with rby1 core and the SDK port answers. It says
nothing about the robot, so a control manager fault is healthy. Docker does not act on it.

### A client in another container

Put it into the simulator's network, where the address stays `127.0.0.1:50051`:

```bash
docker run --rm -it --network container:rby1 CLIENT_IMAGE
```

The ROS 2 driver needs it this way: it takes only `127.0.0.1:50051` or `localhost:50051` for a simulator. With Docker
Compose:

```yaml
services:
  sim:
    image: IMAGE
    stop_grace_period: 30s   # Isaac Sim closes for about 10 s; Compose would kill it after 10
  client:
    image: CLIENT_IMAGE
    network_mode: "service:sim"
    depends_on:
      sim:
        condition: service_healthy
```

For Isaac Sim add `shm_size: 2g`, the two volumes and a [GPU
reservation](https://docs.docker.com/compose/how-tos/gpu-support/). Write `ACCEPT_EULA: "Y"` into your own file after you
have read the license, not as `${ACCEPT_EULA}`: Compose would take a value that some other program left in your shell.

### The gripper

`--gripper` loads the RB gripper. Publish its command port too, `-p 127.0.0.1:5007:5007/udp`, and use `SimDynamixelBus("sim")`
of this repository's `rby1_sim` package in place of rby1-sdk's `DynamixelBus` ([README](../README.md#gripper-bridge)). A
gripper of your own (Isaac Sim) is a folder mounted into the container:

```bash
-v /path/to/my_hand:/run/rby1-sim/grippers/my_hand:ro       # before the image name; readable by uid 1234
--gripper --gripper-name my_hand --gripper-dir /run/rby1-sim/grippers        # after it
```

### Windows and macOS

The MuJoCo and Core images are Linux containers that need no GPU, so Docker Desktop should run them. Nobody has tested
that yet (DEC-48). In PowerShell write the command on one line.

## Who can reach the robot

The SDK port has **no authentication**: whoever reaches it can move the robot.

- `-p 127.0.0.1:50051:50051` opens it for this host only. `-p 50051:50051` opens it for your whole network, past `ufw`.
- From another PC use an SSH tunnel: `ssh -L 50051:127.0.0.1:50051 HOST`.
- Docker before version 28 lets hosts of the same network segment reach ports published on `127.0.0.1`
  ([Docker](https://docs.docker.com/engine/network/port-publishing/)). Update it, or use a firewall, on a shared network.
- Other containers on Docker's default network can reach the port too. Where that matters, `docker network create` one for
  the simulator and add `--network`.

## The NVIDIA license

Isaac Sim starts only after you accept the
[NVIDIA Isaac Sim Additional Software and Materials License](https://www.nvidia.com/en-us/agreements/enterprise-software/isaac-sim-additional-software-and-materials-license/).
`-e ACCEPT_EULA=Y`, typed by you, is the acceptance; without it the container exits 3 and prints the link. No image, script or
example file of this repository sets it for you. `rby1-sim run` asks in its own way and ignores the variable in your
shell. NVIDIA's usage data collection stays off.

## How it ends

Nothing is restarted inside the container: when the plant or rby1 core ends, the other one is stopped and the container
ends.

| Exit code | Meaning |
|---|---|
| 0 | the simulator ended by itself without an error: `--steps`, a closed window, `--help` |
| 2 | unknown flag or value |
| 3 | configuration: no license consent, a setting that misses the image's rby1 core, no display for a window |
| 4 | mismatch of versions or models |
| 5 | rby1 core or the simulator was lost, or the simulator ended by itself in a fault |
| 70 | internal error |
| 125 | from Docker itself: the container did not start. Usually port 50051 is in use (publish another: `-p 127.0.0.1:50681:50051`) or Docker has no GPU support |
| 130, 143 | you stopped it: Ctrl-C, `docker stop` |
| 137 | killed: by you, by Docker when a stop took too long, or for lack of memory |

`docker stop` waits 10 s by default, and Isaac Sim needs about that long to close: `--stop-timeout 30` in the command above
gives it the time. Leave `--restart` off: Docker cannot tell a wrong setting from a lost peer and would start the same
error again.

`docker logs rby1` holds the lines of both processes: those of rby1 core begin with a date in brackets. The Isaac Sim plant
prints a line every second; for long runs add `--log-opt max-size=10m --log-opt max-file=3`.

## For developers

`-e RBY1_SIM_CORE=external` starts the plant alone, which then waits for an rby1 core that you start in its container. This
is how `rby1-sim run` uses the images. [image.md](image.md#entry-point-and-exit-codes) describes the entry point.
