# Isaac Sim engine image

`docker/isaac.Dockerfile` builds the Isaac Sim engine image `rby1-sim-isaac` (plan task P3.06); the MuJoCo engine
image has [its own section](#mujoco-engine-image). The Isaac Sim image holds:

| Part | Path in the image | From |
|---|---|---|
| NVIDIA Isaac Sim | `/isaac-sim` | `nvcr.io/nvidia/isaac-sim`, pinned by digest in the Dockerfile (`release.toml` `[isaac] version` names the same release) |
| rby1 Core (`app_main`, control JSON, `build_info.json`) | `/opt/rby1/core` (`<exe_dir>` = `/opt/rby1/core/app`) | `/root/exe` of a Core image `rby1-sim` of the same robot |
| rby1_sim (the plant) | `/opt/rby1/sim/src` | this checkout, installed by pip with its metadata |
| USD assets | `/opt/rby1/sim/assets` | the robot's own USD and `grippers/rb_gripper` of this checkout (P5.06) |
| rby1-sdk Python package | `/opt/rby1/sim/site-packages` | the PyPI wheel `release.toml` `[sdk] version` pins |
| Entry point | `/opt/rby1/sim/bin/entrypoint.sh` | `docker/isaac/` |
| Kit Python that keeps the exit code | `/opt/rby1/sim/bin/kit_python.sh` | `docker/isaac/` (see below) |
| Licenses and notices | `/opt/rby1/sim/licenses/` | `LICENSE` and `NOTICE` of this checkout (rby1_sim) and `docker/isaac/NOTICE.md` (every part of the image, NVIDIA and third-party notices). Core brings its own notices and an SPDX SBOM in `/opt/rby1/core/app/licenses/` |
| Legacy Core path | `/opt/rby1-sim-isaac/sdk` → `/opt/rby1/core` | kept for the deprecation window (DEC-10, DEC-16) |

The default install stays a `docker pull` of the published image by digest (DEC-24). Building the image locally,
below, is the alternative: for a Core you built yourself, or to avoid redistributing the image.

Unlike the images up to 0.12.0, this image runs the `rby1_sim` package it contains. It does not run a `src/`
mounted from a checkout: see [Legacy invocations](#legacy-invocations).

## Building it locally

You need Docker with BuildKit (`docker buildx`), the Core image `rby1-sim` of the robot (built from the rby1 Core
sources with their `tools/sim-image/build.sh`, or pulled), and a clean checkout of this repository:

```bash
PYTHONPATH=src python -m rby1_sim.image build --model m_v1.3 --core-image rby1-sim:0.12.0-m_v1.3
# image=rby1-sim-isaac-local:0.12.0-m_v1.3-isaac6.2.0

PYTHONPATH=src python -m rby1_sim.image build --model m_v1.3 --core-image rby1-sim:0.12.0-m_v1.3 --check
# docker buildx build --check only: the Dockerfile linter, nothing is built
```

The command

- reads the Core image's labels, refuses a Core image of another robot (exit 4) and passes them on;
- sends the committed tree of `HEAD` as the build context (`git archive`), so no uncommitted edit, untracked file
  or user gripper reaches the image; a work tree with changes is refused (exit 3) unless you pass
  `--allow-dirty`, which builds the work tree and marks the `sim.commit` label `-dirty`. The tree is exported to
  a temporary directory under `--work-dir` (default: the system temp dir, `$TMPDIR`) and removed afterwards;
- builds under a temporary name and gives the image its name only after the check of
  [What is checked](#what-is-checked) has passed on the built image and the image's own Python (Isaac Sim's
  `python.sh`) has imported `rby1_sdk` and `rby1_sim` in a container without network. That import runs only when
  the target platform is the platform of the Docker host; for a cross build it is skipped with a note that
  prints the command to run on a host of the target platform;
- never pushes. The default name `rby1-sim-isaac-local:<core>-<robot>_v<version>-isaac<version>` is not the
  published repository; `--tag` picks another.

Extra `docker buildx build` arguments go after `--`, for example `-- --progress=plain`. `--platform` selects the
target platform (default `linux/amd64`); the builder stages run on the build platform and only download or copy
files for the target, so a cross build needs no emulation. The Core image must have a variant for the target
platform (BuildKit resolves `--core-image` for it). Only the import check above would need emulation, which is why
a cross build skips it.

`docker buildx build --load` needs the Isaac Sim base on the host. CI cannot afford that (see
[Building it in CI](#building-it-in-ci)); a local build can.

How the Dockerfile keeps the image small and rebasable:

- The final stage has no `RUN`, only `COPY --link` of five trees: skeleton, Core, rby1-sdk, assets and rby1_sim
  (most stable first). No layer repeats another's files (the earlier image carried Core twice through a
  `chown -R` layer), and a base update can rebase the layers without rebuilding them.
- Each tree is assembled with its owners in a builder stage: the Core, package and asset files belong to the
  container user 1234; `/opt`, `/opt/rby1` and `/opt/rby1/sim` stay root's.
- The builder stages start from a small Python image (`BUILDER_BASE`, pinned by digest), not from Isaac Sim. They
  run pip under the base's interpreter path and pip release (`BASE_PYTHON`, `BASE_PIP_VERSION`), so the trees hold
  the same files pip in the base would write, down to the `#!` line of the console script. The rby1-sdk wheel is
  picked for `PYTHON_VERSION`, the Python of the base. No build runs the base to check these three:
  `tests/image/test_dockerfile.py` holds them as read from each base digest and fails when `ISAAC_BASE` changes
  without them (its comment has the command that reads them). The import check above, in a local build on a host
  of the target platform, is the only check that runs the base's Python.
- The Isaac Sim cache and log directories (`/isaac-sim/.cache`, `/isaac-sim/.nv/ComputeCache`,
  `/isaac-sim/kit/cache`, `/isaac-sim/.local/share/ov/{data,pkg}`, `/isaac-sim/.nvidia-omniverse/logs`) exist and
  belong to 1234, so a new named volume mounted there takes that owner without `sudo` or a `chown` container.
  Keep them in volumes: with empty caches Isaac Sim compiles GPU code in the background on every start, and the
  plant waits for that before it links with Core (README, "First start with empty caches").
- `pip install --no-deps`: Isaac Sim bundles numpy, which `rby1_sim` and `rby1_sdk` use; pip must not replace it.

For Model M v1.3 the image adds about 0.37 GB to the Isaac Sim base: Core 0.30 GB, the USD 0.04 GB, rby1-sdk
0.03 GB, rby1_sim and the rest under 0.01 GB (layer sizes of `docker history`, uncompressed).

## Building it in CI

`.github/workflows/images.yml` builds every image `release.toml` pins, for `linux/amd64` and (experimental,
DEC-47) `linux/arm64`, on GitHub-hosted runners. A hosted runner has about 14 GB of free disk, less than the Isaac
Sim base, so the build never loads the image and never downloads the base:

```bash
python tools/ci/image_build.py isaac --model m_v1.3                         # Core from release.toml, else a stub
python tools/ci/image_build.py isaac --model m_v1.3 --core-image rby1-sim:0.12.0-m_v1.3
python tools/ci/image_build.py isaac --model m_v1.3 --platform linux/arm64  # the stub Core has no executable
```

With `--core-image`, the Core is copied from the image's variant for `--platform` (pulled for it when the image is
not on the host). A Core image without that variant, or one whose `app_main` is built for another architecture,
is refused with exit 4: the label checks alone would pass an x86-64 Core inside an arm64 image.

The tool runs on a temporary `docker-container` builder of its own and

1. exports the `delta` stage of the Dockerfile (everything the image adds to the base, with owners and modes) and
   checks it: the labels the image will carry against the `build_info.json` and control JSON in it (the
   `verify --built` check), the owners of the layout, and the 0.4 GB size limit;
2. builds the `runtime` stage with `--output type=cacheonly`: the whole image assembles;
3. checks the builder's records (`docker buildx du`): the Isaac Sim base must not have been downloaded, which only
   holds while the final stage is `COPY --link` only.

Because the base is never downloaded, CI does not run the base's Python. The `PYTHON_VERSION`, `BASE_PYTHON` and
`BASE_PIP_VERSION` pins are checked against the base only by the table in `tests/image/test_dockerfile.py` (unit
job) and by the import check of a local build.

The Core comes from the `core_image` `release.toml` pins for the model, or from `--core-image`. While no labelled
Core image is published (the 0.12.0 pins have none), a stub Core stands in: a `build_info.json` and a control JSON
without `app_main`. The job then checks the build and the layout, not a Core. Nothing is pushed: publishing is a
separate promotion workflow with required reviewers (DEC-17), not part of this repository yet.

Exit codes: 0 ok, 3 Docker, git or `release.toml` problem, 4 a check failed.

## Following new Core images

`.github/workflows/core-image-bump.yml` (P3.15b) looks at Docker Hub once a day for a newer Core image in the
`rby1-sim` repository. A Core version counts when every model `release.toml` pins has a tag
`<core>-<robot>_v<version>` of it, and each of those images carries the Core labels of that model and version.
Release candidates (`-rc.N`) are skipped. For the newest such version above `[core] version`, the workflow pushes
the branch `bump/rby1-sim-<core>` and starts the CPU CI (`ci.yml`) on it. It uses no secret, only the run's
`GITHUB_TOKEN`: a branch pushed with that token starts no workflow, so the CI run is started explicitly.

The bump sets `[core]` version and commit and pins each model's Core image by digest (`core_image`, with its
`control_sha256`; schema 1.1). It leaves the engine image pins alone. Before the branch can be merged, the engine
images are built from the new Core images, promoted by digest (DEC-17) and pinned, and the `[core]` summary is
written. When the Core was built against another rby1-sdk commit, the commit message says so: the assets and the
rby1-sdk pins are then re-synced by hand. A branch that exists already is never touched again.

The same steps run without the network, from files:

```bash
python tools/ci/hub_bump.py poll --tags-file tags.json --labels-file labels.json --plan bump.json
PLAN=bump.json REMOTE=/path/to/a/test/remote.git tools/ci/hub_bump_push.sh
```

`tags.json` is a Docker Hub tag page (`{"results": [{"name": ..., "digest": ...}]}`) or a list of such entries;
`labels.json` maps a tag to its image labels.

Exit codes (DEC-08) of both tools: 0 ok (also when there is nothing newer, or the branch exists already), 3
Docker Hub, a file or a git step failed (remote unreachable, push refused), 4 an image contradicts its tag or the
plan names an unexpected branch.

The CPU CI on a bump branch runs the whole test suite on the bumped `release.toml`. Tests of the file format, the
image check and the bump itself therefore edit frozen 0.12.0 pins (`tests/fixtures/release-1.0.toml`), and only
the tests of the checkout read its live pins.

## Isaac Sim base notes

Isaac Sim 6.2.0, the base of this image (`release.toml` `[isaac] version`), checked in the pinned base:

- Ubuntu 24.04, Python 3.12, numpy 2.3 bundled with Isaac Sim. Core is built on Ubuntu 22.04 and runs on this base
  unchanged (newer glibc, the libraries it needs are in the base). The plant and `rby1_sdk` use the bundled numpy,
  which is why rby1-sdk is installed with `--no-deps` into its own directory.
- The plant uses `isaacsim.core.api`, `isaacsim.core.prims` and `isaacsim.core.utils`. Isaac Sim 6.0 moved them to
  `extsDeprecated/`; 6.2.0 still loads them, a later major release may not. The successor is
  `isaacsim.core.experimental.*`; [isaac-core-api.md](isaac-core-api.md) lists every use and the migration cost.
- The base pulls from `nvcr.io` without a login. Only if a pull fails with `unauthorized`, log in with an NGC API
  key (`docker login nvcr.io`, user `$oauthtoken`).
- The base is a multi-architecture image, but NVIDIA supports Isaac Sim on arm64 only on DGX Spark (not on Jetson),
  so the arm64 images are experimental (DEC-47). The driver each release needs is on NVIDIA's
  [Isaac Sim requirements](https://docs.isaacsim.omniverse.nvidia.com/6.2.0/installation/requirements.html) page.

## Labels

`com.rainbow-robotics.rby1.*` keys. The Core labels repeat the Core image's labels, key for key; Core derives each
from its `build_info.json`, so the check compares them with the `build_info.json` the engine image holds.

| Label | Value | Group |
|---|---|---|
| `robot`, `model_version` | `m`, `1.3` (as `build_info.json` names them) | Core |
| `core.version`, `core.commit` | Core version and 40-hex commit | Core |
| `sdk.commit` | rby1-sdk commit Core is built with | Core |
| `control.sha256` | sha256 of the control JSON file in the image (`build_info.json` `control_json.file_sha256`) | Core |
| `control.servo_model` | servo model of that control JSON | Core |
| `engine` | `isaac` | engine |
| `core.image` | `<reference>@sha256:<digest>` of the Core image the Core was copied from | engine |
| `sim.version`, `sim.commit` | rby1_sim package version and the commit it was built from (`-dirty` for a work tree) | engine |
| `sdk.version` | rby1-sdk Python wheel in the image | engine |
| `isaac.version` | Isaac Sim release of the base | engine |

The OCI labels `org.opencontainers.image.{title,description,vendor,version,revision,base.name}` say the same in
standard form (`version` = `sim.version`, `revision` = `sim.commit`, `base.name` = the Isaac Sim base by digest).
No label holds a path, an address or an author e-mail (DEC-27, DEC-28).

## What is checked

`python -m rby1_sim.image verify` (P3.07) is the check that `rby1-sim run` makes before it starts an image (P3.09;
`--image` takes the `--built` form, see [cli.md](cli.md#sessions)). `pull` does not check yet. It reads the image with `docker image inspect` and copies
`build_info.json` and the control JSON it names out of a created, never started container:

```bash
PYTHONPATH=src python -m rby1_sim.image verify --model m_v1.3                        # the image release.toml pins
PYTHONPATH=src python -m rby1_sim.image verify --model m_v1.3 --image IMAGE --built  # a local build
```

| Check | Refused when |
|---|---|
| Digest | the image does not answer to the digest `release.toml` pins |
| Core labels vs the Core in the image | a Core label is missing or differs from `build_info.json`; `control.servo_model` differs from `servo_model` of the control JSON `build_info.json` names, or that file is not in the image |
| Engine labels | one is missing, or `engine` is not `isaac` |
| Robot | the image is of another robot than `--model` |
| Release pins (images with `core_image` in `release.toml`) | `core.version`, `core.commit`, `sdk.commit`, `sdk.version`, `isaac.version`, `core.image` (by digest) or `control.sha256` differs from `release.toml` |

A problem exits 4 (DEC-08) and names the label and both values. `--allow-mismatch` reports the problems as
warnings and goes on: for developers running an image on purpose. `--built` checks a local build without the
release pins: its labels describe its Core, and it is of the robot asked for.

Images pinned before the labels existed (the 0.12.0 images, without `core_image` in `release.toml`) are checked by
digest only, and the check says so.

`release.toml` schema 1.1 adds the two keys a labelled image needs in `[[images.isaac]]`; a file that uses them
says `schema_version = "1.1"`:

```toml
schema_version = "1.1"

[[images.isaac]]
robot = "m"
version = "1.3"
ref = "rainbowroboticsofficial/rby1-sim-isaac:<core>-m_v1.3-isaac6.2.0"
digest = "sha256:<engine image digest>"
repo_tag = "sim-vX.Y.Z"
core_image = "<Core image repository>@sha256:<Core image digest>"
control_sha256 = "<64 hex: control_json.file_sha256 of its build_info.json>"
```

## Entry point and exit codes

Started with plain `docker run`, the image is a whole simulator ([docker.md](docker.md), DEC-93). `entrypoint.sh`
checks the license consent (exit 3 without `ACCEPT_EULA=Y`, DEC-94) and runs the supervisor
(`rby1_sim.container.supervisor`) as PID 1. The supervisor starts the plant with the arguments of `docker run`, `--udp`
and, where the container has no `DISPLAY`, `--headless`; it starts Core once the plant waits for one, and ends the
container when either ends. The plant tells it the state of its link, and the arguments its Core needs, through
`/tmp/rby1-sim/link.json`, a file internal to the image that the `HEALTHCHECK` and `rby1-reset` read too.

| The entry point runs the plant alone | Who asks for it |
|---|---|
| `RBY1_SIM_CORE=external` | `rby1-sim run`, which starts Core itself with `docker exec` for its own log and `core restart` |
| `renderer` as the first argument | the renderer container of a session (P5.03) |
| `--help`, `--print-config` | no simulator starts, so these need no license consent either |

`isaac_plant.sh` runs the plant, `python -m rby1_sim.isaac` (the same entry as `src/simulation.py` of a checkout),
under Isaac Sim's `python.sh`. `python.sh` reports every failure as exit 1; the script recovers the plant's own code
(DEC-08: 2 usage, 3 configuration, 4 mismatch, 5 Core lost, 70 internal) through a status file, so the launch scripts
no longer need to.

The image replaces the `HEALTHCHECK` of its base, which looks for a line of NVIDIA's streaming app in a log that the
plant does not write, so that the container stayed `unhealthy` for its whole life.

The image sets `OMNI_TELEMETRY_DISABLE_ANONYMOUS_DATA=1`: Isaac Sim's app files turn anonymous usage data on, and
`PRIVACY_CONSENT` is read only by NVIDIA's own start scripts, which this entry point does not use. `rby1-sim run
--privacy-consent` sets it to `0` (DEC-88). While it is not `0`, the plant and the renderer also override
consents that a mounted home has in `~/.nvidia-omniverse/config/privacy.toml`.

`docker stop` (TERM) and Ctrl-C (INT) reach the plant. Below the supervisor the container then ends with 143 or 130 once
both processes have; a plant that runs alone ends it with its own code (or `docker stop` runs out of time). Once Isaac Sim has started, the plant and the renderer
(`renderer` argument, P5.03) replace Isaac Sim's own INT handler, which would end the process with 0 at once: INT
and TERM end them through their close path within 15 s, with 130 (128 + INT) or 143 (128 + TERM). Before that,
Ctrl-C raises Python's KeyboardInterrupt.

A tool that runs a script of its own in the image (`docker run --entrypoint ...` or `docker exec`) runs it with
`/opt/rby1/sim/bin/kit_python.sh <script> [arguments]` instead of `/isaac-sim/python.sh`. It sets up the same
environment (it sources `python.sh`) and then replaces itself with Kit's Python, so the container or the `docker
exec` ends with the script's own code where `python.sh` would report 1, and signals reach the script directly.
`tools/acceptance/plant_replay.sh` and `tools/golden/harness.sh` mount it from the checkout, so they keep the code
on images built before it was added, the 0.12.0 images included.

`app_main` is at `/opt/rby1/core/app/app_main`; `/opt/rby1-sim-isaac/sdk/app/app_main` still works through the
legacy link.

## Legacy invocations

An older checkout or tool cannot start this image the old way. Where the image can tell, it exits 4 with a message that
names what to use:

| Invocation | Why it cannot work |
|---|---|
| `src/` mounted at `/opt/rby1-sim-isaac/app` (`docker/run.sh` of a checkout from before P3.13) | the image runs its own `rby1_sim`, and the mounted sources would be silently ignored |
| `rby1-sim run` of a `dev` checkout from before DEC-93 (2027-01) | it starts Core itself and does not tell the image, which then starts one too: the session ends with exit 3, `Address already in use`. Update the checkout |
| `--entrypoint /opt/rby1-sim-isaac/entrypoint.sh` | the entry point of the old images, which ran the mounted `src/simulation.py` |

Use `rby1-sim` of the image's release, or keep the old checkout and start an image of its release (see its README,
"Supported images").

## MuJoCo engine image

`docker/mujoco.Dockerfile` builds the MuJoCo engine image `rby1-sim-mujoco` (plan task P4.05) for the
[MuJoCo plant](mujoco.md). It needs no GPU and no NVIDIA license, and stays under 2 GB (Model M v1.3 about 0.96 GB,
Model A v1.2 about 0.79 GB on Core 0.12.0). It holds:

| Part | Path in the image | From |
|---|---|---|
| Ubuntu 22.04, Python 3.10, Mesa, `tini` | `/` | `ubuntu:22.04`, pinned by digest in the Dockerfile |
| MuJoCo and its Python dependencies | `/opt/rby1/sim/venv` | PyPI wheels pinned in `docker/mujoco/requirements.txt`; `mujoco` is Core's version (DEC-11) |
| rby1-sdk Python wheel | `/opt/rby1/sim/venv` | PyPI, the `[sdk] version` of `release.toml` (build argument `RBY1_SDK_VERSION`); for the world reset's Core calls ([mujoco.md](mujoco.md#world-reset)) |
| rby1 Core (`app_main`, `libmujoco.so.<version>`, MJCF, control JSON, `build_info.json`) | `/opt/rby1/core` | `/root/exe` of a Core image `rby1-sim` of the same robot |
| rby1_sim (the plant) | `/opt/rby1/sim/src` | this checkout, installed by pip with its metadata |
| Licenses and notices | `/opt/rby1/sim/licenses/` | `LICENSE` and `NOTICE` of this checkout (rby1_sim) and `docker/mujoco/NOTICE.md` (every part of the image). Core brings its own notices and an SPDX SBOM in `/opt/rby1/core/app/licenses/` |

The plant loads the robot from Core's MJCF, so the image carries no USD; rby1-sdk is there only for the world reset,
which powers Core off before the world is reset and lets `rby1-sim reset` power it on again. Core and rby1_sim belong
to the container user (uid 1234), `/opt` stays root's. The entry point works as the Isaac Sim image's
([above](#entry-point-and-exit-codes)), without a license: the supervisor with the plant (`python -m rby1_sim.mujoco`) and
Core, or with `RBY1_SIM_CORE=external` the plant alone under `tini`, as `rby1-sim run --engine mujoco` uses it
([mujoco.md](mujoco.md)). The image sets no `LD_LIBRARY_PATH` itself: Core's directory holds Core's own
`libmujoco.so.3.2.0`, which would otherwise replace the wheel's library in the plant
([mujoco.md](mujoco.md#mujoco-version)).

Build and check it locally as the Isaac Sim image, with `--engine mujoco` (release.toml pins no MuJoCo image yet, so
`verify` needs `--built`):

```bash
PYTHONPATH=src python -m rby1_sim.image build --engine mujoco --model m_v1.3 --core-image rby1-sim:0.12.0-m_v1.3
# image=rby1-sim-mujoco-local:0.12.0-m_v1.3
PYTHONPATH=src python -m rby1_sim.image verify --engine mujoco --model m_v1.3 \
    --image rby1-sim-mujoco-local:0.12.0-m_v1.3 --built
```

On a host whose default buildx builder is a `docker-container` builder, which cannot see local images, pass the
`docker` driver's builder: `... build ... -- --builder default`. Before the image gets its name the build checks its
labels (the engine labels are `engine` = `mujoco`, `core.image`, `sim.version`, `sim.commit`, `sdk.version` and
`mujoco.version`, which must equal the `mujoco_version` of Core's `build_info.json` when Core writes one, from
`rby1.core.build_info` 1.1 on;
the Core labels are those of the Isaac Sim image) and runs the image's Python without network: the rby1-sdk import, the MuJoCo version
guard against Core's library, the check that the plant runs its wheel's `libmujoco`, and the plant's model load
with Core's control JSON and the RB gripper.

In CI, `python tools/ci/image_build.py mujoco --model m_v1.3 [--core-image REF] [--platform linux/arm64]` builds the
whole image on a temporary builder, exports its file system once and checks the labels, the owners, the venv's
MuJoCo against the Core's (skipped for the stub Core) and the 2 GB limit, then deletes the export. When the runner
can run the image (same platform), it then loads the image under a temporary tag and runs
`tools/ci/mujoco_image_smoke.py` in it with `--network none`: the pinned `mujoco` running its wheel's library, the
plant's entry point and, with a real Core, 50 lockstep steps against the mock Core of `tests/link` with the RB
gripper loaded; the tag is removed afterwards (`--no-smoke` loads nothing). The stub Core has no robot model, so
with it the run against the mock Core is skipped. The job runs natively on amd64 and on arm64; arm64 is experimental
(its failure does not fail the run) until an arm64 MuJoCo image has run once. Exit codes as for the Isaac Sim
image.

