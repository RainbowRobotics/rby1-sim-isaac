# Provenance: the image build repository

Up to the 0.12.0 images, the Isaac Sim images `rby1-sim-isaac` were built and pushed from a separate private
repository (the "build repository"). It held the rby1 Core as a git submodule, compiled it in a Dockerfile stage,
compiled the UDP codec with Cython, and pushed with a shell script. This repository now does everything the images
need, so the build repository is to be archived read-only (plan task P6.10, after approval). Its name is not given
here, as for every private repository (DEC-28).

No history was moved: the build repository's history holds personal mail addresses and a large binary that this
public repository must not carry. Every file below was rewritten or replaced here, not copied.

## File by file

The build repository tracked twelve entries. Each one and what replaced it:

| Build repository file | Replaced by | Notes |
|---|---|---|
| `docker/sim.dockerfile`, stage `cpp-builder` | the Core image `rby1-sim` (built in the rby1 Core repository, plan task P2.25) | The engine image copies Core from the Core image instead of compiling it, so one Core build serves every engine. |
| `docker/sim.dockerfile`, stage `py-builder` | nothing | It compiled the codec with Cython so that its source was not visible; the codec is public now (next rows). |
| `docker/sim.dockerfile`, runtime stage | [`docker/isaac.Dockerfile`](../../docker/isaac.Dockerfile) (P3.06), [docs/image.md](../image.md) | Kept: the Isaac Sim base, `rby1-sdk` installed with `--no-deps` so that Isaac Sim's numpy stays (the old build compared numpy before and after; the new one installs into its own directory and imports both packages with the base's Python), container user 1234, `RBY1_SKIP_CONTROL_TIMEOUT`/`RBY1_SKIP_RT_LOOP_TIMEOUT`. Changed: `COPY --link` only (no `chown -R` layer carrying Core twice), Core at `/opt/rby1/core` with the old `/opt/rby1-sim-isaac/sdk` as a link (DEC-10), labels and `build_info.json` checks, NVIDIA and third-party notices, no trailing `:` in `PYTHONPATH`, and the image runs its own `rby1_sim` package instead of a `src/` mounted from a checkout. |
| `python/udp_protocol.py` | [`src/rby1_sim/common/rt_protocol.py`](../../src/rby1_sim/common/rt_protocol.py) (P1.03) | Rewritten from the public rby1-sdk header, parses without allocation, and returns nothing for a truncated packet instead of raising. Bit-exact against the rby1-sdk C++ codec in CI (`codec-cpp`). The optional KP/KD fields at the end of a command packet are dropped: the rby1-sdk protocol has no such fields and nothing sends them. The old compiled module is read only to compare legacy images ([tools/codec](../../tools/codec/README.md)). |
| the Cython setup script beside the codec in `python/` | nothing | It compiled the codec so that its source stayed hidden; there is nothing to hide any more. Its name is left out on purpose: a `git grep` for it is the check (plan task P3.14) that none of that build came over. |
| `build_and_push_rby1_isaac_sim.sh` | [`.github/workflows/images.yml`](../../.github/workflows/images.yml) and [`tools/ci/image_build.py`](../../tools/ci/image_build.py) (P3.15) for the build; a promotion workflow with required reviewers for publishing (DEC-17, not written yet) | Kept: the model list (now the images `release.toml` pins), the tag form ([README](../../README.md#docker-image-tag-convention)), amd64 and arm64. Not kept: checking out a version tag that did not exist and going on after the failure, the registry build cache (it exported private build layers to the public registry; CI keeps no cache), building a dirty tree on request without marking it (the local build sends the committed tree and marks `--allow-dirty` builds `-dirty`), and pushing by tag from a workstation. |
| `docker/build.sh` | `python -m rby1_sim.image build` (P3.06, [docs/image.md](../image.md#building-it-locally)) | Versions come from `release.toml` and the Core image's labels instead of the submodule's files; the image is named only after it passed the check. |
| `docker/run.sh` | [`docker/run.sh`](../../docker/run.sh) of this repository and the `rby1-sim` command ([docs/cli.md](../cli.md)) | The session isolation of the `rby1-sim` command (per-session network, X authorization without `xhost`, named volumes instead of `sudo chown` of a host directory) is plan task P3.09. |
| `README.md`, `ISAAC_SIM_README.md` | [docs/image.md](../image.md) and the manual (below) | Useful text was rewritten without personal paths; the rest described the removed scripts. |
| `.gitmodules`, `rby1` (submodule) | nothing | Core comes from the Core image. |
| `.dockerignore` | this repository's [`.dockerignore`](../../.dockerignore) | |
| `.gitignore` | nothing | |

## For the manual (P6.06)

Text from the two READMEs that belongs in the user manual's simulator pages, now in this repository:

- Host requirements: NVIDIA driver, Docker and the NVIDIA Container Toolkit, and how to check them
  ([README](../../README.md#requirements)); the driver each Isaac Sim release needs
  ([docs/image.md](../image.md#isaac-sim-base-notes)).
- Pulling the Isaac Sim base without an NGC login, and logging in only when a pull is refused
  ([docs/image.md](../image.md#isaac-sim-base-notes)).
- arm64: supported by NVIDIA on DGX Spark only, so the arm64 images are experimental (DEC-47).
- Isaac Sim 6.x notes: Ubuntu 24.04 and Python 3.12 in the base, the deprecated `isaacsim.core.*` modules the plant
  still uses ([docs/image.md](../image.md#isaac-sim-base-notes)).
- The image tag convention ([README](../../README.md#docker-image-tag-convention)) and building an image locally as
  the alternative to pulling it ([docs/image.md](../image.md#building-it-locally)).
