# syntax=docker/dockerfile:1.29.0@sha256:572cebbc2b15e6f84c077742952674889cb63cd5e9b80abdffcbe587b6f19183
# check=skip=InvalidDefaultArgInFrom
# (Parser directives above. CORE_FROM has no default on purpose, there is no Core image to fall back to, which
# the skipped check would report.)
# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
#
# MuJoCo engine image `rby1-sim-mujoco` (P4.05): Ubuntu 22.04 + Python 3.10 with MuJoCo 3.2.0 (DEC-11) and the
# rby1-sdk wheel + the rby1 Core of a Core image `rby1-sim` + the rby1_sim plant package. No GPU and no NVIDIA license: the plant runs on the
# CPU and its window (`--viewer`) renders with Mesa. docs/image.md describes the layout, the labels and the local
# build; `python -m rby1_sim.image build --engine mujoco` fills in the build args below from release.toml and the
# Core image.
#
#   python -m rby1_sim.image build --engine mujoco --model m_v1.3 --core-image <rby1-sim Core image>
#
# The runtime stage only adds `COPY --link` layers to the `base` stage, most stable first (Python and its packages,
# then Core, then rby1_sim, which changes with every commit). The file trees are made in their own stages with the
# owner they must have, so no `chown -R` layer duplicates files and /opt stays root's (see docker/isaac.Dockerfile,
# TREES, for why `COPY --link --chown` is not used on the final image directly).

# Ubuntu 22.04 (Python 3.10, the lowest Python of rby1_sim), pinned by its multi-architecture index.
ARG UBUNTU_BASE=ubuntu:22.04@sha256:f8094bc50f643efc04935a4bc01e4050c7e117cfaefc6653c8215aa876f7762f
# DEC-11: the MuJoCo built into rby1 Core; docker/mujoco/requirements.txt pins the same (tests/image keep them equal).
ARG MUJOCO_VERSION=3.2.0
# The Core image `rby1-sim` (Core docker/sim.dockerfile) of the robot; its /root/exe is Core. As for the Isaac
# image, a local Core image is named by its tag and the label CORE_IMAGE carries its digest.
ARG CORE_FROM

FROM ${CORE_FROM} AS core

# ============ BASE (target platform) ============
FROM ${UBUNTU_BASE} AS base
# - python3.10-venv: the plant's own interpreter environment, apart from the system's packages;
# - libx11-6, libudev1: app_main's libraries outside its directory (ldd), as in the Core image;
# - libgl1, libglx-mesa0, libgl1-mesa-dri, libegl1 and the X libraries GLFW opens: the passive viewer through the
#   host's X socket, rendered by Mesa on the CPU (no GPU runtime needed);
# - tini: PID 1 of a container that runs the plant alone (docker/mujoco/entrypoint.sh).
# - user rby1 (uid 1234, as in the Isaac Sim image): its home, where Mesa may keep a shader cache, is a system
#   directory, so no path of the image looks like a person's home.
RUN set -eu; \
    apt-get update; \
    DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
        python3.10 python3.10-venv libx11-6 libudev1 libgl1 libglx-mesa0 libgl1-mesa-dri libegl1 \
        libxrandr2 libxinerama1 libxcursor1 libxi6 libxxf86vm1 tini; \
    rm -rf /var/lib/apt/lists/*; \
    groupadd --gid 1234 rby1; \
    useradd --uid 1234 --gid 1234 --create-home --home-dir /var/lib/rby1 --shell /usr/sbin/nologin rby1
COPY docker/mujoco/requirements.txt /tmp/requirements.txt
# --no-compile: bytecode would be written by root at build time and could not be refreshed by uid 1234 anyway.
RUN set -eu; \
    python3.10 -m venv /opt/rby1/sim/venv; \
    /opt/rby1/sim/venv/bin/pip install --no-cache-dir --no-compile --disable-pip-version-check \
        --only-binary=:all: -r /tmp/requirements.txt; \
    rm /tmp/requirements.txt
# rby1-sdk (release.toml [sdk] version, as in the Isaac image): the plant's world reset powers the session's own Core
# off and rby1-sim reset powers it on (rby1_sim.mujoco.reset, rby1_sim.isaac.session_power). --no-deps: its one
# dependency, numpy, is pinned above. A layer of its own, so a new pin does not reinstall MuJoCo.
ARG RBY1_SDK_VERSION
RUN set -eu; \
    [ -n "${RBY1_SDK_VERSION}" ] || { echo "RBY1_SDK_VERSION is required (release.toml [sdk] version)" >&2; exit 2; }; \
    /opt/rby1/sim/venv/bin/pip install --no-cache-dir --no-compile --disable-pip-version-check --no-deps \
        --only-binary=:all: "rby1-sdk==${RBY1_SDK_VERSION}"

# ============ TREES ============
FROM base AS tree-base
RUN mkdir -p /out/opt/rby1/sim

FROM tree-base AS core-tree
COPY --chown=1234:1234 --from=core /root/exe/ /out/opt/rby1/core/

# The rby1_sim package as pip installs it (with its dist-info). Only the files the package build reads are copied,
# so an edit of tests or docs does not rebuild this stage. The plant needs no assets/: its robot model is Core's MJCF.
FROM tree-base AS sim-tree
COPY pyproject.toml README.md LICENSE NOTICE /work/
COPY src/rby1_sim /work/src/rby1_sim
COPY LICENSE NOTICE docker/mujoco/NOTICE.md /out/opt/rby1/sim/licenses/
COPY --chmod=0755 docker/mujoco/entrypoint.sh docker/common/healthcheck.sh /out/opt/rby1/sim/bin/
COPY --chmod=0755 docker/common/rby1-reset.sh /out/usr/local/bin/rby1-reset
RUN set -eu; \
    target=/out/opt/rby1/sim/src; \
    /opt/rby1/sim/venv/bin/pip install --no-cache-dir --no-compile --disable-pip-version-check --no-deps \
        --target "${target}" /work; \
    chown -R 1234:1234 "${target}"

# ============ RUNTIME ============
# The last stage, so a build without --target builds it.
FROM base AS runtime
COPY --link --from=core-tree /out/ /
COPY --link --from=sim-tree /out/ /

# The model the Core is compiled for: the plant refuses another --model (exit 4) by these two (P1.05).
ARG ROBOT_MODEL_NAME
ARG ROBOT_MODEL_VERSION
ARG SIM_VERSION
ENV ROBOT_MODEL_NAME=${ROBOT_MODEL_NAME} \
    ROBOT_MODEL_VERSION=${ROBOT_MODEL_VERSION} \
    RBY1_SIM_VERSION=${SIM_VERSION} \
    RBY1_SKIP_CONTROL_TIMEOUT=1 \
    RBY1_SKIP_RT_LOOP_TIMEOUT=1 \
    RBY1_LINK_STATUS_FILE=/tmp/rby1-sim/link.json \
    PYTHONPATH=/opt/rby1/sim/src \
    PYTHONDONTWRITEBYTECODE=1 \
    PYTHONUNBUFFERED=1 \
    PATH=/opt/rby1/sim/venv/bin:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin
# No trailing ':' in PYTHONPATH: an empty entry is the working directory.
# No LD_LIBRARY_PATH for the whole image: Core's directory holds its own source-built libmujoco.so.3.2.0, which would
# then replace the wheel's library in the plant's Python, and the plant would run a MuJoCo binary that no check of
# DEC-11 looks at. app_main has no RUNPATH, so only Core's process gets the variable (rby1_sim.container.supervisor,
# or `docker exec --env` of rby1-sim run).

USER 1234:1234
WORKDIR /var/lib/rby1
# For docker ps and docker run -P only: 50051 is the SDK, 5007 the gripper bridge of --gripper.
EXPOSE 50051/tcp 5007/udp
HEALTHCHECK --interval=10s --timeout=5s --retries=3 --start-period=60s CMD ["/opt/rby1/sim/bin/healthcheck.sh"]
# The plant and Core (docs/docker.md); arguments go to the plant, `python -m rby1_sim.mujoco` (docs/mujoco.md).
ENTRYPOINT ["/opt/rby1/sim/bin/entrypoint.sh"]
CMD []

# Last, so new values only rewrite the image config. docs/image.md "Labels"; the Core labels repeat the Core
# image's (python -m rby1_sim.image build copies them and checks them against build_info.json after the build).
ARG UBUNTU_BASE
ARG MUJOCO_VERSION
ARG CORE_IMAGE
ARG CORE_ROBOT
ARG CORE_MODEL_VERSION
ARG CORE_VERSION
ARG CORE_COMMIT
ARG SDK_COMMIT
ARG RBY1_SDK_VERSION
ARG CONTROL_SHA256
ARG CONTROL_SERVO_MODEL
ARG SIM_COMMIT
LABEL org.opencontainers.image.title="rby1-sim-mujoco" \
      org.opencontainers.image.description="RB-Y1 simulator: MuJoCo plant with the RB-Y1 Core" \
      org.opencontainers.image.vendor="Rainbow Robotics" \
      org.opencontainers.image.version="${SIM_VERSION}" \
      org.opencontainers.image.revision="${SIM_COMMIT}" \
      org.opencontainers.image.base.name="${UBUNTU_BASE}" \
      com.rainbow-robotics.rby1.engine="mujoco" \
      com.rainbow-robotics.rby1.mujoco.version="${MUJOCO_VERSION}" \
      com.rainbow-robotics.rby1.core.image="${CORE_IMAGE}" \
      com.rainbow-robotics.rby1.robot="${CORE_ROBOT}" \
      com.rainbow-robotics.rby1.model_version="${CORE_MODEL_VERSION}" \
      com.rainbow-robotics.rby1.core.version="${CORE_VERSION}" \
      com.rainbow-robotics.rby1.core.commit="${CORE_COMMIT}" \
      com.rainbow-robotics.rby1.sdk.commit="${SDK_COMMIT}" \
      com.rainbow-robotics.rby1.sdk.version="${RBY1_SDK_VERSION}" \
      com.rainbow-robotics.rby1.control.sha256="${CONTROL_SHA256}" \
      com.rainbow-robotics.rby1.control.servo_model="${CONTROL_SERVO_MODEL}" \
      com.rainbow-robotics.rby1.sim.version="${SIM_VERSION}" \
      com.rainbow-robotics.rby1.sim.commit="${SIM_COMMIT}"
