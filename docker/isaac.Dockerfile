# syntax=docker/dockerfile:1.29.0@sha256:572cebbc2b15e6f84c077742952674889cb63cd5e9b80abdffcbe587b6f19183
# check=skip=InvalidDefaultArgInFrom
# (Parser directives above. CORE_FROM has no default on purpose, there is no Core image to fall back to, which
# the skipped check would report.)
# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
#
# Isaac Sim engine image `rby1-sim-isaac` (P3.06): NVIDIA Isaac Sim + the rby1 Core of a Core image `rby1-sim` +
# the rby1_sim plant package + the rby1-sdk Python wheel. docs/image.md describes the layout, the labels and the
# local build; `python -m rby1_sim.image build` fills in the build args below from release.toml and the Core image.
#
#   python -m rby1_sim.image build --model m_v1.3 --core-image <rby1-sim Core image>
#
# The final stage has no RUN, only `COPY --link`: every layer is independent of the base, so a base update rebases
# the image without rebuilding it, and no `chown -R` layer duplicates files (the earlier build repository image
# carried 309 MB twice that way). The builder stages run on the build platform from a small Python image, not from
# Isaac Sim: pip only downloads or copies files for the target, so a cross-architecture build needs no emulation,
# and a build that does not load the image (CI, tools/ci/image_build.py) never downloads the Isaac Sim base.

# NVIDIA Isaac Sim, pinned by its multi-architecture index. release.toml [isaac] version names the same release
# (tests/image/test_dockerfile.py keeps them together).
ARG ISAAC_VERSION=6.2.0
ARG ISAAC_BASE=nvcr.io/nvidia/isaac-sim:6.2.0@sha256:a025b65a7442d56806a1cc3f5eed081caf736c24b72d62dccf68ef66945d8690
# The Python of that base (the rby1-sdk wheel is picked for it), its path and its pip release. The builder stages run
# pip as that path and release, so the trees hold what pip in the base would write (the console script's #! line
# names the interpreter that ran pip). No build here runs the base: tests/image/test_dockerfile.py holds these three
# as read from each base digest and fails when ISAAC_BASE changes without them, and `python -m rby1_sim.image build`
# imports rby1_sdk with the base's own Python before it names an image (CI and cross builds cannot).
ARG PYTHON_VERSION=3.12
ARG BASE_PYTHON=/isaac-sim/kit/python/bin/python3
ARG BASE_PIP_VERSION=26.2.1
# Builder stages only (file trees, nothing of it reaches the image), pinned by its multi-architecture index.
ARG BUILDER_BASE=python:3.12-slim-bookworm@sha256:632b142d1919e68b62ff253ce73cec78dc0ea7ae7809f096f50e36311ac3d0b2
# The Core image `rby1-sim` (Core docker/sim.dockerfile) of the robot; its /root/exe is Core. A release build
# names it by digest. A local Core image that was never pushed can only be named by its tag here (BuildKit looks a
# digest up in the registry), so the label CORE_IMAGE carries its digest instead, and the build tool checks after
# the build that the Core in the image is the one the labels describe.
ARG CORE_FROM

FROM ${CORE_FROM} AS core

# ============ TREES (build platform) ============
# Each stage below holds one part of the final file system under /out, with the owner and mode it must have, and
# the final stage copies it with `COPY --link --from=<stage> /out/ /`. The parents (/opt, /opt/rby1, /opt/rby1/sim)
# come from tree-base and stay root's: `COPY --link --chown` would give the parents it creates the new owner too,
# and with --link each layer carries its own parents, so the last such layer would hand /opt to uid 1234.
FROM --platform=$BUILDPLATFORM ${BUILDER_BASE} AS tree-base
ARG BASE_PYTHON
ARG BASE_PIP_VERSION
# a throwaway builder: pip's root and new-release notices only add noise to the build log
ENV PIP_ROOT_USER_ACTION=ignore \
    PIP_DISABLE_PIP_VERSION_CHECK=1
RUN set -eu; \
    mkdir -p /out/opt/rby1/sim "$(dirname "${BASE_PYTHON}")"; \
    ln -s "$(command -v python3)" "${BASE_PYTHON}"; \
    "${BASE_PYTHON}" -m pip install --no-cache-dir --no-compile "pip==${BASE_PIP_VERSION}"

FROM tree-base AS core-tree
COPY --chown=1234:1234 --from=core /root/exe/ /out/opt/rby1/core/

FROM tree-base AS sdk-tree
ARG TARGETARCH
ARG BASE_PYTHON
ARG PYTHON_VERSION
ARG RBY1_SDK_VERSION
# --no-deps: Isaac Sim bundles numpy, which the plant and rby1_sdk use; pip must not replace it.
RUN set -eu; \
    case "${TARGETARCH}" in \
        amd64) platform=manylinux_2_35_x86_64 ;; \
        arm64) platform=manylinux_2_35_aarch64 ;; \
        *) echo "no rby1-sdk wheel platform for ${TARGETARCH}" >&2; exit 2 ;; \
    esac; \
    [ -n "${RBY1_SDK_VERSION}" ] || { echo "RBY1_SDK_VERSION is required (release.toml [sdk] version)" >&2; exit 2; }; \
    "${BASE_PYTHON}" -c "import sys; v = '%d.%d' % sys.version_info[:2]; \
assert v == '${PYTHON_VERSION}', f'the builder runs Python {v}, PYTHON_VERSION says ${PYTHON_VERSION}'"; \
    target=/out/opt/rby1/sim/site-packages; \
    "${BASE_PYTHON}" -m pip install --no-cache-dir --no-compile --no-deps --only-binary=:all: \
        --platform "${platform}" --implementation cp --python-version "${PYTHON_VERSION}" \
        --target "${target}" "rby1-sdk==${RBY1_SDK_VERSION}"; \
    chown -R 1234:1234 "${target}"

# The rby1_sim package as pip installs it (with its dist-info, which carries the entry points). Only the files
# the package build reads are copied, so an edit of tests or docs does not rebuild this stage.
FROM tree-base AS sim-tree
ARG BASE_PYTHON
COPY pyproject.toml README.md LICENSE NOTICE /work/
COPY src/rby1_sim /work/src/rby1_sim
RUN target=/out/opt/rby1/sim/src && \
    "${BASE_PYTHON}" -m pip install --no-cache-dir --no-compile --no-deps --target "${target}" /work && \
    chown -R 1234:1234 "${target}"

# assets/ beside src/, as in a checkout: rby1_sim finds its USD files relative to its own location. Only the
# robot's own layered USD directory (robots/<robot>/<version>/isaac/, P5.04) and the modular gripper folder (A,
# M v1.2; grippers/<name>/, P5.06) go in; the forwarding files at the old flat paths are for checkouts only.
FROM tree-base AS assets-tree
ARG MODEL_ASSET_DIR
COPY --chown=1234:1234 assets/${MODEL_ASSET_DIR}/ /out/opt/rby1/sim/assets/${MODEL_ASSET_DIR}/
COPY --chown=1234:1234 assets/grippers/rb_gripper/ /out/opt/rby1/sim/assets/grippers/rb_gripper/

# Directories and links the final stage cannot create without RUN:
# - the Isaac Sim cache and log directories, owned by the container user 1234, so that a new named volume mounted
#   there takes that owner (no sudo, no chown container); their parents keep the base's owner (1234) and mode;
# - the legacy Core path, a link to /opt/rby1/core (DEC-10), kept for the deprecation window of DEC-16, and the
#   legacy entry point, which says what replaced it.
FROM tree-base AS skeleton
COPY --chmod=0755 docker/isaac/legacy_entrypoint.sh /out/opt/rby1-sim-isaac/entrypoint.sh
COPY --chmod=0755 docker/isaac/entrypoint.sh docker/isaac/isaac_plant.sh docker/isaac/kit_python_status.sh \
    docker/isaac/kit_python.sh docker/common/healthcheck.sh /out/opt/rby1/sim/bin/
COPY --chmod=0755 docker/common/rby1-reset.sh /out/usr/local/bin/rby1-reset
COPY LICENSE NOTICE docker/isaac/NOTICE.md /out/opt/rby1/sim/licenses/
RUN set -eu; \
    root=/out/isaac-sim; \
    mkdir -p "${root}/.cache" "${root}/.nv/ComputeCache" "${root}/kit/cache" "${root}/.local/share/ov/data" \
             "${root}/.local/share/ov/pkg" "${root}/.nvidia-omniverse/logs" "${root}/.nvidia-omniverse/config"; \
    chown -R 1234:1234 "${root}"; \
    chmod -R 0755 "${root}"; \
    chmod 0750 "${root}"; \
    ln -s /opt/rby1/core /out/opt/rby1-sim-isaac/sdk

# What the runtime stage adds to the base, as one tree with its owners and modes. Not part of the image:
# tools/ci/image_build.py exports it to check the image content and size where the Isaac Sim base cannot be loaded
# (a hosted CI runner has about 14 GB of disk). Same copies, same order as the runtime stage.
FROM scratch AS delta
COPY --link --from=skeleton /out/ /
COPY --link --from=core-tree /out/ /
COPY --link --from=sdk-tree /out/ /
COPY --link --from=assets-tree /out/ /
COPY --link --from=sim-tree /out/ /

# ============ RUNTIME ============
# The last stage, so a build without --target builds it.
FROM ${ISAAC_BASE} AS runtime

# Most stable first; the rby1_sim layer, which changes with every commit, last.
COPY --link --from=skeleton /out/ /
COPY --link --from=core-tree /out/ /
COPY --link --from=sdk-tree /out/ /
COPY --link --from=assets-tree /out/ /
COPY --link --from=sim-tree /out/ /

# The model the Core is compiled for: rby1_sim refuses another --model (exit 4) by these two (P1.05).
ARG ROBOT_MODEL_NAME
ARG ROBOT_MODEL_VERSION
ARG SIM_VERSION
# OMNI_TELEMETRY_DISABLE_ANONYMOUS_DATA: Isaac Sim's app files turn anonymous usage data on, and PRIVACY_CONSENT is
# read only by NVIDIA's own start scripts, which this image does not run. rby1-sim run --privacy-consent sets it to 0.
ENV ROBOT_MODEL_NAME=${ROBOT_MODEL_NAME} \
    ROBOT_MODEL_VERSION=${ROBOT_MODEL_VERSION} \
    RBY1_SIM_VERSION=${SIM_VERSION} \
    RBY1_SKIP_CONTROL_TIMEOUT=1 \
    RBY1_SKIP_RT_LOOP_TIMEOUT=1 \
    OMNI_TELEMETRY_DISABLE_ANONYMOUS_DATA=1 \
    RBY1_LINK_STATUS_FILE=/tmp/rby1-sim/link.json \
    LD_LIBRARY_PATH=/opt/rby1/core/app \
    PYTHONPATH=/opt/rby1/sim/src:/opt/rby1/sim/site-packages \
    PYTHONUNBUFFERED=1
# No trailing ':' in LD_LIBRARY_PATH or PYTHONPATH: an empty entry is the working directory.

# For docker ps and docker run -P only: 50051 is the SDK, 5007 the gripper bridge of --gripper.
EXPOSE 50051/tcp 5007/udp
# Instead of the base's check, which reads the log of an app this image does not run and so never succeeds. The first
# start compiles GPU code for minutes (README "First start"); the first success ends the start period.
HEALTHCHECK --interval=10s --timeout=5s --retries=3 --start-period=1500s CMD ["/opt/rby1/sim/bin/healthcheck.sh"]

USER 1234:1234
ENTRYPOINT ["/opt/rby1/sim/bin/entrypoint.sh"]
CMD []

# Last, so new values only rewrite the image config. docs/image.md "Labels"; the Core labels repeat the Core
# image's (python -m rby1_sim.image build copies them and checks them against build_info.json after the build).
ARG ISAAC_VERSION
ARG ISAAC_BASE
ARG CORE_IMAGE
ARG CORE_ROBOT
ARG CORE_MODEL_VERSION
ARG CORE_VERSION
ARG CORE_COMMIT
ARG SDK_COMMIT
ARG CONTROL_SHA256
ARG CONTROL_SERVO_MODEL
ARG SIM_COMMIT
ARG RBY1_SDK_VERSION
LABEL org.opencontainers.image.title="rby1-sim-isaac" \
      org.opencontainers.image.description="RB-Y1 simulator: NVIDIA Isaac Sim plant with the RB-Y1 Core" \
      org.opencontainers.image.vendor="Rainbow Robotics" \
      org.opencontainers.image.version="${SIM_VERSION}" \
      org.opencontainers.image.revision="${SIM_COMMIT}" \
      org.opencontainers.image.base.name="${ISAAC_BASE}" \
      com.rainbow-robotics.rby1.engine="isaac" \
      com.rainbow-robotics.rby1.isaac.version="${ISAAC_VERSION}" \
      com.rainbow-robotics.rby1.core.image="${CORE_IMAGE}" \
      com.rainbow-robotics.rby1.robot="${CORE_ROBOT}" \
      com.rainbow-robotics.rby1.model_version="${CORE_MODEL_VERSION}" \
      com.rainbow-robotics.rby1.core.version="${CORE_VERSION}" \
      com.rainbow-robotics.rby1.core.commit="${CORE_COMMIT}" \
      com.rainbow-robotics.rby1.sdk.commit="${SDK_COMMIT}" \
      com.rainbow-robotics.rby1.control.sha256="${CONTROL_SHA256}" \
      com.rainbow-robotics.rby1.control.servo_model="${CONTROL_SERVO_MODEL}" \
      com.rainbow-robotics.rby1.sdk.version="${RBY1_SDK_VERSION}" \
      com.rainbow-robotics.rby1.sim.version="${SIM_VERSION}" \
      com.rainbow-robotics.rby1.sim.commit="${SIM_COMMIT}"
