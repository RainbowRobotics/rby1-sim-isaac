# syntax=docker/dockerfile:1
# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
#
# Developer check image of the MuJoCo torque plant (P4.03): rby1 Core from a Core image at the engine image path
# (/opt/rby1/core, DEC-10), Python 3.10 with MuJoCo 3.2.0 (DEC-11), numpy, rby1-sdk and pytest. The simulator
# sources are mounted at run time (tools/mujoco_plant/core_bridge.sh), so one image checks every commit.
#
# Not the release image: that is docker/mujoco.Dockerfile (P4.05), built from the sources, with labels and uid 1234.
ARG CORE_IMAGE
FROM ${CORE_IMAGE} AS core

FROM ubuntu:22.04
ARG SDK_VERSION=0.10.2
ARG ROBOT_MODEL_NAME
ARG ROBOT_MODEL_VERSION
# libx11-6 and libudev1: app_main's own libraries outside its directory (ldd), as in the Core image.
RUN apt-get update \
    && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends python3 python3-pip libx11-6 \
       libudev1 \
    && rm -rf /var/lib/apt/lists/*
RUN python3 -m pip install --no-cache-dir "mujoco==3.2.0" numpy "rby1-sdk==${SDK_VERSION}" "pytest>=7"
COPY --link --from=core /root/exe/ /opt/rby1/core/
# As in the engine images (docker/isaac.Dockerfile): the model the Core is built for, and Core's simulator settings.
ENV ROBOT_MODEL_NAME=${ROBOT_MODEL_NAME} \
    ROBOT_MODEL_VERSION=${ROBOT_MODEL_VERSION} \
    RBY1_SKIP_CONTROL_TIMEOUT=1 \
    RBY1_SKIP_RT_LOOP_TIMEOUT=1 \
    LD_LIBRARY_PATH=/opt/rby1/core/app \
    PYTHONPATH=/opt/rby1/sim/src \
    PYTHONDONTWRITEBYTECODE=1
WORKDIR /opt/rby1/sim
