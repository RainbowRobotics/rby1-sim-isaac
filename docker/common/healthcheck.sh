#!/bin/bash
# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
#
# HEALTHCHECK of the engine images: healthy while the plant is linked with rby1 Core (rby1_sim.common.link_status) and
# the SDK port accepts a connection, which is when a client can use the simulator. It says nothing about the robot: a
# control manager fault is healthy. Bash only, since Docker runs it every few seconds beside a 2 ms loop.
grep -q '"phase": "linked"' "${RBY1_LINK_STATUS_FILE:-/tmp/rby1-sim/link.json}" 2>/dev/null || exit 1
exec 3<>/dev/tcp/127.0.0.1/50051 || exit 1
