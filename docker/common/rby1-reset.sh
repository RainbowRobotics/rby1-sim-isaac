#!/bin/bash
# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
#
# `docker exec CONTAINER rby1-reset`: resets the robot and the world (rby1_sim.container.reset), in both engine images.
# rby1_sdk needs numpy, which Isaac Sim's Python finds only in the environment python.sh sets up (kit_python.sh).
readonly KIT_PYTHON=/opt/rby1/sim/bin/kit_python.sh
if [[ -x "${KIT_PYTHON}" ]]; then
    exec "${KIT_PYTHON}" -m rby1_sim.container.reset "$@"
fi
exec /opt/rby1/sim/venv/bin/python -m rby1_sim.container.reset "$@"
