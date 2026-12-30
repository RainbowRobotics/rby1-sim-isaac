#!/bin/bash
# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
#
# /opt/rby1-sim-isaac/entrypoint.sh of the engine image: the entry point of the images built before P3.06, which
# ran a mounted src/simulation.py. Tools of that time name it explicitly (`docker run --entrypoint ...`); here it
# says what replaced it and exits 4 (DEC-08: an old checkout invoking a new image).
{
    echo "[entrypoint] ERROR: /opt/rby1-sim-isaac/entrypoint.sh is the entry point of images older than"
    echo "[entrypoint]   rby1-sim ${RBY1_SIM_VERSION:-of this image}, which ran a mounted src/. This image runs its built-in"
    echo "[entrypoint]   rby1_sim package: start it without --entrypoint (rby1-sim run), or keep the old tool and"
    echo "[entrypoint]   start an image of its release (README \"Supported images\" of that checkout)."
    echo "[entrypoint]   Core is at /opt/rby1/core/app/app_main (/opt/rby1-sim-isaac/sdk links there)."
} >&2
exit 4
