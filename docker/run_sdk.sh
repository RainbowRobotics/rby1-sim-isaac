#!/usr/bin/env bash
# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
#
# Deprecated: starts `rby1-sim run`, the simulator and rby1 core in one isolated container.
#
#   ./docker/run_sdk.sh --help                 # what became of the old flags and environment variables
#   ./docker/run_sdk.sh --dry-run --image TAG  # the session this would start, as JSON
#
# The mapping is in src/rby1_sim/cli/launch_scripts.py; docs/migration_p3.md explains it.
set -euo pipefail

CHECKOUT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck source=lib/launch.sh
source "${CHECKOUT}/docker/lib/launch.sh"
launch_exec run_sdk.sh "${CHECKOUT}" "$@"
