#!/bin/bash
# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
#
# The rby1-ros2 part of the consumer smoke (P3.18). It runs inside an rby1-ros2 container that shares the session
# container's network namespace, so the driver's own default address 127.0.0.1:50051 is the session's Core and
# nothing of it reaches the host's 50051.
#
#   ros2_smoke.sh MODEL VERSION OUT_DIR TEST...      (TEST: the tools/sim_validation/validate.py tests)
#
# Exit: 0 the driver came up and validate.py ran, 4 the driver did not come up, otherwise validate.py's exit code
# (124 on its timeout).
set -u
model=$1 version=$2 out=$3
shift 3
# The ROS setup scripts read unset variables.
set +u
# The ROS distribution is the container's, known only at run time.
# shellcheck source=/dev/null
source "/opt/ros/$ROS_DISTRO/setup.bash"
source /ws/install/setup.bash
set -u

: >"$out/validate.log"
: >"$out/validate.times"
ros2 launch rby1_bringup rby1_sim.launch.py "model:=$model" "version:=$version" >"$out/driver.log" 2>&1 &
launch=$!
active=0
for _ in $(seq 1 "${DRIVER_TIMEOUT_S:-120}"); do
  if grep -q "RB-Y1 hardware active" "$out/driver.log"; then active=1; break; fi
  kill -0 "$launch" 2>/dev/null || break
  sleep 1
done

rc=4
if [ "$active" = 1 ]; then
  # The controller spawners start only after the hardware is active; validate.py switches between them.
  sleep "${SPAWN_WAIT_S:-8}"
  # validate.py prints a test's RESULT line when the test ends. validate.times gets the wall time of each line, so the
  # driver's guard warnings (wall-clock ROS stamps) can be told apart per test. $EPOCHREALTIME: no fork per line.
  timeout "${VALIDATE_TIMEOUT_S:-900}" python3 -u /ws/src/rby1-ros2/tools/sim_validation/validate.py "$@" 2>&1 \
    | while IFS= read -r line; do
        printf '%s\n' "$line" >>"$out/validate.log"
        [[ $line == RESULT* ]] && printf '%s %s\n' "$EPOCHREALTIME" "${line:0:200}" >>"$out/validate.times"
      done
  rc=${PIPESTATUS[0]}
fi

# Ctrl-C as a user stops the driver: the hardware interface's deactivation is part of what a consumer does.
kill -INT "$launch" 2>/dev/null
for _ in $(seq 1 30); do kill -0 "$launch" 2>/dev/null || break; sleep 1; done
kill -KILL "$launch" 2>/dev/null
wait "$launch" 2>/dev/null
echo "driver_active=$active validate_rc=$rc" >>"$out/driver.log"
exit "$rc"
