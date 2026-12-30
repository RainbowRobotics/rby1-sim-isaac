#!/bin/bash
# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
#
# The rby1-ros2 main part of the consumer smoke (P3.18): the rby1_driver node users start by default, with its own
# driver_parameters.yaml (robot_ip 127.0.0.1:50051). It runs inside an rby1-ros2 container that shares the session
# container's network namespace, so that address is the session's Core, as on a robot PC, and the driver's
# is_simulator() (an address comparison) holds as it does on a robot PC with the simulator.
#
#   ros2_main_smoke.sh MODEL OUT_DIR
#
# Steps, one log each in OUT_DIR/steps/: power off and on with the robot's own device name "48v" (the driver turns it
# into the simulator's ".*" only when is_simulator() holds, and logs the name it used), then the rby1_examples
# 06_zero_pose, 07_joint_command and 01_power_control. OUT_DIR/steps.txt gets one line per step: its name, exit code,
# and the driver.log line count before and after it, so the caller can read what the driver logged for that step.
#
# Exit: 0 the driver came up and every step ran to its end, 4 the driver did not come up, 1 a step failed to run.
# Whether a step succeeded is judged from its log by the caller.
set -u
model=$1 out=$2
# The ROS setup scripts read unset variables.
set +u
# The ROS distribution is the container's, known only at run time.
# shellcheck source=/dev/null
source "/opt/ros/$ROS_DISTRO/setup.bash"
source /ws/install/setup.bash
set -u
mkdir -p "$out/steps"
: >"$out/steps.txt"

ros2 launch rby1_driver rby1_ros2_driver.launch.py "model:=$model" >"$out/driver.log" 2>&1 &
launch=$!
up=0
for _ in $(seq 1 "${DRIVER_TIMEOUT_S:-120}"); do
  if grep -q "Robot Info: Model=" "$out/driver.log"; then up=1; break; fi
  kill -0 "$launch" 2>/dev/null || break
  sleep 1
done

lines() { wc -l <"$out/driver.log"; }

step() {  # NAME TIMEOUT COMMAND...
  local name=$1 seconds=$2 before
  shift 2
  before=$(lines)
  timeout "$seconds" "$@" >"$out/steps/$name.log" 2>&1
  local rc=$?
  sleep 0.5  # the driver's log line of the request may trail the service's answer
  echo "$name $rc $before $(lines)" >>"$out/steps.txt"
  return "$rc"
}

power=(ros2 service call /rby1/robot_power rby1_msgs/srv/StateOnOff)

rc=4
if [ "$up" = 1 ]; then
  rc=0
  # The services come up with the node; give discovery a moment so the first call does not race it.
  sleep "${SERVICE_WAIT_S:-3}"
  step power_off_48v 60 "${power[@]}" "{state: false, parameters: '48v'}" || rc=1
  step power_on_48v 60 "${power[@]}" "{state: true, parameters: '48v'}" || rc=1
  step zero_pose 120 ros2 run rby1_examples 06_zero_pose || rc=1
  step joint_command 180 ros2 run rby1_examples 07_joint_command || rc=1
  step power_control 120 ros2 run rby1_examples 01_power_control || rc=1
fi

# Ctrl-C as a user stops the driver.
kill -INT "$launch" 2>/dev/null
for _ in $(seq 1 30); do kill -0 "$launch" 2>/dev/null || break; sleep 1; done
kill -KILL "$launch" 2>/dev/null
wait "$launch" 2>/dev/null
echo "driver_up=$up rc=$rc" >>"$out/driver.log"
exit "$rc"
