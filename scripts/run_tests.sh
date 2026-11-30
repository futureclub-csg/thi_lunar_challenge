#!/usr/bin/env bash
# Run the tests of the autonomy framework, the motion command gate and the mission package in the container. No simulator is needed:
# they use simulated sensor data. Extra arguments are passed to pytest, for example:  ./scripts/run_tests.sh -k stale
set -Eeuo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "${repo_root}"

scripts/start_gazebo_container.sh
export ROS_DOMAIN_ID="$((200 + RANDOM % 30))" ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST     # isolated from a running simulation
exec scripts/exec_in_gazebo_container.sh --user bash -lc '
  source /workspace/thirover/ros2_ws/install/setup.bash
  cd /workspace/thirover/ros2_ws/src
  PYTHONDONTWRITEBYTECODE=1 python3 -m pytest -q -p no:cacheprovider rover_autonomy/test rover_gazebo/test rover_mission/test "$@"
' _ "$@"
