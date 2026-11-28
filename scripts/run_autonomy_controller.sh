#!/usr/bin/env bash
# Run the autonomous example controller (ros2_ws/src/rover_autonomy) against the running simulation.
# Start the simulation first:  ./scripts/run_competition_luna_participant.sh
set -Eeuo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "${repo_root}"

scripts/start_gazebo_container.sh
exec scripts/exec_in_gazebo_container.sh --user bash -lc '
  source /workspace/thirover/ros2_ws/install/setup.bash
  exec ros2 launch rover_autonomy autonomy_controller.launch.py
'
