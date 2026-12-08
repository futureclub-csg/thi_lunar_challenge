#!/usr/bin/env bash
# Manual keyboard control of the rover (training). Arrow keys drive, space stops, q quits.
# Start the simulation first: ./scripts/run_training_simulation.sh
# Do not run it together with an autonomy implementation: the rover stops when two nodes publish /cmd_vel.
set -Eeuo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "${repo_root}"

scripts/start_gazebo_container.sh
exec scripts/exec_in_gazebo_container.sh --user bash -lc '
  source /workspace/thirover/ros2_ws/install/setup.bash
  exec ros2 run rover_gazebo manual_control --ros-args -p use_sim_time:=true
'
