#!/usr/bin/env bash
# Open RViz with the rover configuration (robot model, TF, odometry, LiDAR scan, scan rays, front camera image).
# The training simulation starts RViz by default; use this to reopen it. Needs a running simulation and a display.
set -Eeuo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "${repo_root}"

scripts/start_gazebo_container.sh
exec scripts/exec_in_gazebo_container.sh --user bash -lc '
  source /workspace/thirover/ros2_ws/install/setup.bash
  exec rviz2 -d "$(ros2 pkg prefix rover_gazebo)/share/rover_gazebo/rviz/rover.rviz" --ros-args -p use_sim_time:=true
'
