#!/usr/bin/env bash
# Run an autonomy implementation on the rover.
#
#   ./scripts/run_autonomy.sh                                  your implementation: rover_autonomy/autonomy_implementation.py
#   ./scripts/run_autonomy.sh --example lidar_report           an example: lidar_report | camera_report | drive_forward_and_stop | drive_while_clear | rotate_and_stop | beacon_report | marker_report
#   ./scripts/run_autonomy.sh --implementation my_algo.py      your own file in this repository (or module name, or file:Class)
#
# Start the simulation first (./scripts/run_training_simulation.sh). Stop with Ctrl+C: the rover brakes smoothly.
set -Eeuo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "${repo_root}"

implementation="rover_autonomy.autonomy_implementation"
while [[ $# -gt 0 ]]; do
  case "$1" in
    --example)        implementation="rover_autonomy.examples.${2:?missing example name}"; shift 2 ;;
    --implementation) implementation="${2:?missing implementation}"; shift 2 ;;
    -h|--help) sed -n '2,9p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 0 ;;
    *) echo "Unknown argument: $1 (try --help)" >&2; exit 2 ;;
  esac
done
# a file path inside this repository is made absolute for the container
if [[ "${implementation%%:*}" == *.py && "${implementation}" != /* ]]; then
  implementation="/workspace/thirover/${implementation}"
fi

scripts/start_gazebo_container.sh
exec scripts/exec_in_gazebo_container.sh --user bash -lc "
  source /workspace/thirover/ros2_ws/install/setup.bash
  exec ros2 launch rover_autonomy autonomy.launch.py implementation:='${implementation}'
"
