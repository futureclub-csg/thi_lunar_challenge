#!/usr/bin/env bash
# Start the lunar rover simulation (Gazebo + ROS 2 bridges + rover) in the project container.
#
#   ./scripts/run_training_simulation.sh [--mission <id or number>] [--gui true|false] [--rviz true|false]
#   ./scripts/run_training_simulation.sh --list-missions
#
# Training mode: known environment. Default: Gazebo runs headless (no Gazebo window) and RViz shows the rover, LiDAR and front
# camera: this needs the least CPU and memory (docs/performance.md). --gui true adds the Gazebo window (3D view of the whole
# scene), --rviz false --gui false is a fully headless run. --mission starts a training mission (rover start pose, stations, beacon,
# evaluation); without it the world is empty of missions ("free" mode). Uses only tracked assets: nothing is generated at startup.
set -Eeuo pipefail

world="02"
gui="false"
rviz="true"
mission=""

missions_dir="$(dirname "${BASH_SOURCE[0]}")/../ros2_ws/src/rover_mission/missions"
list_missions() {
  for f in "${missions_dir}"/*.yaml; do
    printf '%s  %-14s Level %s  %s\n' "$(sed -n 's/^number: //p' "$f")" "$(sed -n 's/^id: //p' "$f")" "$(sed -n 's/^level: //p' "$f")" "$(sed -n 's/^title: //p' "$f")"
  done | sort -n
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --world) world="${2:?missing value for --world}"; shift 2 ;;
    --gui)   gui="${2:?missing value for --gui}"; shift 2 ;;
    --rviz)  rviz="${2:?missing value for --rviz}"; shift 2 ;;
    --mission) mission="${2:?missing value for --mission}"; shift 2 ;;
    --list-missions) list_missions; exit 0 ;;
    -h|--help)
      cat <<'EOF'
Usage: scripts/run_training_simulation.sh [--mission <id or number>] [--world 02] [--gui true|false] [--rviz true|false]
       scripts/run_training_simulation.sh --list-missions

Defaults: --gui false --rviz true   (headless Gazebo + RViz: the lightest training configuration), no mission
--mission ID   start a training mission, for example --mission 2 or --mission l1_direct (see --list-missions)
--gui true     also open the Gazebo window (more CPU and memory)
--rviz false   no RViz; with --gui false the simulation is fully headless
EOF
      exit 0 ;;
    *) echo "Unknown argument: $1" >&2; exit 2 ;;
  esac
done

[[ "${world}" =~ ^[0-9]+$ ]] || { echo "World must be a numeric identifier such as 02." >&2; exit 2; }
[[ "${gui}" == "true" || "${gui}" == "false" ]] || { echo "GUI must be true or false." >&2; exit 2; }
[[ "${rviz}" == "true" || "${rviz}" == "false" ]] || { echo "RViz must be true or false." >&2; exit 2; }

if [[ -n "${mission}" ]] && ! grep -qE "^(id|number): ${mission}\$" "${missions_dir}"/*.yaml; then
  printf "Unknown mission '%s'. Available:\n" "${mission}" >&2; list_missions >&2; exit 2
fi
[[ -z "${mission}" || "${world}" == "02" ]] || { echo "Missions use world 02." >&2; exit 2; }
world_padded="$(printf '%02d' "$((10#$world))")"
repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "${repo_root}"

world_rel="ros2_ws/src/rover_gazebo/worlds/luna_training_scene_${world_padded}.sdf"
if [[ ! -f "${world_rel}" ]]; then
  echo "World file not found: ${world_rel}" >&2
  echo "Available worlds:" >&2
  (cd ros2_ws/src/rover_gazebo/worlds && ls luna_training_scene_*.sdf) >&2
  exit 1
fi

container_name="${THIROVER_GZ_CONTAINER:-thirover_gz_jazzy_gui}"
scripts/start_gazebo_container.sh

if docker exec "${container_name}" pgrep -f 'gz sim' >/dev/null; then
  echo "Gazebo is already running in ${container_name}; stop it (Ctrl+C in its terminal) before starting another world." >&2
  exit 1
fi

cat <<'EOF'
Simulation starting. In a second terminal, in this repository, run:
  ./scripts/run_manual_control.sh      (keyboard control, training)
  ./scripts/run_autonomy.sh            (your autonomy implementation; --example NAME for examples)
EOF

if [[ -n "${mission}" ]]; then
  ros_launch="ros2 launch rover_mission training_mission.launch.py mission:=${mission} gui:=${gui} rviz:=${rviz} \\
    results_dir:=/workspace/thirover/outputs/mission_results"
else
  ros_launch="ros2 launch rover_gazebo gazebo_rover.launch.py gui:=${gui} world:=/workspace/thirover/${world_rel} camera_bridge:=true rviz:=${rviz}"
fi
launch_command="
  set -Eeo pipefail
  cd /workspace/thirover/ros2_ws
  source /opt/ros/jazzy/setup.bash
  source install/setup.bash
  export GZ_SIM_RESOURCE_PATH=/workspace/thirover/ros2_ws/src/rover_gazebo/models:\${GZ_SIM_RESOURCE_PATH:-}
  exec ${ros_launch}
"
exec scripts/exec_in_gazebo_container.sh --user bash -lc "${launch_command}"
