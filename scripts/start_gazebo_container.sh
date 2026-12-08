#!/usr/bin/env bash
# Start (or reuse) the long-lived Gazebo/RViz container and make sure the ROS 2 workspace is built.
#
# The repository is mounted at /workspace/thirover. The container is created once and reused by all
# other scripts (simulation, remote control, autonomy), so a second terminal never recreates it.
#
# Environment overrides:
#   THIROVER_GZ_CONTAINER   container name            (default thirover_gz_jazzy_gui)
#   THIROVER_GZ_IMAGE       image                      (default ghcr.io/turnwald/thirover-gz-jazzy-gui:latest)
#   THIROVER_GZ_BASE_IMAGE  fallback base image        (default unfrobotics/docker-ros2-jazzy-gz-rviz2:latest)
#   THIROVER_GZ_SOFTWARE_GL auto|0|1                   (default auto: software rendering only if the host
#                                                       exposes neither /dev/dxg (WSL2 GPU) nor /dev/dri)
set -Eeuo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "${repo_root}"

"${repo_root}/scripts/check_wslg.sh"        # warns about WSLg "COPY MODE" (a WSL problem of the computer), see the script

container_name="${THIROVER_GZ_CONTAINER:-thirover_gz_jazzy_gui}"
image="${THIROVER_GZ_IMAGE:-ghcr.io/turnwald/thirover-gz-jazzy-gui:latest}"
legacy_image="${THIROVER_GZ_LEGACY_IMAGE:-thirover-gz-jazzy-gui:latest}"
base_image="${THIROVER_GZ_BASE_IMAGE:-unfrobotics/docker-ros2-jazzy-gz-rviz2:latest}"
software_gl="${THIROVER_GZ_SOFTWARE_GL:-auto}"
display_value="${DISPLAY:-:0}"

# --- host capabilities -> docker run arguments (also the list of mounts a reused container must have) ---
run_args=(
  --privileged --network host
  -e DISPLAY="${display_value}" -e QT_QPA_PLATFORM=xcb -e QT_X11_NO_MITSHM=1
  -v /dev:/dev
  -v "${repo_root}:/workspace/thirover"
  -w /workspace/thirover
)
required_mounts=("/workspace/thirover" "/dev")
if [[ -d /tmp/.X11-unix ]]; then
  run_args+=(-v /tmp/.X11-unix:/tmp/.X11-unix:rw)
  required_mounts+=("/tmp/.X11-unix")
fi
gpu_note="none detected"
if [[ -d /mnt/wslg ]]; then                                   # WSL2 with WSLg
  run_args+=(-e WAYLAND_DISPLAY=wayland-0 -e XDG_RUNTIME_DIR=/mnt/wslg/runtime-dir
             -e MESA_D3D12_DEFAULT_ADAPTER_NAME="${MESA_D3D12_DEFAULT_ADAPTER_NAME:-NVIDIA}"
             -v /mnt/wslg:/mnt/wslg:rw)
  required_mounts+=("/mnt/wslg")
  if [[ -d /usr/lib/wsl ]]; then                              # WSL GPU user-space libraries (D3D12 mesa driver)
    run_args+=(-e LD_LIBRARY_PATH="/usr/lib/wsl/lib:${LD_LIBRARY_PATH:-}" -v /usr/lib/wsl:/usr/lib/wsl:ro)
    required_mounts+=("/usr/lib/wsl")
  fi
  [[ -e /dev/dxg ]] && gpu_note="WSL2 GPU (/dev/dxg)"
else
  run_args+=(-e XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/tmp/runtime}")
  [[ -d /dev/dri ]] && gpu_note="DRI (/dev/dri)"
fi
case "${software_gl}" in
  1|true|yes) use_software=1 ;;
  0|false|no) use_software=0 ;;
  auto)       [[ "${gpu_note}" == "none detected" ]] && use_software=1 || use_software=0 ;;
  *) echo "THIROVER_GZ_SOFTWARE_GL must be auto, 0 or 1" >&2; exit 2 ;;
esac
if (( use_software )); then
  run_args+=(-e LIBGL_ALWAYS_SOFTWARE=1 -e MESA_LOADER_DRIVER_OVERRIDE=swrast -e QT_OPENGL=software)
  render_note="software rendering (llvmpipe), expect a lower LiDAR/camera rate"
else
  render_note="hardware rendering if the GPU driver initialises, otherwise Mesa falls back to software"
fi

# --- image: pull, else reuse a local legacy tag or the base image ---
if ! docker image inspect "${image}" >/dev/null 2>&1; then
  if docker pull "${image}" >/dev/null 2>&1; then :
  elif docker image inspect "${legacy_image}" >/dev/null 2>&1; then docker tag "${legacy_image}" "${image}"
  elif docker image inspect "${base_image}" >/dev/null 2>&1; then docker tag "${base_image}" "${image}"
  else echo "Could not pull ${image} and no local fallback image exists." >&2; exit 1
  fi
fi

container_id="$(docker ps -aq --filter "name=^/${container_name}$")"
if [[ -n "${container_id}" ]]; then
  # Reuse only a container that matches what we would create now; otherwise tell the user how to recreate.
  recreate_hint=$'Recreate it with:\n  docker rm -f '"${container_name}"$'\n  '"${BASH_SOURCE[0]}"
  existing_image="$(docker inspect --format '{{.Config.Image}}' "${container_name}")"
  if [[ "${existing_image}" != "${image}" && "${existing_image}" != "${legacy_image}" ]]; then
    printf 'Container %s uses image %s, but %s is expected.\n%s\n' "${container_name}" "${existing_image}" "${image}" "${recreate_hint}" >&2
    exit 1
  fi
  mounts="$(docker inspect --format '{{range .Mounts}}{{println .Source .Destination}}{{end}}' "${container_name}")"
  missing=()
  for m in "${required_mounts[@]}"; do
    grep -Eq " ${m}\$" <<<"${mounts}" || missing+=("${m}")
  done
  if (( ${#missing[@]} > 0 )); then
    printf 'Container %s is missing required mounts: %s\n%s\n' "${container_name}" "${missing[*]}" "${recreate_hint}" >&2
    exit 1
  fi
  if ! grep -Fxq "${repo_root} /workspace/thirover" <<<"${mounts}"; then
    printf 'Container %s mounts a different repository checkout at /workspace/thirover.\n%s\n' "${container_name}" "${recreate_hint}" >&2
    exit 1
  fi
  docker ps --format '{{.Names}}' | grep -Fxq "${container_name}" || docker start "${container_name}" >/dev/null
  echo "Gazebo/RViz container is running: ${container_name}"
else
  echo "Starting Gazebo/RViz container: ${container_name}"
  echo "  image:     ${image}"
  echo "  GPU:       ${gpu_note}"
  echo "  rendering: ${render_note}"
  docker run -d --name "${container_name}" "${run_args[@]}" "${image}" \
    bash -lc 'trap : TERM INT; sleep infinity & wait' >/dev/null
  echo "Gazebo/RViz container is running: ${container_name}"
fi

# --- build the workspace once, as the host user so that later rebuilds by students just work ---
"${repo_root}/scripts/exec_in_gazebo_container.sh" --user bash -lc '
  cd /workspace/thirover/ros2_ws
  # build on the first start, and again when a package was added since the last build (for example after a git pull)
  needs_build=0; [[ -f install/setup.bash ]] || needs_build=1
  for package_dir in src/*/; do [[ -d "install/$(basename "${package_dir}")" ]] || needs_build=1; done
  if (( needs_build )); then
    echo "Building the ROS 2 workspace..."
    colcon build --symlink-install
  fi
'
