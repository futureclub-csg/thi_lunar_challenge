#!/usr/bin/env bash
set -Eeuo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "${repo_root}"

container_name="${THIROVER_GZ_CONTAINER:-thirover_gz_jazzy_gui}"
mode="user"
software_gl="${THIROVER_GZ_SOFTWARE_GL:-0}"

if [[ "${1:-}" == "--root" ]]; then
  mode="root"
  shift
elif [[ "${1:-}" == "--user" ]]; then
  mode="user"
  shift
elif [[ "${1:-}" == "--help" || "${1:-}" == "-h" ]]; then
  cat <<'EOF'
Usage:
  scripts/exec_in_gazebo_container.sh [--user] [command...]
  scripts/exec_in_gazebo_container.sh --root [command...]

Runs a command inside the long-lived thirover Gazebo/RViz GUI container.
Default mode uses the host UID/GID; --root uses root for system GUI smoke.
EOF
  exit 0
fi

if ! docker ps --format '{{.Names}}' | grep -Fxq "${container_name}"; then
  echo "Container ${container_name} is not running."
  echo "Start it first with: scripts/start_gazebo_container.sh"
  exit 1
fi

if (( $# == 0 )); then
  set -- bash
fi

docker_tty=()
if [[ -t 0 && -t 1 ]]; then
  docker_tty=(-it)
fi

# Isolation for parallel simulations: forward ROS/Gazebo discovery settings when set on the host.
passthrough_env=()
for var in ROS_DOMAIN_ID GZ_PARTITION ROS_AUTOMATIC_DISCOVERY_RANGE ROS_LOCALHOST_ONLY; do
  if [[ -n "${!var:-}" ]]; then
    passthrough_env+=(-e "${var}=${!var}")
  fi
done

gl_env=()
if [[ "${software_gl}" == "1" || "${software_gl}" == "true" || "${software_gl}" == "yes" ]]; then
  gl_env=(
    -e LIBGL_ALWAYS_SOFTWARE=1
    -e MESA_LOADER_DRIVER_OVERRIDE=swrast
    -e QT_OPENGL=software
  )
fi

# The command inside the container records its process id. If this script is ended by a closed terminal (SIGHUP), by SIGTERM or, without a
# terminal, by SIGINT, the trap stops that process (Ctrl+C-style, to its whole process group: `ros2 run` has a child), because `docker exec`
# does not: the program would run on, unseen, as an orphan. In a terminal Ctrl+C reaches the program directly through the terminal.
pidfile="/tmp/thirover-run-$$.pid"
stop_command_in_container() {
  docker exec "${container_name}" bash -c "[[ -f '${pidfile}' ]] && pid=\$(<'${pidfile}'); kill -INT -- -\${pid} 2>/dev/null || kill -INT \${pid}" >/dev/null 2>&1 || true
}
trap 'stop_command_in_container; exit 143' HUP TERM
trap '[[ -t 0 ]] || stop_command_in_container' INT

if [[ "${mode}" == "root" ]]; then
  home_dir="/tmp/thirover-root"
  runtime_dir="${home_dir}/runtime"
  user_args=()
  docker exec "${container_name}" bash -lc "mkdir -p '${home_dir}' '${runtime_dir}' && chmod 700 '${runtime_dir}'"
else
  host_uid="$(id -u)"
  host_gid="$(id -g)"
  home_dir="/tmp/thirover-user-${host_uid}"
  runtime_dir="${home_dir}/runtime"
  user_args=(-u "${host_uid}:${host_gid}")
  docker exec "${container_name}" bash -lc "mkdir -p '${home_dir}' '${runtime_dir}' && chown '${host_uid}:${host_gid}' '${home_dir}' '${runtime_dir}' && chmod 700 '${runtime_dir}'"
fi

# Run in the background and wait for it: a trapped signal interrupts `wait` at once, a foreground child would defer the trap until it ended.
# (<&0 keeps the terminal as its input: background commands of a script would otherwise read /dev/null.)
docker exec "${docker_tty[@]}" \
  "${gl_env[@]}" "${passthrough_env[@]}" \
  "${user_args[@]}" \
  -e HOME="${home_dir}" \
  -e XDG_RUNTIME_DIR="${runtime_dir}" \
  "${container_name}" \
  bash -lc 'set -Eeo pipefail; source /opt/ros/jazzy/setup.bash; set -u; mkdir -p "$HOME"; cd /workspace/thirover; echo $$ > "$1"; shift; exec "$@"' \
  bash "${pidfile}" "$@" <&0 &
docker_pid=$!
wait "${docker_pid}" || status=$?
status="${status:-0}"
while (( status > 128 )) && kill -0 "${docker_pid}" 2>/dev/null; do     # woken by a trapped signal that was not meant to end the program
  wait "${docker_pid}" && status=0 || status=$?
done
exit "${status}"
