# Troubleshooting

Run commands from the repository root. Messages are quoted as printed.

| Symptom | Cause and fix |
|---|---|
| `Container thirover_gz_jazzy_gui is missing required mounts …` or "mounts a different repository checkout" | The container was created by an older version or from another clone. `docker rm -f thirover_gz_jazzy_gui`, then start again. |
| `Gazebo is already running in thirover_gz_jazzy_gui` | A simulation is still running. Stop it with `Ctrl+C` in its terminal, or `docker exec thirover_gz_jazzy_gui pkill -f "gz sim"`. Run only one simulation at a time. |
| First start is slow | It pulls the 6.5 GB image and builds the workspace (once). Later starts take about 20 s. |
| `waiting for lidar data; the rover stays stopped` | The simulation is not running yet, or runs in another ROS domain. Start `./scripts/run_training_simulation.sh` first and wait until the rover appears. |
| `lidar data is stale (… s old …): stopping the rover` | The simulation is paused or very slow (real-time factor ≪ 1). Close RViz / do not use `--gui true`, see [performance](performance.md). The rover resumes by itself when data flows again. |
| `N publishers on /cmd_vel (…): stopping. Run only one command source` | Manual control and an autonomy implementation (or two autonomy processes, even of the same program, or a `ros2 topic pub`) run at the same time. Stop all but one. |
| The rover does not move with `./scripts/run_autonomy.sh` | The starting implementation returns `STOP` until you edit it. Try `--example drive_forward_and_stop` to check that the setup works. |
| The rover does not move with manual control | The terminal running `run_manual_control.sh` must have focus (it reads the keyboard). Press an arrow key; `space` stops. Is an autonomy implementation also running (see above)? |
| `step() raised an exception, stopping the rover:` followed by a traceback | A bug in your code. The rover is stopped, the runtime keeps running. Fix the file, stop with `Ctrl+C` and start again. |
| `command … exceeds the rover limits` | You returned more than 0.6 m/s or 1.2 rad/s. The drive controller limits the value; your command is reported, not changed. |
| `step() must return a MotionCommand` / `non-finite command` | `step` returned `None`, a tuple, or NaN/inf. Return `MotionCommand(linear_mps=…, angular_radps=…)` with finite numbers. |
| `ERROR: cannot import 'my_algorithm.py' …` / `… must define exactly one subclass of AutonomyBase` | Syntax or import error in your file, or no/several classes. Use `file.py:ClassName` when a file has several. |
| `file not found: …` | `--implementation` paths are relative to the repository root, for example `my_algorithm.py`. |
| New file in the package is not found | A new module inside an existing package is found automatically; a new *package* needs a rebuild: `./scripts/exec_in_gazebo_container.sh --user bash -lc 'cd /workspace/thirover/ros2_ws && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install'`. |
| The rover is upside down or stuck | Collisions with crater rims can flip the rover. Restart the simulation (`Ctrl+C`, start again). |
| The ground shows up as a wall in the LiDAR scan | The rover is pitched nose-down (the scan plane is only 0.19 m above the ground). The drive controller ramps speed changes (0.5 m/s²) for every command source. |
| No Gazebo or RViz window (WSL2) | Needs WSLg (Windows 11 or recent Windows 10). Try without `--gui true` (the default has no Gazebo window) and open RViz with `./scripts/run_rviz.sh`, or recreate the container with software rendering: `docker rm -f thirover_gz_jazzy_gui && THIROVER_GZ_SOFTWARE_GL=1 ./scripts/start_gazebo_container.sh`. |
| A window shows only a thumbnail or the text `WARN:COPY MODE` (WSL2) | WSLg fell back to its slow copy mode for a window. Close the windows and recreate the container with software rendering: `docker rm -f thirover_gz_jazzy_gui && THIROVER_GZ_SOFTWARE_GL=1 ./scripts/start_gazebo_container.sh`. If it persists, run `wsl --shutdown` in Windows PowerShell and start again. Opening fewer windows helps: the default start uses RViz only (no Gazebo window). |
| Very low frame rates, high CPU | See [performance](performance.md): do not use `--gui true`, close RViz, close other programs. |
| Image pull fails | Check the network; the image is public (`docker pull ghcr.io/turnwald/thirover-gz-jazzy-gui:latest`). |
| Several people on one network see each other's rovers | ROS 2 discovery crosses the network. Set `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` (and a private `ROS_DOMAIN_ID`) in the shell before starting the scripts: they are passed to the container. |

Useful commands

```bash
./scripts/exec_in_gazebo_container.sh --user bash                    # shell in the container
# inside: source /workspace/thirover/ros2_ws/install/setup.bash
ros2 topic list -t ; ros2 topic hz /scan ; ros2 topic echo --once /odom ; ros2 node list
```
