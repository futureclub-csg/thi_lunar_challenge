# The challenge, the missions, the examples and the interfaces

Reference for the [README](../README.md) (what the repository is, how to start and write your first program). Practical advice for the missions:
[training guide](training_guide.md). Every value of the autonomy interface: [autonomy interface](autonomy_interface.md).

1. [The challenge](#1-the-challenge)
2. [Mission levels and milestones](#2-mission-levels-and-milestones)
3. [Examples](#3-examples)
4. [ROS 2 interfaces and architecture](#4-ros-2-interfaces-and-architecture)
5. [Scripts and the equivalent ROS 2 commands](#5-scripts-and-the-equivalent-ros-2-commands)

## 1. The challenge

A light rover (differential drive, 0.6 m/s) starts on a 24 m × 24 m walled field with 20 craters, rocks and boulders. Its sensors are a front
**LiDAR** (one horizontal plane, 181 rays, 8 m), a front **camera** (320 × 240, 60°, up to 10 m) and wheel odometry that drifts. Targets are
**science stations**: a coloured plinth, a cube with an ArUco marker on every side, a mast and a lamp. Missions get harder:

- **Level 1, beacon navigation**: a beacon tells you the *direction* to the target; sense it, turn towards it, drive there, avoid craters.
- **Level 2, visual acquisition**: the beacon switches off near the target; find it with the camera.
- **Level 3, treasure hunt**: no beacon; explore and find three stations.

Crater rims are ridges 0.35 m high: driving into one at speed can flip the rover (lunar gravity). The rover does not avoid anything by itself.

![A station in the rover's view](images/front_camera_station.jpg)

## 2. Mission levels and milestones

| # | `--mission` | Level | Milestone | Goal | Time limit |
|---|---|---|---|---|---|
| 1 | `l1_orientation` | 1 | Sense, **Orient** | face the target (the rover starts facing away) | 60 s |
| 2 | `l1_direct` | 1 | **Navigate** | drive to the target and stop next to it | 180 s |
| 3 | `l1_obstacle` | 1 | **Avoid** | the same, with a crater in the way | 300 s |
| 4 | `l2_visual` | 2 | Visual acquisition | the beacon goes off 3 m from the target; find it with the camera | 300 s |
| 5 | `l3_treasure` | 3 | Treasure hunt | no beacon; reach all three stations, each counts once | 900 s |

The four milestones of Level 1 are *Sense* (read LiDAR and beacon), *Orient*, *Navigate* and *Avoid*. The infrastructure provides sensors, the beacon
and the evaluation; it performs none of these tasks for you. Times are simulation time; the evaluator checks the rover's true position (success is a
stop within 1 m of the target). Practical advice, the physics you have to respect and the evaluation in detail:
**[training guide](training_guide.md)**.

## 3. Examples

Small programs that each show **one capability** of the autonomy interface. They use the same interface and runtime as your file, run on their own and
are meant to be read and copied from. They read sensors, send a fixed motion or stop in front of an obstacle: none of them navigates to a target.

| Command (after starting a simulation) | Shows |
|---|---|
| `./scripts/run_autonomy.sh --example lidar_report` | reading the LiDAR: valid rays, closest return, what is straight ahead |
| `./scripts/run_autonomy.sh --example camera_report` | reading the camera image as an array; saves `/tmp/front_camera.png` |
| `./scripts/run_autonomy.sh --example drive_forward_and_stop` | sending motion commands for a while (3 s at 0.2 m/s), then stopping |
| `./scripts/run_autonomy.sh --example drive_while_clear` | the smallest sensor-driven behaviour: drive while the LiDAR says the way is clear, otherwise stop (README, "Your first program") |
| `./scripts/run_autonomy.sh --example rotate_and_stop` | closing a loop with the odometry: turn 90° and stop |
| `./scripts/run_autonomy.sh --example beacon_report` | reading the beacon direction and coping with "no direction" (start with `--mission 1`) |
| `./scripts/run_autonomy.sh --example marker_report` | finding ArUco markers in the camera image with OpenCV |

Source: `ros2_ws/src/rover_autonomy/rover_autonomy/examples/`.

## 4. ROS 2 interfaces and architecture

```text
Your autonomy implementation        <- the one file you edit
        |  SensorData -> MotionCommand
Autonomy runtime  (ROS 2 node: subscriptions, conversion, 20 Hz control loop, safety)
        |  /scan  /front_camera/image_raw  /odom  /beacon/direction  /target/arrived   |   /cmd_vel
ROS 2  +  motion command gate  +  drive controller  +  Gazebo simulation of the rover
                                        ^  mission node: beacon, arrival indication, evaluation (trusted side)
```

You normally never touch ROS 2. You may use the documented topics directly (rules and details in [autonomy_interface.md](autonomy_interface.md)):

| Topic | Type | Direction |
|---|---|---|
| `/scan` | `sensor_msgs/msg/LaserScan` | rover → you |
| `/front_camera/image_raw`, `/front_camera/camera_info` | `sensor_msgs/msg/Image`, `CameraInfo` | rover → you |
| `/odom` | `nav_msgs/msg/Odometry` | rover → you |
| `/beacon/direction` | `geometry_msgs/msg/Vector3Stamped` | mission → you: unit vector to the target in the rover frame, `NaN` = no direction |
| `/target/arrived` | `std_msgs/msg/Bool` | mission → you (Level 1): within the arrival radius of the target |
| `/joint_states`, `/tf`, `/tf_static`, `/clock` | standard | rover → you |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | you → rover (exactly one publisher) |

Packages (`ros2_ws/src/`): `rover_autonomy` (interface, runtime, **your file**, examples) · `rover_mission` (mission definitions, beacon, evaluation) ·
`rover_gazebo` (simulation launch, motion command gate, manual control, RViz configuration, world, meshes, station models) · `rover_description`
(rover URDF/Xacro). The training environment is known and has a GUI; the competition world will be unknown, headless and **without simulator ground
truth**: develop against the sensor interfaces only. Asset provenance: [assets.md](assets.md).

## 5. Scripts and the equivalent ROS 2 commands

All scripts are thin wrappers: they start (or reuse) the Docker container `thirover_gz_jazzy_gui` with this repository mounted at `/workspace/thirover`,
set up the environment and run a native ROS 2 command inside it. Run them from the repository root.

| Script | Purpose and arguments | Equivalent inside the container |
|---|---|---|
| `scripts/start_gazebo_container.sh` | Start or reuse the container, build the workspace if needed. Called by the other scripts; run it yourself to prepare or recreate. Environment: `THIROVER_GZ_CONTAINER` (name), `THIROVER_GZ_IMAGE`, `THIROVER_GZ_SOFTWARE_GL=auto\|0\|1` (software rendering) | `colcon build --symlink-install` in `ros2_ws` |
| `scripts/check_wslg.sh` | Called by `start_gazebo_container.sh`: prints an explanation when WSLg is in "COPY MODE" (see Troubleshooting); silent otherwise | `grep rdp_allocate_shared_memory /mnt/wslg/weston.log` |
| `scripts/exec_in_gazebo_container.sh [--user\|--root] [command…]` | Run a command (default: a shell) in the container, as your user or as root | `docker exec -it thirover_gz_jazzy_gui bash` |
| `scripts/run_training_simulation.sh [--mission ID] [--gui true\|false] [--rviz true\|false] [--list-missions]` | Start the simulation. Defaults: no mission, no Gazebo window, RViz on. `--mission` takes an id or a number | `ros2 launch rover_mission training_mission.launch.py mission:=ID gui:=false rviz:=true` (without mission: `ros2 launch rover_gazebo gazebo_rover.launch.py camera_bridge:=true rviz:=true`) |
| `scripts/run_manual_control.sh` | Keyboard control: arrows drive, space stops, q quits | `ros2 run rover_gazebo manual_control --ros-args -p use_sim_time:=true` |
| `scripts/run_autonomy.sh [--example NAME] [--implementation FILE\|MODULE]` | Run your implementation (default), an example, or your own file (a path relative to the repository, a module name, or `file.py:Class`) | `ros2 launch rover_autonomy autonomy.launch.py implementation:=…` |
| `scripts/run_rviz.sh` | Open RViz with the rover configuration (after closing it) | `rviz2 -d $(ros2 pkg prefix rover_gazebo)/share/rover_gazebo/rviz/rover.rviz --ros-args -p use_sim_time:=true` |
| `scripts/run_tests.sh [pytest arguments]` | Run the framework, gate and mission tests (no simulator needed) | `python3 -m pytest rover_autonomy/test rover_gazebo/test rover_mission/test` in `ros2_ws/src` |

Working inside the container yourself:

```bash
./scripts/exec_in_gazebo_container.sh --user bash
source /opt/ros/jazzy/setup.bash && source /workspace/thirover/ros2_ws/install/setup.bash
ros2 topic echo /beacon/direction            # any ROS 2 tool works: ros2 topic list, ros2 topic hz /scan, ros2 service call /mission/restart std_srvs/srv/Trigger …
```
