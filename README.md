# THI Lunar Rover Challenge

![The training field: craters, rocks, and two science stations](docs/images/overview.jpg)

Drive a standardized lunar rover to scientific stations on a cratered field, **with your own robotics algorithms**. A containerized
**ROS 2 Jazzy + Gazebo Sim** simulation provides the rover, its LiDAR, camera and a directional beacon, a control loop with safety,
and five training missions. You write the algorithm in **one Python file**.

```bash
git clone https://github.com/THI-Robotics-Lab/thi_lunar_challenge.git && cd thi_lunar_challenge
./scripts/run_training_simulation.sh --mission 2            # terminal 1: Gazebo + RViz with the mission "Direct navigation"
./scripts/run_autonomy.sh --example beacon_report           # terminal 2: print what the beacon says (the rover stays still)
```

## Contents

1. [The challenge](#1-the-challenge)
2. [Prerequisites and installation](#2-prerequisites-and-installation)
3. [Quick start](#3-quick-start)
4. [Manual control](#4-manual-control)
5. [Seeing what the rover sees: RViz](#5-seeing-what-the-rover-sees-rviz)
6. [Running autonomy implementations](#6-running-autonomy-implementations)
7. [Your file](#7-your-file)
8. [Examples](#8-examples)
9. [Mission levels and milestones](#9-mission-levels-and-milestones)
10. [ROS 2 interfaces and architecture](#10-ros-2-interfaces-and-architecture)
11. [Scripts and the equivalent ROS 2 commands](#11-scripts-and-the-equivalent-ros-2-commands)
12. [Troubleshooting](#12-troubleshooting)

## 1. The challenge

A light rover (differential drive, 0.6 m/s) starts on a 24 m × 24 m walled field with 20 craters, rocks and boulders. Its sensors are a front
**LiDAR** (one horizontal plane, 181 rays, 8 m), a front **camera** (320 × 240, 60°, up to 10 m) and wheel odometry that drifts. Targets are
**science stations**: a coloured plinth, a cube with an ArUco marker on every side, a mast and a lamp. Missions get harder:

- **Level 1, beacon navigation**: a beacon tells you the *direction* to the target; sense it, turn towards it, drive there, avoid craters.
- **Level 2, visual acquisition**: the beacon switches off near the target; find it with the camera.
- **Level 3, treasure hunt**: no beacon; explore and find three stations.

Crater rims are ridges 0.35 m high: driving into one at speed can flip the rover (lunar gravity). The rover does not avoid anything by itself.

![A station in the rover's view](docs/images/front_camera_station.jpg)

## 2. Prerequisites and installation

- **Docker**, **Git**, and Linux or **WSL2** (Windows 11 recommended: windows need WSLg). Nothing else: ROS 2, Gazebo and RViz are inside the image.
- Disk about 7 GB (the image is 6.5 GB, downloaded on the first start). RAM: the simulation used 0.7–2.0 GB in the measured modes (the default start about
  0.8 GB). A GPU is optional (software rendering is used without one, slower). Measured results and estimated requirements, and what is untested:
  [docs/performance.md](docs/performance.md).

Installation is the `git clone` above: the first start pulls the Docker image and builds the ROS 2 workspace inside it (a few minutes, once).

## 3. Quick start

```bash
./scripts/run_training_simulation.sh --list-missions        # the five training missions
./scripts/run_training_simulation.sh --mission 2            # start one (id or number): Gazebo without window + RViz
./scripts/run_training_simulation.sh                        # no mission: the empty field for free experiments
./scripts/run_training_simulation.sh --mission 2 --gui true # also open the Gazebo window (more CPU and memory)
```

The terminal prints the mission events and, at the end, the result (success, simulation time, collisions). `Ctrl+C` stops everything: the rover
brakes smoothly. Use a second terminal in the same repository for the next steps. Missions in detail: [docs/training_guide.md](docs/training_guide.md).

## 4. Manual control

```bash
./scripts/run_manual_control.sh          # arrow keys drive, space stops, q quits (training only)
```

Run **either** manual control **or** an autonomy implementation, not both: with two command sources the *motion command gate* stops the rover
and warns.

## 5. Seeing what the rover sees: RViz

RViz opens with the simulation. The large panel on the left is the **front camera**: exactly the picture your code receives. The 3D view shows the
rover, the **LiDAR scan** (red points, green rays) and the wheel odometry; the *Displays* panel switches things on and off. RViz is limited to
10 frames per second (the sensors update at 8–10 Hz). Closed it by accident: `./scripts/run_rviz.sh`.

![RViz: front camera, LiDAR and rover](docs/images/rviz_window.jpg)

## 6. Running autonomy implementations

```bash
./scripts/run_autonomy.sh                                   # your implementation (see section 7); as delivered the rover stays still
./scripts/run_autonomy.sh --example lidar_report            # one of the examples (section 8)
./scripts/run_autonomy.sh --implementation my_algo.py       # your own file in this repository (or module name, or file.py:ClassName)
```

`Ctrl+C` stops it and the rover brakes. The runtime calls your `step(sensors)` 20 times per second with the newest sensor data and sends the
`MotionCommand` you return. Saved changes take effect on the next start: no rebuild. The complete interface (units, frames, rates, invalid data,
limits, safety): [docs/autonomy_interface.md](docs/autonomy_interface.md).

## 7. Your file

```text
ros2_ws/src/rover_autonomy/rover_autonomy/autonomy_implementation.py       class AutonomyImplementation, method step(self, sensors)
```

It contains five marked sections to fill in (sensor processing, obstacle detection, decision making, motion planning and control, command
generation). They are guidance, not a structure you must keep: add functions, classes, modules, state machines, mapping or learning as you like.

```python
def step(self, sensors):
    bearing_rad = sensors.beacon.bearing_rad   # direction to the target: 0 = ahead, > 0 = left; None = no direction (missions only)
    scan = sensors.lidar                       # LiDAR: ranges and angles; scan.nearest(min_angle, max_angle) -> (range_m, angle_rad) or None
    picture = sensors.camera.rgb               # camera: uint8 array (240, 320, 3), RGB   (add "camera" to required_sensors)
    return MotionCommand(linear_mps=0.2, angular_radps=0.0)       # forward 0.2 m/s; angular > 0 turns left
```

**First program in two minutes**: start a simulation (`./scripts/run_training_simulation.sh`, terminal 1). In `autonomy_implementation.py` add `import math` at the
top and replace the whole `step` method (including its marked sections) by the one below. Save, then run `./scripts/run_autonomy.sh` in terminal 2: the rover drives
forward and stops in front of the first obstacle (the same program is the example `drive_while_clear`). Change a number, save, press `Ctrl+C`, run again: no rebuild.

```python
    def step(self, sensors: SensorData) -> MotionCommand:
        ahead = sensors.lidar.nearest(-math.radians(20), math.radians(20))      # (range in m, bearing in rad) of the closest return ahead, or None
        if ahead is not None and ahead[0] < 1.2:                                # something within 1.2 m: stop
            return STOP
        return MotionCommand(linear_mps=0.3, angular_radps=0.0)                 # otherwise drive forward at 0.3 m/s
```

Test your logic without a simulator with plain Python and synthetic `SensorData` (`./scripts/run_tests.sh`, see the interface reference, section 6).

## 8. Examples

Small programs that each show **one capability** of the autonomy interface. They use the same interface and runtime as your file, run on their own and
are meant to be read and copied from. They read sensors, send a fixed motion or stop in front of an obstacle: none of them navigates to a target.

| Command (after starting a simulation) | Shows |
|---|---|
| `./scripts/run_autonomy.sh --example lidar_report` | reading the LiDAR: valid rays, closest return, what is straight ahead |
| `./scripts/run_autonomy.sh --example camera_report` | reading the camera image as an array; saves `/tmp/front_camera.png` |
| `./scripts/run_autonomy.sh --example drive_forward_and_stop` | sending motion commands for a while (3 s at 0.2 m/s), then stopping |
| `./scripts/run_autonomy.sh --example drive_while_clear` | the smallest sensor-driven behaviour: drive while the LiDAR says the way is clear, otherwise stop (section 7) |
| `./scripts/run_autonomy.sh --example rotate_and_stop` | closing a loop with the odometry: turn 90° and stop |
| `./scripts/run_autonomy.sh --example beacon_report` | reading the beacon direction and coping with "no direction" (start with `--mission 1`) |
| `./scripts/run_autonomy.sh --example marker_report` | finding ArUco markers in the camera image with OpenCV |

Source: `ros2_ws/src/rover_autonomy/rover_autonomy/examples/`.

## 9. Mission levels and milestones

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
**[docs/training_guide.md](docs/training_guide.md)**.

## 10. ROS 2 interfaces and architecture

```text
Your autonomy implementation        <- the one file you edit
        |  SensorData -> MotionCommand
Autonomy runtime  (ROS 2 node: subscriptions, conversion, 20 Hz control loop, safety)
        |  /scan  /front_camera/image_raw  /odom  /beacon/direction  /target/arrived   |   /cmd_vel
ROS 2  +  motion command gate  +  drive controller  +  Gazebo simulation of the rover
                                        ^  mission node: beacon, arrival indication, evaluation (trusted side)
```

You normally never touch ROS 2. You may use the documented topics directly (rules and details in [docs/autonomy_interface.md](docs/autonomy_interface.md)):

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
truth**: develop against the sensor interfaces only. Asset provenance: [docs/assets.md](docs/assets.md).

## 11. Scripts and the equivalent ROS 2 commands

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

## 12. Troubleshooting

| Problem | Try |
|---|---|
| Strange start errors, or "missing required mounts" | `docker rm -f thirover_gz_jazzy_gui`, then start again |
| Windows show `[WARN: COPY MODE]` (WSL2) | a WSL problem of your computer, not of this project (the start scripts explain it): close all windows, `wsl --shutdown` in Windows PowerShell, start WSL again; details in [docs/troubleshooting.md](docs/troubleshooting.md) |
| No Gazebo/RViz window at all (WSL2) | needs WSLg (Windows 11); try `--rviz false` and look at the log; see [docs/troubleshooting.md](docs/troubleshooting.md) |
| The rover does not move with `run_autonomy.sh` | the delivered implementation returns `STOP` until you edit it; try `--example drive_forward_and_stop` |
| "N publishers on /cmd_vel … stopping" | run manual control **or** autonomy, not both |
| Very slow simulation | do not use `--gui true`; close other programs; see [docs/performance.md](docs/performance.md) |

Everything else: [docs/troubleshooting.md](docs/troubleshooting.md). Known limitations: [docs/known_limitations.md](docs/known_limitations.md). Changes between versions: [CHANGELOG.md](CHANGELOG.md).
Container image: `ghcr.io/turnwald/thirover-gz-jazzy-gui` (the validated version is in the changelog).
