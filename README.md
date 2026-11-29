# THI Lunar Rover Challenge – simulation and autonomy framework

A containerized **ROS 2 Jazzy + Gazebo Sim** environment for the THI Lunar Rover Challenge. You develop an autonomy
implementation for a standardized lunar rover in simulation; the ROS 2 plumbing, sensor conversion, control loop and
runtime safety are provided. The world, terrain and meshes are included: nothing has to be generated or downloaded
besides the Docker image.

```text
Your autonomy implementation        <- the one file you edit
        |  SensorData -> MotionCommand
Autonomy runtime  (ROS 2 node: subscriptions, conversion, 20 Hz control loop, safety)
        |  /scan  /front_camera/image_raw  /odom   |   /cmd_vel
ROS 2  +  motion command gate  +  Gazebo simulation of the rover
```

## Requirements

- Docker, Git, and Linux or **WSL2** (Windows). Disk: about 7 GB (the image is 6.5 GB, downloaded on the first start).
- RAM: the simulation container used 0.7-2.0 GB in the measured modes (the default start about 0.8 GB). Tested only on a machine with 9.7 GB available to WSL2.
- A GPU is optional and used automatically when available; otherwise software rendering is used (slower). [docs/performance.md](docs/performance.md)
  separates **measured** results (one laptop) from **estimated** requirements for other machines, and lists what has not been tested.

> ROS 2, Gazebo and RViz are inside the Docker image. Nothing is installed on your computer.

## Quick start

```bash
git clone https://github.com/THI-Robotics-Lab/thi_lunar_challenge.git
cd thi_lunar_challenge
```

**Terminal 1 – start the training simulation** (Gazebo runs without a window; RViz opens with the rover, LiDAR and front camera; the first start pulls the image and builds the workspace):

```bash
./scripts/run_training_simulation.sh
```

Also open the Gazebo window (3D view of the whole scene, needs more CPU and memory): `./scripts/run_training_simulation.sh --gui true`.
No windows at all: `./scripts/run_training_simulation.sh --rviz false`. RViz only, e.g. after closing it: `./scripts/run_rviz.sh`.

**Terminal 2, same repository – drive manually** (training only; arrow keys, `space` = stop, `q` = quit):

```bash
./scripts/run_manual_control.sh
```

**Terminal 2 – run an autonomy implementation:**

```bash
./scripts/run_autonomy.sh                                  # your implementation (starts stationary)
./scripts/run_autonomy.sh --example lidar_report           # an example: lidar_report | camera_report | drive_forward_and_stop
```

Stop with `Ctrl+C`: the rover brakes smoothly. Run **either** manual control **or** an autonomy implementation, not both: when two
nodes command the rover the motion command gate stops it and prints a warning.

## Your autonomy implementation

Edit exactly one file:

```text
ros2_ws/src/rover_autonomy/rover_autonomy/autonomy_implementation.py
```

Class `AutonomyImplementation`, method `step(self, sensors)`. It is called 20 times per second with the newest sensor data and
returns a `MotionCommand`. As delivered it returns `STOP`: the rover stays where it is. `step` contains five marked sections
to fill in: **1. sensor processing, 2. obstacle detection, 3. decision making, 4. motion planning / control, 5. motion command
generation**. They are guidance, not a structure you must keep: add functions, classes, modules, state machines, mapping,
planning, optimisation or learning as you like. Saved changes take effect the next time you run `./scripts/run_autonomy.sh`
(no rebuild). You may keep your code in other files of this repository and select it with
`./scripts/run_autonomy.sh --implementation my_algorithm.py`.

```python
def step(self, sensors):
    scan = sensors.lidar                       # LiDAR: raw ranges and angles
    angles, ranges = scan.valid_points()       # only usable measurements
    ahead = scan.nearest(-0.26, 0.26)          # (range_m, angle_rad) of the closest valid return within +-15 deg, or None
    image = sensors.camera.rgb                 # camera: uint8 array (240, 320, 3), RGB      (add "camera" to required_sensors)
    pose = sensors.odometry                    # x_m, y_m, yaw_rad (wheel odometry)           (add "odometry" to required_sensors)
    return MotionCommand(linear_mps=0.2, angular_radps=0.0)     # forward 0.2 m/s; angular > 0 turns left
```

Everything about the data (units, frames, rates, invalid values, limits, safety behaviour) is in
**[docs/autonomy_interface.md](docs/autonomy_interface.md)**. The three examples under
`ros2_ws/src/rover_autonomy/rover_autonomy/examples/` show how to read the LiDAR, read the camera and generate motion commands; they
are not navigation solutions.

**Test your changes**

- Logic without a simulator: write plain Python tests with synthetic `SensorData`; the framework's own tests show how
  (`ros2_ws/src/rover_autonomy/test/`). Run them with `./scripts/run_tests.sh`.
- In the simulator: start it, run `./scripts/run_autonomy.sh`, watch the rover in Gazebo and the LiDAR/camera in RViz. Use
  `self.log("...")` inside your code to print values.

## The rover and the environment

| | |
|---|---|
| Drive | differential drive, forward speed limit 0.6 m/s, turn rate limit 1.2 rad/s |
| LiDAR `/scan` | 181 rays, -90°…+90°, 0.1…8 m, 10 Hz, one horizontal plane ≈ 0.19 m above level ground, at the front |
| Camera `/front_camera/image_raw` | 320 × 240 RGB, 8 Hz, 60° horizontal field of view, at the front, tilted slightly down |
| Odometry `/odom` | wheel odometry in frame `odom` (starts at 0, drifts), 50 Hz |
| Field | 24 m × 24 m, walled; 20 craters, rocks and boulders; the rover starts near the centre |

- **Crater rims are obstacles**: raised ridges about 0.35 m high that the rover cannot drive over. The LiDAR sees them because they
  rise above its scan plane. Driving into one at speed can flip the rover (lunar gravity). The rover does **not** avoid obstacles by itself.
- The LiDAR scan plane is horizontal: it sees rims, rocks and walls, not the flat ground. If the rover pitches nose-down the ground
  can appear in the scan as a wall a couple of metres ahead; the drive controller limits speed changes to 0.5 m/s² for every command source to keep the rover level.
  A stop from 0.6 m/s takes about 1.2 s and 0.4 m: react to obstacles at about 1 m or earlier.

## ROS 2 interfaces

The runtime hides ROS 2 for the common case; you may also use the documented topics directly (details and rules in
[docs/autonomy_interface.md](docs/autonomy_interface.md)):

| Topic | Type | Direction |
|---|---|---|
| `/scan` | `sensor_msgs/msg/LaserScan` | rover → you |
| `/front_camera/image_raw`, `/front_camera/camera_info` | `sensor_msgs/msg/Image`, `CameraInfo` | rover → you |
| `/odom` | `nav_msgs/msg/Odometry` | rover → you |
| `/joint_states`, `/tf`, `/tf_static`, `/clock` | standard | rover → you |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | you → rover (exactly one publisher) |

## Training and competition

This repository is the **training environment**: a known world, Gazebo GUI and RViz, manual control and repeated experiments are
allowed. In the competition the world will be unknown and Gazebo will run without GUI; the rover will be operated autonomously, with
no manual control and **no access to simulator ground truth** (positions, hidden target information, world definition). Develop
against the documented sensor interfaces only.

## Problems?

See [docs/troubleshooting.md](docs/troubleshooting.md). The most common fix: `docker rm -f thirover_gz_jazzy_gui`, then start again.
Do not run several simulations at the same time on one computer.

## Repository map

- `ros2_ws/src/rover_autonomy`: autonomy framework (interface, runtime, **your implementation**, examples, tests)
- `ros2_ws/src/rover_gazebo`: simulation launch, motion command gate, odometry relay, manual control, RViz configuration, world and meshes
- `ros2_ws/src/rover_description`: rover URDF/Xacro (geometry, LiDAR, camera, drive)
- `scripts/`: container, simulation, manual control, autonomy, RViz and test launchers
- Container image: `ghcr.io/turnwald/thirover-gz-jazzy-gui:latest` (ROS 2 Jazzy, Gazebo Sim 8.7, RViz2). See [CHANGELOG.md](CHANGELOG.md) for the validated version.

![Initial scene](docs/init_scene.png)
