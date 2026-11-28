# 🌕 ThiRover – THI Lunar Rover Challenge

A complete **ROS 2 Jazzy + Gazebo Sim** environment for the **THI Lunar Rover Challenge**.

This repository allows students to:

- 🚀 Launch the rover simulation
- 🌍 Explore the lunar competition world
- 🎮 Manually control the rover
- 📡 Access camera, LiDAR, and odometry data
- 🤖 Develop and test autonomous navigation algorithms
- 🧪 Visualize everything in Gazebo and RViz

Everything you need is in this repository: the world, the terrain and all meshes are included and nothing has to be
generated or downloaded besides the Docker image.

---

# ✅ Requirements

- Docker
- Git
- Linux or WSL2 (Windows). A GPU is optional: it is used automatically when available, otherwise software rendering is used
  (works, but the camera and LiDAR update more slowly).

> ROS 2 and Gazebo are already installed in the Docker image. Nothing is installed on your computer.

The image used by this project is `ghcr.io/turnwald/thirover-gz-jazzy-gui:latest` (ROS 2 Jazzy, Gazebo Sim, RViz2).
It is downloaded automatically on the first start (about 6 GB).

---

# 🚀 Quick Start

## 1. Clone the repository

```bash
git clone https://github.com/THI-Robotics-Lab/thi_lunar_challenge.git
cd thi_lunar_challenge
```

## 2. Start the simulation (Terminal 1)

```bash
./scripts/run_competition_luna_participant.sh
```

This script automatically:

- 🐳 Starts (or reuses) the Docker container
- 🔨 Builds the ROS 2 workspace (first start only)
- 🌍 Starts Gazebo with the lunar world
- 🤖 Spawns the rover
- 📺 Starts RViz
- 🔗 Starts the ROS–Gazebo bridges

No display? Run it headless: `./scripts/run_competition_luna_participant.sh --gui false --rviz false`

## 3. Control the rover (Terminal 2, same repository)

Manually with the keyboard (arrow keys, `space` = stop, `q` = quit):

```bash
./scripts/run_gazebo_rover_remote_control.sh
```

or run the autonomous example controller:

```bash
./scripts/run_autonomy_controller.sh
```

---

# ⚠️ Important

Please **do not run multiple simulations simultaneously.** Running multiple Gazebo instances on one computer may cause
conflicts and unexpected robot behavior. Stop the simulation with `Ctrl+C` in Terminal 1.

**Problems?** Reset the container: `docker rm -f thirover_gz_jazzy_gui` and start again.
If an older container was created by a previous version of this repository, the scripts tell you to do exactly this.

---

# 🤖 Implement Your Own Algorithm

The main autonomy controller is located at:

```text
ros2_ws/src/rover_autonomy/rover_autonomy/autonomy_controller.py
```

Search for:

```python
WRITE YOUR ALGORITHM HERE
```

and implement your own navigation algorithm. The workspace is built with `--symlink-install`, so a saved change
is used the next time you run `./scripts/run_autonomy_controller.sh`.

---

# 🌋 Craters and the LiDAR

The world contains craters, rocks and boulders inside a walled 24 m x 24 m field. **Crater rims are obstacles**: they are
raised ridges (about 0.35 m high) that the rover cannot drive over. Driving into one at speed can flip the rover.

The LiDAR is a single horizontal scan plane:

| Property | Value |
|---|---|
| Topic | `/scan` (`sensor_msgs/msg/LaserScan`, frame `lidar_link`) |
| Field of view | 181 rays, -90° … +90° (1° resolution) |
| Range | 0.1 m … 8 m |
| Update rate | 10 Hz (lower with software rendering) |
| Height | about 0.19 m above level ground, mounted at the front |

Tips for every team:

- The scan sees only what rises **above its plane**: rims, rocks and walls, not the flat ground.
- **Accelerate and brake smoothly** (for example at most 0.5 m/s²). Abrupt velocity steps tilt the light rover by several degrees; a
  nose-down tilt puts the ground into the scan and makes it look like an obstacle a couple of metres ahead.
- At 0.6 m/s (the speed limit) a ramped stop takes about 0.4 m; react to obstacles at about 1 m or earlier.

---

# 📥 Available Sensor Topics

| Topic | Description |
|--------|-------------|
| `/odom` | Rover odometry |
| `/scan` | LiDAR scan |
| `/front_camera/image_raw` | RGB camera |
| `/front_camera/camera_info` | Camera calibration |

# 📤 Control Topic

Publish velocity commands on:

```text
/cmd_vel
```

Example:

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
"{linear: {x: 0.3}, angular: {z: 0.2}}"
```

Stop the rover:

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
"{linear: {x: 0.0}, angular: {z: 0.0}}"
```

(Run ROS commands inside the container: `./scripts/exec_in_gazebo_container.sh --user bash`.)

---

# 📡 Useful ROS Topics

| Topic | Message |
|--------|---------|
| `/odom` | `nav_msgs/msg/Odometry` |
| `/scan` | `sensor_msgs/msg/LaserScan` |
| `/front_camera/image_raw` | `sensor_msgs/msg/Image` |
| `/front_camera/camera_info` | `sensor_msgs/msg/CameraInfo` |
| `/cmd_vel` | `geometry_msgs/msg/Twist` |
| `/joint_states` | `sensor_msgs/msg/JointState` |
| `/tf`, `/tf_static` | `tf2_msgs/msg/TFMessage` |
| `/clock` | `rosgraph_msgs/msg/Clock` |

List all topics:

```bash
./scripts/exec_in_gazebo_container.sh --user bash -lc 'source /workspace/thirover/ros2_ws/install/setup.bash && ros2 topic list -t'
```

---

# 🌕 Initial Simulation

![Initial Scene](docs/init_scene.png)
