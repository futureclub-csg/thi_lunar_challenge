# 🌕 ThiRover – THI Lunar Rover Challenge

A complete **ROS 2 Jazzy + Gazebo Sim** environment for the **THI Lunar Rover Challenge**.

This repository allows students to:

- 🚀 Launch the rover simulation
- 🌍 Explore the lunar competition worlds
- 🎮 Manually control the rover
- 📡 Access camera, LiDAR, and odometry data
- 🤖 Develop and test autonomous navigation algorithms
- 🧪 Visualize everything in Gazebo and RViz

---

# 📦 Docker Image

The public Docker image used by this project is:

```text
ghcr.io/turnwald/thirover-gz-jazzy-gui:latest
```

The image already contains:

- ROS 2 Jazzy
- Gazebo Sim
- RViz2
- Required simulation dependencies

---

# ✅ Requirements

Before starting, make sure you have:

- Docker
- Git
- WSL2 (Windows) or Linux

> **Note:** ROS 2 and Gazebo are already installed inside the Docker image.

---

# 🚀 Quick Start

## 1. Clone the repository

```bash
git clone https://github.com/THI-Robotics-Lab/thi_lunar_challenge.git
cd thi_lunar_challenge
```

---

## 2. Start the simulation

Open **Terminal 1** and run:

```bash
./scripts/run_competition_luna_participant.sh
```

This script automatically:

- 🐳 Starts (or reuses) the Docker container
- 🔨 Builds the ROS 2 workspace
- 🌍 Starts Gazebo
- 🤖 Spawns the rover
- 📺 Starts RViz
- 🔗 Starts the required ROS-Gazebo bridges

---

## 3. Start remote control

Open **Terminal 2** inside the same repository and run:

```bash
./scripts/run_gazebo_rover_remote_control.sh
```

---

# ⚠️ Important

Please **do not run multiple simulations simultaneously.**  Running multiple Gazebo instances may result in conflicts which can cause unexpected robot behavior.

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

and implement your own navigation algorithm.

---

# 📥 Available Sensor Topics

| Topic | Description |
|--------|-------------|
| `/odom` | Rover odometry |
| `/scan` | LiDAR scan |
| `/front_camera` | RGB camera |
| `/camera_info` | Camera calibration |

---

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

---

# 📡 Useful ROS Topics

| Topic | Message |
|--------|---------|
| `/odom` | `nav_msgs/msg/Odometry` |
| `/scan` | `sensor_msgs/msg/LaserScan` |
| `/front_camera` | `sensor_msgs/msg/Image` |
| `/camera_info` | `sensor_msgs/msg/CameraInfo` |
| `/cmd_vel` | `geometry_msgs/msg/Twist` |
| `/joint_states` | `sensor_msgs/msg/JointState` |
| `/tf` | `tf2_msgs/msg/TFMessage` |
| `/tf_static` | `tf2_msgs/msg/TFMessage` |
| `/clock` | `rosgraph_msgs/msg/Clock` |

List all topics:

```bash
ros2 topic list -t
```

---

# 🌕 Initial Simulation

![Initial Scene](docs/init_scene.png)