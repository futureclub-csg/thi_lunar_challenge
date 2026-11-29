# Autonomy interface reference

All names below are in `ros2_ws/src/rover_autonomy/rover_autonomy/autonomy_interface.py` (plain Python + numpy, no ROS needed
to use or test it). The ROS 2 side is `autonomy_runtime.py`; you normally never touch it.

## 1. How it runs

```text
./scripts/run_autonomy.sh  ->  ros2 launch rover_autonomy autonomy.launch.py implementation:=<your file>
                               node `autonomy_runtime` (use_sim_time) at 20 Hz:
                                 sensors -> SensorData -> your step() -> MotionCommand -> validation -> /cmd_vel
```

| Your code | When it is called |
|---|---|
| `on_start()` | once, before the first `step`. Create your state here. |
| `step(sensors) -> MotionCommand` | every control period (20 Hz by default), **only** while all `required_sensors` are fresh. Keep it fast (< 50 ms): a slow `step` delays commands. |
| `on_stop()` | once at shutdown (`Ctrl+C`). The runtime then brakes the rover to a stop. |
| `self.log(text)` | print a line through the ROS logger. |

`required_sensors` is a tuple of `"lidar"`, `"camera"`, `"odometry"` (default `("lidar",)`). Add what your `step` uses. While a required
sensor has never delivered data or is older than 0.5 s, `step` is **not** called and the rover is stopped (smoothly); a warning
tells you which sensor. A sensor you do not require may be `None` (check before use).

Select what runs: `--example NAME`, `--implementation module.name`, `--implementation path/file.py`, optionally `:ClassName`
(without a class name the file must define exactly one subclass of `AutonomyBase`). Several classes in one file: use `file.py:ClassName`.

## 2. SensorData

All times in seconds on the robot clock (simulation time in Gazebo: it stops when the simulation is paused). Angles in radians,
counter-clockwise (positive = left), 0 = straight ahead. Frames: x forward, y left, z up. SI units.

| Field | Type | Meaning |
|---|---|---|
| `time_s` | float | current time |
| `lidar` | `LidarScan` or `None` | newest LiDAR sweep |
| `camera` | `CameraImage` or `None` | newest camera image |
| `odometry` | `Odometry2D` or `None` | newest wheel odometry |
| `lidar_age_s`, `camera_age_s`, `odometry_age_s` | float or `None` | seconds since the newest measurement arrived (`None` = never) |

The same measurement object is delivered in several consecutive steps until a new one arrives (LiDAR 10 Hz, camera 8 Hz, control 20 Hz).
Compare `stamp_s` to detect a new measurement.

### LidarScan (frame `lidar_link`, origin at the sensor at the front of the rover)

| | |
|---|---|
| `ranges_m` | numpy array, one value per ray, **raw** as measured. `inf` = no return within range, `nan` = invalid |
| `angles_rad` | bearing of every ray, same length (181 rays from -π/2 to +π/2 in 1° steps in the simulation) |
| `valid` | boolean mask: finite and within `[range_min_m, range_max_m]` (0.1 … 8.0 m) |
| `valid_points()` | `(angles_rad, ranges_m)` of valid rays only |
| `points_xy_m()` | valid returns as an (N, 2) array `[x, y]` in the LiDAR frame |
| `nearest(min_angle, max_angle)` | `(range_m, angle_rad)` of the closest valid return in the sector, or `None` |
| `stamp_s`, `frame_id`, `angle_min_rad`, `angle_increment_rad`, `range_min_m`, `range_max_m` | message metadata |

One horizontal plane about 0.19 m above level ground. It sees objects that rise above that plane (crater rims, rocks, walls), not
the ground. Nothing is removed or filtered: use `valid` before computing with ranges. When the rover is tilted the plane tilts with it.

### CameraImage

| | |
|---|---|
| `rgb` | numpy `uint8` array, shape `(240, 320, 3)` = (rows, columns, channels), **RGB** order, row 0 = top. Writable copy. |
| `width`, `height`, `stamp_s`, `frame_id` | metadata |

8 Hz, horizontal field of view 60° (1.047 rad), frame `front_camera_link`, mounted on the front face, tilted slightly down. OpenCV
(`cv2`) and numpy are available in the container. OpenCV expects BGR: convert with `image.rgb[:, :, ::-1]`. Camera intrinsics are on
`/front_camera/camera_info`.

### Odometry2D

`x_m`, `y_m`, `yaw_rad` in frame `odom` (origin and heading = pose at start), `linear_mps`, `angular_radps`, `stamp_s`. Wheel
odometry: it **drifts**, especially when the wheels slip. It is not simulator ground truth.

## 3. MotionCommand and what the infrastructure does with it

`MotionCommand(linear_mps, angular_radps)`: forward speed (negative = backward) and turn rate (positive = left). `STOP` is a zero command.

Every command passes through three layers before it reaches the wheels. **Speed and acceleration limits are enforced in one place, the rover's drive controller, for every command source**: using this runtime, manual control or your own node gives no advantage or disadvantage.


| Layer | Behaviour |
|---|---|
| **Autonomy runtime** (your process) | non-`MotionCommand` return value or NaN/inf → stop and warning. A command beyond ±0.6 m/s or ±1.2 rad/s is passed on and reported (the drive controller limits it). Exception in `step` → stop, traceback in the log, the runtime keeps running. Missing/stale required sensor → stop. `Ctrl+C` → `on_stop()`, zero command. |
| **Motion command gate** (rover side, node `motion_command_gate`) | no command for 0.5 s (your process died, communication lost) → zero command. Non-finite command → zero. **More than one node publishing `/cmd_vel` → zero** with a warning that names the nodes. Otherwise valid commands are forwarded unchanged. |
| **Drive controller** (rover side, `diff_drive_controller`, `rover_gazebo/config/rover_controllers.yaml`) | **Speed limit ±0.6 m/s, turn-rate limit ±1.2 rad/s, forward-speed changes limited to 0.5 m/s²** (also when stopping, after a timeout and after a gate stop): the light rover tilts on abrupt speed changes and flips on a step to full speed. A stop from 0.6 m/s takes 1.2 s and 0.38 m. The turn rate is not ramped. |

Not provided, on purpose: obstacle avoidance, goal navigation, path planning. Collision avoidance is your task, and the physical
consequences of collisions with crater rims are real.

## 4. Using ROS 2 directly (advanced)

You may skip the runtime and write your own ROS 2 node. Permitted interfaces are those in the table of the
[README](../README.md#ros-2-interfaces). Rules:

- Subscribe with sensor QoS (`rclpy.qos.qos_profile_sensor_data`, best effort) to `/scan` and `/front_camera/image_raw`.
- Use simulation time: `use_sim_time:=true` (`/clock` is published).
- Command the rover **only** by publishing `geometry_msgs/Twist` on `/cmd_vel`, continuously (at least every 0.5 s), as the **only**
  publisher. Do not publish to `/diff_drive_controller/*` or other controller topics.
- You do not have to ramp your speed changes: the drive controller limits them to 0.5 m/s² for every source. Plan with it: a stop from 0.6 m/s takes 1.2 s and 0.38 m, and the rover keeps moving while it brakes.
- Stop the rover (publish zero) before your node exits.

## 5. Testing your logic without the simulator

`step` is an ordinary method: feed it synthetic data.

```python
import math, numpy as np
from rover_autonomy.autonomy_interface import LidarScan, SensorData
from rover_autonomy.autonomy_implementation import AutonomyImplementation

def scan(ranges):
    return LidarScan(stamp_s=0.0, frame_id="lidar_link", angle_min_rad=-math.pi / 2, angle_increment_rad=math.pi / 180,
                     range_min_m=0.1, range_max_m=8.0, ranges_m=np.array(ranges, dtype=float))

def test_stops_for_a_wall_straight_ahead():
    impl = AutonomyImplementation()
    impl.on_start()
    wall = [math.inf] * 181
    wall[85:96] = [0.6] * 11                       # 0.6 m directly ahead
    command = impl.step(SensorData(time_s=1.0, lidar=scan(wall), lidar_age_s=0.0))
    assert command.linear_mps == 0.0
```

Put such tests in a file under `ros2_ws/src/rover_autonomy/test/` and run `./scripts/run_tests.sh`. The framework's tests in that directory
(`test_autonomy_interface.py`, `test_autonomy_runtime.py`) show how to test with message conversion and fake sensors.

## 6. Training mode and competition mode

| | Training (this repository) | Competition (later) |
|---|---|---|
| Environment | known training world | previously unknown world |
| Gazebo | GUI allowed | headless |
| RViz | allowed | allowed, authorized robot information only |
| Control | manual control, repeated experiments | autonomous, no manual intervention |
| Ground truth | not part of the interface (do not use Gazebo services or transport topics to read poses) | not available |

Write your implementation against `SensorData` and `MotionCommand` only: then it runs unchanged in both modes.
