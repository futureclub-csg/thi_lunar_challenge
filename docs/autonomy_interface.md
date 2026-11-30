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
| `beacon` | `BeaconSignal` or `None` | newest beacon reading (missions only, see section 3) |
| `lidar_age_s`, `camera_age_s`, `odometry_age_s`, `beacon_age_s` | float or `None` | seconds since the newest measurement arrived (`None` = never) |
| `camera_calibration` | `CameraCalibration` or `None` | pinhole model of the camera (constant) |
| `target_reached` | bool | Level 1 only: the rover is within the arrival radius of the target; always `False` otherwise |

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

### CameraCalibration

`width`, `height`, `fx`, `fy`, `cx`, `cy` (pixels) and `matrix`: the 3 x 3 camera matrix K as OpenCV expects it (for example for
`cv2.solvePnP`). The camera image is rectified: there is no lens distortion in the simulation.

### Odometry2D

`x_m`, `y_m`, `yaw_rad` in frame `odom` (origin and heading = pose at start), `linear_mps`, `angular_radps`, `stamp_s`. Wheel
odometry: it **drifts**, especially when the wheels slip. It is not simulator ground truth.

## 3. Missions, beacon and arrival indication

The training missions (`./scripts/run_training_simulation.sh --mission <id or number>`, see the [training guide](training_guide.md))
add three signals. They are delivered like sensor data: as fields of `SensorData` and as ROS 2 topics. Without a mission there is no beacon:
`sensors.beacon` stays `None`.

### BeaconSignal: the direction to the target

```python
sensors.beacon.bearing_rad      # float, or None
sensors.beacon.available        # True when bearing_rad is a number
```

`bearing_rad` is the direction to the target **in the rover frame**, measured from the rover's forward axis, counter-clockwise (ROS convention):

```text
            0  target straight ahead
   > 0 (+)    target to the left         e.g. +1.57 rad (90 deg): the target is exactly left of the rover
   < 0 (-)    target to the right        e.g. -0.52 rad (-30 deg)
   +-pi       target behind the rover
```

There is **no distance and no map position**: only the direction. Three situations are distinguished:

| Situation | What you see |
|---|---|
| Direction available | `bearing_rad` is a number, `beacon_age_s` stays small |
| Intentionally unavailable | `beacon` is not `None`, `bearing_rad is None`, `beacon_age_s` stays small: the beacon works but gives no direction (Level 2 inside the target region, Level 3) |
| Beacon silent (stale) | `beacon_age_s` keeps growing. If `"beacon"` is in `required_sensors` the runtime stops the rover and does not call `step` until messages arrive again |

An unavailable direction is *not* an error: your implementation keeps running and has to cope without it. Add `"beacon"` to
`required_sensors` only if your algorithm cannot do anything useful without the beacon channel.

The training beacon is noise free. Do not rely on that: a later beacon may carry noise.

| ROS 2 topic | Type | Content |
|---|---|---|
| `/beacon/direction` | `geometry_msgs/msg/Vector3Stamped`, frame `base_link` | unit vector towards the target (x forward, y left); `NaN` = no direction. 10 Hz |
| `/target/arrived` | `std_msgs/msg/Bool`, latched | Level 1 only: `true` while the rover is within the arrival radius (1 m) of the target |
| `/mission/state` | `std_msgs/msg/String`, latched | `waiting` (the rover is still moving after the start) -> `ready` -> `running` (clock started with the first motion) -> `succeeded` / `timeout` / `overturned` |

### Levels

| Level | Beacon | `target_reached` | What the camera is for |
|---|---|---|---|
| 1 Beacon navigation | direction always available | `True` within 1 m of the target | not needed |
| 2 Visual target acquisition | direction available until the rover is within 3 m of the target; then **off for the rest of the mission** (it does not come back if you leave the region) | never | finding and approaching the target |
| 3 Treasure hunt | never | never | finding the stations |

`target_reached` is a proximity indication, **not** the success criterion: a mission is completed when the evaluator sees the rover
stopped next to the target (see below).

### How a mission is evaluated

An evaluator running next to the simulator compares the rover's true pose with the mission definition. This is *training* infrastructure;
your code never receives these values and must not read them (the simulator publishes ground truth in the training environment, for example
`/sim/ground_truth/poses` and the Gazebo transport topics: they will not exist in the competition).

- The mission clock starts with the first motion of the rover (after it has been at rest). Times are **simulation time**.
- Success: *arrive*: the rover stops (below 0.05 m/s) within 1 m of the target for 1.5 s. *orient* (Level 1 milestone "Orient"): the heading
  stays within 10 degrees of the direction to the target for 1.5 s. *collect* (Level 3): the same stopping criterion at each station; a
  station counts once.
- Recorded: targets reached, elapsed simulation time, collisions, overturning, final pose, the rover's track (once per second). The log of
  the simulation terminal shows events as they happen; the result is written to `outputs/mission_results/<mission id>.json`.
- A **collision** is inferred (there is no contact sensor): the wheels drive forward at more than 0.15 m/s but the rover does not move,
  while it drives roughly straight. Overturning (roll or pitch above 60 degrees) ends the mission.
- Arrival is geometric. It shows that the rover reached the target, not which sensor or algorithm brought it there.
- `ros2 service call /mission/restart std_srvs/srv/Trigger` puts the rover back to the start pose and restarts the mission. Stop your
  autonomy implementation first.

## 4. MotionCommand and what the infrastructure does with it

`MotionCommand(linear_mps, angular_radps)`: forward speed (negative = backward) and turn rate (positive = left). `STOP` is a zero command.

Every command passes through three layers before it reaches the wheels. **Speed and acceleration limits are enforced in one place, the rover's drive controller, for every command source**: using this runtime, manual control or your own node gives no advantage or disadvantage.


| Layer | Behaviour |
|---|---|
| **Autonomy runtime** (your process) | non-`MotionCommand` return value or NaN/inf → stop and warning. A command beyond ±0.6 m/s or ±1.2 rad/s is passed on and reported (the drive controller limits it). Exception in `step` → stop, traceback in the log, the runtime keeps running. Missing/stale required sensor → stop. `Ctrl+C` → `on_stop()`, zero command. |
| **Motion command gate** (rover side, node `motion_command_gate`) | no command for 0.5 s (your process died, communication lost) → zero command. Non-finite command → zero. **More than one node publishing `/cmd_vel` → zero** with a warning that names the nodes. Otherwise valid commands are forwarded unchanged. |
| **Drive controller** (rover side, `diff_drive_controller`, `rover_gazebo/config/rover_controllers.yaml`) | **Speed limit ±0.6 m/s, turn-rate limit ±1.2 rad/s, forward-speed changes limited to 0.5 m/s²** (also when stopping, after a timeout and after a gate stop): the light rover tilts on abrupt speed changes and flips on a step to full speed. A stop from 0.6 m/s takes 1.2 s and 0.38 m. The turn rate is not ramped. |

Not provided, on purpose: obstacle avoidance, goal navigation, path planning. Collision avoidance is your task, and the physical
consequences of collisions with crater rims are real.

## 5. Using ROS 2 directly (advanced)

You may skip the runtime and write your own ROS 2 node. Permitted interfaces are those in the table of the
[challenge reference](challenge.md#4-ros-2-interfaces-and-architecture). Rules:

- Subscribe with sensor QoS (`rclpy.qos.qos_profile_sensor_data`, best effort) to `/scan` and `/front_camera/image_raw`.
- Use simulation time: `use_sim_time:=true` (`/clock` is published).
- Command the rover **only** by publishing `geometry_msgs/Twist` on `/cmd_vel`, continuously (at least every 0.5 s), as the **only**
  publisher. Do not publish to `/diff_drive_controller/*` or other controller topics.
- You do not have to ramp your speed changes: the drive controller limits them to 0.5 m/s² for every source. Plan with it: a stop from 0.6 m/s takes 1.2 s and 0.38 m, and the rover keeps moving while it brakes.
- Stop the rover (publish zero) before your node exits.

## 6. Testing your logic without the simulator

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

## 7. Training mode and competition mode

| | Training (this repository) | Competition (later) |
|---|---|---|
| Environment | known training world | previously unknown world |
| Gazebo | GUI allowed | headless |
| RViz | allowed | allowed, authorized robot information only |
| Control | manual control, repeated experiments | autonomous, no manual intervention |
| Ground truth | not part of the interface (do not use Gazebo services or transport topics, `/sim/ground_truth/poses` or `/mission/*` services to read poses) | not available |

Write your implementation against `SensorData` and `MotionCommand` only: then it runs unchanged in both modes.
