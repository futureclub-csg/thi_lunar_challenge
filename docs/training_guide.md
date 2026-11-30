# Training guide

How to practise for the challenge: start a mission, look at what the rover sees, write your algorithm, run it, and check the result.
Reference for every value: [autonomy interface](autonomy_interface.md). Problems: [troubleshooting](troubleshooting.md).

## 1. The missions

Five training missions on the known training field. They get harder; the infrastructure only provides sensors, the beacon and the
evaluation: **sensing, orienting, navigating and avoiding are your algorithm's job**.

| # | `--mission` | Level | What you practise | Time limit |
|---|---|---|---|---|
| 1 | `l1_orientation` | 1 | **Sense, Orient**: read the beacon and turn the rover to face the target | 60 s |
| 2 | `l1_direct` | 1 | **Navigate**: drive to the target and stop next to it; the straight line is free | 180 s |
| 3 | `l1_obstacle` | 1 | **Avoid**: a crater lies between you and the target | 300 s |
| 4 | `l2_visual` | 2 | **Visual acquisition**: the beacon switches off 3 m from the target; find it with the camera | 300 s |
| 5 | `l3_treasure` | 3 | **Treasure hunt**: no beacon; find and reach all three stations | 900 s |

The four milestones of Level 1 are *Sense* (read LiDAR and beacon), *Orient* (mission 1), *Navigate* (mission 2) and *Avoid* (mission 3).
All times are simulation time. A mission is **deterministic**: same start pose, same stations. Your algorithm should work from other start
poses and headings too (use `ros2 service call /mission/restart std_srvs/srv/Trigger` and change your start yourself in your tests).

The stations: a coloured plinth, a cube with a black-and-white ArUco marker on all four sides, a thin mast with a lamp. Each station has its own
accent colour (orange, magenta, cyan, lime) and marker id (11, 12, 13, 14; dictionary `DICT_4X4_50`). They are solid objects: the LiDAR sees
them, and the rover cannot drive through them.

## 2. Start a mission and look around

```bash
./scripts/run_training_simulation.sh --mission 2        # terminal 1: Gazebo (no window) + RViz
```

RViz shows the rover model, the LiDAR scan (red points, green rays) and, large on the left, the **front camera** image: that is exactly the
picture your code receives. Add `--gui true` to see the whole scene in the Gazebo window (more CPU and memory).

Inspect the beacon from a second terminal:

```bash
./scripts/exec_in_gazebo_container.sh --user bash -lc 'source /workspace/thirover/ros2_ws/install/setup.bash; ros2 topic echo /beacon/direction'
./scripts/run_autonomy.sh --example beacon_report       # the same through the autonomy interface, once per second
```

Other examples: `lidar_report`, `camera_report`, `marker_report` (ArUco markers in the camera image), `drive_forward_and_stop`, `drive_while_clear`, `rotate_and_stop`. They only
read sensors, issue a fixed motion or stop in front of an obstacle: none of them navigates to a target.

## 3. Your algorithm

Edit one file: `ros2_ws/src/rover_autonomy/rover_autonomy/autonomy_implementation.py`. As delivered, `step` returns `STOP`: the rover stays put.

```python
class AutonomyImplementation(AutonomyBase):
    required_sensors = ("lidar", "beacon")          # step() runs only while these are fresh

    def step(self, sensors):
        bearing = sensors.beacon.bearing_rad        # radians, 0 = target straight ahead, > 0 = target to the left; None = no direction
        scan = sensors.lidar                        # ranges and angles, see the interface reference
        ...                                         # decide
        return MotionCommand(linear_mps=..., angular_radps=...)
```

Run it in a second terminal while the mission runs: `./scripts/run_autonomy.sh` (stop with `Ctrl+C`; saved changes need no rebuild).
Put larger programs in your own modules and select them with `--implementation my_algorithm.py`.

**Test without the simulator first**: `step` is an ordinary method. Feed it synthetic `SensorData` (see the interface reference, section 6) and run
the framework's tests with `./scripts/run_tests.sh`.

## 4. Facts that your algorithm has to respect

These come from the simulated rover, which is the same in every mission and in the competition.

| Fact | Consequence |
|---|---|
| Speed limit 0.6 m/s, turn-rate limit 1.2 rad/s. Forward speed changes by at most 0.5 m/s² | A stop from 0.6 m/s takes 1.2 s and 0.4 m. Look ahead: obstacles at 1 m are already close |
| **Turning in place has a dead zone**: commands below about 0.6 rad/s hardly move the rover (a command of 0.5 rad/s gave 0.13 rad/s, 1.0 gave 0.7) | A proportional controller alone cannot fine-tune the heading while standing. While driving, small turn rates work (about 70 % of the command) |
| Crater rims are ridges about 0.35 m high. The LiDAR scan plane is 0.19 m above the ground: it sees the *crest* of a rim, not the slope beside it, which reaches about 0.3 m further out | Keep **at least 0.5 m** from the nearest rim return. Driving along a rim flank tips the light rover over |
| The rover does not avoid anything by itself; driving into a rim at speed or turning hard on a slope can flip it | Overturning ends the mission |
| LiDAR: 181 rays, 180° in front, 0.1 to 8 m, 10 Hz. Camera: 320 x 240, 60° field of view, 8 Hz, sees up to **10 m** | A station beyond 10 m is not in the image. The beacon is the only long-range cue |
| Wheel odometry drifts, especially while turning | Do not integrate it over minutes |
| Everything runs on simulation time | A slow computer changes how long you wait, not what your algorithm sees |

## 5. Level 1: beacon navigation

The beacon gives the direction to the target as `bearing_rad` (0 = ahead, positive = left). It gives no distance, and the target is a solid
object: the LiDAR sees it at the end of your approach. `sensors.target_reached` becomes `True` within 1 m of the target. **A mission is
completed when the rover is stopped next to the target** (below 0.05 m/s for 1.5 s), not when you touch the arrival flag.

1. **Sense** (`--mission 2`, `./scripts/run_autonomy.sh --example beacon_report`): print the bearing and the nearest LiDAR return in front. Drive the rover
   by hand (`./scripts/run_manual_control.sh`, training only) and watch the bearing change when you turn.
2. **Orient** (`--mission 1`): turn the rover until it faces the target (heading within 10° for 1.5 s). The rover starts facing away.
   Think about: which way is shorter, the dead zone of turning in place, when to stop turning.
3. **Navigate** (`--mission 2`): after orienting, drive to the target and stop. Think about: speed versus braking distance, what the LiDAR
   sees in front when the target is close (that is the target itself), and how to use `target_reached`.
4. **Avoid** (`--mission 3`): the direct line crosses a crater rim. Think about: how to find free directions in the scan, how to keep the
   0.5 m rim clearance, and how not to lose the target direction while going around.

## 6. Level 2: visual target acquisition

The beacon guides you until the rover is within 3 m of the target, then it switches off **for good** (it does not return if you leave the
region; there is no arrival flag). Inside the region the camera is your only way to find the target.

- The camera is tilted slightly down and sees 60°. When the beacon switches off the target may not be in the image: you may have to look around.
- Stations are easy to find by **colour** (saturated accent colour against grey regolith and black sky, visible from far) and easy to identify
  by their **ArUco marker** (OpenCV read it in 77-100 % of the tested views between 1.5 m and 4 m, 100 % at 3 m; closer than 1.5 m part of the cube leaves
  the picture, beyond 5 m it is only 15-20 pixels wide and often missed; the example `marker_report` shows what the detector returns).
- `sensors.camera_calibration` gives the focal length and principal point: with them an image column becomes a bearing angle.
- The target is a solid object. Plan the final approach slowly. **The plinth under the cube is 0.6 m wide but below the LiDAR scan plane**: the LiDAR sees
  only the 0.45 m cube, so stop at a LiDAR range of about 0.4 m (about 1 m from the station centre); closer and the rover touches the plinth. Next to a
  station, **back away before you turn**: turning in place with a corner against the plinth does not free the rover.

## 7. Level 3: treasure hunt

No beacon. Three stations of different colours and marker ids are spread over the 24 m x 24 m field; each counts once, however often you pass it.

- The field is walled and cratered; the stations stand on open ground. Systematic coverage beats wandering: think about how often you turn on
  the spot to look around (a full turn takes about 8 s at 0.8 rad/s), how far you drive between looks, and which headings you have already tried.
- Remember what you have found: the marker id identifies a station when it is readable.
- 900 s is long enough for several passes over the field, but a rover that stalls at a rim for a minute will not finish.

## 8. Run, check, repeat

- The simulation terminal prints mission events (`target_reached`, `collision`, `overturned`, `timeout`) and the result with the elapsed
  simulation time. The result file: `outputs/mission_results/<mission id>.json` (outcome, time, targets reached, collisions, final pose, the
  rover's track once per second).
- Restart the same mission without restarting the simulation: stop your algorithm, then
  `./scripts/exec_in_gazebo_container.sh --user bash -lc 'source /workspace/thirover/ros2_ws/install/setup.bash; ros2 service call /mission/restart std_srvs/srv/Trigger'`.
- A *collision* is inferred from the rover's state (wheels driving, rover not moving); it is counted for you, not for scoring (scoring is not
  defined yet).
- Arrival is checked from the rover's position: it does not tell which sensor your algorithm used.

## 9. Training and competition

The training missions are published; the competition missions are not. The competition runs Gazebo without GUI on an unknown world, with the
same rover and sensors and **no ground truth**: your code must work from `SensorData` alone. Do not read Gazebo topics or services,
`/sim/ground_truth/poses` or the mission services from your algorithm: they exist only for the training environment.
