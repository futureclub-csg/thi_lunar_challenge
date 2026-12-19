# THI Lunar Rover Challenge

![The training field: craters, rocks, and two science stations](docs/images/overview.jpg)

Drive a standardized lunar rover to scientific stations on a cratered field, **with your own robotics algorithms**. A containerized
**ROS 2 Jazzy + Gazebo Sim** simulation provides the rover, its LiDAR, camera and a directional beacon, a control loop with safety,
and five training missions. You write the algorithm in **one Python file**.

## Quick start

You need **Docker**, **Git** and **Linux** or **WSL2** (Windows 11: the windows need WSLg). ROS 2, Gazebo and RViz are inside the image
(about 7 GB on disk; the first start downloads it and builds the workspace, a few minutes, once). A GPU is optional.

```bash
git clone https://github.com/THI-Robotics-Lab/thi_lunar_challenge.git && cd thi_lunar_challenge
./scripts/run_training_simulation.sh            # terminal 1: the empty training field; Gazebo without window + RViz
```

`Ctrl+C` in this terminal stops everything. Open a **second terminal** in the same directory for the next steps. Start a training
mission instead with `./scripts/run_training_simulation.sh --mission 2` (`--list-missions` shows all five); add `--gui true` to also open the Gazebo window.

**RViz** opens with the simulation: the large panel on the left is the **front camera**, exactly the picture your code receives; the 3D view
shows the rover and the **LiDAR scan** (red points, green rays). Closed it by accident: `./scripts/run_rviz.sh`.

![RViz: front camera, LiDAR and rover](docs/images/rviz_window.jpg)

## Drive by hand

```bash
./scripts/run_manual_control.sh          # arrow keys drive, space stops, q quits (training only)
```

Run **either** manual control **or** an autonomy program, not both: with two command sources the rover stops and a warning names them.

## Your first program

The file you edit:

```text
ros2_ws/src/rover_autonomy/rover_autonomy/autonomy_implementation.py       class AutonomyImplementation, method step(self, sensors)
```

The runtime calls `step(sensors)` 20 times per second with the newest sensor data and sends the `MotionCommand` you return. As delivered, `step` returns
`STOP`: the rover stays still. Add `import math` at the top of the file and replace the whole `step` method (including its marked sections) by:

```python
    def step(self, sensors: SensorData) -> MotionCommand:
        ahead = sensors.lidar.nearest(-math.radians(20), math.radians(20))      # (range in m, bearing in rad) of the closest return ahead, or None
        if ahead is not None and ahead[0] < 1.2:                                # something within 1.2 m: stop
            return STOP
        return MotionCommand(linear_mps=0.3, angular_radps=0.0)                 # otherwise drive forward at 0.3 m/s
```

Save, and run it in the second terminal (the simulation keeps running):

```bash
./scripts/run_autonomy.sh                # Ctrl+C stops it and the rover brakes
```

The rover drives forward and stops in front of the first obstacle. Change a number, save, press `Ctrl+C`, run again: no rebuild. (The same program is the
example `drive_while_clear`.) Other things `step` can read: `sensors.camera.rgb` (the picture, 240 × 320 × 3, add `"camera"` to `required_sensors`),
`sensors.odometry` and, in missions, `sensors.beacon.bearing_rad` (direction to the target: 0 = ahead, > 0 = left, `None` = no direction).

More ways to run: `./scripts/run_autonomy.sh --example lidar_report` (an example that prints what the LiDAR sees; all examples in the
[examples list](docs/challenge.md#3-examples)) and `./scripts/run_autonomy.sh --implementation my_algo.py` (your own file in this repository). Test your logic
without a simulator with `./scripts/run_tests.sh`.

## If something goes wrong

| Problem | Try |
|---|---|
| Strange start errors | `docker rm -f thirover_gz_jazzy_gui`, then start again |
| "N publishers on /cmd_vel … stopping" | run manual control **or** autonomy, not both; a stray program: `./scripts/exec_in_gazebo_container.sh --user pkill -f '[a]utonomy_runtime\|[m]anual_control'` |
| The rover does not move with `run_autonomy.sh` | the delivered file returns `STOP` until you edit it; try `--example drive_while_clear` |
| Windows show `[WARN: COPY MODE]` (WSL2) | a WSL problem of your computer, not of this project: close all windows, `wsl --shutdown` in Windows PowerShell, start again |
| No window, or a very slow simulation | `--rviz false`; do not use `--gui true`; see [troubleshooting](docs/troubleshooting.md) and [performance](docs/performance.md) |

## Documentation

| | |
|---|---|
| [The challenge and the missions](docs/challenge.md) | the task, the five training missions, all examples, the ROS 2 topics and architecture, every script with its ROS 2 equivalent |
| [Training guide](docs/training_guide.md) | how to practise: the physics your algorithm must respect, advice per level, running and checking missions |
| [Autonomy interface](docs/autonomy_interface.md) | every value of `SensorData` and `MotionCommand`: units, frames, rates, invalid data, limits, safety, testing |
| [Troubleshooting](docs/troubleshooting.md) | symptoms and fixes |
| [Performance](docs/performance.md) · [Known limitations](docs/known_limitations.md) · [Assets](docs/assets.md) · [Changelog](CHANGELOG.md) | measurements and requirements · what does not work well yet · provenance of the assets · changes between versions |

Container image: `ghcr.io/turnwald/thirover-gz-jazzy-gui` (the validated version is in the changelog).
