# Changelog

## v0.3.0 (2026-11-29)

Autonomy framework, professional naming, one enforcement point for motion limits, lighter default training start.

**Participants**
- New autonomy framework (`ros2_ws/src/rover_autonomy`): edit **one file**, `rover_autonomy/autonomy_implementation.py`. The runtime
  handles ROS 2, sensor conversion (LiDAR with angles and valid-range mask, RGB camera image, odometry), the 20 Hz control loop,
  command checks and safety stops. The delivered implementation is safe: the rover stays stationary. Three small examples read the
  LiDAR, read the camera and generate motion commands.
- Safety: the rover brakes smoothly when your process ends or crashes, when required sensor data is missing or stale, on invalid
  commands and on exceptions in your code. A new motion command gate stops the rover when two nodes publish `/cmd_vel`.
- New scripts: `run_training_simulation.sh`, `run_manual_control.sh`, `run_autonomy.sh`, `run_rviz.sh`, `run_tests.sh`. **Renamed:**
  `run_competition_luna_participant.sh` -> `run_training_simulation.sh`, `run_gazebo_rover_remote_control.sh` -> `run_manual_control.sh`,
  `run_autonomy_controller.sh` -> `run_autonomy.sh`.
- Removed: the example obstacle-avoidance controller (the starting implementation no longer contains navigation behaviour).
- Documentation: `docs/autonomy_interface.md` (units, frames, rates, invalid data, limits), `docs/troubleshooting.md`, `docs/performance.md`.

**Names** (ROS interfaces and topics unchanged): rover model `student_rover` -> `lunar_rover`; world `competition_luna_scene_02` ->
`luna_training_scene_02`; node `cmd_vel_relay` -> `motion_command_gate`; node `rover_remote_control` -> `manual_control` (now publishes
`/cmd_vel`); `autonomy_controller` -> `autonomy_runtime`.

**Motion limits (one enforcement point).** Speed (0.6 m/s, 1.2 rad/s) and forward acceleration (0.5 m/s²) limits are now enforced by the rover's
drive controller (`rover_gazebo/config/rover_controllers.yaml`) for **every** command source: the autonomy runtime, manual control and your own
node publishing `/cmd_vel` behave identically, and bypassing the runtime gives no advantage. The runtime no longer clamps or ramps; it reports
commands beyond the limits. The motion command gate commands zero velocity (timeout, invalid command, two publishers) and the controller brakes
smoothly. Stopping behaviour is unchanged: 0.38 m from 0.6 m/s. Fixed: the runtime could raise `Logger severity cannot be changed between calls`
when it reported different kinds of problems.

**Default training start.** `./scripts/run_training_simulation.sh` now starts **headless Gazebo and RViz** (no Gazebo window), the lightest
configuration; `--gui true` opens the Gazebo window as well. RViz refreshes at 10 FPS and its default layout shows the front camera at
480 x 360 pixels (it was a small strip). The sky texture is 4096 x 2048 (saves 220-520 MiB RAM); the odometry relay and the gate use much less CPU.
`docs/performance.md` lists measured performance and, separately, estimated requirements.

Terrain, rover geometry, LiDAR and camera configuration are unchanged from v0.2.0. Package versions: 0.3.0.

## v0.2.0 (2026-11-28)

Simulation recovery: crater rims can be detected reliably by the rover's existing LiDAR.

**Terrain**
- Crater rims are now at least 0.35 m high above the surrounding terrain (previously 0.14-0.34 m, and almost absent for the smallest craters).
  The same mesh is used for visuals and collisions. Crater positions and sizes, rocks, walls, rover, LiDAR and topics are unchanged.
- Validated with a reference stopping controller (0.6 m/s): every crater is detected at 1.7 m or more before the rim, the rover stops before
  the rim in all valid test approaches, and no approach flips the rover.

**Students**
- WSL2: the second terminal (remote control / autonomy) no longer fails with "missing required mounts".
- Keyboard remote control: arrow keys now work.
- Autonomy example: camera topics now match the bridged names (`/front_camera/image_raw`, `/front_camera/camera_info`).
- New `./scripts/run_autonomy_controller.sh`. Scene 02 is the default world and the only supported one; the broken scene 01 and basic
  worlds were removed. The launch file finds the world meshes itself; no manual `GZ_SIM_RESOURCE_PATH` is needed.
- GPU is used when available; otherwise software rendering is selected automatically.

**Validated with** container image `ghcr.io/turnwald/thirover-gz-jazzy-gui@sha256:1d773ef0589ce0cac431bddb8b1a6e11bbceeef385e904927d0cb67d318c3a1e`
(ROS 2 Jazzy, Gazebo Sim 8.7.0). The scripts still pull the tag `latest`; the image is unchanged in this release.

## v0.1.0 (untagged)

Initial public release (20 June 2026) and student start-up fixes (June-July 2026).
