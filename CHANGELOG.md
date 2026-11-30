# Changelog

## v0.4.0 (2026-11-30)

Training missions: a lunar environment with stations, a beacon and five training missions.

**Participants**
- **Five training missions** (`./scripts/run_training_simulation.sh --mission <id or number>`, `--list-missions`): Level 1 beacon navigation (orientation, direct
  navigation, obstacle avoidance), Level 2 visual target acquisition, Level 3 treasure hunt. Practical guide: `docs/training_guide.md`.
- **Beacon**: the direction to the target in the rover frame (`sensors.beacon.bearing_rad`: 0 = ahead, positive = left, `None` = intentionally no direction;
  ROS topic `/beacon/direction`), the Level 1 arrival indication (`sensors.target_reached`, `/target/arrived`) and camera calibration
  (`sensors.camera_calibration`). `"beacon"` is a valid entry of `required_sensors`; a beacon without direction does not block your implementation.
- **New example** `drive_while_clear` (drive while the LiDAR shows a free path, stop otherwise) and a two-minute first program in the README. The examples were
  rewritten as learning material.
- **No orphaned programs**: ending `run_autonomy.sh` or `run_manual_control.sh` with `q`, `Ctrl+C` or by closing the terminal now also stops the program
  inside the container (`exec_in_gazebo_container.sh` signals it on SIGHUP/SIGTERM); previously a closed terminal left it running and the motion command gate
  then reported several command sources.
- **Science stations**: coloured plinth, ArUco marker (ids 11 to 14) on all four sides, mast and lamp; solid objects that the LiDAR sees.
- **Evaluation** (training): the mission clock starts with the rover's first motion, times are simulation time; success is a stop within 1 m of the target
  (or, for the orientation mission, a heading within 10 degrees); collisions (inferred from wheel odometry and ground truth), overturning and the track are
  recorded in `outputs/mission_results/<mission>.json`; `ros2 service call /mission/restart std_srvs/srv/Trigger` restarts a mission.
- **Examples** reworked as teaching material (one capability each, explicit units, comments): `lidar_report`, `camera_report`, `drive_forward_and_stop`
  (now: 3 s straight ahead), new `rotate_and_stop` (odometry closes the loop), `beacon_report`, new `marker_report` (ArUco detection).
- **README** shortened to what the repository is, the quick start, manual control, RViz and the first program; the challenge, missions, examples, ROS 2 interfaces and every
  script with its equivalent ROS 2 command moved to `docs/challenge.md`.
- **Environment**: regolith texture, a lower sun (42 degrees) with visible relief, the Earth in the sky of the Gazebo window, stations. Terrain geometry, collision
  geometry, rover, LiDAR and camera are unchanged (the geometry hash is pinned by a test). The Earth is not visible in the rover's camera (clipping distance 10 m).
- **Fix**: the controllers could stay inactive after a slow start (the activation now waits for the first LiDAR scan).
- **WSL2**: the start scripts explain the `[WARN: COPY MODE]` window label (a WSLg shared-memory problem of the computer, not of this project) and how to fix it
  (`scripts/check_wslg.sh`).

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
