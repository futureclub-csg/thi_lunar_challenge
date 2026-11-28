# Changelog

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
