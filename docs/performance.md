# Performance, system requirements and visuals

This page has two clearly separated parts: **measured** results (one computer, listed below) and **estimated** requirements (derived
from those measurements, **not tested** on other hardware).

## Part 1 - Measured

### Tested configuration

| | |
|---|---|
| Computer | laptop: Intel Core i7-13700H (14 cores, 20 threads), 9.7 GB RAM available to WSL2, NVIDIA GeForce RTX 4050 Laptop GPU (6 GB, driver 591.55) |
| System | Windows 11 Education with WSL2 (kernel 6.18.33.2-microsoft-standard-WSL2), Docker 29.8.2 |
| Image | `ghcr.io/turnwald/thirover-gz-jazzy-gui` digest `sha256:1d773ef0589ce0cac431bddb8b1a6e11bbceeef385e904927d0cb67d318c3a1e` (ROS 2 Jazzy, Gazebo Sim 8.7.0) |
| Software version | v0.3.0 (this release) |
| "GPU" | WSL2 GPU acceleration (D3D12), used automatically by the scripts |
| "software" | forced Mesa software rendering: `docker rm -f thirover_gz_jazzy_gui && THIROVER_GZ_SOFTWARE_GL=1 ./scripts/start_gazebo_container.sh` |
| "4 CPUs" | the container limited with `docker update --cpus 4`. **A proxy, not a 4-core computer**: clock speed, cache and memory bandwidth of the real machine are those of this laptop |
| Measurement | fresh container per run; 25 s warm-up, then 30 s with an idle rover; startup = launch until the first `/scan` message; RAM and CPU are those of the whole container (Gazebo, bridges, RViz, Gazebo GUI if enabled) |

Real-time factor (RTF) 1.0 = the simulation runs as fast as the clock. In **simulation** time the LiDAR always delivers 10 Hz and the camera
8 Hz; your code runs on simulation time, so a slow RTF changes how long you wait, not what your algorithm sees.

**The machine was not idle** (the host ran other programs, load average 4-17), and some single runs were visibly disturbed by it: the
first full-machine software-rendering runs gave RTF 0.33 and 0.27, their repeats 0.79 and 0.66. Therefore every row shows the **range of all
runs (n = number of runs)**. Treat differences below about ±0.1 RTF as noise.

### Startup configurations on the full machine (20 threads)

| Configuration | n | RTF | Container CPU [% of one core] | Container RAM [MiB] |
|---|---|---|---|---|
| **GPU, headless Gazebo + RViz (default)** | 3 | 0.84 - 0.90 | 438 - 549 | 811 - 830 |
| GPU, Gazebo GUI + RViz (`--gui true`, everything enabled) | 3 | 0.86 - 0.87 | 682 - 709 | 1176 - 1198 |
| GPU, headless, no RViz (`--rviz false`) | 1 | 0.91 | 370 | 688 |
| software rendering, headless Gazebo + RViz | 2 | 0.33 - 0.79 (disturbed by host load) | 567 - 790 | 1211 - 1226 |
| software rendering, Gazebo GUI + RViz | 2 | 0.27 - 0.66 (disturbed by host load) | 983 - 1122 | 1984 - 1989 |

With a fast GPU on a fast machine the Gazebo window costs no speed but about 0.35 GB more RAM and about 2 cores more CPU time than the default.
Startup (launch to first `/scan`) took 10 - 20 s in these runs (one disturbed run 32 - 45 s).

### Smaller machines: container limited to 4 CPUs (a proxy)

| Configuration (4 CPUs) | n | RTF | Container RAM [MiB] |
|---|---|---|---|
| GPU, headless, no RViz | 2 | 0.90 | 661 - 684 |
| GPU, headless Gazebo + RViz (default) | 2 | 0.63 - 0.86 | 812 - 813 |
| GPU, Gazebo GUI + RViz | 1 | 0.53 | 1156 |
| software rendering, headless, no RViz | 2 | 0.65 - 0.69 | 1040 - 1042 |
| **software rendering, headless Gazebo + RViz** | 3 | 0.23 - 0.44 | 1210 - 1211 |
| software rendering, Gazebo GUI + RViz | 2 | 0.15 - 0.28 | 1982 - 1983 |

RViz at its old default of 30 FPS cost far more than at the shipped 10 FPS (measured before this release on 4 CPUs with a GPU: RTF 0.19 versus
0.69; with software rendering 0.15 versus 0.22). 10 FPS loses nothing: the sensors update at 8 - 10 Hz.
Earlier runs with 2 CPUs (GPU, headless): RTF 0.22; (software, headless): 0.16.

### Recommendations (from the measurements above only)

- The default start (`./scripts/run_training_simulation.sh`) is **headless Gazebo + RViz**: the front camera, LiDAR and rover are in RViz, and
  it needs about 30 % less memory and CPU than also opening the Gazebo window. Use `--gui true` when you want to see the whole scene.
- Without a GPU, prefer `--rviz false` (RTF 0.65 - 0.69 with 4 CPUs) when you only need the rover to run, and open RViz only to look.
- A slow simulation is still correct: use simulation time (the framework does) and never measure time with the wall clock.

## Part 2 - Estimated requirements (NOT measured on this hardware)

These are engineering estimates extrapolated from Part 1. They have **not** been verified on any machine other than the one above.

| Item | Estimate | Basis |
|---|---|---|
| Disk | about 7 GB | image 6.5 GB (measured) plus workspace |
| RAM available to Docker / WSL2 | 8 GB recommended, 4 GB probably workable for the default start | the container used 0.7 - 2.0 GB in every mode (measured); the rest is the operating system, Docker and your own editor and tools |
| CPU, with a GPU, default start | 4 modern cores should reach RTF of 0.6 or better | 4-CPU proxy: 0.63 - 0.86 |
| CPU, no GPU, headless + RViz | 8 or more cores for RTF near 0.8; 4 cores give RTF around 0.2 - 0.4 | full-machine run 0.79 used about 5.7 cores; 4-CPU proxy 0.23 - 0.44 |
| CPU, no GPU, headless without RViz | 4 cores: RTF around 0.65 | 4-CPU proxy |
| GPU | any with working Docker/WSLg acceleration; not required | not tested with other GPUs |

Not tested at all: native Linux, macOS, Windows without WSL2, AMD or Intel GPUs, Apple silicon (the image is amd64 only), Wayland/X11 setups
other than WSLg, machines with less than 9.7 GB RAM, real laptops with 2 - 8 cores (only the container CPU limit above), several simulations at once.

## Graphics profiles

Terrain, collision geometry, physics, rover and sensor configuration are identical in every mode: they are the standardized, validated
configuration and have **no** graphics-dependent variants. A separate "lightweight" profile was investigated (earlier measurements, software
rendering with the Gazebo GUI) and **not added**, because it does not pay off:

| Experiment (software rendering) | RTF | RAM [MiB] |
|---|---|---|
| Gazebo GUI (no RViz), shipped world | 0.72 | 2409 |
| no shadows | 0.69 | 2333 |
| no sky dome | 0.58 | 1509 |
| no shadows, no sky dome | 0.77 | 1348 |

Shadows cost no measurable speed. The sky dome cost RAM, not speed: its 8192 x 4096 texture decodes to about 170 MiB per rendering context.
The texture is now 4096 x 2048 (still more than the camera's 5 pixels/degree and a 1080p window's 21 pixels/degree can use), which saves
220 - 520 MiB without a profile switch. The odometry relay does not use time any more (38 % -> 3 % of a core) and the motion command gate no
longer subscribes to `/joint_states` (42 % -> 27 %).

## Visual environment

![Gazebo overview](images/gazebo_overview.jpg)
![Rover and terrain](images/gazebo_rover_view.jpg)

Gazebo window (`--gui true`) and RViz (default layout: displays at the top left, the front camera at 480 x 360 pixels below them):

![Gazebo GUI](images/gazebo_gui_window.jpg)
![RViz](images/rviz_window.jpg)

What the rover's camera sees (320 x 240, the picture RViz shows in the *Front Camera* panel):

![Front camera: crater rim](images/front_camera_crater_rim.jpg) ![Front camera: rocks](images/front_camera_rocks.jpg)

Present: a recognizable lunar surface with 20 craters, rocks and boulders in a walled field, a directional "sun" with shadows, a starfield
sky, a rover model with wheels and legs. Known limitations (unchanged in this release because the terrain geometry is validated and a
visual change must not cost performance): the regolith is a uniform grey without surface texture, there is no Earth in the sky, crater rims
show the faceting of the 0.19 m terrain mesh, the rover model is simple, and scientific stations and treasures are not yet visually
distinguishable. These are planned for a later visual iteration.
