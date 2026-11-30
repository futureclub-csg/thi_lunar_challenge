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
| Software version | v0.4.0 (unreleased); Part 1 compares it with v0.3.0 in the section "Phase 3 versus v0.3.0" below. The older tables were measured with v0.3.0 |
| "GPU" | WSL2 GPU acceleration (D3D12), used automatically by the scripts |
| "software" | forced Mesa software rendering: `docker rm -f thirover_gz_jazzy_gui && THIROVER_GZ_SOFTWARE_GL=1 ./scripts/start_gazebo_container.sh` |
| "4 CPUs" | the container limited with `docker update --cpus 4` (a time quota). **A proxy, not a 4-core computer**; with software rendering it is pessimistic (see below) |
| "4 cores (affinity)" | the container restricted to four cores with `docker update --cpuset-cpus 0-3`: closer to a 4-core computer, but clock speed, cache and memory bandwidth are those of this laptop |
| Measurement | fresh container per run; 25 s warm-up, then 30 s with an idle rover; startup = launch until the first `/scan` message; RAM and CPU are those of the whole container (Gazebo, bridges, RViz, Gazebo GUI if enabled) |

Real-time factor (RTF) 1.0 = the simulation runs as fast as the clock. In **simulation** time the LiDAR always delivers 10 Hz and the camera
8 Hz; your code runs on simulation time, so a slow RTF changes how long you wait, not what your algorithm sees.

**The machine was not idle** (the host ran other programs, load average 4-17), and some single runs were visibly disturbed by it: the
first full-machine software-rendering runs gave RTF 0.33 and 0.27, their repeats 0.79 and 0.66. Therefore every row shows the **range of all
runs (n = number of runs)**. Treat differences below about ±0.1 RTF as noise.

## Phase 3 versus v0.3.0

Same computer, same image, same measurement; v0.3.0 and v0.4.0 runs alternate so that both see the same host load (load average 2.4 - 6). A mission adds
the stations, the beacon and the evaluator (mission 5 = three stations; "free" = the empty field, as in v0.3.0). n = number of runs; RTF = real-time factor.

| Configuration | v0.3.0 | v0.4.0 free field | v0.4.0 with mission 5 |
|---|---|---|---|
| GPU, headless, no RViz | 2: RTF 0.89, CPU 295 - 297 %, RAM 687 MiB | 2: RTF 0.89, CPU 264 - 276 %, RAM 686 - 710 MiB | - |
| **GPU, headless Gazebo + RViz (default)** | 2: RTF 0.89, CPU 418 - 423 %, RAM 789 - 812 MiB | 2: RTF 0.89, CPU 381 - 419 %, RAM 812 - 836 MiB | 2: RTF 0.89, CPU 429 - 453 %, RAM 933 - 934 MiB |
| GPU, Gazebo GUI + RViz | 1: RTF 0.87, CPU 659 %, RAM 1205 MiB | 1: RTF 0.87, CPU 627 %, RAM 1271 MiB | - |
| software, headless, no RViz | 1: RTF 0.82, CPU 398 %, RAM 1042 MiB | 1: RTF 0.75, CPU 509 %, RAM 1051 MiB | - |
| software, headless Gazebo + RViz | 1: RTF 0.80, CPU 534 %, RAM 1212 MiB | 1: RTF 0.71, CPU 663 %, RAM 1224 MiB | 1: RTF 0.72, CPU 662 %, RAM 1345 MiB |
| GPU, default, 4-CPU quota | 1: RTF 0.72, RAM 810 MiB | 1: RTF 0.72, RAM 835 MiB | - |
| software, default, 4 cores (affinity) | 2: RTF 0.76 - 0.77, RAM 1208 - 1210 MiB | 2: RTF 0.64 - 0.66, RAM 1220 - 1223 MiB | - |
| software, default, 4-CPU quota | 1: RTF 0.15, RAM 1208 MiB | 1: RTF 0.24, RAM 1219 MiB | - |

In every configuration the LiDAR delivered 10 Hz and the camera 8 Hz in simulation time (wall-time rates = RTF x 10 and x 8: 8.9 and 7.1 Hz at RTF 0.89), and the
start (launch to first `/scan`) took 10 - 15 s. Results:

- **With a GPU nothing measurable changed**: same RTF (0.89), RAM +25 MiB (free field) or +120 MiB (mission 5: stations and mission node), CPU within the run-to-run spread.
- **With software rendering v0.4.0 is about 10 - 15 % slower** (RTF 0.64 - 0.66 against 0.76 - 0.77 with four cores): the cause was not investigated (the new regolith texture and lighting are the
  candidates). It stays usable and was not optimised further.
- **The very low software-rendering numbers of v0.3.0's 4-CPU proxy were a measurement artefact, not the speed of a 4-core computer**: `--cpus 4` is a CPU *time quota*, and
  the software renderer starts one thread per core of the host (20 here), which the quota throttles. Restricting the container to four *cores* (affinity)
  gives RTF 0.64 - 0.77 for the same configuration instead of 0.15 - 0.24. Setting the renderer's thread count to 4 changed nothing (RTF 0.66, one run), so no option for it is provided.
- The public repository grew from 11.7 MB to 12.4 MB (+0.7 MB, of which models and textures +0.45 MB: regolith texture, four station models, a sky texture that now includes the Earth);
  the Docker image is unchanged (same digest, 6.5 GB). Production code: 2087 -> 3184 lines (new package `rover_mission` 589 lines, examples and interface +270), tests 579 -> 1153 lines.

### Startup configurations on the full machine (20 threads; v0.3.0 measurements)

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
- Without a GPU, the default start is usable on four cores of this laptop's speed (RTF about 0.65); `--rviz false` saves further CPU when you only need the rover to run (open RViz only to look).
- A slow simulation is still correct: use simulation time (the framework does) and never measure time with the wall clock.

## Part 2 - Estimated requirements (NOT measured on this hardware)

These are engineering estimates extrapolated from Part 1. They have **not** been verified on any machine other than the one above.

| Item | Estimate | Basis |
|---|---|---|
| Disk | about 7 GB | image 6.5 GB (measured) plus workspace |
| RAM available to Docker / WSL2 | 8 GB recommended, 4 GB probably workable for the default start | the container used 0.7 - 2.0 GB in every mode (measured); the rest is the operating system, Docker and your own editor and tools |
| CPU, with a GPU, default start | 4 modern cores should reach RTF of 0.6 or better | 4-CPU proxy: 0.63 - 0.86 |
| CPU, no GPU, headless + RViz | 4 cores of this laptop's speed: RTF about 0.65 (v0.4.0); the quota proxy's 0.2 - 0.4 is too pessimistic. Slower cores will be slower | 4-core affinity run 0.64 - 0.66; the full machine used about 5.5 - 6.6 cores for RTF 0.7 |
| CPU, no GPU, headless without RViz | 4 cores: RTF around 0.65 or better | 4-CPU proxy 0.65 - 0.69 (v0.3.0) |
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

![The training field](images/overview.jpg)
![A science station](images/station.jpg)

Gazebo window (`--gui true`) and RViz (default layout: displays at the top left, the front camera at 480 x 360 pixels below them):

![Gazebo GUI](images/gazebo_gui_window.jpg)
![RViz](images/rviz_window.jpg)

What the rover's camera sees (320 x 240, the picture RViz shows in the *Front Camera* panel):

![Front camera: crater rim](images/front_camera_crater_rim.jpg) ![Front camera: a station](images/front_camera_station.jpg)

The Earth in the sky of the Gazebo window (it is part of the 50 m sky dome, which the rover's 10 m camera does not render):

![Earth](images/earth.jpg)

Present: a lunar surface with a regolith texture, 20 craters, rocks and boulders in a walled field, a low directional sun (42 degrees) with shadows, a starfield
sky with the Earth, science stations (colour, ArUco marker, mast), a rover model with wheels and legs. Known limitations: crater rims show the faceting of the
0.19 m terrain mesh, the rover model is simple, the Earth is not visible in the rover's camera (its clipping distance of 10 m is standardized and shorter than the
sky dome), and the texture repeats every 3 m (visible only when looking for it).
