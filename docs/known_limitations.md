# Known limitations (v0.4.0) and ideas for future iterations

What does not work as well as it should, stated as measured. None of these blocks the training missions 1 - 4; mission 5 is affected by the first item.

## 1. Level 3: interaction with the stations

- **The plinth is invisible to the LiDAR.** The station's 0.6 m wide plinth is below the LiDAR scan plane (0.19 m above the ground); the LiDAR sees only the 0.45 m cube above it. A rover that
  stops at a LiDAR range of 0.4 m therefore stands against the plinth, and **turning in place with a corner against the plinth does not free it**. In the private reference runs this jam
  ended 2 of 5 Level 3 trials: the rover stayed in place for about 700 s. Participants have to back away first (training guide, section 6).
- **No reliable reference for Level 3.** With sensor information only, the reference explorer completed all three stations in 1 of 3 trials (829 s of 900 s); a map-assisted variant (station
  positions known, no planner) reached 2/3 and 1/3 stations. Level 3 is therefore shown to be solvable and the stations reachable (placement test), but not shown to be solvable
  reliably within 900 s.
- **Station detection is classical-vision only by design** (colour, ArUco ids 11 - 14). Markers are read reliably at 1.5 - 4 m (77 - 100 %), poorly below 1 m and beyond 5 m
  (training guide, section 6).
- Ideas: a shorter plinth or a plinth marked in the LiDAR plane, a documented "docking" helper for participants, a Level 3 map with a longer time limit.

## 2. Software-rendering performance

- With the GPU, v0.4.0 runs at the same speed as v0.3.0 (real-time factor 0.89 on the test machine). **With software rendering it is about 10 - 15 % slower** (RTF 0.64 - 0.66 against 0.76 - 0.77
  on four cores); the cause was not investigated (the regolith texture and lighting are the candidates). Measured on one machine only: [performance](performance.md).
- Docker's `--cpus` quota is a poor proxy for a small computer with software rendering (RTF 0.15 - 0.24 instead of 0.64 - 0.77 with four cores by affinity).
- Ideas: profile the software renderer (texture size, shadows), a lower-resolution regolith texture for machines without a GPU, measurements on real 4-core laptops.

## 3. The Earth is not visible in the front camera

The Earth is part of the 50 m sky dome and shows in the Gazebo window. The front camera's far clipping distance is 10 m (a standardized sensor property), so it does not render the dome.
Raising the clip distance would show the Earth but changes a standardized sensor and renders the whole field: an open decision, not made in this release.

## 4. LiDAR: what "invalid" means

`LidarScan.valid` is true for finite ranges within 0.1 - 8.0 m. Everything else is **one class**: `inf` (nothing within 8 m), `nan` (invalid), and any value below 0.1 m. Consequences for participants:

- `nearest(...)` returns `None` both for "nothing there" and for "something closer than 0.1 m or an invalid measurement". A program that drives while `nearest()` is `None` (as the example
  `drive_while_clear` does) assumes the first. Closer than 0.1 m should not occur while a stop distance of about 1 m is respected, but it is not distinguishable.
- The raw array keeps `inf` and `nan` apart, so a program can tell "no return" from "invalid" if it looks at `ranges_m` itself.
- Idea: separate masks (`no_return`, `too_close`, `invalid`) in `LidarScan`, and a tested statement of what the simulator emits below the minimum range.

## 5. Smaller items

- **Collisions are inferred** from wheel odometry versus true speed (a soft contact can be missed); a contact sensor needs a rover model change.
- **Orphaned program after a hard kill**: `q`, `Ctrl+C` and closing the terminal stop the program inside the container; `kill -9` of the script does not (cleanup command in [troubleshooting](troubleshooting.md)).
- **Mission restart** uses the `gz` command because `ros_gz_bridge` does not bridge `set_pose`; the `restart_pose` parameter of the mission node is a hook for the project's own validation.
- The training missions are published; competition scenarios, hidden placements and scoring do not exist yet (next phase).
