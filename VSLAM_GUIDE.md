# Camera navigation (VSLAM + Nav2) – step by step

Goal: the rover starts in the **Starting zone**, you give it a goal, and it drives to the
**Excavation zone**, then to the **Construction zone** (2 cycles), avoiding rocks, using only the
**stereo depth camera** to know where it is.

```
stereo depth camera ─┬─► visual odometry  "how did I move?"  (tracks floor/wall features ~15x/s)
                     ├─► RTAB-Map VSLAM    builds the map, recognises places, removes drift
                     └─► depth points      "where are the obstacles?"
                                   ▼
             Nav2: plans a path to the goal and drives around obstacles ──► wheels
```
Wheel odometry is only a back-up: a 4-wheel skid-steer rover slides sideways when it turns, so the
wheels cannot measure turning well. If the camera briefly loses track, the rover keeps moving on
the wheels and the **VO watchdog** restarts the camera tracking at the current position.

Tested in Gazebo (16-Dec): start → excavation → construction → excavation → construction,
all 4 arrived inside the zone, ≥ 0.74 m from every rock, camera position error 0.6–6.3 cm.

---------------------------------------------------------------------------------------------------
## 1. Install (once)
```bash
sudo apt update
sudo apt install -y ros-jazzy-rtabmap-ros ros-jazzy-image-proc ros-jazzy-stereo-image-proc ros-jazzy-pointcloud-to-laserscan
sudo apt install --only-upgrade -y 'ros-jazzy-*'
```
The last line keeps all ROS packages the same version (RTAB-Map crashes with
`undefined symbol ... diagnostic_updater` if ROS is old). If it says `Unable to connect`, run it again.

## 2. Build (after every code change)
```bash
cd ~/rover_ws && colcon build --symlink-install
```

## 3. Start everything in simulation (Terminal 1)
```bash
pkill -f "gz sim"
source ~/rover_ws/rover_env.sh
ros2 launch rover_navigation sim_nav.launch.py
```
Wait ~25 s. Gazebo and RViz open. In the terminal you should see
`Managed nodes are active` and lines like `Odom: quality=800` (above ~50 is good).

RViz shows: the arena, the rover, the **camera image**, the **VSLAM map** (grey/black, grows as the
rover looks around), the **costmaps** (pink/blue = keep away), the **planned path** (blue line).

## 4. Send the rover to a zone (Terminal 2)
```bash
source ~/rover_ws/rover_env.sh
ros2 run rover_navigation go_to_zone excavation
```
It prints the distance left every 2 s and finally `>>> ARRIVED at excavation`. Then:
```bash
ros2 run rover_navigation go_to_zone construction
```
Repeat both for the 2nd cycle. Other goals: `go_to_zone start`, or any arena point `go_to_zone 5.0 2.5`.

**Or click in RViz:** toolbar **2D Goal Pose** → click on the map where the rover should go and drag
in the direction it should face.

Zone centres are at the top of `src/rover_navigation/rover_navigation/go_to_zone.py`:
start (1.0, 4.0), excavation (7.5, 2.5), construction (1.0, 0.75) – arena metres.

To stop: Ctrl+C in each terminal.

---------------------------------------------------------------------------------------------------
## 4b. Arena map (PGM/YAML), voxel blocks, obstacle avoidance
**The zones never move, but the rocks can.** So the navigation map contains only the **walls**;
every rock is found live by the depth camera. Obstacle layers follow the "indoor depth camera"
mode of https://github.com/Sarvesh-Raj-J/ROS-2-Autonomous-Navigation-Indoor-Outdoor (nav2_3d_params.yaml).

* **Arena map** (default) `src/rover_navigation/maps/arena_walls.pgm + .yaml` = walls only.
  `arena_layout.*` = walls + the rocks of the Gazebo world (only if the rocks are known).
  Both are made from the Gazebo world:
  ```bash
  ros2 run rover_navigation make_arena_map --no-rocks # walls only  (default map)
  ros2 run rover_navigation make_arena_map            # walls + rocks
  ```
* **Zones** are fixed goals in `go_to_zone.py` (start 1.0,4.0 · excavation 7.5,2.5 · construction 1.0,0.75).
* **Global costmap** = walls map + rocks seen by the camera + keep-away zone. Plans with a 0.48 m
  circle around the rover's corners, so it never squeezes through gaps narrower than ~1 m.
* **Obstacles = STVL** (spatio-temporal voxel layer, `ros-jazzy-spatio-temporal-voxel-layer`):
  5 cm 3-D voxel blocks from the depth camera that **fade out** unless the camera keeps seeing
  them (local costmap 10 s, global 40 s: `voxel_decay`). So wrong "ghost" obstacles after a
  moment of bad position disappear by themselves. RViz: **Voxel blocks (depth camera, local)**.
* **Controller** = Regulated Pure Pursuit + velocity smoother, forward only, 0.25 m/s, 0.5 rad/s.
  The reference repo's DWB is available as `FollowPathDWB`, but in testing it passed too close to
  / got stuck on rocks with this 0.66 x 0.68 m rover.
* `go_to_zone` retries a failed goal up to 3 times.
* RTAB-Map's own camera map is on `/vslam_map` (RViz display "VSLAM map", off by default).

**Test worlds**
```bash
ros2 launch rover_navigation sim_nav.launch.py                               # empty arena (no rocks)
ros2 launch rover_navigation sim_nav.launch.py world:=arena_test_rocks.sdf   # + 4 extra rocks on the routes
```

**Test results (16-Dec, Gazebo, walls-only map = rocks unknown to the map)**
* Normal arena, 2 full cycles: all 4 trips arrived inside the zones (1 needed a retry),
  ≥ 0.88 m rover-centre to rock, position error 2–26 cm.
* `arena_test_rocks.sdf` (13 rocks, 4 on the direct routes): before STVL 2-3 of 4 trips failed
  (ghost obstacles blocked routes). **With STVL: all 4 trips arrived, no retries**, closest pass
  0.42 m rover-centre to rock (body edge 0.34 m), position error 9-48 cm.
* Normal arena: tested before STVL (all 4 arrived); not yet re-tested with STVL.

## 4c. Handheld obstacle test with the real ZED 2 (no rover)
```bash
source ~/rover_ws/rover_env.sh
ros2 launch rover_navigation zed_obstacles.launch.py              # voxels fade after 10 s
ros2 launch rover_navigation zed_obstacles.launch.py voxel_decay:=3.0
```
* Hold the ZED **roughly level** (tilt < ~20 deg), any height.
* **Green points** = floor (found by its shape: level, facing up - `obstacles_detection`).
* **Coloured voxel blocks** = obstacles; the pink/blue 2-D map around them = what Nav2 avoids.
* Move an object away or look elsewhere: its blocks fade out. Looking at a bright window (no
  depth) no longer wipes the map.
* Runs the ZED at 15 fps and WITHOUT RTAB-Map mapping: at 30 fps + mapping the laptop was
  overloaded, the camera position arrived up to 1.4 s late and the costmap glitched.

## 4d. AUTONOMOUS MISSION (runs until you press Ctrl+C)
```bash
# terminal 1
source ~/rover_ws/rover_env.sh
ros2 launch rover_navigation sim_nav.launch.py
# terminal 2 (after "Managed nodes are active")
source ~/rover_ws/rover_env.sh
ros2 run rover_navigation mission                     # cycles until you press Ctrl+C
ros2 run rover_navigation mission --ros-args -p dig_time:=8.0 -p dump_time:=8.0 -p run_time:=600.0
```
* One cycle: drive to EXCAVATION -> actuator EXTEND (dig) -> drive to CONSTRUCTION -> actuator
  RETRACT (dump). Repeats for ever.
* **Ctrl+C** in terminal 2: the current drive is cancelled (rover stops), actuator gets "stop",
  summary printed. `run_time` (s) > 0 adds an automatic limit that never starts a cycle that
  cannot be finished.
* Actuator commands: `/actuator/command` (std_msgs/String: extend / retract / stop) - the
  Arduino side is not built yet.
* **Transparent arena walls:** the depth camera sees through them, so the walls come only from
  the walls map, in BOTH costmaps (planning and the close-range collision check).
  `wall_matching:=true` (match the camera to the walls map) is therefore OFF; it is only for
  solid walls (and even then it did worse in testing: 4 cycles vs 5).

Test 16-Dec (Gazebo, normal arena, walls-only map, walls in both costmaps, run_time 600):
**5 cycles** (95-108 s each), rocks >= 0.88 m away, final position error 1.4 cm.
Ctrl+C stop verified in Gazebo: rover driving at 0.25 m/s -> 0.00 m/s, summary printed.
(SIGTERM, e.g. `kill`, stops it the same way.)

## 5. Settings you may want to change
| What | File | Setting |
|---|---|---|
| Driving speed | `src/rover_navigation/config/nav2_params.yaml` | `FollowPath.desired_linear_vel: 0.25` + `velocity_smoother.max_velocity` (m/s) |
| Turning speed | same | `rotate_to_heading_angular_vel: 0.5` + `velocity_smoother.max_velocity` (rad/s) |
| Distance kept from obstacles | same | `inflation_radius` (local 0.8, global 1.0) + global `robot_radius: 0.48` |
| "Arrived" tolerance | `nav2_real.yaml` (real rover) | `xy_goal_tolerance: 0.15` (m) |
| Rover outline | same | `footprint` (both costmaps) – measure the real rover |
| Zone positions | `go_to_zone.py` | `ZONES = {...}` |
| Keep the map between runs | launch with | `new_map:=false` (map is saved in `~/.ros/rover_vslam.db`) |

## 6. Files
| File | What it does |
|---|---|
| `rover_navigation/launch/sim_nav.launch.py` | everything in one command (Gazebo + VSLAM + Nav2 + RViz) |
| `rover_navigation/launch/vslam.launch.py` | camera → visual odometry + RTAB-Map + obstacle points + watchdog |
| `rover_navigation/launch/navigation.launch.py` | Nav2 (planner, controller, recoveries) |
| `rover_navigation/config/nav2_params.yaml` | Nav2 settings |
| `rover_navigation/config/navigate_rover.xml` | Nav2 behaviour without "back up" (camera cannot see behind) |
| `rover_navigation/rover_navigation/go_to_zone.py` | `go_to_zone excavation / construction / start` |
| `rover_navigation/rover_navigation/arena_align.py` | start alignment: look → case 1-5 → turn → check (`tag_align:=true`) |
| `rover_navigation/rover_navigation/tag_pose.py` | finds the ArUco tags in the picture, calculates the rover's position |
| `rover_navigation/rover_navigation/align_view.py` | window with the camera picture during the alignment |
| `rover_navigation/config/start_tags.yaml` | where the 4 tags are, their size |
| `rover_navigation/rover_navigation/vo_watchdog.py` | restarts camera tracking if it gets lost |
| `rover_gazebo/launch/sim.launch.py slam:=true` | simulation in VSLAM mode (used by sim_nav) |

## 7. Troubleshooting
| Problem | Fix |
|---|---|
| `undefined symbol ... diagnostic_updater` / `fastcdr` | step 1, last line (update ROS) |
| `ANOTHER GAZEBO` / rover does not move | `pkill -f "gz sim"` and start again |
| `Odom: quality=0` for a long time | camera sees nothing to track (blank wall, covered lens); the watchdog restarts it after 1 s |
| `go_to_zone`: `no TF map <- world` | the launch in Terminal 1 is not running (or not finished starting) |
| Rover stops and turns on the spot | normal recovery: it clears the map and looks around, then continues |

## 8. Real camera: ZED 2 handheld test (no rover needed)
Camera: **Stereolabs ZED 2** (`lsusb`: `2b03:f780 STEREOLABS ZED 2`), plug it into a **USB 3** port.
Installed (16-Dec): NVIDIA driver 595 (RTX 2050), **ZED SDK 5.6.1** (`/usr/local/zed`), CUDA 12.9,
ZED ROS 2 driver v5.6.1 in its own workspace `~/zed_ws` (loaded by `rover_env.sh`).

```bash
source ~/rover_ws/rover_env.sh
ros2 launch rover_navigation zed_handheld.launch.py
```
The FIRST start takes several minutes (the ZED SDK optimises its AI depth model for the GPU).
Then hold the ZED and walk **slowly** around the room: RViz shows the camera image, the
3-D map in the real colours of the room (`/cloud_map`) and the yellow camera path (`/mapPath`). Walk back to the start: RTAB-Map
recognises the place and snaps the map together.

  ZED node (GPU): colour image + depth + visual-INERTIAL odometry (camera + IMU)  ->  TF odom -> zed_camera_link
  RTAB-Map:       map, place recognition, drift removal                          ->  TF map -> odom

If the GPU stops working after a kernel update (`nvidia-smi` fails):
```bash
sudo apt install -y linux-modules-nvidia-595-open-generic-hwe-24.04 nvidia-driver-595-open
```
then reboot.

## 9. REAL ROVER - step by step

**ONE COMMAND does the whole job** (23-Dec): rover in the **Starting zone centre, facing the
Excavation zone**, floor in front of the camera clear, then
```bash
source ~/rover_ws/rover_env.sh
ros2 launch rover_navigation real_nav.launch.py mission:=true
```
In ONE process, automatically:
1. **camera calibration** - the ZED's tilt + height are measured from the arena floor in front of it
   (`camera_mount`, log: `CAMERA MOUNT READY`) and saved for next time;
2. **mapping starts** (RTAB-Map) - the camera map is built and stored WHILE driving
   (`~/rover_maps/runs/run_<date>_<time>/`), no separate mapping drive;
3. **Nav2 + YOUR points** (24-Dec): when the terminal says `MISSION READY`, set the points in
   RViz, **Navigation 2 panel** (left side):
   1. click **"Waypoint / Nav Through Poses Mode"**
   2. click **"Nav2 Goal"** (top bar), then click on the map = point 1. "Nav2 Goal" again for
      point 2, 3, ... (the clicked points show numbered on the map). Real rover: it stops within
      15 cm of each point and does NOT turn to the arrow's direction (no final spin, 24-Dec).
   3. click **"Start Waypoint Following"** (NOT "Start Nav Through Poses")

   The rover then drives point 1 -> 2 -> ... -> last -> 1 -> 2 -> ... **until Ctrl+C**, straight
   on from each point to the next (no stop). RViz "Mission points" shows the list, the point it
   drives to now in yellow. **"Cancel"** in the panel = rover stops, then set new points the same
   way; new points (steps 1-3 again) replace the old ones at any time. One point only = it drives
   there and waits for new points. The panel's "Num of loops" is not needed (it always repeats).
   Points closer than 0.9 m to the arena walls are moved inwards (the walls are transparent, the
   camera does not see them, and the rover needs room to turn) - the terminal says so.
   One plain "Nav2 Goal" click (NOT in waypoint mode) while the mission runs: the rover goes there
   first, then the mission continues its list.
   `waypoints:=zones` = no clicking: the built-in loop start -> excavation -> construction ->
   excavation -> ... (zone centres from `go_to_zone.py`).
   Paths are **straight lines**; rocks, bricks and pit holes seen by the camera are avoided with
   straight segments and REMEMBERED in the map being stored (the next trips plan around them).
   A point that cannot be reached is retried until it works.
   **The path (blue line) is ONLY on floor the camera has already seen** - the whole arena is
   never mapped first. At the start only the floor in front of the camera is known, so the blue
   line ends at the EDGE of the seen floor; the rover drives along it looking ahead, the camera sees
   more floor, and the line grows (every second) until it reaches the zone. How the edge point is
   chosen: a route to the zone is planned treating unseen floor as "maybe drivable" (walls, rocks,
   pits as they are) and only its part on seen floor is driven - so the rover never heads into a
   dead end it already knows about. In RViz the unseen floor shows as obstacle colour in the
   global costmap; it clears as the camera sees it. `known_only:=false` = old way (plans over
   unseen floor).
   **One click is enough**: an RViz Nav2 Goal on unseen floor is followed all the way - at the end
   of the blue line the rover waits 1 s, the line grows, it drives on (`navigate_rover.xml`).
   **Distance: the camera is the reference.** The encoder distance is compared with the ZED
   camera's while driving straight and corrected live (`wheel_scale`, HARDWARE_GUIDE.md STEP 8),
   so RViz and the real rover agree over the whole 9 m arena.
4. **Ctrl+C** in that terminal: drive cancelled, rover stops, summary printed, everything closes.
Options: `actuator:=true` (dig / dump at the points: dig at point 1, dump at point 2, dig at the
next ...; zones: dig at excavation, dump at construction), `run_time:=600` (stop after 10 min),
`speed:=0.4`, `zone_wait:=10` (stop 10 s at each point; default 0 = drives straight on).
Tested 23-Dec in simulation (rocks + brick world, 15 min, built-in zones, then still with 30 s waits): 3 full cycles
(201 / 230 / 272 s), each zone trip ONE Nav2 goal through floor not seen at the start, 0 failed
goals; 513 planned paths, none touching unseen floor (108 ended at the edge of the seen floor and
grew). Ctrl+C stops it cleanly. Not yet run on the real rover.
Safety nets: goals are kept >= 0.9 m from the arena walls (construction centre y 0.75 ->
0.90, still in the zone); if the rover cannot move (wedged next to a wall / rock, cannot turn) it
reverses 30 cm slowly the way it came (`back_out:=false` = never); no progress for 45 s -> it
turns left / right to look for more floor.
`real_nav.launch.py` starts everything on the rover's laptop: Arduino link (`rover_base`), ZED 2
(its own camera + IMU tracking), RTAB-Map VSLAM, obstacle detection (STVL), Nav2 with the walls
map, arena markers and RViz. Checked 17-Dec with the real ZED: rover centre starts at (0, 0).

**Safety first:** first tests with the WHEELS IN THE AIR. Always be ready to stop:
Ctrl+C in the mission / go_to_zone terminal -> drive cancelled; Ctrl+C in the launch terminal
-> Arduino stops the motors 0.5 s later; battery switch -> everything off.

### Step 1 - Arduino program
Upload `firmware/rover_base/rover_base.ino` (direction settings already the working ones:
`INVERT_LEFT_MOTOR=false, INVERT_RIGHT_MOTOR=false, INVERT_LEFT_ENCODER=false, INVERT_RIGHT_ENCODER=true`).
Then **close the Serial Monitor** (only one program can use the USB port).

### Step 2 - Mount the ZED (tilt + height are measured AUTOMATICALLY)
Fix the ZED firmly, facing forward. Measure with a tape from the ground point under the centre
of the 4 wheels to the camera's bottom screw hole: `cam_x` = forward (m), `cam_y` = left (m,
usually 0). The **tilt and height are measured by the camera itself at every start** of
real_nav (it looks at the floor in front: keep ~2 m in front of the camera clear), log line
`CAMERA MOUNT READY: tilt down .. deg, height .. m`. Saved to `~/rover_maps/camera_mount.yaml`.
If a later start measures something very different (> 8 deg / 10 cm, e.g. a box in front of the
camera), it keeps the saved values and warns. If the camera does NOT see open floor (chairs, a
desk, a wall in front - like the 23-Dec 13:30 lab test) the measurement is refused ("NOT the floor
/ not enough floor in view") and the saved values are used - or, before the first good
measurement, the defaults measured from the real 23-Dec recording: **19.3 deg down, 0.615 m**.
Camera re-mounted on purpose? Re-measure by hand:
```bash
ros2 launch rover_navigation real_nav.launch.py          # terminal 1, wait ~25 s
ros2 run rover_navigation camera_calibrate               # terminal 2 -> answer y to save
```
(`auto_calibrate:=false` skips the measuring; `cam_pitch:=0.30 cam_z:=0.61` forces values.)
**Why (23-Dec):** the stored real maps had almost the whole floor BLACK (= obstacle). Their floor
rose going forward: the ZED points ~19 deg DOWN (measured from the raw depth images: lab floor
19.0-19.8 deg, 0.61 m; sandy ground ~20 deg) while the software thought it was level, so the far
floor looked like a wall. That caused the "calibration issue" (blocked / curved paths, fake
obstacles). The floor-plane measurement (camera_mount at every start, or camera_calibrate by hand)
fixes it. **Maps recorded before 23-Dec are wrong** (old tilt): don't use them with stored_map.

### Step 3 - Start everything (terminal 1), wheels in the air
```bash
source ~/rover_ws/rover_env.sh
ros2 launch rover_navigation real_nav.launch.py      # add cam_x:=0.20 if your camera is not 0.175 m forward
```
Wait ~25 s. You must see: `Connected to Arduino on /dev/ttyACM0`, `Camera successfully opened`,
`Managed nodes are active`. RViz: rover in the Starting zone, camera picture, voxel blocks on
objects in front.

### Step 4 - Wheel direction test (still in the air, terminal 2)
```bash
source ~/rover_ws/rover_env.sh
ros2 run rover_navigation go_to_zone 3.0 4.0       # 2 m straight ahead
```
All 4 wheels must turn FORWARD (the camera sees no movement, so it keeps driving). Ctrl+C after 3 s.

### Step 5 - First drives on the floor
Rover on the floor, 2-3 m free space in front. Repeat Step 4 (`go_to_zone 2.0 4.0` = 1 m ahead):
it should drive ~1 m and stop. Then try a turn: `go_to_zone 2.0 5.0` (diagonal left).

**Goal by mouse (no coordinates):** in RViz click **2D Goal Pose** (top toolbar), then click on the
map where the rover should go, hold the button and drag to set the direction it should face, release.
The rover plans a path (blue line) and drives there. Click again any time for a new goal.
To stop: click **Cancel** in the Nav2 panel, or `Ctrl+C` the launch. (Works in sim and on the real rover.)

**Real-rover driving settings** (only for `real_nav.launch.py`; the simulation keeps its own):
* **Position = wheels + camera fused** (`config/ekf_real.yaml`, robot_localization EKF): encoders give
  forward speed, the ZED gyroscope gives turning speed, the ZED images give movement + heading.
* **Turns = spin on the spot at FULL motor speed** (`config/nav2_real.yaml`): left turn = right wheels
  forward + left wheels backward, right turn = the opposite. If the heading is off by more than 20 deg the
  rover stops and spins. Too fast (overshoots / camera loses track)? lower
  `rotate_to_heading_angular_vel` (2.8 = max) in `config/nav2_real.yaml`, then restart the launch.
* The ZED must be plugged **directly into a USB 3 port** (blue / "SS"), not into a USB hub.

**Camera map - stored automatically.** The coloured voxel blocks fade on purpose (rocks can move).
The camera map RTAB-Map builds is KEPT: RViz "Camera 3-D map (kept, colour)", and every run is stored
in `~/rover_maps/runs/run_<date>_<time>.db` (newest = `~/rover_maps/runs/latest.db`).
```bash
# after a run: Ctrl+C the launch first (RTAB-Map writes its map on exit), then name + export it:
ros2 run rover_navigation save_map arena_run1        # -> ~/rover_maps/arena_run1/ (.db, .ply, .pgm/.yaml)
rtabmap-databaseViewer ~/rover_maps/arena_run1/arena_run1.db     # look at it (3-D view)
# drive again ON a stored map (it keeps growing):
ros2 launch rover_navigation real_nav.launch.py new_map:=false                 # the last run's map
ros2 launch rover_navigation real_nav.launch.py database:=$HOME/rover_maps/arena_run1/arena_run1.db new_map:=false
```
(About 0.5-1 GB per run: delete old ones in `~/rover_maps/runs/` when the disk gets full.)

**THE MAP IS STORED LIVE, WHILE YOU DRIVE** (no extra step)
Every `real_nav.launch.py` run gets its own folder `~/rover_maps/runs/run_<date>_<time>/`:
`run_<..>.db` (RTAB-Map, full map), and - rewritten every 30 s while driving, and on Ctrl+C -
`run_<..>.pgm/.yaml` (2-D map) + `run_<..>_cloud.ply` (coloured 3-D). Switching the laptop off
without Ctrl+C loses at most the last 30 s. In RViz: "Camera 3-D map (kept, colour)".

Drive with the **Nav tool**: RViz **Nav2 Goal** (or 2D Goal Pose) -> click + drag -> the rover
drives there autonomously, avoiding obstacles. Planning uses the arena walls + the live camera
obstacles (fading voxels) + the map being built (live map, default since 23-Dec: obstacles seen
earlier are remembered, and paths stay on floor the camera has seen - see the top of section 9).
`live_map:=false` = walls + fading voxels only (old way).

**Navigate on a stored run later** (rover in the SAME start spot and direction as that run):
```bash
ros2 launch rover_navigation real_nav.launch.py stored_map:=last                      # newest run
ros2 launch rover_navigation real_nav.launch.py stored_map:=~/rover_maps/runs/run_20261222_120226.db
ros2 run rover_navigation save_map arena_map   # optional: copy + name a run -> stored_map:=arena_map
```
RTAB-Map then only LOCALIZES (the stored map is not changed); Nav2 plans on ONE combined map
(`map_combiner` -> `/nav_map`: arena walls + stored camera map, 3 m margin) + live obstacles.
22-Dec simulation test: goals reached while storing live; stored run re-used, goals reached,
stored map unchanged.

**STRAIGHT-LINE PATHS, ONLY ON A STORED (KNOWN) MAP** (23-Dec, optional - the one-command
mission above maps and plans in the same run instead)
```bash
ros2 launch rover_navigation real_nav.launch.py stored_map:=last    # re-use the last run's map
```
Then RViz **Nav2 Goal** / **2D Goal Pose** (click + drag), `move`, `go_to_zone` or `mission`:
* **Straight lines.** The path (blue line) is ONE straight line from the rover to the goal
  (planner `rover_planner/StraightLinePlanner`, used in every mode). The rover spins on the spot to
  face the goal, then drives straight.
* **Obstacle in the way -> straight segments round it**, sharp corners, no curves; the rover drives
  a segment, spins at the corner, drives the next. Replanned every second, so a rock that appears
  later is avoided too. Straight segments keep ~0.75 m from obstacles where there is room
  (`line_cost` in nav2_params.yaml), never closer than the rover's own radius.
* **Only on known floor.** The path may only use floor the camera map has SEEN; floor it never saw
  counts as an obstacle (`known_only:=false` turns this off). With the LIVE map (normal mode, the
  one-command mission) a goal on unseen floor gives a path to the edge of the seen floor that grows
  while driving (top of section 9). With `stored_map:=...` the map does not grow, so a goal on
  unmapped floor is refused: "goal is on an obstacle / too close to one / on floor the map does not
  know"; no route over known floor -> "no way to the goal".
* **Obstacles = rocks, bricks, pit holes**, seen live by the depth camera:
  rocks (obstacles_detection, things sticking up), **bricks lying flat and small rocks** (5-40 cm
  above the floor) and **pit holes / drop-offs** (floor missing, the camera sees below the floor) from
  `pit_detector` -> `/camera/hazards`. Pits and bricks are seen up to ~2.5-3 m ahead. TUNE in
  `vslam.launch.py`: `pit_depth` (0.08 m), `bump_height` (0.05 m, 0 = off). These need a calibrated
  camera.
* Tested 23-Dec in simulation: plans of 1-2 straight segments to the zones; a goal on unmapped floor
  refused; a detour round unmapped floor + a rock on 2 straight segments (0 of 23 plans touched
  unmapped floor); flat brick 6.5 cm seen and avoided, 0 false obstacles; pits tested on simulated
  depth data (1.0 x 0.8 m pit found from 2.9 m, shallow 12 cm and small 0.4 m pits too, no false
  pits with the rover rocking +-3 deg). The REAL rover has not run this yet.

**Mission without the actuator** (default now): `ros2 run rover_navigation mission` only drives the
cycles; dig/dump with `--ros-args -p actuator:=true`.

**MOVE BY DISTANCE: type an axis + metres, press Enter** (distance measured by the camera)
```bash
ros2 run rover_navigation move        # with real_nav.launch.py (or sim_nav) running
move> x 2          # 2 m along X  (X = the direction the rover faced at the start)
move> y -1.5       # 1.5 m along Y (Y = left of the start direction; minus = right)
move> x 2 y 1      # diagonal          move> f 1    # 1 m forward (current heading)
move> t 90         # turn 90 deg left  move> home   # back to the start point
move> where        # position          move> q      # quit      Ctrl+C = stop now
```
Nav2 drives (straight lines, avoids obstacles, knows the walls), then a slow straight "fine
approach" so it stops within a few cm. Targets outside the arena or closer than 0.65 m to a wall are
refused (the rover must be able to spin there); with `stored_map:=` also targets on unmapped floor. 22-Dec simulation (vs Gazebo truth): camera distance within 1-3 cm,
stop 1-7 cm from the target, turns within 2 deg.

**Speed control**
```bash
ros2 launch rover_navigation real_nav.launch.py speed:=0.4 turn_speed:=1.5   # start values
ros2 run rover_navigation set_speed 0.5          # change WHILE driving (m/s)
ros2 run rover_navigation set_speed 0.5 2.0      # + spin-turn speed (rad/s)
ros2 run rover_navigation set_speed              # show the current speeds
```
Limits: driving 0.05-0.74 m/s (0.74 = motors flat out), turning 0.2-2.8 rad/s. Faster = less time
for the camera to see rocks and more blur: go up in small steps.

**Rover position source**: `odom_source:=fused` (default: wheel encoders + ZED gyroscope + ZED
camera images) or `odom_source:=wheel_imu` (wheel encoders + ZED gyroscope only; the camera is then
used for the map, obstacles and RTAB-Map's corrections).

**Keyboard / Nav2 directions swapped** (`i` drives backward AND `j` turns right): set
`invert_drive: true` in `src/rover_hardware/config/rover_base.yaml` (or test first with
`invert_drive:=true` on the launch line). Only one of the two swapped = wiring/firmware, see
HARDWARE_GUIDE.md STEP 3.

**Linear actuator (dig / dump)**: SmartElex 15D on the Arduino (wiring: HARDWARE_GUIDE.md 1g).
With `actuator:=true`, `mission` homes it (fully in, ~52 s) at the start while driving, EXTENDS it
fully at the 1st point / excavation (50 s = dig) and RETRACTS it fully at the next one /
construction (50 s = dump), waiting for the Arduino's position feedback. Ctrl+C stops the wheels
AND the actuator.
**Check it by itself** (24-Dec): `ros2 run rover_navigation actuator extend` / `retract` / `stop`
/ `50%` (no command = where is it). With real_nav or manual_drive running it goes through ROS;
with nothing running it talks to the Arduino over USB itself (close the Serial Monitor first).
Ctrl+C = actuator stops.

### BACKUP - drive by hand + actuator by hand, looking through the camera (separate command)
Nothing of real_nav runs here - only the Arduino link (wheels + actuator), the ZED (picture only,
light for the laptop) and one window with the camera picture:
```bash
source ~/rover_ws/rover_env.sh
ros2 launch rover_navigation manual_drive.launch.py
```
Click into the window, then **HOLD** a key - the rover stops when you let go:
`Up / W` forward, `Down / S` backward, `Left / A` spin left, `Right / D` spin right, two keys
together = curve, `+ / -` = faster / slower (or the two sliders under the picture). It also
stops when you click outside the window; closing the window ends it all.
**Actuator** (25-Dec): **PRESS** once - it then moves by itself, the whole 50 s + 2 s:
`E` = extend (out), `R` = retract (in), `X` = stop the actuator (or the 3 buttons under the
sliders). `Space` / red **STOP ALL** button = wheels AND actuator stop. The picture shows
`ACTUATOR EXTENDING 38 %  12 s of ~52 s` while it moves, `actuator stopped 100 % (fully out)`
after. The Arduino restarts when manual_drive starts, so it shows 0 % at first (a full E / R still
runs to the end). Closing the window or Ctrl+C also stops a moving actuator.
The camera only looks forward - reverse slowly. Options: `speed:=0.4 turn_speed:=1.5`,
`port:=/dev/ttyACM1`, `camera:=false` (keyboard only). Do NOT run it together with real_nav (both
use the Arduino + camera). With real_nav running WITHOUT mission:=true you can open just the
window: `ros2 run rover_navigation drive_camera` (drive by hand, the map is still stored; the
actuator keys work there too - but not while mission:=true runs, the mission moves it itself).

### Speed while it runs
real_nav opens a small **speed window**: 2 sliders (driving m/s, spin-turn rad/s), applied when
you let go of the slider - also during the mission. Same as typing
`ros2 run rover_navigation set_speed 0.4 1.5`. `speed_window:=false` = don't open it;
`speed:=0.4 turn_speed:=1.5` = start values.

### Step 6 - In the arena
1. Rover **anywhere in the Starting zone, facing any way** -> add `tag_align:=true` to the command: it finds
   the wall tags and turns to the Excavation zone first (COMMANDS.md section 1d).
   Without `tag_align`: YOU put it in the **centre, facing the Excavation zone**, floor in front clear.
2. `ros2 launch rover_navigation real_nav.launch.py mission:=true` -> everything (see the top of
   section 9): at `MISSION READY` set your points in RViz (Waypoint mode -> Nav2 Goal clicks ->
   Start Waypoint Following); it loops them until you press **Ctrl+C**.
   (By hand instead: launch without mission:=true, then `ros2 run rover_navigation go_to_zone
   excavation` / `... construction`, or `ros2 run rover_navigation mission`.)

### Not done yet
* Start alignment (tag_align): on the real rover the 27-Dec version often kept spinning (28-Dec logs): it refused
  every pair of tags whose distance was a few cm off, missed near tags, and needed the exact camera tilt. New logic
  28-Dec (cases, COMMANDS.md 1d): direction from the walls, not from tag distances. Tested on the pictures of
  that run and in simulation. Real rover 28-Dec 14:42-14:47: 6 of 6 runs aligned (cases 2, 3, 4, 5; 5-10 s, own
  measurement within 2 deg). Case 1 not yet seen on the rover. There, tags 0-1 hung 1.10 m and 2-3 1.04 m apart
  (start_tags.yaml: 1.15 m) - fine for the direction, position on the map up to ~10 cm off.
* Encoder counts for ONE wheel turn: measure on the real rover (HARDWARE_GUIDE.md STEP 8-0) and
  put it in rover_base.yaml `counts_per_wheel_rev`. wheel_scale (camera vs encoders) is tested
  only with made-up test data (15 % over-count -> corrected to 0.870); real rover 27-Dec: 1.044, over 4.2 m only.
* 24-Dec "reaches the point, then starts to spin": the camera maps of the 24-Dec runs showed the
  spins OVERSHOOTING (once ~450 deg). Fixed: real rover arrives within 0.30 m (0.15 m since 27-Dec) at any heading (no
  final spin), the turn command may drop fast (max_angular_accel 15, smoother brake 15 rad/s^2,
  config/nav2_real.yaml) and the Arduino's wheel speed controller no longer winds up (pidStep in
  rover_base.ino - UPLOAD IT AGAIN). Model test: overshoot per stop ~36 -> ~15 deg. Not yet tried
  on the rover; if it still overshoots: lower the spin speed in the speed window (e.g. 1.5).
* Linear actuator: works with `firmware/actuator_test/actuator_test.ino` (24-Dec: DIR pin 42, LOW =
  extend, 50 s, PWM 230). rover_base.ino now uses exactly that (it had DIR on pin 24 - why it did not
  move). Upload rover_base.ino again, then check with `ros2 run rover_navigation actuator extend`.
  Tested on the laptop with the real rover_base.ino code on a fake Arduino, not yet on the rover.
* Real rover: camera_calibrate, straight-line known-floor paths, pit / brick detection and `move`
  are tested in simulation only.
* YOUR points from RViz (24-Dec): tested with a stand-in Nav2 (order, loop, Cancel, new list,
  1 point, plain Nav2 Goal in between, Ctrl+C) and in simulation with the real Nav2 (2 points, 9
  rounds ~55 s each, a plain Nav2 Goal in between handled; 3 drives retried once after the known
  simulation-only "Transform data too old" during a spin). Not yet on the real rover.
