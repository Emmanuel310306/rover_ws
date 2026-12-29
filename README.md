# Excavation Rover – ROS 2 Jazzy + Gazebo Harmonic

Autonomous excavation rover: placed **anywhere in the Starting zone, facing any way**, it finds itself with
the **ArUco tags on the walls**, turns to face the Excavation zone ([how](#start-alignment-with-aruco-tags)) and
repeats **dig point → actuator EXTEND (dig) → P4 → berm → actuator RETRACT (dump) → P4 → NEXT dig point**
(a new point next to the last one every trip) until the operator stops it (Ctrl+C after the 10-minute run).
One command: `ros2 launch rover_navigation real_nav.launch.py tag_align:=true mission:=dig`
([COMMANDS.md 1e](COMMANDS.md)).
Localization and obstacle avoidance use a **stereo depth camera (Stereolabs ZED 2)**:
camera VSLAM (RTAB-Map) + Nav2, rocks detected live as decaying 3-D voxels (STVL),
transparent arena walls taken from a fixed walls map.

## New to the project? -> [TEAM COURSE: from "what is ROS?" to SLAM + Nav2 + the depth camera](tutorial/README.md)

## New laptop? -> [INSTALL.md](INSTALL.md)  ·  all commands -> [COMMANDS.md](COMMANDS.md)  ·  every library + version -> [LIBRARIES.md](LIBRARIES.md)
ONE command (Ubuntu 24.04) downloads this project into `~/rover_ws` and installs everything (ROS 2 Jazzy,
Nav2, RTAB-Map, NVIDIA/CUDA, ZED SDK + wrapper, Arduino IDE, this rover's calibration):
```bash
bash <(wget -qO- https://raw.githubusercontent.com/Emmanuel310306/rover_ws/main/install.sh)
```
Package lists it uses: `requirements/apt-system.txt`, `requirements/apt-ros.txt`.

## ALL run commands -> [COMMANDS.md](COMMANDS.md)
The main commands (each SEPARATE, one at a time; every new terminal first `source ~/rover_ws/rover_env.sh`):
```bash
ros2 launch rover_navigation real_nav.launch.py tag_align:=true mission:=dig   # FULL AUTOMATIC RUN: align, dig -> berm -> dig ...
ros2 launch rover_navigation real_nav.launch.py mission:=true   # navigation: loops YOUR points clicked in RViz
#   + tag_align:=true  = COMPETITION START: find the wall tags, face the Excavation zone, then navigate
ros2 run rover_navigation actuator extend                       # actuator OUT by itself (~52 s)
ros2 run rover_navigation actuator retract                      # actuator IN by itself (~52 s)
ros2 launch rover_navigation manual_drive.launch.py             # drive by hand (camera picture) + actuator E / R / X
```

## Start alignment with ArUco tags
The judges may put the rover anywhere in the Starting zone, facing any way. With `tag_align:=true` it finds
out by itself where it stands and turns to face the Excavation zone **before** navigation starts:
```bash
source ~/rover_ws/rover_env.sh
```
```bash
ros2 launch rover_navigation real_nav.launch.py mission:=true tag_align:=true
```
**The rover turns on the spot by itself about 10-20 s after this command - keep 1 m away.**

| the camera sees | so the rover faces | what it does |
|---|---|---|
| **CASE 1** no tag | unknown | turns **right 90 deg**, looks again (after a full circle 45 deg further, to look in between) |
| **CASE 2** only tag 1 (or 2) | near the end (side) wall | turns **right up to 45 deg** to see 0 + 1 (2 + 3) |
| only tag 0 (or 3) | near the end (side) wall | turns **left up to 45 deg** to see 0 + 1 (2 + 3) |
| **CASE 3** tags 0 + 1 | the BACK (end wall) | turns **about 180 deg** |
| **CASE 4** tags 0 + 2 | the CORNER | turns **about 135 deg right**; if needed it looks at 2 + 3 on the way (more exact) |
| **CASE 5** tags 2 + 3 | the SIDE wall | turns **about 90 deg right** |
| 3 or 4 tags | - | like case 3 / 5 |
| one tag, the other one covered | - | uses the one tag (about +-4 deg) |
| no tag in 3 full circles | - | stops: `ALIGN FAILED`, navigation does not start |

Then it checks the turn with gyro, camera and wheel encoders, prints **`ARENA ALIGNED`**, and mapping +
navigation (+ mission) start. It takes about 10-25 s.

A window "START ALIGNMENT - camera" shows the live picture with a green frame around every tag it sees.

**Where the 4 tags go** (seen from above; DICT_4X4_50, black square 160 mm, centre 0.35 m above the floor, upright):
```
   side wall (9 m)
   +---[2]-----------[3]-------- ...        corner -> tag 2: 0.25 m    corner -> tag 3: 1.40 m
   |
  [0]                                       corner -> tag 0: 0.25 m    corner -> tag 1: 1.40 m
   |      STARTING ZONE
   |        2 m x 2 m         ----> Excavation zone
  [1]
   |
 end wall (5 m)
```
Print them for practice: [tags/start_tags_A4.pdf](tags/start_tags_A4.pdf) at **100 %** (the black square must measure
160 mm). Other places or size: `src/rover_navigation/config/start_tags.yaml`. More: [COMMANDS.md](COMMANDS.md) section 1d.

**Tested so far:** new logic of 28-Dec (the one of 27-Dec needed exact tag distances and often kept spinning in the
lab): checked on the rover's own lab pictures, in several hundred simulated starts (tags a few cm off and crooked:
usually within 1-2 deg, at worst about 4 deg) and in Gazebo.
**Real rover, 28-Dec-2026: 6 of 6 runs aligned** (cases 2, 3, 4 and 5), 5-10 s each, final heading within 2 deg by the
rover's own measurement. Case 1 (no tag in view at the start) did not come up in these runs.

## Real rover - everyday commands
```bash
source ~/rover_ws/rover_env.sh
ros2 launch rover_navigation real_nav.launch.py mission:=true      # ONE COMMAND: calibrate camera, map live, loop
#   at "MISSION READY": RViz Navigation 2 panel -> "Waypoint / Nav Through Poses Mode" -> "Nav2 Goal" clicks
#   -> "Start Waypoint Following": loops YOUR points 1 -> 2 -> ... -> 1 (straight lines, avoids rocks/bricks/pits), Ctrl+C stops
#   waypoints:=zones = no clicking: start -> excavation -> construction -> excavation -> ...
#   paths ONLY on floor the camera has seen: the blue line ends at the edge of the seen floor and grows while driving
#   + a SPEED WINDOW (2 sliders: driving / turning speed, changed live, also during the mission)
ros2 launch rover_navigation manual_drive.launch.py               # BACKUP: camera picture + keyboard driving (hold arrows/WASD), nothing else
#   + actuator by hand: E = extend, R = retract, X = stop actuator (or the buttons), Space = STOP ALL
ros2 launch rover_navigation real_nav.launch.py                    # rover only; map is stored live in ~/rover_maps/runs/
#   RViz "Nav2 Goal": click + drag -> the rover drives there autonomously
ros2 launch rover_navigation real_nav.launch.py stored_map:=last   # STRAIGHT-LINE paths, only on the stored (known) map
ros2 run rover_navigation camera_calibrate                         # by hand (real_nav also measures it at every start)
ros2 run rover_navigation move                                     # type 'x 2' / 'y -1' / 't 90' -> drives that far
ros2 run rover_navigation set_speed 0.3 1.5                        # speed m/s, spin rad/s (while running)
ros2 run rover_navigation mission                                  # the mission (your RViz points; -p waypoints:=zones = zone loop)
ros2 run rover_navigation save_map my_map                          # name + export a stored run
ros2 run rover_navigation actuator extend                         # actuator by itself: extend | retract | stop | 50%
python3 ~/rover_ws/firmware/wheel_test.py                          # motor/encoder direction test (no ROS)
```
Details: [VSLAM_GUIDE.md](VSLAM_GUIDE.md) section 9, wiring: [HARDWARE_GUIDE.md](HARDWARE_GUIDE.md).

## Quick start (simulation)
```bash
cd ~/rover_ws && colcon build --symlink-install
source ~/rover_ws/rover_env.sh
ros2 launch rover_navigation sim_nav.launch.py          # Gazebo + VSLAM + Nav2 + RViz
ros2 launch rover_navigation sim_nav.launch.py mission:=true   # same + the mission (your RViz points, or waypoints:=zones)
ros2 launch rover_navigation sim_nav.launch.py tag_align:=true x:=0.8 y:=3.7 yaw:=2.5   # start anywhere: tag alignment
# 2nd terminal (source rover_env.sh first):
ros2 run rover_navigation mission                       # autonomous cycles, Ctrl+C stops the rover
ros2 run rover_navigation go_to_zone excavation         # or one goal by hand
```
Full step-by-step guides: **[VSLAM_GUIDE.md](VSLAM_GUIDE.md)** (camera navigation, mission, ZED 2)
and **[HARDWARE_GUIDE.md](HARDWARE_GUIDE.md)** (Arduino Mega, BTS7960 drivers, encoders, digital twin).

## Packages
| package | what |
|---|---|
| `rover_description` | URDF/xacro of the SolidWorks model, meshes, ros2_control (4 wheels), stereo/RGB-D camera, controller configs |
| `rover_gazebo` | Arena world from `world.STL` (+ test world with extra rocks), textures, `sim.launch.py`, arena markers |
| `rover_encoders` | `encoder_sim`, `encoder_monitor` (counts → rpm / distance / RViz text), `encoder_check` |
| `rover_hardware` | `rover_base` (laptop ↔ Arduino Mega serial bridge, odometry), digital twin (`twin.launch.py`), `odom_check` |
| `rover_navigation` | VSLAM (`vslam.launch.py`), Nav2 (`navigation.launch.py`, `nav2_params.yaml`), `sim_nav.launch.py`, `real_nav.launch.py`, `mission`, `go_to_zone`, `move`, `drive_camera` + `manual_drive.launch.py` (camera + keyboard backup), `speed_window`, `camera_calibrate`, `camera_mount` (auto tilt/height at start), `pit_detector` (pits + flat bricks), `map_combiner` (known-floor planning map), `wheel_scale` (encoder distance corrected by the camera), `vo_watchdog`, `make_arena_map`, `arena_align` + `tag_pose` + `align_view` (start alignment with ArUco tags), arena maps, ZED 2 handheld tests |
| `rover_planner` | Nav2 planner plugin `StraightLinePlanner`: one straight line to the goal, straight segments around obstacles, only on seen floor (path to the edge of the seen floor while the goal is not seen yet) (C++) |
| `firmware/` | Arduino Mega sketches: `rover_base.ino` (ROS bridge, wheel PID, actuator) and test sketches (`actuator_test.ino` ...) |
| `calibration/` | this rover's camera mount, wheel distance correction + ZED 2 factory calibration (install.sh puts them in place) |
| `tags/` | the 4 start tags to print (A4 PDF) |

Not in this repository: the ZED ROS 2 driver (`install.sh` builds `stereolabs/zed-ros2-wrapper` in `~/zed_ws`:
v5.6.1 with ZED SDK 5.6 on RTX cards, 5.0.0 with ZED SDK 5.0 on GTX 10xx cards - the code works with both).

## Arena frame (= Gazebo world frame)
Origin = inner arena corner at the Construction Zone, x along 9 m, y along 5 m, floor z = 0.

| zone | x [m] | y [m] | centre |
|---|---|---|---|
| Starting | 0 – 2 | 3 – 5 | **(1.0, 4.0)** ← rover spawns here, facing +x (real rover with `tag_align:=true`: anywhere, any way) |
| Construction | 0 – 2 | 0 – 1.5 | (1.0, 0.75) |
| Obstacle | 2 – 6 | 0 – 5 | |
| Excavation | 6 – 9 | 0 – 5 | (7.5, 2.5) |

## Manual driving (Step 1)
```bash
cd ~/rover_ws && colcon build --symlink-install
source ~/rover_ws/rover_env.sh          # every new terminal
ros2 launch rover_gazebo sim.launch.py  # Gazebo + RViz, rover at Starting-zone centre
```
Drive the motors (2nd terminal, after `source ~/rover_ws/rover_env.sh`):
```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  -p stamped:=true -r cmd_vel:=/diff_drive_controller/cmd_vel
```
Encoder values: text above the front wheels in RViz, or
```bash
ros2 topic echo /encoders/left/ticks
ros2 run rqt_plot rqt_plot /encoders/left/rpm/data /encoders/right/rpm/data
```

## Encoder topics (same on simulation and real robot)
| topic | type | meaning |
|---|---|---|
| `/encoders/{left,right}/ticks` | `std_msgs/Int64` | cumulative signed counts, + = forward |
| `/encoders/{left,right}/rpm` | `std_msgs/Float64` | wheel (gearbox output) rpm |
| `/encoders/{left,right}/distance` | `std_msgs/Float64` | metres travelled |
| `/encoders/markers` | `MarkerArray` | RViz text |

Counts per wheel revolution = `counts_per_motor_rev` × `gear_ratio` = 48 × 52.1 = 2500.8
(edit `rover_encoders/config/encoders.yaml` after measuring the real encoder).

## Step 2 – Stereo camera + checking
Stereo camera: `rover_description/urdf/rover.stereo_camera.xacro` (baseline 6 cm, 640x480, HFOV 1.2 rad, 15 Hz,
mounted 0.562 m above ground). Topics: `/stereo/{left,right}/image_raw`, `/stereo/{left,right}/camera_info`,
frames `camera_{left,right}_optical_frame`.

Simulation-only ground truth: `/ground_truth/odom` (green arrows in RViz).

Automatic encoder test (drives 1 m straight, compares encoders vs odometry vs Gazebo truth):
```bash
ros2 run rover_encoders encoder_check --ros-args -p use_sim_time:=true
ros2 run rover_encoders encoder_check --ros-args -p use_sim_time:=true -p distance:=-0.5   # reverse
```
