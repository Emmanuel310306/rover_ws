# Excavation Rover – ROS 2 Jazzy + Gazebo Harmonic

Autonomous excavation rover: starts in the Starting zone (always facing the Excavation zone) and
repeats **Excavation zone → actuator EXTEND (dig) → Construction zone → actuator RETRACT (dump)**
until the operator stops it (Ctrl+C after the 10-minute run).
Localization and obstacle avoidance use a **stereo depth camera (Stereolabs ZED 2)**:
camera VSLAM (RTAB-Map) + Nav2, rocks detected live as decaying 3-D voxels (STVL),
transparent arena walls taken from a fixed walls map.

## New laptop? -> [INSTALL.md](INSTALL.md)  ·  all commands -> [COMMANDS.md](COMMANDS.md)  ·  every library + version -> [LIBRARIES.md](LIBRARIES.md)
One script installs everything (ROS 2 Jazzy, Nav2, RTAB-Map, NVIDIA/CUDA, ZED SDK + wrapper, Arduino IDE).
Package lists it uses: `requirements/apt-system.txt`, `requirements/apt-ros.txt`.
```bash
git clone https://github.com/Emmanuel310306/rover_ws.git ~/rover_ws && cd ~/rover_ws && ./install.sh
```

## ALL run commands -> [COMMANDS.md](COMMANDS.md)
The 4 main commands (each SEPARATE, one at a time; every new terminal first `source ~/rover_ws/rover_env.sh`):
```bash
ros2 launch rover_navigation real_nav.launch.py mission:=true   # navigation: loops YOUR points clicked in RViz
ros2 run rover_navigation actuator extend                       # actuator OUT by itself (~52 s)
ros2 run rover_navigation actuator retract                      # actuator IN by itself (~52 s)
ros2 launch rover_navigation manual_drive.launch.py             # drive by hand (camera picture) + actuator E / R / X
```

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
| `rover_navigation` | VSLAM (`vslam.launch.py`), Nav2 (`navigation.launch.py`, `nav2_params.yaml`), `sim_nav.launch.py`, `real_nav.launch.py`, `mission`, `go_to_zone`, `move`, `drive_camera` + `manual_drive.launch.py` (camera + keyboard backup), `speed_window`, `camera_calibrate`, `camera_mount` (auto tilt/height at start), `pit_detector` (pits + flat bricks), `map_combiner` (known-floor planning map), `wheel_scale` (encoder distance corrected by the camera), `vo_watchdog`, `make_arena_map`, arena maps, ZED 2 handheld tests |
| `rover_planner` | Nav2 planner plugin `StraightLinePlanner`: one straight line to the goal, straight segments around obstacles, only on seen floor (path to the edge of the seen floor while the goal is not seen yet) (C++) |
| `firmware/` | Arduino Mega sketches: `rover_base.ino` (ROS bridge, wheel PID, actuator) and test sketches (`actuator_test.ino` ...) |
| `calibration/` | this rover's camera mount + ZED 2 factory calibration (install.sh puts them in place) |

Not in this repository: the ZED ROS 2 driver (build `stereolabs/zed-ros2-wrapper` v5.6.1 in `~/zed_ws`,
needs the ZED SDK 5.6.1 + CUDA).

## Arena frame (= Gazebo world frame)
Origin = inner arena corner at the Construction Zone, x along 9 m, y along 5 m, floor z = 0.

| zone | x [m] | y [m] | centre |
|---|---|---|---|
| Starting | 0 – 2 | 3 – 5 | **(1.0, 4.0)** ← rover spawns here, facing +x |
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
