# Libraries and software needed to run the whole project

Everything below is installed by **one command** on a fresh Ubuntu 24.04 laptop (see [INSTALL.md](INSTALL.md)):
```bash
git clone https://github.com/Emmanuel310306/rover_ws.git ~/rover_ws && cd ~/rover_ws && ./install.sh
```
The package lists the installer uses are plain text files you can read and edit:
[`requirements/apt-system.txt`](requirements/apt-system.txt) and
[`requirements/apt-ros.txt`](requirements/apt-ros.txt).

Versions are the ones on the original (working) laptop, 22-Dec-2026. Newer patch versions from the
same ROS 2 Jazzy / Ubuntu 24.04 repositories work too.

## 1. Computer
| What | Version on the working laptop | Needed for |
|---|---|---|
| Ubuntu | **24.04 LTS** (64-bit), kernel 7.0.0-44 | everything (ROS 2 Jazzy runs only on 24.04) |
| Python | 3.12.3 (Ubuntu's own) | all rover programs |
| NVIDIA GPU | RTX 2050 (original laptop); GTX 10xx works too (see below) | ZED 2 depth + tracking |
| USB 3 port | - | ZED 2 camera (must NOT be on a USB 2 hub) |

## 2. ROS 2 and robot packages (apt, ROS 2 repository)
| Package | Version | Used for |
|---|---|---|
| ros-jazzy-desktop | 0.11.0 | ROS 2 Jazzy, RViz 2 (rviz2 14.1.24) |
| ros-dev-tools, python3-colcon-common-extensions, python3-rosdep | 1.0.1 / 0.3.0 / 0.27.0 | building (`colcon build`) |
| ros-jazzy-ros-gz | 1.0.25 | Gazebo Harmonic simulation + ROS bridge (gz-harmonic 1.0.0) |
| ros-jazzy-gz-ros2-control | 1.2.20 | wheels in Gazebo |
| ros-jazzy-ros2-control / ros2-controllers | 4.50.0 / 4.43.1 | diff_drive_controller (simulation) |
| ros-jazzy-xacro, robot-state-publisher, joint-state-publisher-gui, sdformat-urdf | 2.1.1 / 3.3.4 / 2.4.3 / 1.0.2 | rover 3-D model |
| ros-jazzy-navigation2, nav2-bringup | **1.3.14** | Nav2: path planning, Regulated Pure Pursuit, map_server, Nav2 RViz tools |
| ros-jazzy-spatio-temporal-voxel-layer | 2.5.5 | STVL: obstacle voxels from the depth camera (fade out) |
| ros-jazzy-robot-localization | 3.8.4 | EKF: wheel encoders + ZED gyroscope + ZED camera |
| ros-jazzy-rtabmap-ros (rtabmap core) | 0.23.13 (0.23.14) | camera map (VSLAM), `rtabmap-export`, `rtabmap-databaseViewer` |
| ros-jazzy-image-proc, stereo-image-proc | 5.0.13 | image tools |
| ros-jazzy-pointcloud-to-laserscan | 2.0.2 | optional wall matching |
| ros-jazzy-zed-msgs, zed-description | 5.6.0 / 0.2.0 | ZED 2 messages + camera model |
| ros-jazzy-teleop-twist-keyboard | 2.4.1 | keyboard driving |

## 3. System / Python packages (apt, Ubuntu)
| Package | Version | Used for |
|---|---|---|
| python3-serial | 3.5 | USB link to the Arduino (`rover_base`, `firmware/wheel_test.py`) |
| python3-yaml | 6.0.1 | launch files, configs |
| python3-numpy | 1.26.4 | `live_map_saver`, `map_combiner` |
| python3-tk | 3.12.3 (Tk 8.6) | `drive_camera`, `speed_window` windows |
| python3-opencv | 4.6.0 | `drive_camera` picture, `pit_detector` / calibration tools, ArUco start tags |
| python3-pil | 10.2.0 | map image tools |
| zstd | 1.5.5 | unpacks the ZED SDK installer |
| libfuse2t64 | 2.9.9 | runs the Arduino IDE AppImage |
| git, curl, wget, build-essential | - | download + build |

No `pip install` is needed: every Python module comes from apt.

## 4. GPU + camera (ZED 2) - only for the real camera
| What | Version | How it is installed |
|---|---|---|
| NVIDIA driver | **595 open** (595.112.07) | `ubuntu-drivers install nvidia:595-open` (+ reboot) |
| CUDA toolkit | **12.9** (cuda-toolkit-12, 12.9.2) | NVIDIA apt repo (cuda-keyring) |
| ZED SDK | **5.6.1**, CUDA 12.8 build, TensorRT 10.9 | `ZED_SDK_Ubuntu24_cuda12.8_tensorrt10.9_v5.6.1.zstd.run` from https://download.stereolabs.com/zedsdk/5.6/cu12/ubuntu24, run with `-- silent skip_python skip_drivers` |
| ZED ROS 2 wrapper | **v5.6.1** | `git clone --branch v5.6.1 https://github.com/stereolabs/zed-ros2-wrapper` into `~/zed_ws/src`, `colcon build --symlink-install --cmake-args=-DCMAKE_BUILD_TYPE=Release` |

**GTX 10xx laptops** (e.g. GTX 1050, "compute capability" below 7.5 - ZED SDK 5.6 does not support them).
`install.sh` finds the card by itself and installs instead:

| Part | Version | Source |
|---|---|---|
| NVIDIA driver | **580** (the last branch for GTX 9xx/10xx; no "open" variant) | `ubuntu-drivers install nvidia:580` |
| CUDA toolkit | **12.6** (cuda-toolkit-12-6) | NVIDIA apt repo |
| ZED SDK | **5.0.7**, CUDA 12.6 build, **TensorRT 8.6** (the last ZED SDK for these cards) | `ZED_SDK_Ubuntu24_cuda12.6_tensorrt8.6_v5.0.7.zstd.run` from https://download.stereolabs.com/zedsdk/5.0/cu12_trt8/ubuntu24 |
| ZED ROS 2 wrapper | **humble-v5.0.0** (builds on Jazzy too) | `git clone --branch humble-v5.0.0 https://github.com/stereolabs/zed-ros2-wrapper` |

The ZED driver 5.0 names the colour picture `rgb/image_rect_color` (5.1+: `rgb/color/rect/image`);
`rover_navigation/zed_names.py` picks the right name, so the rover code is the same on both laptops.

The ZED SDK and the wrapper are NOT stored in this repository (1.5 GB installer, Stereolabs licence,
own git repository): `install.sh` downloads the exact versions above.

## 5. Arduino (motor controller)
| What | Version | Notes |
|---|---|---|
| Arduino IDE | **2.3.9** (AppImage) | installed to `~/Applications/` by `install.sh` |
| Board package | Arduino AVR Boards **1.8.8** (`arduino:avr`) | built into the IDE; board "Arduino Mega or Mega 2560" |
| Extra Arduino libraries | **none** | `firmware/rover_base/rover_base.ino` uses only the core |
| USB permission | user in group `dialout` | `install.sh` adds it (log out/in once) |

## 6. Hardware the code expects
| Part | Details |
|---|---|
| Arduino Mega 2560 | `firmware/rover_base/rover_base.ino` |
| 2 x BTS7960 (IBT-2) | left + right wheel motors (pins: HARDWARE_GUIDE.md STEP 1) |
| 4 x DC gear motors, 2 encoders (SCX3530) | encoders on the front-left / front-right motors |
| SmartElex 15D | linear actuator (PWM1 -> pin 44, DIR1 -> pin 24), optional |
| Stereolabs ZED 2 | USB 3, serial 29583471 on the original rover |
| 12 V battery + fuses + switch | motors and drivers |

## 7. This repository's own packages (built with `colcon build --symlink-install`)
| Package | What it contains |
|---|---|
| `rover_description` | URDF model, controller configs |
| `rover_gazebo` | arena world, textures, simulation launch |
| `rover_hardware` | `rover_base` (Arduino bridge, actuator), robot / twin launch |
| `rover_encoders` | encoder display in RViz |
| `rover_navigation` | real_nav / sim_nav launches, VSLAM, Nav2 config, mission, go_to_zone, move, set_speed, save_map, live_map_saver, map_combiner (known-floor planning map + /seen_map), wheel_scale (encoder distance corrected by the ZED camera), drive_camera + manual_drive.launch.py (camera picture + keyboard backup driving), speed_window (live speed sliders), camera_calibrate + camera_mount (ZED tilt + height, measured at every start), pit_detector (pits + flat bricks), arena_align + tag_pose + align_view (start alignment with ArUco tags) |
| `rover_planner` | Nav2 planner plugin `StraightLinePlanner` (C++): straight line to the goal, straight segments around obstacles, only on seen floor (partial path to the edge of the seen floor) |
| `firmware/` | Arduino code + `wheel_test.py` (motor direction test without ROS) |

Check that everything is there after installing:
```bash
source ~/rover_ws/rover_env.sh
ros2 pkg list | grep -E "rover_|zed_wrapper|rtabmap_slam|nav2_bringup|robot_localization|spatio_temporal"
nvidia-smi
```
