# Excavation Rover – Team Course (from "what is ROS?" to SLAM navigation with a depth camera)

This course teaches **everything that was built in this repository**, from zero, using the real
code of our rover. After it, every team member should be able to run, understand, debug and change
the rover.

**Written for beginners:** no robotics, ROS or programming knowledge is needed. Every new word is
explained with an everyday picture the first time it appears (and collected in the
[Glossary](GLOSSARY.md)). Parts marked **EXTRA** go deeper – skip them on the first read.

**What the rover does:** it starts in the Starting zone of a 9 × 5 m arena. It drives to the
Excavation zone, digs with a linear actuator, drives to the Construction zone and dumps. It repeats
this until we stop it. It finds its way with **one stereo depth camera (ZED 2)**: the camera builds
a map (SLAM), tells the rover where it is, and shows where the obstacles are. **Nav2** plans the
path and drives the wheels through an **Arduino Mega**.

```mermaid
flowchart LR
    CAM["ZED 2 depth camera<br/>pictures + depth + IMU"] --> SLAM["RTAB-Map SLAM<br/>map + where am I?"]
    CAM --> OBS["Obstacle detection<br/>rocks, bricks, pits"]
    ENC["Wheel encoders"] --> EKF["EKF fusion<br/>smooth position"]
    CAM --> EKF
    EKF --> SLAM
    SLAM --> NAV["Nav2<br/>plan a path + follow it"]
    OBS --> NAV
    MISSION["Mission<br/>your RViz points / zones<br/>dig + dump"] --> NAV
    NAV --> BASE["rover_base node<br/>(laptop)"]
    BASE -- USB serial --> ARD["Arduino Mega<br/>wheel PID + actuator"]
    ARD --> MOT["4 motors + actuator"]
    ARD --> ENC
```

---------------------------------------------------------------------------------------------------
## The modules

| # | module | you learn | hands-on on your own laptop | needs the rover / camera |
|---|---|---|---|---|
| 0 | [Setup + Linux basics](00_setup_and_linux.md) | terminal, install, `source`, git | yes | – |
| 1 | [ROS 2 basics](01_ros2_basics.md) | **node, topic, message, publisher, subscriber, service, action, parameter, QoS** | yes (turtlesim + your own Python nodes) | – |
| 2 | [Workspace, packages, launch files](02_workspace_packages_launch.md) | colcon, package.xml, setup.py, launch files, YAML parameters | yes | – |
| 3 | [Robot model + TF (coordinate frames)](03_robot_model_and_tf.md) | URDF/xacro, links, joints, TF tree, RViz | yes | – |
| 4 | [Simulation: Gazebo + ros2_control](04_simulation_gazebo.md) | worlds, bridge, diff-drive controller, sim time | yes | – |
| 5 | [Hardware: Arduino, motors, encoders, actuator](05_hardware_arduino.md) | H-bridge, PWM, encoders, PID, serial protocol, rover_base | maths exercises | demo station |
| 6 | [Odometry + sensor fusion](06_odometry_and_fusion.md) | wheel odometry, why it fails in turns, IMU, visual odometry, EKF | yes (sim) | – |
| 7 | [The depth camera (ZED 2)](07_depth_camera.md) | stereo → depth, point clouds, camera calibration, obstacle detection | yes (sim camera) | ZED demo |
| 8 | [SLAM with RTAB-Map](08_slam_rtabmap.md) | mapping + localisation, loop closure, occupancy grid, stored maps | yes (sim) | – |
| 9 | [Navigation with Nav2](09_navigation_nav2.md) | costmaps, planner, controller, behaviour tree, our custom planner | yes (sim) | – |
| 10 | [The full system + mission](10_full_system_and_mission.md) | real_nav, mission, waypoints, actuator, manual drive, maps | yes (sim) | real-rover run |
| 11 | [Lessons learned + debugging](11_lessons_and_debugging.md) | 26 real problems we hit and how we found them | yes | – |
| – | [Glossary](GLOSSARY.md) | every word in one place | | |

Every module has the same parts:
* **Why** – what problem it solves for our rover.
* **Theory** – short, with pictures (diagrams).
* **In our rover** – the exact files in this repository.
* **Hands-on** – copy-paste commands and what you should see.
* **Check yourself** – questions (answers hidden under "Answer" – click to open).

---------------------------------------------------------------------------------------------------
## Suggested timetable (10 people)

| session | modules | time |
|---|---|---|
| 1 | 0 + 1 | 3 h (install at home first if possible – it takes 1–2 h) |
| 2 | 2 + 3 | 3 h |
| 3 | 4 + 5 | 3 h |
| 4 | 6 + 7 | 3 h |
| 5 | 8 + 9 | 3 h |
| 6 | 10 + 11 + full real-rover run | 3–4 h |

* **Pairs:** 5 pairs, one Ubuntu 24.04 laptop per pair (installed with [INSTALL.md](../INSTALL.md)).
  One person types, one reads the module; swap every module.
* **The simulation does almost everything the real rover does** (same code, same Nav2, same SLAM,
  a simulated stereo camera). Everyone practises in the simulation on their own laptop.
* **One rover, one ZED 2:** for modules 5, 7 and 10 run a **demo station** – one pair at a time at
  the rover while the others do the simulation exercises, ~15 min per pair.
* A laptop **without an NVIDIA GPU** can do everything except the real ZED camera
  (`./install.sh --no-zed`).

## For the instructor
* Before session 1: every laptop runs `ros2 launch rover_navigation sim_nav.launch.py` once
  (it proves the install works and fills caches). Fix problems before the session, not during.
* Show the **big picture diagram above** at the start of EVERY session and point at the part of
  today's module. People learn the pieces much faster when they always see where a piece fits.
* Let them **break things in the simulation** (stop a node, change a parameter) – it is the
  fastest way to understand what a piece does.
* Real-rover safety rules (teach them in module 5, repeat them every time):
  1. First tests with the **wheels in the air**.
  2. One person holds the **battery switch** while the rover drives.
  3. **Ctrl+C** in the launch terminal stops everything; the Arduino also stops the wheels by
     itself 0.5 s after the laptop stops talking.
* All run commands for later: [COMMANDS.md](../COMMANDS.md). Deep details: [VSLAM_GUIDE.md](../VSLAM_GUIDE.md),
  [HARDWARE_GUIDE.md](../HARDWARE_GUIDE.md).
