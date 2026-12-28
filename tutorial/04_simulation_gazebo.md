# Module 4 – Simulation: Gazebo, the virtual arena, and how the wheels are driven

**Goal:** run the virtual rover, drive it by hand, read its wheel counters, and understand why we
built (and tested) almost everything in simulation first.
**Time:** ~1.5 h. **Needs:** your laptop.

---------------------------------------------------------------------------------------------------
## 4.1 Why simulate?
* **One rover, ten people** – everyone can drive "the rover" on their own laptop.
* **Nothing breaks** – crash into a wall as often as you like.
* **We know the truth** – Gazebo knows exactly where the rover REALLY is, so we can measure how
  wrong the rover's own position estimate is (this is how we tested SLAM: errors of 1–6 cm).
* **Same code** – the simulation uses the same topic names as the real rover (module 1: same "group
  chats", different "people"). Nav2, SLAM and the mission do not know whether they drive a real
  or a virtual rover.

What is different: the simulated camera is perfect (no glare, no blur), the floor is perfectly
flat, wheels slip differently, and there is no Arduino.

---------------------------------------------------------------------------------------------------
## 4.2 The pieces of our simulation
```mermaid
flowchart LR
    subgraph GZ["Gazebo (gz sim) - the fake world"]
        W["arena.sdf<br/>walls, floor, zones, textures"]
        R["the rover model<br/>(from the URDF)"]
        CAM["simulated stereo camera<br/>(left = colour + depth)"]
        PHY["physics engine<br/>(gravity, friction, collisions)"]
    end
    GZ -- "ros_gz_bridge<br/>(translator)" --> ROS["ROS 2 topics<br/>/stereo/left/image_raw<br/>/stereo/depth/image_raw<br/>/clock, /ground_truth/odom"]
    CTRL["ros2_control<br/>diff_drive_controller"] -- "wheel speeds" --> R
    CMD["/diff_drive_controller/cmd_vel<br/>(teleop, Nav2 ...)"] --> CTRL
    CTRL --> ODOM["/diff_drive_controller/odom<br/>/joint_states"]
```

| piece | what it is (simple) | our file |
|---|---|---|
| **world (SDF)** | the description of the fake arena: walls, floor, zones, light, textures | [rover_gazebo/worlds/arena.sdf](../src/rover_gazebo/worlds/arena.sdf), `arena_test_rocks.sdf` (+ rocks) |
| **rover model** | the URDF from module 3 + physics data (mass, friction) + sensors | [rover_description/urdf/](../src/rover_description/urdf/) |
| **simulated camera** | Gazebo renders pictures like a game engine; the left "eye" also gives depth | [rover.stereo_camera.xacro](../src/rover_description/urdf/rover.stereo_camera.xacro) – 640×480, 15 pictures/s |
| **ros_gz_bridge** | a **translator**: Gazebo has its own message system; the bridge copies messages between Gazebo and ROS | [rover_gazebo/config/gz_bridge.yaml](../src/rover_gazebo/config/gz_bridge.yaml) |
| **ros2_control + diff_drive_controller** | the "motor controller" of the virtual rover: takes a speed command, turns the 4 wheels | [rover_description/config/controllers.yaml](../src/rover_description/config/controllers.yaml) |
| **encoder_sim** | turns the virtual wheel angles into encoder counts like the real encoders | `rover_encoders` |
| **launch** | starts it all and puts the rover in the Starting zone | [rover_gazebo/launch/sim.launch.py](../src/rover_gazebo/launch/sim.launch.py) |

### Sim time (`/clock`)
Gazebo has its **own clock**: if the laptop is slow, simulated time runs slower than real time.
Every node in the simulation must use that clock: parameter `use_sim_time:=true` (our launch
files set it). A tool started by hand in the simulation needs it too, e.g.
`ros2 run rover_encoders encoder_check --ros-args -p use_sim_time:=true`.
Forgetting it = "transform data too old" warnings or nothing works.

### How the wheels are driven: differential drive ("skid-steer")
Our rover has **no steering** – like a tank:
* both sides same speed forward → **straight**
* right side faster than left → **curve left**
* left side backwards, right side forwards → **spin on the spot** to the left

The controller gets **one command**: forward speed `v` (m/s) and turning speed `w` (rad/s), and
computes each side's wheel speed:
```
left  wheel ground speed = v - w × (wheel_separation / 2)
right wheel ground speed = v + w × (wheel_separation / 2)          wheel_separation = 0.52 m
```
(The same formula runs in `rover_base` for the real rover – module 5.)

---------------------------------------------------------------------------------------------------
## 4.3 The arena (same numbers as the real one)
Origin = inner arena corner at the Construction zone; x along the 9 m side, y along the 5 m side.

| zone | x (m) | y (m) | centre |
|---|---|---|---|
| Starting | 0 – 2 | 3 – 5 | **(1.0, 4.0)** – the rover starts here, facing +x |
| Construction | 0 – 2 | 0 – 1.5 | (1.0, 0.75) |
| Obstacle area | 2 – 6 | 0 – 5 | rocks |
| Excavation | 6 – 9 | 0 – 5 | (7.5, 2.5) |

```
 y=5 ┌──────────┬────────────────────────────┬───────────────┐
     │ STARTING │                            │               │
     │   (1,4)→ │       OBSTACLE AREA        │  EXCAVATION   │
 y=3 ├──────────┤         (rocks)            │    (7.5,2.5)  │
     │          │                            │               │
 1.5 ├──────────┤                            │               │
     │CONSTRUCT.│                            │               │
 y=0 └──────────┴────────────────────────────┴───────────────┘
    x=0        x=2                          x=6             x=9
```
The real arena walls are **transparent** – the camera sees through them, so the walls come from a
fixed map, not from the camera (module 9).

---------------------------------------------------------------------------------------------------
## Hands-on
**A. Drive the virtual rover by hand**

Terminal 1 – Gazebo + RViz, rover in the Starting zone:
```bash
ros2 launch rover_gazebo sim.launch.py
```
Terminal 2 – keyboard driving (click into this terminal; `i` forward, `,` back, `j` / `l` turn,
`k` stop, `q` / `z` faster / slower):
```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true -r cmd_vel:=/diff_drive_controller/cmd_vel
```
(`-r cmd_vel:=...` is a **remapping** – module 1 – the teleop's `cmd_vel` is renamed to the topic
our rover listens to. `stamped:=true` sends `TwistStamped`, the type the controller wants.)

Terminal 3 – watch:
```bash
ros2 topic echo /diff_drive_controller/cmd_vel      # what teleop sends
ros2 topic echo /encoders/left/ticks                # the virtual encoder counts
ros2 topic hz /stereo/left/image_raw                # the virtual camera: up to 15 pictures / s
```
Also: the wheel counts as text above the front wheels in RViz.
(On a slow laptop the simulation runs slower than real time – then the camera shows fewer
pictures per second measured with the wall clock, e.g. 3–5. That is normal.)

**B. The truth vs the rover's opinion** – drive a few circles with teleop, then compare:
```bash
ros2 topic echo --once /ground_truth/odom --field pose.pose.position          # Gazebo: the TRUTH
```
```bash
ros2 topic echo --once /diff_drive_controller/odom --field pose.pose.position # wheels: the OPINION
```
After a few turns they disagree – the wheels slip when the rover turns. That is the reason for
module 6 (fusion) and the camera.

**C. Automatic encoder test** – drives 1 m and compares encoders, odometry and truth:
```bash
ros2 run rover_encoders encoder_check --ros-args -p use_sim_time:=true
```

**D. The full simulation** (camera + SLAM + Nav2 – used in modules 6–10):
```bash
ros2 launch rover_navigation sim_nav.launch.py
```
```bash
ros2 launch rover_navigation sim_nav.launch.py world:=arena_test_rocks.sdf     # with rocks
```
```bash
ros2 launch rover_navigation sim_nav.launch.py headless:=true                 # no Gazebo window = lighter laptop
```

> **If Gazebo behaves strangely** (rover does not move in Gazebo but does in RViz, two rovers ...):
> an OLD Gazebo is still running. Check `pgrep -fa "gz sim"` and close it (or reboot).

---------------------------------------------------------------------------------------------------
## Check yourself
<details><summary>1. What does the ros_gz_bridge do?</summary>

It translates messages between Gazebo's own message system and ROS 2 topics (e.g. the simulated
camera picture → `/stereo/left/image_raw`).
</details>
<details><summary>2. v = 0, w = 1 rad/s. What do the two sides do?</summary>

Left = 0 − 1 × 0.26 = −0.26 m/s (backwards), right = +0.26 m/s (forwards) → the rover spins left
on the spot.
</details>
<details><summary>3. Why must tools in the simulation use <code>use_sim_time:=true</code>?</summary>

Gazebo runs its own clock (published on `/clock`), which can be slower than the wall clock. Nodes
that use the laptop clock think all sensor data is old.
</details>
<details><summary>4. The simulation worked perfectly. Will the real rover work the same?</summary>

Not automatically: the real camera has glare and noise, the floor is sand, wheels slip more,
motors are weaker, the camera is mounted with a tilt. The simulation proves the LOGIC; the real
rover then needs tuning (modules 5, 7, 11).
</details>
