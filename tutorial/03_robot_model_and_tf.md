# Module 3 – The robot model, coordinate frames (TF), and what RViz and Gazebo are

**Goal:** understand how the software knows the rover's shape, where the camera sits, and where the
rover is in the arena – and the difference between the two big windows you always see: RViz and
Gazebo.
**Time:** ~1.5 h. **Needs:** your laptop.

---------------------------------------------------------------------------------------------------
## 3.1 RViz and Gazebo – what are they? (the simple version)

| | **RViz** | **Gazebo** |
|---|---|---|
| in one sentence | a **screen that SHOWS what the robot believes** | a **fake world with physics** – a video game for robots |
| everyday picture | the **dashboard / GPS screen** in a car | a **driving simulator** |
| does it move the robot? | no – it only draws | yes – simulated motors push a simulated rover, a simulated camera takes pictures |
| used with the real rover? | **yes, always** (to watch it and to click goals) | **no** (only for the simulation, and the "digital twin" in module 5) |
| what you see | the robot model, the map, the planned path (blue line), obstacles, camera picture, coordinate frames | a 3-D arena with walls, rocks, light, the rover driving |
| started by | `rviz2` (our launch files do it, layout from `rviz/*.rviz`) | `gz sim` (`sim.launch.py` does it) |

**The key idea:** Gazebo is *reality* (fake reality). RViz is *the robot's opinion about reality*.
In the simulation you see both side by side: if they **disagree** (RViz shows the rover 1 m away
from where Gazebo has it), the robot's position estimate is wrong – that is how we tested SLAM.
On the real rover, reality is the real arena, and RViz is still the robot's opinion.

What you will use in RViz:
* **Displays** (left panel): each one draws one topic – tick / untick to show / hide.
  `Add` → `By topic` adds a new one.
* **Fixed Frame** (top of the displays): the coordinate system everything is drawn in
  (`map` for navigation).
* **Nav2 Goal** (top bar): click + drag on the map = "drive here" (module 9).
* **Navigation 2 panel** (left): waypoint mode, start, cancel (module 10).
* Mouse: left-drag = rotate, middle-drag (or Shift + left) = move, wheel = zoom.

---------------------------------------------------------------------------------------------------
## 3.2 The robot model (URDF / xacro)
The software needs a **description of the rover's body**: which parts it has, how big, how they are
attached, which ones turn. That is the **URDF** (Unified Robot Description Format) – a text file.

* a **link** = one rigid **part** (chassis, a wheel, the camera)
* a **joint** = how two links are **attached**: `fixed` (glued, e.g. the camera) or `continuous`
  (spins forever, e.g. a wheel)
* **xacro** = URDF with variables and copy-paste helpers (`<xacro:wheel name="left_front" .../>`
  makes one wheel; used 4 times)

Our model: [src/rover_description/urdf/rover.urdf.xacro](../src/rover_description/urdf/rover.urdf.xacro)
– made from the team's **SolidWorks** model (the 3-D shapes are the `.STL` meshes in
`rover_description/meshes/`).

```mermaid
flowchart TB
    BF["base_footprint<br/>(point on the floor under the rover centre)"] --> BL["base_link<br/>(wheel-axle height)"]
    BL --> CH["chassis"]
    CH --> W1["left_front_wheel"]
    CH --> W2["right_front_wheel"]
    CH --> W3["left_back_wheel"]
    CH --> W4["right_back_wheel"]
    CH --> CM["camera_mount"]
```
**robot_state_publisher** = the node that reads the URDF and tells everyone where each part is
(it publishes the model on `/robot_description` and the part positions on TF – next section).

---------------------------------------------------------------------------------------------------
## 3.3 TF – coordinate frames ("where is what?")
### The simple version
A robot constantly needs answers like: *"the camera sees a rock 2 m straight ahead of the
CAMERA – where is that rock in the ARENA?"* To answer, it needs to know where the camera is on the
rover, and where the rover is in the arena.

Every part and every "place" gets its own **frame** = its own little **coordinate system**
(an origin + 3 arrows). **TF** (transform) is the ROS system that keeps track of how all frames are
placed relative to each other, **at every moment**, and can convert any point from one frame to
another. The frames form a **family tree**: every frame has exactly one parent.

**Arrow colours in RViz:** **x = red = forward**, **y = green = left**, **z = blue = up**.
Angles are in **radians**: 90° = 1.57 rad, 180° = 3.14 rad. **Yaw** = which way it faces
(turning left = positive).

### Our rover's frames (real rover)
```mermaid
flowchart TB
    W["world<br/>arena corner at the Construction zone<br/>(the arena frame, zones are measured here)"] -- "fixed: start pose (1, 4), facing +x" --> M["map<br/>where the rover STARTED<br/>(the SLAM map is built here)"]
    M -- "RTAB-Map SLAM<br/>(may JUMP a little when it recognises a place)" --> O["odom<br/>smooth, but slowly drifts"]
    O -- "EKF fusion: wheels + camera + gyro<br/>(always smooth)" --> BF["base_footprint<br/>the rover"]
    BF -- "fixed: robot model" --> BL["base_link → chassis → wheels"]
    BF -- "camera_mount node:<br/>measured tilt + height" --> ZC["zed_camera_link<br/>the camera"]
    O -- "fixed" --> ZO["zed_odom<br/>(the camera's own tracking)"]
```

| frame | what / where | who publishes it |
|---|---|---|
| `world` | the arena: origin = inner arena corner at the Construction zone, x along the 9 m side, y along the 5 m side | `real_nav.launch.py` (fixed) |
| `map` | the start pose: Starting zone centre (1.0, 4.0), facing +x | fixed, from `start_x/start_y/start_yaw` |
| `odom` | "where I think I am, smoothly" | RTAB-Map publishes `map → odom` |
| `base_footprint` | the rover, on the floor, centre between the wheels | EKF publishes `odom → base_footprint` |
| `zed_camera_link` | the camera (0.175 m forward, ~0.67 m up, tilted ~12° down on our rover) | `camera_mount` node (measured at start) |

### Why both `map` AND `odom`? (EXTRA, but important later)
Two kinds of position knowledge:
* **odom** = counting your own steps with closed eyes: smooth, never jumps, but the error
  **grows** (after 50 steps you are a bit off).
* **map** = opening your eyes and recognising the room: correct, but it may **jump** a little
  when you recognise something ("oh, I am actually 5 cm further left").

Nav2's **steering** uses the smooth `odom` frame (a jump would make it jerk). The **path** and the
**goal** use the `map` frame (correct in the arena). SLAM fixes the drift by moving `odom` inside
`map` – the `map → odom` link. This is the standard ROS layout (called **REP-105**).

### In the simulation
Almost the same: `world → map → odom → wheel_odom → base_footprint`. RTAB-Map publishes
`map → odom`; the simulated **wheels** publish `wheel_odom → base_footprint`, and the camera's
**visual odometry** publishes the correction `odom → wheel_odom` (the wheels drift in turns, the
camera fixes it – module 6). The simulated stereo camera has frames `camera_link`,
`camera_left_optical_frame`, ...
"**optical frame**" = the camera's own convention: z forward, x right, y down.

---------------------------------------------------------------------------------------------------
## Hands-on
**A. The robot model in RViz** (no Gazebo):
```bash
ros2 launch rover_description display.launch.py
```
* A slider window opens: move the wheel sliders – the wheels turn in RViz.
* In RViz, tick **TF** in the displays: the arrows of every frame appear. Open the TF display
  (small triangle) and tick **Show Names** to see each frame's name.
* Change **Fixed Frame** to `left_front_wheel` and move its slider. What happens? (The whole
  rover now turns around the wheel – everything is drawn relative to the fixed frame.)

**B. Ask TF questions** (keep A running, 2nd terminal):
```bash
ros2 run tf2_ros tf2_echo base_footprint camera_mount
```
→ where the camera mount is, seen from the rover's floor point (translation in metres,
rotation). Ctrl+C.
```bash
cd ~ && ros2 run tf2_tools view_frames
```
→ writes `frames_<date>.pdf` in your home folder: the family tree as a picture. Open it.

**C. RViz vs Gazebo side by side:**
```bash
ros2 launch rover_navigation sim_nav.launch.py
```
Gazebo (the fake world) and RViz (the robot's opinion) open. Give a goal in RViz with
**Nav2 Goal** – the rover moves in BOTH. In RViz, change **Fixed Frame** to `odom`, then back to
`map`. Make `view_frames` again – the tree is now bigger (world, map, odom, wheel_odom, camera
frames). Ask where the rover is in the map – in the simulation, TF tools need the **simulation
clock** (module 4), so add `--ros-args -p use_sim_time:=true`:
```bash
ros2 run tf2_ros tf2_echo map base_footprint --ros-args -p use_sim_time:=true
```
(Without it: "frame does not exist" – the tool waits for data with the wrong clock.)

---------------------------------------------------------------------------------------------------
## Check yourself
<details><summary>1. In one sentence each: what is RViz, what is Gazebo?</summary>

RViz shows what the robot believes (model, map, path, sensor data). Gazebo is a simulated world
with physics in which a simulated rover drives and simulated sensors measure.
</details>
<details><summary>2. Do you need Gazebo when driving the real rover?</summary>

No. The real arena is the "world". RViz is still used to watch and to give goals.
</details>
<details><summary>3. The camera sees a rock 2 m ahead. Which frames does TF chain to put it in the map?</summary>

camera frame → `base_footprint` (camera mount) → `odom` (EKF) → `map` (SLAM).
</details>
<details><summary>4. Why is the camera's tilt in the TF tree so important?</summary>

If TF says the camera looks straight ahead but it really looks 12° down, every floor point is
placed too high – the floor far away looks like a rising slope and is marked as an OBSTACLE. This
really happened to us (module 7 and 11).
</details>
<details><summary>5. Which frame does the steering use, and why not <code>map</code>?</summary>

`odom`, because it never jumps; `map` can jump a little when SLAM recognises a place, which
would make the steering jerk.
</details>
