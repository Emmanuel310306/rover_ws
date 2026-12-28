# Module 10 – The full system: one command, the mission, the actuator, manual driving

**Goal:** see how all modules work together on the real rover, run the mission (your clicked points
in a loop, with dig/dump), and know the 4 everyday commands by heart.
**Time:** ~1.5 h + a real-rover run. **Needs:** your laptop (simulation); the rover for the final run.

---------------------------------------------------------------------------------------------------
## 10.1 The 4 everyday commands (each one SEPARATE – run only one at a time)
| what | command |
|---|---|
| **Navigation**: the rover drives YOUR points clicked in RViz, in a loop | `ros2 launch rover_navigation real_nav.launch.py mission:=true` |
| **Actuator out** by itself (~52 s) | `ros2 run rover_navigation actuator extend` |
| **Actuator in** by itself (~52 s) | `ros2 run rover_navigation actuator retract` |
| **Manual**: drive by hand with the camera picture + actuator by hand | `ros2 launch rover_navigation manual_drive.launch.py` |

Every other command: [COMMANDS.md](../COMMANDS.md).

---------------------------------------------------------------------------------------------------
## 10.2 What happens when you start `real_nav.launch.py mission:=true`
```mermaid
sequenceDiagram
    participant You
    participant Launch as real_nav launch
    participant Cam as camera_mount
    participant SLAM as RTAB-Map
    participant Nav as Nav2
    participant Mis as mission
    You->>Launch: ros2 launch ... mission:=true
    Launch->>Launch: start rover_base (Arduino), ZED 2, EKF, robot model, RViz, speed window
    Launch->>Cam: measure camera tilt + height from the floor
    Cam-->>Launch: "CAMERA MOUNT READY"
    Launch->>SLAM: start mapping (stored live in ~/rover_maps/runs/)
    Launch->>Nav: start Nav2 (+4 s) → "Managed nodes are active"
    Launch->>Mis: start mission (+12 s) → "MISSION READY"
    You->>Mis: click points in RViz + "Start Waypoint Following"
    loop until Ctrl+C
        Mis->>Nav: drive to point 1, 2, ..., last, 1, ...
        Mis->>Mis: (actuator:=true) dig at one point, dump at the next
    end
    You->>Launch: Ctrl+C → rover stops, map saved, summary printed
```
**Log lines to watch for, in order:**
1. `Connected to Arduino on /dev/ttyACM0` – the Arduino link works.
2. `CAMERA MOUNT READY` – the camera measured itself (start facing open floor!).
3. `Managed nodes are active` – Nav2 is ready.
4. `MISSION READY` – now click your points.

## 10.3 The whole system on one page
```mermaid
flowchart TB
    subgraph SENSORS
        ZED["ZED 2<br/>colour, depth, IMU, own tracking"]
        ENC["encoders (via Arduino)"]
    end
    subgraph LAPTOP["Laptop (ROS 2)"]
        RB["rover_base"]
        EKF["EKF (robot_localization)"]
        CM["camera_mount"]
        WS["wheel_scale"]
        SLAM["RTAB-Map + obstacles_detection + pit_detector"]
        MC["map_combiner<br/>walls + camera map + seen floor"]
        NAV["Nav2: planner (straight lines) + controller (RPP) + BT"]
        MIS["mission (FollowWaypoints server)"]
        RV["RViz + speed window"]
    end
    ARD["Arduino Mega<br/>PID + actuator"]
    ZED --> EKF & SLAM & CM & WS
    ENC --> RB --> EKF
    WS --> RB
    CM --> SLAM
    EKF --> SLAM --> MC --> NAV
    SLAM -- "obstacles, pits" --> NAV
    RV -- "clicked points" --> MIS --> NAV
    MIS -- "/actuator/command" --> RB
    NAV -- "/diff_drive_controller/cmd_vel" --> RB --> ARD
```

## 10.4 The mission node (our "boss")
[src/rover_navigation/rover_navigation/mission.py](../src/rover_navigation/rover_navigation/mission.py)
– it gives Nav2 one goal after another.
* It is an **action server** called `follow_waypoints` (module 1): the RViz Navigation 2 panel's
  "Start Waypoint Following" button sends it your list of points.
* **Click mode** (default): it drives point 1 → 2 → … → last → 1 → … **until Ctrl+C**.
  - **Cancel** in the panel → the rover stops and waits for new points;
  - a **new list** replaces the old one at any time;
  - **one point** only → drives there and waits;
  - points closer than **0.9 m** to an arena wall are moved inwards (the walls are transparent and
    the rover needs room to turn);
  - a plain **Nav2 Goal** click while the mission runs → the rover goes there first, then the
    mission continues.
* **Zones mode** (`waypoints:=zones`): no clicking – the built-in loop Starting → Excavation →
  Construction → Excavation → …
* **Actuator** (`actuator:=true`): the actuator is homed (fully in, ~52 s) at the start while
  driving; **dig** (extend, 52 s) at one point, **dump** (retract) at the next.
* **Safety nets:** it never gives up on a point (retries); no progress for 45 s → it looks around;
  wedged against a wall or rock → reverses 30 cm slowly the way it came (`back_out:=false` = never).
* **Ctrl+C** → the drive is cancelled, the rover stops, a summary (rounds, time) is printed.

### Clicking the points (RViz, Navigation 2 panel on the left)
1. click **Waypoint / Nav Through Poses Mode**
2. click **Nav2 Goal** (top bar), click on the map = point 1; again for point 2, 3, …
3. click **Start Waypoint Following** (NOT "Start Nav Through Poses")

RViz "Mission points" shows the numbered list; the point it drives to now is yellow.

## 10.5 The actuator by hand
```bash
ros2 run rover_navigation actuator extend      # also: retract, stop, home, 50%, (nothing) = where is it
```
It prints the position every 2 s; **Ctrl+C = stop**. It works with ROS running (through
`rover_base`) or with nothing running (talks to the Arduino over USB itself).

## 10.6 Manual driving (the backup)
```bash
ros2 launch rover_navigation manual_drive.launch.py
```
Only the Arduino link + the ZED picture + a window – no SLAM, no Nav2. Click into the window:

| key | does |
|---|---|
| **hold** ↑ / W, ↓ / S | forward / backward (stops when you let go) |
| **hold** ← / A, → / D | spin left / right |
| + / − | faster / slower (or the sliders) |
| **E** / **R** | actuator extend / retract (press once, it runs ~52 s) |
| **X** | stop the actuator |
| **Space** / red **STOP ALL** | stop wheels AND actuator |

## 10.7 Speed
A **speed window** (2 sliders: driving m/s, turning rad/s) opens with real_nav – changed live, also
during the mission. Or: `ros2 run rover_navigation set_speed 0.3 1.5`. Start values:
`real_nav.launch.py speed:=0.3 turn_speed:=1.5`. Maximum: 0.74 m/s, 2.8 rad/s (module 5).

---------------------------------------------------------------------------------------------------
## Hands-on
**A. The mission in the simulation (everyone):**
```bash
ros2 launch rover_navigation sim_nav.launch.py mission:=true
```
Wait for `MISSION READY`, click 3 points (10.4), Start Waypoint Following. Then try: Cancel; a
new list of 2 points; a point right next to a wall (watch the terminal: "moved X m inwards");
a plain Nav2 Goal in between. Finally **Ctrl+C** and read the summary.

**B. Zones mode:**
```bash
ros2 launch rover_navigation sim_nav.launch.py mission:=true waypoints:=zones
```

**C. Watch it from outside** (2nd terminal):
```bash
python3 ~/rover_ws/tutorial/examples/rover_watch.py --ros-args -p use_sim_time:=true
```
```bash
ros2 action list
```

**D. The real-rover run (whole team, instructor leads)** – checklist:
1. Battery charged, switch OFF. Arduino on USB, ZED in a **USB 3** port (not a hub).
2. `rover_base.ino` uploaded (module 5). Arduino Serial Monitor closed.
3. Rover in the Starting zone centre, **facing the Excavation zone**, open floor in front of it.
4. One person on the **battery switch**, everyone else outside the arena.
5. Battery ON. Terminal: `source ~/rover_ws/rover_env.sh`, then
   `ros2 launch rover_navigation real_nav.launch.py mission:=true`
6. Check the 4 log lines (10.2). Click the points. Start Waypoint Following.
7. Ctrl+C to stop. Battery OFF.
8. Afterwards: look at the stored map (`~/rover_maps/runs/latest.db` with `rtabmap-databaseViewer`).

---------------------------------------------------------------------------------------------------
## Check yourself
<details><summary>1. What are the 4 log lines you wait for, and what does each mean?</summary>

`Connected to Arduino` (Arduino link), `CAMERA MOUNT READY` (camera measured itself),
`Managed nodes are active` (Nav2 ready), `MISSION READY` (click your points).
</details>
<details><summary>2. Why must the rover face open floor at the start?</summary>

`camera_mount` measures the camera's tilt and height from the floor it sees. Facing a wall or
chairs, it cannot find enough floor and falls back to the last saved values.
</details>
<details><summary>3. How does RViz send your list of points to the mission node?</summary>

As a goal of the action `follow_waypoints` – the mission node is that action's server.
</details>
<details><summary>4. Manual drive: you press Space. What stops?</summary>

Everything: the wheels and the actuator. (X stops only the actuator; letting go of the arrow
keys stops only the wheels.)
</details>
