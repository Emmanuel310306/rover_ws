# Module 6 – Odometry and sensor fusion: "how far did I move?"

**Goal:** understand how the rover knows how it moved, why the wheels alone are not good enough,
and how we combine wheels + camera + gyroscope into one good answer.
**Time:** ~1.5 h. **Needs:** your laptop (simulation).

---------------------------------------------------------------------------------------------------
## 6.1 The simple version
**Odometry** = estimating your movement by **counting your own steps**. Close your eyes, take 10
steps forward, turn right, 5 steps: you have a rough idea where you are. But every step is a
little off, and the errors **add up**. After a few minutes with closed eyes you are lost.

The rover has three ways to "count its steps", each good and bad at different things:

| source | how it works | good at | bad at |
|---|---|---|---|
| **wheel encoders** | count wheel turns (module 5) | straight driving, never "blind" | **turning** (the wheels slide sideways), sand (wheels spin) |
| **gyroscope (IMU in the ZED 2)** | measures how fast the body turns | **turning** – very good | does not measure distance; drifts very slowly |
| **visual odometry (camera)** | follows points in the picture from frame to frame | distance AND turning, no slip | blind with glare, plain walls, too fast moves, darkness |

**Sensor fusion** = combining them so each covers the others' weak spots. Like three witnesses
of an accident: you trust each one on what they saw best.

---------------------------------------------------------------------------------------------------
## 6.2 Wheel odometry (the maths in `rover_base`)
Every 20 ms the Arduino sends the counts. For the change since the last message:
```
dl = left counts  / 2500.8 × 2π × 0.075      (metres the left side rolled)
dr = right counts / 2500.8 × 2π × 0.075
forward    ds = (dl + dr) / 2
turn       dθ = (dr − dl) / 0.52              (radians, + = left)
position   x += ds × cos(θ + dθ/2),   y += ds × sin(θ + dθ/2),   θ += dθ
```
(Look for these lines in `on_ticks` in
[rover_base_node.py](../src/rover_hardware/rover_hardware/rover_base_node.py).)

### Why it fails on our rover – "skid-steer"
A tank-style rover turns by making its wheels **slide sideways**. The encoders count the wheels'
turning, but the rover does not move the way the wheels "think". **In the simulation, after one trip
across the arena the wheel odometry was 2.5 m and 40° wrong.** On the real rover, on sand, the
wheels also **spin** in place – the encoders said the rover drove further than it did, so the real
rover **stopped short** of where RViz showed it (23-Dec, module 11).

## 6.3 Visual odometry (VO)
The camera finds **features** – small, recognisable spots (corners, texture, stones) – in each
picture, finds the same spots in the next picture, and computes how the camera must have moved.
With depth (module 7) it knows how far away each spot is, so it gets real metres.
* Needs **texture**: a plain white wall or a uniform floor gives no features → lost. (In the
  simulation we had to put pictures (textures) on the walls and floor for this reason – and every
  wall a DIFFERENT one, otherwise the camera mixed them up and "flipped" 180°.)
* Real rover: the **ZED 2's own tracking** (camera + its IMU together, "visual-inertial odometry")
  → topic `/zed/zed_node/odom`.
* Simulation: RTAB-Map's `rgbd_odometry` node → topic `/odom`; `vo_watchdog` restarts it if it
  gets lost.

## 6.4 The EKF – combining them (robot_localization)
**EKF** = Extended Kalman Filter. Simple version: it keeps a **best guess** of the position + how
**sure** it is. Every new measurement moves the guess – a lot if that sensor is trusted, a little
if not. The "trust" is a number each sensor sends with its data (the **covariance** – small =
"I am sure").

```mermaid
flowchart LR
    W["wheels /wheel/odom<br/>forward speed ✔, sideways = 0 ✔<br/>turning ✘ (low trust)"] --> EKF["EKF<br/>ekf_node<br/>30 times / s"]
    I["ZED gyro /zed/zed_node/imu/data<br/>turning speed ✔✔"] --> EKF
    V["ZED tracking /zed/zed_node/odom<br/>movement x, y + heading ✔<br/>(only its CHANGES)"] --> EKF
    EKF --> OUT["TF odom → base_footprint<br/>+ /diff_drive_controller/odom<br/>(Nav2 uses this)"]
```
Our settings: [src/rover_navigation/config/ekf_real.yaml](../src/rover_navigation/config/ekf_real.yaml).
* `two_d_mode: true` – a ground rover: only x, y and heading.
* The camera is used in **differential** mode = only its *movements* are used, not its absolute
  position. If the ZED suddenly "re-finds itself" and jumps, the EKF does not jump.
* If the camera goes blind (glare), the wheels + gyro carry on alone until it sees again.
* Option: `odom_source:=wheel_imu` = wheels + gyro only (if the camera tracking misbehaves).

### `wheel_scale` – the camera corrects the wheels
On straight drives, the `wheel_scale` node compares the encoder distance with the camera's and
adjusts `rover_base`'s `distance_scale` **live** (and remembers it in
`~/rover_maps/wheel_scale.yaml`). So RViz and the real rover agree over the whole 9 m arena.

### `calibrate_distance` – the tape measure is the final judge
The camera can be wrong too, so the real check is a **tape measure**. With real_nav running:
```bash
ros2 run rover_navigation calibrate_distance
```
The rover drives 4 m straight by itself; you measure how far it really went and type it in. It
prints what RViz, the wheels and the camera each said (e.g. wheels +17.6 %, camera +1 %) and fixes
the wheels' `distance_scale` (saved, marked `measured_by: tape`, so `wheel_scale` then only
checks). If the camera was more than 5 % off as well, real_nav uses the camera only for turning
from then on. Run it again (`calibrate_distance -4` drives back) until it says "RViz is RIGHT".

### The whole chain of "where am I"
| level | gives | smooth? | drifts? | made by |
|---|---|---|---|---|
| wheels | movement | yes | yes, a lot when turning | rover_base |
| EKF (`odom → base_footprint`) | movement | yes | slowly | robot_localization |
| SLAM (`map → odom`) | position in the map | can jump a bit | **no** – corrects the drift by recognising places | RTAB-Map (module 8) |

---------------------------------------------------------------------------------------------------
## Hands-on (simulation)
Terminal 1:
```bash
ros2 launch rover_navigation sim_nav.launch.py
```
Give 2–3 goals with **Nav2 Goal** in RViz (make it turn a lot). Then compare the three opinions
with the truth (each prints once):
```bash
ros2 topic echo --once /ground_truth/odom --field pose.pose.position              # TRUTH (Gazebo)
```
```bash
ros2 topic echo --once /diff_drive_controller/odom --field pose.pose.position     # wheels only
```
```bash
ros2 topic echo --once /odom --field pose.pose.position                           # camera (VO)
```
Note: the truth is in the **arena** frame (starts at 1, 4), the others in the **odom** frame
(start at 0, 0) – subtract (1, 4) from the truth before comparing.
Which one is closer to the truth after many turns? (Usually the camera; the wheels drift.)

Watch the rates:
```bash
ros2 topic hz /odom
```

---------------------------------------------------------------------------------------------------
## Check yourself
<details><summary>1. Why are wheel encoders bad at measuring turns on our rover?</summary>

It is a skid-steer rover: it turns by sliding its wheels sideways, so the wheel turning does not
match the body's turning.
</details>
<details><summary>2. What does the EKF do with a sensor it does not trust much?</summary>

It still uses it, but its measurement moves the best guess only a little (large covariance =
low weight).
</details>
<details><summary>3. Why is the camera's odometry fed to the EKF in "differential" mode?</summary>

Only its movements (changes) are used, so a sudden jump of the camera's own position (when it
re-localises) does not make the rover's position jump.
</details>
<details><summary>4. Odometry always drifts. What removes the drift?</summary>

SLAM (module 8): it recognises places it has seen before and corrects the position –
the `map → odom` transform.
</details>
