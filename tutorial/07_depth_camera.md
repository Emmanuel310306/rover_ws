# Module 7 – The depth camera (ZED 2): how a stereo camera sees distance, and how we use it to navigate

**Goal:** understand how two cameras give **distance**, what data the ZED 2 sends, and the
**8 jobs** the camera does for our rover's navigation.
**Time:** ~2 h. **Needs:** your laptop (simulated camera); the ZED 2 at a demo station.

---------------------------------------------------------------------------------------------------
## 7.1 The simple version – try it with your own eyes
Hold a finger in front of your face. Close the left eye, then the right eye, again and again: the
finger **jumps** sideways against the background. Move the finger further away – it jumps **less**.
Your brain uses exactly this jump to feel distance.

A **stereo camera** = two cameras side by side, like two eyes. The **ZED 2** has two lenses
**12 cm apart**. For every point in the left picture, it finds the same point in the right picture
and measures how far it **shifted** (in pixels). Big shift = close, small shift = far.
The result is a **depth image**: a picture where every pixel holds a **distance in metres**
instead of a colour.

> Our whole navigation is built on this ONE camera: no laser scanner (lidar), no GPS.

---------------------------------------------------------------------------------------------------
## 7.2 The maths (EXTRA – but short and worth it)
```
            focal length (pixels) × baseline (m)
depth Z  =  ────────────────────────────────────
                  disparity d (pixels)
```
* **baseline B** = distance between the lenses = **0.12 m** (ZED 2; the simulated camera: 0.06 m)
* **focal length f** = how "zoomed" the lens is, in pixels. Our ZED's factory calibration file
  ([calibration/zed/SN29583471.conf](../calibration/zed/SN29583471.conf)) says `fx = 531.66` at HD
  resolution (1280 × 720).
* **disparity d** = how many pixels the point shifted between left and right picture.

**Example:** a rock shifts 32 pixels → Z = 531.66 × 0.12 / 32 = **2.0 m**.

**Why far away is inaccurate:** finding the shift is only exact to ~1 pixel.
* at 1 m the shift is 64 px; 1 px wrong → 1.6 cm error
* at 4 m the shift is 16 px; 1 px wrong → **25 cm** error

The error grows with the **distance squared**. That is why our map only uses depth up to
**4 m** (`Grid/RangeMax 4.0` in the SLAM settings) – far floor is the least trustworthy.

From a depth pixel to a 3-D point (the camera "un-projects" each pixel):
```
X = (u − cx) × Z / fx        Y = (v − cy) × Z / fy        (u, v = pixel column, row; cx, cy = picture centre)
```
Doing this for every pixel gives a **point cloud** – thousands of 3-D dots.

---------------------------------------------------------------------------------------------------
## 7.3 What the ZED 2 sends (ROS topics)
The ZED SDK (Stereolabs' software) computes depth on the laptop's **NVIDIA graphics card** – that
is why the rover laptop needs CUDA and an NVIDIA GPU. The **ZED ROS 2 wrapper** publishes:

| topic | what | type |
|---|---|---|
| `/zed/zed_node/rgb/color/rect/image` | colour picture (left lens, straightened) | Image |
| `/zed/zed_node/depth/depth_registered` | **depth image** – metres per pixel, lined up with the colour picture | Image (32-bit float) |
| `/zed/zed_node/rgb/color/rect/camera_info` | fx, fy, cx, cy … (the numbers above) | CameraInfo |
| `/zed/zed_node/imu/data` | **gyroscope + accelerometer** (the ZED 2 has an IMU inside) | Imu |
| `/zed/zed_node/odom` | the ZED's **own tracking** (camera + IMU) – module 6 | Odometry |

The simulated camera gives the same kinds of data: `/stereo/left/image_raw` (colour),
`/stereo/depth/image_raw` (depth), `/stereo/left/camera_info`.

Our ZED runs at **15 pictures per second** (not 30) – the laptop must also run SLAM and Nav2, and
at 30 it fell behind.

---------------------------------------------------------------------------------------------------
## 7.4 Where the camera is: the mount (and the mistake that cost us a day)
The software must know **exactly** where the camera is on the rover and **how much it is tilted**.
If the camera looks 12° down but the software thinks it looks straight ahead, every floor point
far away is placed too **high** → the floor looks like a hill rising in front of the rover → the
floor is marked as an **obstacle**, the map turns black, paths get blocked.
**This really happened** (23-Dec): our first real maps were mostly black.

**The fix – the camera measures itself:** at every start, the `camera_mount` node looks at the
floor in front of the rover, fits a flat plane to the depth points (the floor), and computes the
camera's **tilt and height**. It prints `CAMERA MOUNT READY`, saves the result in
`~/rover_maps/camera_mount.yaml` (our rover: **12° down, 0.67 m high**) and only then are SLAM
and Nav2 started. If it sees too little floor (rover facing chairs, a wall) it refuses and keeps
the last saved values.
→ **Start the rover facing open floor.**
By hand: `ros2 run rover_navigation camera_calibrate`.

---------------------------------------------------------------------------------------------------
## 7.5 ★ How we use the stereo camera for navigation – the 8 jobs ★

```mermaid
flowchart TB
    ZED["ZED 2 stereo camera"]
    ZED --> J1["Job 1: Visual-inertial tracking<br/>'how did I move?'<br/>/zed/zed_node/odom"]
    ZED --> J2["Job 2: Gyroscope<br/>'how fast am I turning?'<br/>/zed/zed_node/imu/data"]
    ZED --> J3["Job 3: SLAM: map + 'where am I?'<br/>RTAB-Map (colour + depth)"]
    ZED --> J4["Job 4: Obstacles<br/>rocks, bricks, pit holes"]
    ZED --> J5["Job 5: 'Seen floor'<br/>paths only where the camera has looked"]
    ZED --> J6["Job 6: Self-calibration<br/>tilt + height from the floor"]
    ZED --> J7["Job 7: Wheel correction<br/>encoder distance vs camera"]
    ZED --> J8["Job 8: Eyes for the driver<br/>manual-drive window"]
    J1 --> EKF["EKF fusion"]
    J2 --> EKF
    J7 --> EKF
    EKF --> J3
    J3 --> NAV["Nav2: plan + drive"]
    J4 --> NAV
    J5 --> NAV
    J6 -.-> J3 & J4
```

| # | job | how (simple) | node / topic | module |
|---|---|---|---|---|
| 1 | **Track movement** | follows features between pictures, helped by its IMU | ZED SDK → `/zed/zed_node/odom` → EKF | 6 |
| 2 | **Measure turning** | built-in gyroscope | `/zed/zed_node/imu/data` → EKF | 6 |
| 3 | **Build the map + find itself in it (SLAM)** | stores "snapshots" (colour + depth) of places, recognises them again, removes drift; draws a floor map from the depth | `rtabmap` → `map → odom`, `/vslam_map`, `/cloud_map` | 8 |
| 4 | **Find obstacles** | depth → 3-D points → remove the floor → what sticks up is an obstacle; holes below the floor = pits; 5–40 cm bumps = bricks | `obstacles_detection` → `/camera/obstacles`; `pit_detector` → `/camera/hazards`; → STVL voxels in Nav2's costmaps | 7.6, 9 |
| 5 | **Know which floor is safe** | only floor the camera has actually seen may be used for paths; the path ends at the edge of the seen floor and grows as the rover looks further | `map_combiner` → `/seen_map`, `/nav_map`; planner `known_only` | 9 |
| 6 | **Calibrate itself** | fits a plane to the floor → tilt + height | `camera_mount` | 7.4 |
| 7 | **Correct the wheels** | compares encoder distance with camera distance on straight drives | `wheel_scale` → rover_base `distance_scale` | 6 |
| 8 | **Show the driver** | the picture in the manual-drive window | `drive_camera` | 10 |

**Why does this matter?** Our rover has only this one depth camera (no lidar, no GPS), so its
limits shaped many decisions:
* It only looks **forward** → we removed Nav2's "back up" recovery (it reversed into an unseen
  rock in testing); the rover only reverses 30 cm slowly the way it came when wedged.
* The arena walls are **transparent** → the camera sees through them → the walls come from a fixed
  map (`arena_walls.yaml`), not from the camera.
* **Glare** (no depth on shiny spots) must not erase known obstacles → obstacles fade slowly
  (module 9).

## 7.6 From depth picture to obstacles
```mermaid
flowchart LR
    D["depth image<br/>15 / s"] --> PC["point_cloud_xyz<br/>→ /camera/cloud<br/>(3-D points)"]
    PC --> OD["obstacles_detection<br/>splits FLOOR from THINGS<br/>by surface direction"]
    OD -- "/camera/obstacles" --> STVL["Nav2 costmaps<br/>STVL voxels (3-D boxes, fade after 10 / 40 s)"]
    PC --> PD["pit_detector<br/>holes + flat bricks"]
    PD -- "/camera/hazards" --> STVL
```
* **obstacles_detection** (RTAB-Map tool) looks at the **direction of each small surface**: flat
  and facing up = floor, steep = obstacle. Better than "everything higher than 5 cm" because the
  floor is never perfectly flat.
* **pit_detector** (ours): points **below** the floor = a hole (pit); points 5–40 cm above = a low
  obstacle like a flat brick (too small for obstacles_detection).
* **STVL** (spatio-temporal voxel layer): marks 5 cm **voxels** (3-D pixels/boxes) where obstacles
  are; a voxel **fades** if the camera stops seeing it (10 s near the rover, 40 s in the big map) –
  so a wrongly seen "ghost" obstacle disappears by itself.

---------------------------------------------------------------------------------------------------
## 7.7 Rules for using the ZED 2
* Plug it **directly into a USB 3 port** (blue) – never into a hub. On a USB 2 hub it said
  "CAMERA NOT DETECTED".
* `nvidia-smi` must show the graphics card.
* The first start downloads the factory calibration from the internet – we keep a copy in
  `calibration/zed/` (install.sh puts it in place).
* Minimum distance ~0.3 m: closer things are not seen.
* Bad for depth: glare, shiny/transparent surfaces, plain surfaces without texture, darkness.

---------------------------------------------------------------------------------------------------
## Hands-on
**A. The simulated camera** (everyone):
```bash
ros2 launch rover_navigation sim_nav.launch.py
```
In RViz: **Add → By topic** → `/stereo/left/image_raw` → **Image** (the colour picture), then
`/stereo/depth/image_raw` → **Image** (the depth picture: dark = close, bright = far).
Then **Add → By topic** → `/camera/obstacles` → **PointCloud2**: obstacle points only.
In a terminal:
```bash
ros2 topic echo --once /stereo/left/camera_info --field k       # [fx, 0, cx, 0, fy, cy, 0, 0, 1]
ros2 topic hz /stereo/depth/image_raw      # up to 15 / s (less on a slow laptop - the simulation then runs slower)
```
Drive near a wall with **Nav2 Goal** and watch the depth picture change.

**B. Maths:** with fx = 531.66 px and B = 0.12 m – a rock has a disparity of 20 px. How far is it?
If the disparity is wrong by 1 px, how big is the error?
<details><summary>Answer</summary>

Z = 531.66 × 0.12 / 20 = 3.19 m. With 19 px: 3.36 m, with 21 px: 3.04 m → about ±16 cm.
</details>

**C. Demo station – the real ZED 2** (laptop with NVIDIA GPU, ZED in a USB 3 port, no rover needed):
* Stereolabs' own viewer (depth picture + 3-D view): `/usr/local/zed/tools/ZED_Depth_Viewer`
* Walk with the camera and build a 3-D map:
  ```bash
  ros2 launch rover_navigation zed_handheld.launch.py
  ```
* Obstacles as fading 3-D boxes (hold the camera level, walk towards a chair):
  ```bash
  ros2 launch rover_navigation zed_obstacles.launch.py
  ```

---------------------------------------------------------------------------------------------------
## Check yourself
<details><summary>1. Why does a stereo camera need TWO lenses to measure distance?</summary>

Distance comes from how much a point shifts between the two pictures (disparity). One picture
alone has no shift to measure.
</details>
<details><summary>2. Why do we ignore depth further than ~4 m for the map?</summary>

Depth error grows with the distance squared: at 4 m a 1-pixel mistake is already ~25 cm.
</details>
<details><summary>3. The map is almost all black (floor marked as obstacles). What is the first thing you check?</summary>

The camera mount (tilt/height) – a camera tilted down that the software thinks is level makes
the far floor look like a rising wall. Start facing open floor so `camera_mount` can measure it.
</details>
<details><summary>4. Name 4 of the 8 jobs the camera does for navigation.</summary>

Movement tracking, gyroscope, SLAM map + localisation, obstacles/pits, seen-floor planning,
self-calibration, wheel distance correction, picture for manual driving.
</details>
<details><summary>5. Why can the rover not see the arena walls, and how does it still avoid them?</summary>

They are transparent – the depth camera sees through them. The walls are drawn in a fixed map
(`arena_walls.yaml`) that Nav2 always uses; goals are also kept 0.9 m away from the walls.
</details>
