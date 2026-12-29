# ALL RUN COMMANDS - excavation rover (copy-paste)

New laptop? ONE command installs everything - see [section 6](#6-new-laptop) / [INSTALL.md](INSTALL.md).
Details: [VSLAM_GUIDE.md](VSLAM_GUIDE.md) (navigation, mission, camera) ·
[HARDWARE_GUIDE.md](HARDWARE_GUIDE.md) (Arduino, wiring, actuator).

---------------------------------------------------------------------------------------------------
## 0. EVERY new terminal - first this
```bash
source ~/rover_ws/rover_env.sh
```
Stop anything: **Ctrl+C** in its terminal (wheels and actuator stop).

---------------------------------------------------------------------------------------------------
## 1. The 4 main commands (each one SEPARATE - run only one of them at a time)

| what | command |
|---|---|
| **FULL AUTOMATIC RUN**: align with the tags, then dig -> berm -> dig ... until Ctrl+C (1e) | `ros2 launch rover_navigation real_nav.launch.py tag_align:=true mission:=dig` |
| **Navigation**: rover drives YOUR points clicked in RViz, in a loop | `ros2 launch rover_navigation real_nav.launch.py mission:=true` |
| **Actuator OUT** (extend, by itself, ~52 s) | `ros2 run rover_navigation actuator extend` |
| **Actuator IN** (retract, by itself, ~52 s) | `ros2 run rover_navigation actuator retract` |
| **Manual**: drive by hand with the camera picture + actuator by hand | `ros2 launch rover_navigation manual_drive.launch.py` |

### 1a. Navigation - clicking your points in RViz
```bash
ros2 launch rover_navigation real_nav.launch.py mission:=true
```
Wait for **MISSION READY** in the terminal, then in RViz (left, "Navigation 2" panel):
1. click **Waypoint / Nav Through Poses Mode**
2. click **Nav2 Goal** (top bar), then click on the map = point 1 (only the point counts)
3. **Nav2 Goal** again, click = point 2 ... as many as you want
4. click **Start Waypoint Following**

The rover drives 1 -> 2 -> ... -> last -> 1 -> ... until **Ctrl+C**. It counts as "arrived" within
15 cm of a point, facing any way, and drives straight on (no stop).
* New points while it drives: do steps 1-4 again - the new list replaces the old one.
* **Cancel** in the RViz panel = rover stops and waits for new points.
* Points closer than 0.9 m to an arena wall are moved inwards automatically.

Options (add to the command):
```bash
ros2 launch rover_navigation real_nav.launch.py mission:=true actuator:=true          # dig / dump with the actuator at the points
ros2 launch rover_navigation real_nav.launch.py mission:=true waypoints:=zones        # no clicking: excavation <-> construction loop
ros2 launch rover_navigation real_nav.launch.py mission:=true zone_wait:=10           # stop 10 s at each point
ros2 launch rover_navigation real_nav.launch.py mission:=true run_time:=600           # stop after 10 minutes
ros2 launch rover_navigation real_nav.launch.py mission:=true speed:=0.3 turn_speed:=1.5   # slower
ros2 launch rover_navigation real_nav.launch.py mission:=true port:=/dev/ttyACM1      # Arduino on another USB port
```
A **speed window** (2 sliders: driving m/s, turning rad/s) opens with real_nav - changed live,
also during the mission (`speed_window:=false` = don't open it).

### 1b. Actuator by itself (to check it - nothing else moves)
```bash
ros2 run rover_navigation actuator extend      # fully OUT  (always the whole 50 s + 2 s)
```
```bash
ros2 run rover_navigation actuator retract     # fully IN
```
```bash
ros2 run rover_navigation actuator stop
```
```bash
ros2 run rover_navigation actuator home        # fully in, from any position (~52 s)
```
```bash
ros2 run rover_navigation actuator 50%         # to 50 % of the stroke (estimated by time)
```
```bash
ros2 run rover_navigation actuator             # where is it now?
```
It prints the position every 2 s until it stops. **Ctrl+C = actuator stops.**
Works with nothing else running (talks to the Arduino over USB itself - close the Arduino Serial
Monitor first; other port: `--port /dev/ttyACM1`) and also while real_nav / manual_drive runs.

### 1c. Manual driving + actuator by hand (backup, no Nav2)
```bash
ros2 launch rover_navigation manual_drive.launch.py
```
Click into the camera window, then:

| key | does |
|---|---|
| **HOLD** Up / W | forward (stops when you let go) |
| **HOLD** Down / S | backward |
| **HOLD** Left / A, Right / D | spin left / right (two keys together = curve) |
| + / - | faster / slower (or the two sliders) |
| **E** (press once) | actuator EXTEND - moves by itself ~52 s |
| **R** (press once) | actuator RETRACT |
| **X** | stop the actuator |
| **Space** / red **STOP ALL** button | stop wheels AND actuator |

The actuator position (0 % = in, 100 % = out) is shown on the picture.
Options: `speed:=0.4 turn_speed:=1.5`, `port:=/dev/ttyACM1`, `camera:=false` (no ZED, keyboard only).
Closing the window or Ctrl+C ends it (wheels + actuator stop).

### 1d. COMPETITION START: rover placed anywhere in the Starting zone, facing any way
Add `tag_align:=true`. The rover finds itself with the ArUco tags on the Starting-zone walls, turns to
face the Excavation zone, and only then starts the map + navigation (+ mission):
```bash
ros2 launch rover_navigation real_nav.launch.py mission:=true tag_align:=true
```
**The rover TURNS ON THE SPOT BY ITSELF about 10-20 s after this command.** Keep everybody about 1 m
away. It needs about 50 cm free around its centre, and can slide 10-30 cm while it turns.
It always stops (~1.5 s) to look, then turns by one of these cases:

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

"About": it measures how it really stands from the line between the two tags (e.g. 172 deg instead of 180)
and turns exactly that much. `CHECK` in the terminal shows the turn measured by the gyro, the camera and
the wheel encoders (these always show more: the wheels slip in a turn).

A window **"START ALIGNMENT - camera"** shows the live picture: green frame = tag it sees, red text =
no picture / scrambled picture (`camera_window:=false` = no window). RViz stays nearly empty until
`ARENA ALIGNED`: map and navigation start only then.

What the terminal shows: `CASE ...` (what it sees + does) -> `TURN` (to the Excavation zone) -> `CHECK` ->
**`ARENA ALIGNED`** -> navigation starts.
Takes about 10-25 s. `ALIGN FAILED` = the rover stopped and navigation did NOT start; the line says why.

**The 4 tags** (DICT_4X4_50, black square 160 mm, centre 0.35 m above the floor, upright). "Corner" =
where the end wall and the side wall of the Starting zone meet:

| tag | wall | centre from the corner |
|---|---|---|
| 0 | end wall (behind the Starting zone) | 0.25 m |
| 1 | end wall | 1.40 m |
| 2 | side wall (Starting-zone side) | 0.25 m |
| 3 | side wall | 1.40 m |

* Standing in the zone, looking at the corner: end wall on the LEFT, side wall on the RIGHT.
* To practise: print [tags/start_tags_A4.pdf](tags/start_tags_A4.pdf) at **100 %** and measure the
  black square (160 mm). Keep the white border.
* The rover needs to know only which tag is on which WALL; a few cm off or a bit crooked is fine for the
  direction. For the position on the map the places matter (10 cm wrong = up to 10 cm off): if `CHECK`
  prints other distances than expected, hang the tags right or change
  `src/rover_navigation/config/start_tags.yaml`.
* 2 tags in view are best; 1 tag also works.
* Leave `tag_align` out = as before: YOU put the rover in the centre, facing the Excavation zone.

### 1e. FULL AUTOMATIC RUN: align, then dig + dump in a loop until Ctrl+C
```bash
ros2 launch rover_navigation real_nav.launch.py tag_align:=true mission:=dig
```
Rover anywhere in the Starting zone, facing any way, actuator anywhere. Keep everybody 1 m away.

1. **Align** (1d): it turns on the spot by itself until it faces the Excavation zone -> `ARENA ALIGNED`.
   Meanwhile the actuator goes fully IN (homing, ~52 s).
2. **To dig point 1** in the Excavation zone (around rocks / craters), turns to face the far wall.
3. **DIG**: actuator EXTENDS (~52 s) - the bucket scoops the sand in front of the rover.
4. **To P4** (between the Starting and the Construction zone), turns on the spot to **face the berm**.
5. **Straight in, slowly**, until the BUCKET is over the berm - every load at a **NEW spot** on the
   berm (a slight turn at P4: centre, 20 cm left, 20 cm right, 10 cm left, 10 cm right, 30 cm left,
   30 cm right, then again), always with the whole bucket inside the berm area.
6. **DUMP**: actuator RETRACTS (~52 s) - the sand drops on the berm.
7. **Reverses straight back to P4** (never turns on the sand pile), then to the **NEXT** dig point:
   back to 2 with dig point 2, 3, 4 ... - never the same point twice in a row.

Stop: **Ctrl+C** (wheels + actuator stop; the summary shows the loads and the dig points used).
Turns are measured with the ZED gyro; the straight drive into the berm and back is also counted by
the wheel encoders - never more than planned + 25 cm, even if the position on the map jumps.

**The dig points** (where the rover CENTRE stops; the bucket digs 0.5 m in front of it), 28 in all:

| | rover centre x | dig points (y, 40 cm apart) |
|---|---|---|
| row 1 | 7.5 m | 1 = 3.6, 2 = 3.2, ... 7 = 1.2 (going DOWN, towards the Construction side) |
| row 2 | 7.0 m | 8 = 1.2 ... 14 = 3.6 (going back UP, so each point is next to the last) |
| row 3, 4 | 6.5 m, 6.0 m | the same |

All 28 used -> it starts again at point 1 (digs deeper there). A dig point it cannot reach is
skipped. **P4** = (1.0, 2.25), **berm** = (1.0, 0.75).
Change them in `src/rover_navigation/config/dig_mission.yaml` (spacing, rows, P4, berm, bucket
reach, `dump_offsets` = the drop spots on the berm) - save, start again, no rebuild.
See the points + drop spots: `python3 -m rover_navigation.dig_plan`.
RViz "Mission points": grey = dug, yellow = the next one, blue = still to do, orange = P4 / berm
(small orange dots = the drop spots, the bright one is the next).

```bash
ros2 launch rover_navigation real_nav.launch.py tag_align:=true mission:=dig first_dig:=9   # restart: go on at dig point 9
ros2 launch rover_navigation real_nav.launch.py mission:=dig                    # rover put in the start centre by hand, facing the Excavation zone
ros2 launch rover_navigation real_nav.launch.py tag_align:=true mission:=dig actuator:=false   # drive the whole loop without the actuator (test)
ros2 launch rover_navigation real_nav.launch.py tag_align:=true mission:=dig run_time:=900      # stop after 15 min (no new trip if it would not finish)
```

---------------------------------------------------------------------------------------------------
## 2. More real-rover commands

### real_nav without the mission (you send goals yourself)
```bash
ros2 launch rover_navigation real_nav.launch.py                       # RViz "Nav2 Goal": click -> it drives there
ros2 launch rover_navigation real_nav.launch.py stored_map:=last      # straight lines only on the last stored map
ros2 launch rover_navigation real_nav.launch.py stored_map:=my_map    # a map you named with save_map
```
All real_nav options (`name:=value`):

| option | default | meaning |
|---|---|---|
| `mission` | false | true = start the mission (see 1a); **dig = automatic dig + dump loop (1e)** |
| `first_dig` | 1 | `mission:=dig`: dig point to start with (to go on after a restart) |
| `waypoints` | click | click = your RViz points; zones = excavation <-> construction |
| `actuator` | (empty) | true = dig at one point / dump at the next; empty = only with `mission:=dig`; false = never |
| `zone_wait` | 0 | seconds it stops at each point |
| `run_time` | 0 | mission seconds (0 = until Ctrl+C) |
| `speed`, `turn_speed` | 0.25, 2.8 | m/s, rad/s at the start |
| `speed_window` | true | open the speed sliders |
| `port` | /dev/ttyACM0 | Arduino USB port |
| `auto_calibrate` | true | measure camera tilt/height from the floor at the start (face open floor) |
| `stored_map` | (empty) | navigate on a saved map (`last` or a name) |
| `known_only` | true | paths only on floor the camera has seen |
| `live_map` | auto | plan on the camera map being built |
| `new_map` | true | false = continue the map in `database` |
| `start_x`, `start_y`, `start_yaw` | 1.0, 4.0, 0.0 | start position in the arena (start zone centre, facing +x) |
| `tag_align` | false | true = rover placed anywhere in the Starting zone: finds the wall tags, turns to the Excavation zone (see 1d) |
| `odom_source` | fused | fused = encoders + ZED; wheel_imu = encoders + ZED gyro only |
| `wheel_scale` | true | correct encoder distance with the camera (only checks after `calibrate_distance`) |
| `back_out` | true | wedged at a wall -> reverse 30 cm |
| `invert_drive` | (empty) | true = directions swapped (normally set in rover_base.yaml) |
| `cam_x` `cam_y` `cam_z` `cam_pitch` `cam_roll` | (empty) | camera mount by hand (normally measured) |
| `rviz` | true | false = no RViz |

### While real_nav runs (2nd terminal, `source ~/rover_ws/rover_env.sh` first)
```bash
ros2 run rover_navigation set_speed 0.4 1.5        # driving 0.4 m/s, turning 1.5 rad/s (no numbers = show)
ros2 run rover_navigation move                     # type 'x 2' / 'y -1' / 't 90' -> drives that far
ros2 run rover_navigation go_to_zone excavation    # one goal: excavation | construction | start | 5.0 2.5
ros2 run rover_navigation mission                  # the mission, if real_nav was started without mission:=true
ros2 run rover_navigation drive_camera             # the manual window (NOT while the mission runs)
ros2 run rover_navigation actuator extend          # actuator (NOT while mission actuator:=true runs)
```

### RViz distance is not the REAL distance? -> tape-measure calibration
real_nav running WITHOUT `mission:=true`, rover on the arena floor with 5 m of empty floor in front,
tape measure ready. 2nd terminal:
```bash
ros2 run rover_navigation calibrate_distance
```
It drives 4 m straight by itself, then you measure the real distance with the tape and type it in.
It shows what RViz / wheels / camera said and **fixes it** (applied now + saved in
`~/rover_maps/wheel_scale.yaml`, real_nav starts with it every time). Check it, driving back:
```bash
ros2 run rover_navigation calibrate_distance -4
```
Done when it says **"RViz is RIGHT"**. (`calibrate_distance 6` = 6 m, more accurate.)

### Maps
```bash
ros2 run rover_navigation save_map                 # name the last run: map_<date>_<time>
ros2 run rover_navigation save_map arena_run1      # your own name -> stored_map:=arena_run1
```
Every real_nav run is stored by itself in `~/rover_maps/runs/run_<date>_<time>.db`.

### Camera
```bash
ros2 run rover_navigation camera_calibrate         # measure the camera tilt/height by hand (rover facing open floor)
ros2 launch rover_navigation zed_handheld.launch.py   # ZED test without the rover: carry it, see the 3-D map
ros2 launch rover_navigation zed_obstacles.launch.py  # ZED test: obstacles in the costmap
```
ZED in a **USB 3** port (blue), not a hub.

---------------------------------------------------------------------------------------------------
## 3. Arduino (firmware)
Arduino IDE (installed by install.sh):
```bash
~/Applications/arduino-ide_2.3.9_Linux_64bit.AppImage
```
**File -> Open** `~/rover_ws/firmware/rover_base/rover_base.ino`, **Tools -> Board -> Arduino Mega or
Mega 2560**, **Tools -> Port -> /dev/ttyACM0**, **Upload**. Close the Serial Monitor before ROS.

| sketch in `firmware/` | for |
|---|---|
| `rover_base/rover_base.ino` | **THE one for ROS** (wheels + encoders + actuator) - must be on the Arduino |
| `actuator_test/actuator_test.ino` | actuator alone, Serial Monitor 9600: `1` = extend, `0` = retract |
| `motor_test`, `simple_motor_test`, `direction_test`, `forward_backward` | motor tests |
| `encoder_test`, `encoder_move` | encoder tests |

After a test sketch, upload `rover_base.ino` again.

Which USB port is the Arduino on?
```bash
ls /dev/ttyACM*
```
Motor / encoder direction test without ROS (rover_base.ino on the Arduino, wheels in the air):
```bash
python3 ~/rover_ws/firmware/wheel_test.py
```
Serial Monitor tests with rover_base.ino (115200 baud, "Newline"): `A E` extend, `A R` retract,
`A S` stop, `S` stop all (wheel tests: HARDWARE_GUIDE.md step 2).

### Hardware checks with ROS
```bash
ros2 launch rover_hardware robot.launch.py         # real rover (Arduino only, no camera) + RViz
ros2 launch rover_hardware twin.launch.py          # real rover -> RViz + Gazebo digital twin
ros2 run rover_hardware odom_check                 # how far the encoders THINK it drove / turned
ros2 topic echo /encoders/left/ticks               # encoder counts (also /encoders/right/ticks)
ros2 topic echo /actuator/position                 # actuator 0.0 (in) .. 1.0 (out)
```
Encoder counts for one wheel turn -> `counts_per_wheel_rev` in
`src/rover_hardware/config/rover_base.yaml`, then rebuild (section 5).

---------------------------------------------------------------------------------------------------
## 4. Simulation (no rover needed)
First `source ~/rover_ws/rover_env.sh` (NOT install/setup.bash: your ~/.bashrc has hotspot DDS
settings, with them the rover never appears in Gazebo). Only ONE simulation at a time (two = everything
4x slower). `true_position:=true` = demo: the simulated camera odometry gets lost after a few trips in the
plain simulated arena (Gazebo and RViz then disagree); with it the position comes straight from Gazebo.
The simulated rover has the DIGGING BUCKET at the front, like the real one: `extend` curls it UP
(scoops), `retract` turns it back DOWN (sand drops). `dig_time:=10` = one stroke takes 10 s (real: 50).
`ros2 run rover_navigation actuator extend` / `retract` also work in the simulation.
```bash
ros2 launch rover_navigation sim_nav.launch.py                   # Gazebo + camera map + Nav2 + RViz
ros2 launch rover_navigation sim_nav.launch.py mission:=true     # + the mission (your RViz points, as 1a)
ros2 launch rover_navigation sim_nav.launch.py mission:=dig dig_time:=10  # automatic dig + dump loop (1e), bucket stroke 10 s
ros2 launch rover_navigation sim_nav.launch.py tag_align:=true x:=0.8 y:=3.7 yaw:=2.5 mission:=dig dig_time:=10 true_position:=true   # WATCH the whole loop: DEMO, position from Gazebo (never lost)
ros2 launch rover_navigation sim_nav.launch.py mission:=true waypoints:=zones
ros2 launch rover_navigation sim_nav.launch.py world:=arena_test_rocks.sdf   # extra rocks
ros2 launch rover_navigation sim_nav.launch.py headless:=true    # no Gazebo window (lighter)
ros2 launch rover_navigation sim_nav.launch.py tag_align:=true x:=0.8 y:=3.7 yaw:=2.5   # start anywhere (1d): x, y in m, yaw in rad
ros2 launch rover_gazebo sim.launch.py                           # Gazebo + RViz only, drive by hand:
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true -r cmd_vel:=/diff_drive_controller/cmd_vel
ros2 run rover_encoders encoder_check --ros-args -p use_sim_time:=true   # drives 1 m, checks encoders
ros2 launch rover_description display.launch.py                  # robot model only (RViz, wheel sliders)
ros2 run rover_navigation make_arena_map                         # re-make the arena walls map
```

---------------------------------------------------------------------------------------------------
## 5. After changing code or a config file - rebuild
```bash
cd ~/rover_ws && colcon build --symlink-install
```
```bash
source ~/rover_ws/rover_env.sh
```
Only one package (faster): `colcon build --symlink-install --packages-select rover_navigation`

---------------------------------------------------------------------------------------------------
## 6. New laptop
ONE command (Ubuntu 24.04): downloads the project into `~/rover_ws` + installs everything.
On a laptop that already has `~/rover_ws` it gets the newest version (git pull) and builds it.
```bash
bash <(wget -qO- https://raw.githubusercontent.com/Emmanuel310306/rover_ws/main/install.sh)
```
If it says REBOOT: `sudo reboot`, then
```bash
cd ~/rover_ws && ./install.sh
```
Details: [INSTALL.md](INSTALL.md). It also puts this rover's calibration files in place (`calibration/`).

**Graphics card**: found by itself. RTX 20xx and newer -> ZED SDK 5.6. **GTX 10xx (e.g. GTX 1050)**
-> NVIDIA driver 580 + ZED SDK 5.0 + ZED driver 5.0 (the newest ones that still support it). The rover
code works with both. Check which ZED driver a laptop has (and its picture topic):
```bash
python3 -m rover_navigation.zed_names
```

**Not in git** (too big): the stored camera maps in `~/rover_maps/` (~19 GB). Only needed for
`stored_map:=...`. Copy them with a USB stick - on the OLD laptop (USB stick plugged in):
```bash
ls /media/$USER/
```
```bash
rsync -a --info=progress2 ~/rover_maps/ /media/$USER/USB_NAME/rover_maps/
```
(`USB_NAME` = the name `ls` showed). On the NEW laptop:
```bash
rsync -a --info=progress2 /media/$USER/USB_NAME/rover_maps/ ~/rover_maps/
```
Only the last map instead of all: copy the newest folder in `~/rover_maps/runs/` the same way.

---------------------------------------------------------------------------------------------------
## 7. Problems
| message / problem | do |
|---|---|
| `Cannot open /dev/ttyACM0 ... busy` | close the Arduino Serial Monitor / the other launch |
| `No such file /dev/ttyACM0` | Arduino not plugged in - `ls /dev/ttyACM*`, use `port:=...` |
| `Permission denied` on the port | log out and in once (group dialout), or reboot |
| NO CAMERA PICTURE / ZED not found | ZED into a USB 3 port (not a hub); `nvidia-smi` must show the GPU |
| `ros2: command not found` / package not found | `source ~/rover_ws/rover_env.sh` in this terminal |
| actuator does not move | `rover_base.ino` uploaded? (DIR pin 42, PWM 44); battery on |
| `ALIGN FAILED: no start tag seen` | tags on the walls, not covered (people standing in front?), no glare |
| `CHECK: tags 0 and 1 are 1.25 m apart ... says 1.15 m` | direction is fine; for an exact position measure the tags again (1d) |
| `the wheels do not turn` (it tries 3 times) | battery, motor switch / E-stop, Arduino USB plug |
| `no camera picture` / `picture is SCRAMBLED` | push the ZED plug fully in, other USB 3 port, no hub, other cable |
| alignment went wrong - why? | pictures + turning log of the last run: `~/.ros/arena_align/` |
| rover spins too much at turns | lower the turning speed in the speed window (e.g. 1.5) |
| RViz shows it drove further / less than it really did | `ros2 run rover_navigation calibrate_distance` (section 2) |
