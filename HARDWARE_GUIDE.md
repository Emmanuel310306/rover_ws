# Real Rover – Step-by-Step Hardware Guide (Laptop + Arduino Mega + 2× BTS7960 + 4 motors + 2 encoders)

```
 LAPTOP (ROS 2)  ──USB cable──>  ARDUINO MEGA  ──wires──>  BTS7960 LEFT   ──> left-front + left-back motors
   rover_base node                rover_base.ino            BTS7960 RIGHT  ──> right-front + right-back motors
                                  <── encoder wires ──      encoders on left-front and right-front motors
                     12 V BATTERY ──(fuse + switch)──> B+ / B- of both BTS7960 drivers
```
The laptop decides "how fast each side should turn". The Arduino makes the motors turn at
that speed and counts the encoder pulses. The laptop gets the counts back and shows them in RViz.

---------------------------------------------------------------------------------------------------
## STEP 0 – Things you need
- Arduino Mega 2560 + its USB cable
- 2× BTS7960 (IBT-2) motor drivers
- 4× PG28M395 motors, 2 of them with the SCX3530 encoder (front-left, front-right)
- 12 V battery (3S LiPo 11.1 V or 12 V lead-acid), **15 A fuse**, **ON/OFF switch**
- Jumper wires (female-male), thicker wire (at least 18 AWG / 1 mm²) for battery and motors
- Something to put under the rover so the **wheels are in the air** during the first tests

---------------------------------------------------------------------------------------------------
## STEP 1 – Wiring  (do ALL wiring with the battery DISCONNECTED and USB unplugged)

### 1a. LEFT BTS7960  (the side-by-side 8-pin header on the driver)
| BTS7960 pin | goes to Arduino Mega |
|---|---|
| RPWM  | pin **5** |
| LPWM  | pin **6** |
| R_EN  | pin **22** |
| L_EN  | pin **22** too (join R_EN and L_EN together) |
| R_IS, L_IS | nothing (leave empty) |
| VCC | **5V** |
| GND | **GND** |

### 1b. RIGHT BTS7960
| BTS7960 pin | goes to Arduino Mega |
|---|---|
| RPWM  | pin **9** |
| LPWM  | pin **10** |
| R_EN + L_EN | pin **23** |
| R_IS, L_IS | nothing |
| VCC | **5V** |
| GND | **GND** |

### 1c. Power side of each BTS7960 (the big screw terminals)
| terminal | goes to |
|---|---|
| B+ | battery **+** (through the fuse and switch) |
| B- | battery **–** |
| M+ / M- | motors of that side (next step) |

### 1d. Motors – two motors per driver, in parallel
(For the front motors with an encoder, the motor power goes through the encoder's OUT1/OUT2 pins – see 1e.)
- LEFT driver M+ → left-front OUT1 (or red wire) **and** red wire of left-back motor
- LEFT driver M- → left-front OUT2 (or black wire) **and** black wire of left-back motor
- Same for the RIGHT driver with the right motors.
- If later one motor turns the opposite way to its partner, swap **only that motor's** two wires.

### 1e. Encoders (SCX3530 – 6 pins: VCC, GND, OUT1, OUT2, CHANNEL A, CHANNEL B)
The encoder board sits on the back of the motor and has TWO jobs, so it has two groups of pins:

| encoder pin | what it is | LEFT-FRONT encoder goes to | RIGHT-FRONT encoder goes to |
|---|---|---|---|
| VCC | power for the hall sensors | Mega **5V** | Mega **5V** |
| GND | ground | Mega **GND** | Mega **GND** |
| **CHANNEL A** | encoder signal A | Mega pin **2** | Mega pin **18** |
| **CHANNEL B** | encoder signal B | Mega pin **3** | Mega pin **19** |
| OUT1 | motor power (to the motor coil) | LEFT BTS7960 **M+** | RIGHT BTS7960 **M+** |
| OUT2 | motor power (to the motor coil) | LEFT BTS7960 **M-** | RIGHT BTS7960 **M-** |

- **OUT1 / OUT2 carry 12 V motor power. NEVER connect them to the Arduino.**
- The two motors WITHOUT an encoder (left-back, right-back) connect with their own two wires to the
  same M+ / M- of their side (in parallel with OUT1 / OUT2 of the front motor).
- The encoder pins MUST be 2, 3, 18, 19 – these are the Mega "interrupt" pins that can count fast pulses.

**Check before connecting (2 minutes with a multimeter, battery OFF):**
1. Resistance mode between OUT1 and OUT2 → a few ohms (1–20 Ω) = it is the motor coil. ✔
2. Power only VCC (5V) and GND from the Mega. Voltage mode between CHANNEL A and GND, turn the
   wheel slowly by hand → the reading jumps between ~0 V and ~5 V. Same for CHANNEL B. ✔
   (If your board's label/seller sheet says something different, follow the label.)

### 1f. Important rules
- **Never** connect the 12 V battery to the Arduino 5V pin.
- The Arduino gets its power from the laptop USB cable.
- All GNDs must be connected together (Arduino GND ↔ both BTS7960 GND).

### 1g. Linear actuator – SmartElex 15D motor driver (channel 1)
**DIP switches on the 15D: 1 = OFF (0), 2 = OFF (0), 3 = ON (1), 4 = OFF (0)** → PWM mode,
independent, linear (from the 15D manual's "Motor Driver Modes" table). Set them with the power OFF.

| SmartElex 15D | goes to |
|---|---|
| **PWM1** (5-pin header: GND, PWM2, DIR2, PWM1, DIR1) | Mega pin **44** (speed, PWM) |
| **DIR1** | Mega pin **42** (direction: LOW = extend) |
| **GND** (same 5-pin header) | Mega **GND** |
| **PWM2, DIR2** (channel 2, not used) | nothing |
| **VIN** (power terminal) | battery **+** (through its own **10 A fuse** and the ON/OFF switch) |
| **GND** (power terminal) | battery **–** |
| **M1A / M1B** | the actuator's two wires |
| M2A / M2B | nothing |

- The 15D takes **7–28 V**: the 12 V rover battery is fine. It has no 5 V pin for the Arduino - don't
  power anything from it.
- **GND of the 15D must be joined to the Arduino GND** (like the BTS7960s).
- Full stroke: **50 s out, 50 s in** (measured 24-Dec with `firmware/actuator_test/actuator_test.ino`:
  Serial Monitor 9600, `1` = extend, `0` = back). There is no position sensor: the Arduino ESTIMATES
  the position from time (0 % = fully in, 100 % = fully out). A full extend / retract ALWAYS runs the
  whole 50 s + 2 s (like actuator_test.ino), so it reaches the end even if the estimate is wrong -
  the actuator's own end/limit switches stop the motor there. Times are `ACT_EXTEND_MS` /
  `ACT_RETRACT_MS`, power `ACT_POWER` (230) in `rover_base.ino`.
- The wheels' 0.5 s safety stop (laptop stopped talking) does NOT cut a running actuator move; it
  ends by itself after its travel time. `S` / `A S` stop it at once.
- Test (Serial Monitor, 115200, "Newline", battery ON): `A E` → it must EXTEND, the `A <pos> 1` lines
  count up to 100. `A R` → retracts. `A S` → stop. Extends when you typed `A R`? Swap M1A/M1B (or set
  `INVERT_ACTUATOR = true`). The 15D test buttons (M1A/M1B) move it by hand too.
- **Separate command** (rover_base.ino on the Arduino):
  `ros2 run rover_navigation actuator extend` (or `retract`, `stop`, `home`, `50%`; nothing = where
  is it). Shows the position every 2 s until it stops; Ctrl+C = stop. With real_nav / manual_drive
  running it goes through ROS; with nothing running it opens the USB port itself (`--port
  /dev/ttyACM1` for another port; close the Serial Monitor first).
- **In the manual-drive window** (`ros2 launch rover_navigation manual_drive.launch.py`): `E` =
  extend, `R` = retract, `X` = stop actuator (or the buttons), `Space` = stop wheels + actuator; the
  position is shown on the camera picture.
- From ROS by hand: `ros2 topic pub --once /actuator/command std_msgs/msg/String "{data: extend}"`
  (`retract`, `home`, `stop`, or a % like `"50"`); position on `/actuator/position` (0.0-1.0).

---------------------------------------------------------------------------------------------------
## STEP 2 – Put the program on the Arduino
1. Install the Arduino IDE (if not installed): https://www.arduino.cc/en/software  (AppImage for Linux).
2. Plug the Mega into the laptop with USB (battery still OFF).
3. Open the file: `~/rover_ws/firmware/rover_base/rover_base.ino`
4. Menu **Tools → Board → Arduino Mega or Mega 2560**.
5. Menu **Tools → Port → /dev/ttyACM0** (it may be ttyACM1).
6. Click **Upload** (the → arrow). Wait for "Done uploading".

If the port is greyed out / "permission denied": run `sudo usermod -aG dialout $USER` and log out/in
(your user is already in dialout, so this should be fine).

---------------------------------------------------------------------------------------------------
## STEP 3 – Test the ENCODERS by hand (battery still OFF)
1. In the Arduino IDE: **Tools → Serial Monitor**. Bottom right: set **115200 baud** and **Newline**.
2. You will see lines like `E 0 0 12345` → `E <left count> <right count> <time>`.
3. Slowly turn the **left-front wheel FORWARD** (the way it turns when the rover drives forward).
   - The **first number** must change and go **UP** (positive).
   - If it goes DOWN → in the .ino set `INVERT_LEFT_ENCODER` to the opposite (`true`↔`false`), upload again.
   - If it does not change at all → check the CHANNEL A / CHANNEL B / VCC / GND wires of the left encoder.
4. Do the same with the **right-front wheel** and the **second number** (`INVERT_RIGHT_ENCODER`).
5. **Measure the real counts per wheel turn** (very important):
   - type `R` + Enter (counts go to 0)
   - put a tape mark on the wheel, turn it **exactly 1 full turn** forward
   - read the number, e.g. `2501`
   - `counts_per_motor_rev = that number ÷ 52.1` (e.g. 2501 ÷ 52.1 = 48.0)
   - write this value in **both** files:
     `src/rover_encoders/config/encoders.yaml` and `src/rover_hardware/config/rover_base.yaml`
   - also put `MAX_TICKS_PER_SEC = number × 94 ÷ 60` in the .ino (e.g. 2501×94/60 = 3918).

---------------------------------------------------------------------------------------------------
## STEP 4 – Test the MOTORS (wheels in the air!)
1. Put the rover on a box so **no wheel touches the ground**.
2. Switch the battery ON.
3. In the Serial Monitor type (each followed by Enter). The motors stop by themselves after 0.5 s,
   so type the command, watch, and type it again if needed:

| type | what should happen |
|---|---|
| `P 80 0` | both LEFT wheels turn FORWARD, left count goes UP |
| `P 0 80` | both RIGHT wheels turn FORWARD, right count goes UP |
| `P -80 -80` | all wheels BACKWARD, both counts go DOWN |
| `S` | stop |

4. Fixes:
   - a whole side turns backward → flip `INVERT_LEFT_MOTOR` / `INVERT_RIGHT_MOTOR` in the .ino, upload again.
   - only ONE motor of a side turns the wrong way → swap that motor's two wires at M+/M-.
   - motors only hum at `P 80` → try `P 120`; if that works raise `MIN_PWM` in the .ino.
5. Test speed control: `V 1000 1000` → both sides should turn steadily at ~24 rpm
   (1000 ticks/s ÷ 2500.8 × 60).
6. **Close the Serial Monitor** when you are done (ROS cannot use the port while it is open).

---------------------------------------------------------------------------------------------------
## STEP 5 – Run the rover from ROS 2 on the laptop
Terminal 1:
```bash
cd ~/rover_ws && colcon build --symlink-install
source ~/rover_ws/rover_env.sh
ls /dev/ttyACM*                                   # see the port name
ros2 launch rover_hardware robot.launch.py port:=/dev/ttyACM0
```
You should see `Connected to Arduino on /dev/ttyACM0`, and RViz opens with the rover in the start zone.

Terminal 2 (drive with the keyboard, HOLD the key down: `i` forward, `,` back, `j`/`l` turn, `k` stop):
```bash
source ~/rover_ws/rover_env.sh
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true -r cmd_vel:=/diff_drive_controller/cmd_vel
```
**`i` drives BACKWARD and `j` turns RIGHT?** (both swapped) -> in `src/rover_hardware/config/rover_base.yaml`
set `invert_drive: true`, restart terminal 1. (`q`/`z` in the teleop window = faster/slower.)

In RViz: the text above the front wheels shows the **real encoder ticks, rpm and metres**,
the wheels of the 3-D model turn, and the model moves with the real rover.

Check from a terminal:
```bash
ros2 topic echo /encoders/left/ticks
ros2 run rqt_plot rqt_plot /encoders/left/rpm/data /encoders/right/rpm/data
```

---------------------------------------------------------------------------------------------------
## STEP 6 – Calibrate on the floor
1. Mark **1 m** on the floor with tape. Put the rover on the start mark.
2. Drive straight with teleop until the RViz text says `+1.00 m`.
3. Measure where it really stopped:
   - it really drove further (e.g. 1.05 m) → the wheel is bigger: `wheel_radius = 0.075 × 1.05`
   - it really drove less → make `wheel_radius` smaller in the same way.
   Change `wheel_radius` in `rover_base.yaml` and `encoders.yaml`.
4. Turn 360° on the spot; if RViz shows more/less than one turn, change `wheel_separation`
   in `rover_base.yaml` (skid-steer rovers usually need a bigger value than 0.52, e.g. 0.6–0.8).

---------------------------------------------------------------------------------------------------
## Troubleshooting
| problem | fix |
|---|---|
| `Cannot open /dev/ttyACM0` | Serial Monitor still open → close it. Or port is ttyACM1 → `port:=/dev/ttyACM1` |
| Connected but counts are always 0 | encoder wiring / 5V / GND; test again with Serial Monitor |
| Rover jerks or oscillates | lower `KP` and `KI` in the .ino (e.g. 0.02 / 0.03) |
| Rover too slow to react | raise `KP` a bit (0.04–0.05) |
| Rover stops when I let go of the key | normal safety stop (0.5 s without a command). HOLD the key down to keep driving (same in simulation) |
| Teleop `i` turns the rover LEFT (or RIGHT) instead of forward, but RViz shows forward | one side runs backward with its encoder also reversed. Flip BOTH `INVERT_<side>_MOTOR` and `INVERT_<side>_ENCODER` for that side in rover_base.ino (16-Dec: left side flipped) |
| Upload fails: `timeout communicating with programmer` / `unable to open port` | a ROS launch (rover_base) is still using the USB port. Ctrl+C every ROS terminal, then upload |
| `Device or resource busy` in the ROS terminal | the Arduino Serial Monitor is open. Close it (only ONE program can use the port) |
| Serial Monitor: 3rd number keeps counting up | normal: `E <left> <right> <time in ms since Arduino start>` |
| RViz rover far away from Gazebo rover | Arduino restarted (re-plug / upload) - now ignored by rover_base; if it still happens, restart the launch |
| Nothing found in ROS / RViz empty | you forgot `source ~/rover_ws/rover_env.sh` in that terminal |

---------------------------------------------------------------------------------------------------
## STEP 7 – See the REAL encoders in RViz AND Gazebo (digital twin)
```
real wheel turns -> encoder -> Arduino (rover_base.ino) -> USB -> laptop
   -> RViz: real ticks / rpm / metres, 3-D wheels turn
   -> Gazebo: the simulated rover's wheels turn at the same speed
```
1. Upload **rover_base.ino** to the Mega (not encoder_move / motor_test – ROS only talks to rover_base).
2. Close the Arduino Serial Monitor and any open Gazebo window.
3. Terminal 1:
   ```bash
   cd ~/rover_ws && colcon build --symlink-install
   source ~/rover_ws/rover_env.sh
   ros2 launch rover_hardware twin.launch.py port:=/dev/ttyACM0
   ```
4. Turn a front wheel by hand (or drive with teleop in Terminal 2, see STEP 5):
   RViz text above the wheels changes, and in Gazebo the rover's wheels turn and it moves.

### STEP 7 – If Gazebo does NOT move but RViz does
Cause found on 16-Dec: **an old Gazebo was still running** from an earlier run. Two Gazebos with the same
arena fight each other, so the rover gets spawned into / shown from the wrong one and never moves.
- Fixed in `twin.launch.py`: the twin's Gazebo now uses its own private channel (`GZ_PARTITION=rover_twin`),
  and at start it prints `ANOTHER GAZEBO IS ALREADY RUNNING` if an old one exists.
- Before every launch, close everything old:
  ```bash
  pkill -f "gz sim"
  ```
- Check where the Gazebo rover is (run twice while turning a wheel – the numbers should change):
  ```bash
  source ~/rover_ws/rover_env.sh
  GZ_PARTITION=rover_twin gz model -m rover -p
  ```
- Teleop in the twin drives the **real** motors (battery ON). Gazebo only copies the real wheels, so with
  the battery OFF teleop moves nothing anywhere. To drive Gazebo **without** the real rover, use the
  simulation instead: `ros2 launch rover_gazebo sim.launch.py` (STEP 5 teleop command works there too).

---------------------------------------------------------------------------------------------------
## STEP 8 – Calibrate distance and turning (real rover ON THE FLOOR)
**Camera first:** `ros2 run rover_navigation camera_calibrate` (with real_nav running, rover on flat
floor, 2 m of empty floor ahead) measures how the ZED is tilted and how high it is, and saves it to
`~/rover_maps/camera_mount.yaml` - see VSLAM_GUIDE.md section 9 Step 2. A wrong camera tilt marks
the floor as obstacles; that is NOT fixed by the wheel numbers below.

All calibration is in ONE file: `src/rover_hardware/config/rover_base.yaml`
(RViz and Gazebo both follow it; Gazebo copies RViz's motion and corrects its own drift).
After changing it: Ctrl+C the launch and start it again (no rebuild needed).

Terminal 1: `ros2 launch rover_hardware twin.launch.py port:=/dev/ttyACM0`
Terminal 2: teleop (STEP 7)
Terminal 3:
```bash
source ~/rover_ws/rover_env.sh
ros2 run rover_hardware odom_check
```
`odom_check` starts at 0 and shows what the rover THINKS it did. Restart it (Ctrl+C, run again) before each test.

### 8-0. Encoder counts for ONE wheel turn (do this first)
1. Arduino IDE Serial Monitor (115200 baud, real_nav NOT running): the `E` lines show the encoder
   counts (first number = left, second = right).
2. Put a tape mark on a wheel with an encoder, turn that wheel by hand exactly ONE full turn
   forwards, and read how much its number changed (do it twice, take the average).
3. Put that number in `rover_base.yaml`: `counts_per_wheel_rev: <number>`
   (0 = the old 48 x 52.1 = 2500.8). The camera-measured correction below then starts again.

### BEST: tape-measure calibration with real_nav (27-Dec) - RViz distance = real distance
RViz showed the rover drove 9 m, the real rover drove less: the RViz position mixes the wheel
encoders (datasheet counts, slip on sand) with the camera. Fix it with a tape measure:
1. Terminal 1: `ros2 launch rover_navigation real_nav.launch.py` (NO `mission:=true`), wait for READY.
2. Rover on the arena floor, 5 m of empty floor in front. Terminal 2:
   ```bash
   ros2 run rover_navigation calibrate_distance
   ```
3. Stick a tape mark under one point of the rover (e.g. centre of the front-left wheel), press Enter:
   it drives 4 m straight by itself and stops. Mark the same point again, measure mark to mark,
   type it (e.g. `3.42`).
4. It prints RViz / wheel encoders / camera vs the real distance, e.g.
   `wheel encoders 4.77 m  real 4.05 m  +17.6 %`, and fixes it:
   * wheels -> `distance_scale` changed NOW in rover_base + saved in `~/rover_maps/wheel_scale.yaml`
     (real_nav starts with it; `wheel_scale` below then only checks - the tape wins)
   * camera more than 5 % off too -> real_nav uses the camera only for TURNING from its next start
     (it says "Restart real_nav")
5. Check: `ros2 run rover_navigation calibrate_distance -4` (drives back). Done at "RViz is RIGHT".
Other laptop: `cp ~/rover_maps/wheel_scale.yaml ~/rover_ws/calibration/` and commit it -
`install.sh` puts it in place on the new laptop. Delete `~/rover_maps/wheel_scale.yaml` to start again.

### Automatic: the CAMERA corrects the distance (real_nav, 23-Dec)
In RViz the rover reached the end of the arena while the real rover stopped before it: the
encoders said it had driven further than it really had (slip on sand, counts not exact). Now
`real_nav` starts **wheel_scale**: while the rover drives straight it compares the encoder distance
with the ZED camera's own tracking (the camera is the reference) and corrects the encoder distance
LIVE, e.g. log `encoders 3.62 m, camera 3.10 m -> encoders count 17 % too far: distance scale
1.000 -> 0.856 (saved)`. Saved in `~/rover_maps/wheel_scale.yaml` (the next start begins with it;
delete it to measure again). The rover position (EKF) also trusts the camera more than the wheels
for distance. 8a below by hand is still a good check (`wheel_scale:=false` switches it off).

### 8a. Distance -> wheel_radius
1. Mark the floor at the front wheel. Restart odom_check.
2. Hold `i` and drive straight about 2 m. Measure the REAL distance with a tape.
3. new `wheel_radius` = 0.075 x REAL distance / odom_check distance
   e.g. real 1.80 m, odom_check 2.00 m -> 0.075 x 1.80 / 2.00 = 0.0675
4. Put it in rover_base.yaml, restart, repeat once to check (should match within a few cm).

### 8b. Turning -> wheel_separation   (do 8a first)
1. Put a tape line on the floor along the rover. Restart odom_check.
2. Hold `j` until the REAL rover has turned exactly ONE full turn (360 deg, back on the tape line).
3. new `wheel_separation` = 0.52 x odom_check angle / 360
   e.g. odom_check shows +540 deg -> 0.52 x 540 / 360 = 0.78
4. Put it in rover_base.yaml, restart, repeat once to check.
