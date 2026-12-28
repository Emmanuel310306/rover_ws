# Module 5 – The real hardware: Arduino, motor drivers, encoders, PID, the actuator

**Goal:** understand how a speed command from the laptop becomes turning wheels, how we measure the
wheels, and how the digging actuator is driven – and be able to test the hardware safely.
**Time:** ~2 h. **Needs:** your laptop (maths + reading); the rover at a **demo station**.
Wiring details (pins, colours): [HARDWARE_GUIDE.md](../HARDWARE_GUIDE.md).

---------------------------------------------------------------------------------------------------
## 5.1 The big picture
```mermaid
flowchart LR
    L["LAPTOP<br/>(the brain: camera, map, Nav2)<br/>node rover_base"] -- "USB cable<br/>text lines 'V 1327 1327'" --> A["ARDUINO MEGA<br/>(the reflexes: fast + exact timing)<br/>rover_base.ino"]
    A -- "'E 52031 51877 123456'<br/>(wheel counts, 50 / s)" --> L
    A -- "PWM + direction" --> BL["BTS7960 LEFT<br/>(power switch)"]
    A -- "PWM + direction" --> BR["BTS7960 RIGHT"]
    BL --> ML["left-front + left-back motors"]
    BR --> MR["right-front + right-back motors"]
    ML -. "encoder on left-front" .-> A
    MR -. "encoder on right-front" .-> A
    A -- "PWM + direction" --> SE["SmartElex 15D"] --> ACT["linear actuator<br/>(dig / dump)"]
    BAT["12 V battery<br/>fuse + switch"] --> BL & BR & SE
```
**Why two computers?** The laptop is great at heavy thinking (camera, maps), but it is not good
at exact, fast timing – Linux may pause a program for a few milliseconds. The **Arduino** does the
"reflexes": it counts every encoder pulse and corrects the motor power **50 times a second**,
always on time. The laptop only says *how fast*; the Arduino makes it happen.

---------------------------------------------------------------------------------------------------
## 5.2 Motor drivers (BTS7960) and PWM
* An Arduino pin gives **5 V and a tiny current** – a motor needs **12 V and several amps**. The
  **BTS7960** is a big electronic **switch** (an "H-bridge") that connects the battery to the motor
  when the Arduino says so – and can **reverse** the current to turn the motor backwards.
* **PWM** (pulse width modulation) = switching the power on and off very fast (thousands of times a
  second). On 50 % of the time ≈ half speed. The Arduino writes a number **0 – 255**
  (0 = off, 255 = always on) = the **"power"**. Below ~25 the motors only hum (`MIN_PWM = 25`).
* Our 4 motors: the two on each side are wired **together** to one driver – so the rover has two
  "sides", left and right.

## 5.3 Encoders – counting wheel turns
* An **encoder** is a small magnet disc + 2 sensors on the motor shaft. Every bit of turning gives
  a pulse. **Two** sensors (channel A and B, slightly offset) also tell the **direction** – which
  one pulses first.
* The Arduino counts pulses with **interrupts** (it drops everything for a microsecond on each
  pulse – so none are missed). That is why the encoders MUST be on Mega pins **2, 3, 18, 19**.
* Numbers: **48 counts per motor turn × gearbox 52.1 = 2500.8 counts per wheel turn**
  (set `counts_per_wheel_rev` in `rover_base.yaml` once it has been measured on the real wheel).
  One wheel turn = 2π × 0.075 m = **0.471 m** → one count ≈ 0.19 mm.
* Only the **front** motors have encoders; each side's front wheel stands for its side.

## 5.4 PID – keeping the speed right (cruise control)
The laptop asks for "1327 counts per second". Sand, a slope or a low battery change how fast the
wheels really turn for the same power. So the Arduino works like a car's **cruise control**:
every 20 ms it compares **wanted** speed with **measured** speed (from the encoders) and adjusts
the power:
```
power = feed-forward  +  P × error  +  I × (sum of past errors)
        "a good guess"   "too slow now?   "still too slow for a while?
                          push more"        push more and more"
```
* **feed-forward** = wanted / top speed × 255 (top speed 3918 counts/s = 94 rpm).
* **P** (`KP = 0.03`) reacts to the error now; **I** (`KI = 0.06`) removes errors that stay.
  (The "D" of PID is not used – PI is enough here.)
* **Anti-windup** (added 24-Dec, a real lesson – module 11): when the motor is already at full
  power, the "I" sum must stop growing, otherwise it keeps the motors at full power long after
  the laptop says "slow down" – the rover kept spinning past its target.

## 5.5 The serial "language" between laptop and Arduino
USB, 115200 baud, plain text lines (you can type them yourself in the Serial Monitor):

| laptop → Arduino | means |
|---|---|
| `V <left> <right>` | wanted wheel speeds in counts/second (PID, closed loop) – sent 20× per second |
| `P <left> <right>` | raw power −255 … 255, no PID (for testing) |
| `S` | stop everything (wheels AND actuator) |
| `R` | reset the counters to 0 |
| `A E` / `A R` | actuator fully extend (dig) / fully retract (dump) |
| `A H` / `A S` / `A 50` | actuator home (fully in) / stop / go to 50 % |

| Arduino → laptop | means |
|---|---|
| `E <left_count> <right_count> <ms>` | wheel counts, 50 times per second |
| `A <position %> <1 / -1 / 0>` | actuator position estimate + extending / retracting / stopped, 5× per second |

**Safety:** if no `V`/`P` line arrives for **0.5 s** (laptop crashed, cable pulled), the Arduino
stops the wheels by itself.

## 5.6 rover_base – the laptop side
[src/rover_hardware/rover_hardware/rover_base_node.py](../src/rover_hardware/rover_hardware/rover_base_node.py)
is the "translator" node:
1. **subscribes** to `/diff_drive_controller/cmd_vel` (`v`, `w`) → computes each side
   (module 4's formula) → converts to counts/s → sends `V left right`:
   ```
   wheel turn speed (rad/s) = side speed (m/s) / wheel radius (0.075 m)
   counts per second        = wheel turn speed / (2π) × 2500.8
   ```
2. **reads** the `E` lines → **wheel odometry** (module 6) → publishes it + the counts
   (`/encoders/left/ticks` ...);
3. **actuator**: subscribes to `/actuator/command` ("extend", "retract", "stop", "home", "50") →
   sends `A ...`; publishes `/actuator/position` (0.0 – 1.0) and `/actuator/state`;
4. settings in [rover_base.yaml](../src/rover_hardware/config/rover_base.yaml): `port`,
   `wheel_radius 0.075`, `wheel_separation 0.52`, `max_wheel_speed 9.84` rad/s,
   `cmd_timeout 0.5`, `invert_drive` / `swap_sides` (if forward/back or left/right are swapped).

## 5.7 The linear actuator (dig / dump)
* Driven by a **SmartElex 15D** motor driver (DIP switches 1 = OFF, 2 = OFF, 3 = ON, 4 = OFF =
  "PWM mode"). Direction pin **42** (LOW = extend), power pin **44** (power 230).
* A full stroke takes **50 s**. It has **no position sensor**, so the Arduino **estimates** the
  position by time (50 s = 100 %). A full extend / retract always runs the whole 50 s + 2 s
  extra, so it surely reaches the end even if the estimate was wrong.
* Before reversing, it pauses 200 ms (protects the motor and driver).
* Test sketch that first proved the actuator works:
  [firmware/actuator_test/actuator_test.ino](../firmware/actuator_test/actuator_test.ino)
  (Serial Monitor 9600: `1` = extend, `0` = retract).

## 5.8 The firmware files
| file (`firmware/`) | use |
|---|---|
| `rover_base/rover_base.ino` | **the real program** – must be on the Arduino for ROS |
| `actuator_test/` | actuator alone |
| `motor_test/`, `simple_motor_test/`, `direction_test/`, `forward_backward/` | first motor tests |
| `encoder_test/`, `encoder_move/` | encoder tests |
| `wheel_test.py` | laptop script (no ROS): drives forward / back / spin left / spin right and reports the counts |

---------------------------------------------------------------------------------------------------
## 5.9 SAFETY RULES (learn them by heart)
1. Wire only with the **battery OFF** and USB unplugged. **Never** 12 V to the Arduino.
2. First tests with the **wheels in the air** (rover on a box).
3. One person always has a hand on the **battery switch** while the rover moves.
4. **Ctrl+C** in the launch terminal stops everything; the Arduino stops the wheels 0.5 s later
   by itself. The actuator: `X` in the manual window or `ros2 run rover_navigation actuator stop`.
5. Only ONE program can use the Arduino's USB port: **close the Arduino Serial Monitor** before
   starting ROS ("port busy").

---------------------------------------------------------------------------------------------------
## Hands-on
**A. Maths (everyone, paper or Python)** – use r = 0.075 m, wheel separation 0.52 m,
2500.8 counts per wheel turn:
1. The rover should drive straight at 0.25 m/s. How many counts/s does `rover_base` send?
2. It should spin on the spot at 2.8 rad/s. How fast does each side's ground move? Is it below
   the motor limit of 94 rpm?
3. The left counter went up by 5000, the right by 5000. How far did the rover drive?
4. Left +1000, right +3000 counts. Which way did it turn, and by how many degrees?

<details><summary>Answers</summary>

1. 0.25 / 0.075 = 3.33 rad/s → 3.33 / (2π) × 2500.8 = **≈ 1327 counts/s** (`V 1327 1327`).
2. 2.8 × 0.26 = **0.728 m/s** per side → 0.728 / 0.075 = 9.71 rad/s = **92.7 rpm** – just below
   94 rpm. That is why 2.8 rad/s is our maximum spin speed.
3. 5000 / 2500.8 = 2 wheel turns × 0.471 m = **0.94 m**.
4. left 1000 counts = 0.188 m, right 3000 = 0.565 m → turned **left** by
   (0.565 − 0.188) / 0.52 = 0.725 rad = **≈ 42°** (and moved (0.188 + 0.565) / 2 = 0.38 m).
</details>

**B. Demo station (with the rover, wheels in the air, one pair at a time)**
1. Upload: Arduino IDE → open `~/rover_ws/firmware/rover_base/rover_base.ino` → Board "Arduino
   Mega or Mega 2560" → Port `/dev/ttyACM0` → **Upload**.
2. Serial Monitor (115200, "Newline"): type `P 80 80` (both sides forward slowly for 0.5 s),
   `A E` (actuator extends – watch `A <pos> 1` count up), `A S` (stop). Close the Serial Monitor.
3. Wheel test without ROS:
   ```bash
   python3 ~/rover_ws/firmware/wheel_test.py
   ```
4. With ROS – the rover + RViz model, then drive with the manual window (module 10):
   ```bash
   ros2 launch rover_hardware robot.launch.py
   ```
   2nd terminal: `ros2 run rover_hardware odom_check` (how far the encoders think it went) and
   `ros2 topic echo /encoders/left/ticks`.
5. Actuator by itself:
   ```bash
   ros2 run rover_navigation actuator extend
   ```
   (Ctrl+C stops it.)
6. **Digital twin:** the real rover's encoders move a virtual rover in Gazebo + RViz:
   `ros2 launch rover_hardware twin.launch.py`

---------------------------------------------------------------------------------------------------
## Check yourself
<details><summary>1. Why can the laptop not drive the motors directly?</summary>

The laptop has no motor outputs and its timing is not exact enough; the motors need 12 V and
amps. Arduino (timing, counting) + BTS7960 (power switch) do that.
</details>
<details><summary>2. Why two encoder channels (A and B)?</summary>

One channel only counts pulses; with two slightly offset ones, the order (A first or B first)
tells the direction of turning.
</details>
<details><summary>3. What happens if the USB cable is pulled while the rover drives?</summary>

No `V` command for 0.5 s → the Arduino stops the wheels by itself. A running actuator move
finishes by itself (max 52 s) – `S` / `A S` stop it.
</details>
<details><summary>4. Why does a full actuator extend always take 52 s, even if it is already half out?</summary>

There is no position sensor – the position is only estimated by time. Running the full time
guarantees it reaches the end even if the estimate is wrong (e.g. after the Arduino restarted
and assumed 0 %).
</details>
