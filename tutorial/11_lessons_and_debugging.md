# Module 11 – Lessons learned and how to find problems

**Goal:** learn from the real problems we hit while building this rover, and get a step-by-step
method + toolbox for finding the next ones.
**Time:** ~1.5 h. **Needs:** your laptop.

> Robots almost never fail with a clear error message. They "just do something strange". The
> skill is turning "it spins around for no reason" into "the motor controller keeps full power
> 0.5 s too long". Every problem below started as a "strange" symptom.

---------------------------------------------------------------------------------------------------
## 11.1 How to find a problem – 6 steps
1. **Describe the symptom exactly.** Not "navigation is broken", but "the rover reaches the point,
   then turns more than one full circle".
2. **Can you make it happen in the simulation?** If yes, debugging is 10× easier (no battery,
   ground truth, repeatable).
3. **Split the system and test pieces alone.** Wheels without ROS (`wheel_test.py`), actuator
   alone (`actuator`), camera alone (`zed_handheld`), driving without Nav2 (`manual_drive`).
   Which piece misbehaves?
4. **Look at the data, not at your idea of it.** Topics, RViz, logs, the map database (11.3).
5. **Change ONE thing at a time** and test again. Write down what you changed.
6. **Write it down** (the table below exists because we did).

---------------------------------------------------------------------------------------------------
## 11.2 The problems we actually had
### Computer / ROS
| # | symptom | real cause | how we found it | fix |
|---|---|---|---|---|
| 1 | simulation hangs, nodes do not see each other | `~/.bashrc` pointed ROS's network layer at another project's computers | nodes listed in one terminal but not another | `rover_env.sh` undoes it and keeps ROS on this laptop |
| 2 | Gazebo rover does not move, RViz rover does | an **old Gazebo** was still running in the background; the rover spawned into the wrong one | `pgrep -fa "gz sim"` showed two | close old ones; the twin uses its own Gazebo "partition" |
| 3 | simulation froze after the Wi-Fi changed | Gazebo's messaging lost its network address | logs: "Network is unreachable" | `GZ_IP=127.0.0.1` in `rover_env.sh` |
| 4 | an option (`rviz:=false`) switched off RViz in a DIFFERENT part | launch arguments "leak" into included launch files | read the launch logs | wrap includes in `GroupAction` |
| 5 | Nav2 goals aborted instantly when the laptop was busy | the behaviour tree waited only 20 ms for the planner | bt_navigator log | `default_server_timeout: 200` |
| 6 | the laptop (and the Claude app) crashed while analysing a map | a maths function on 1 million points built a 13 GB table | memory monitor | use a 3 × 3 method instead |
| 7 | camera at 30 pictures/s → TF 1.4 s late, "transform too old" | the laptop could not keep up with camera + SLAM + Nav2 | `ros2 topic hz`, TF warnings | camera at 15 pictures/s |

### Simulation
| # | symptom | real cause | how we found it | fix |
|---|---|---|---|---|
| 8 | wheel odometry 2.5 m / 40° wrong after one trip | skid-steer wheels slide in turns | compared with Gazebo's ground truth | camera odometry + EKF (module 6) |
| 9 | virtual rover turned randomly / stalled | different friction values per direction on the wheels | watched wheel speeds vs body | equal friction (mu1 = mu2 = 0.7) |
| 10 | camera tracking lost in the arena | plain-coloured walls and floor: no features | VO "lost" messages | pictures (textures) on walls, floor, rocks |
| 11 | camera "flipped" 180° | all walls had the SAME texture – it confused them | position jumped by 180° | a different texture per wall and zone |
| 12 | map jumped 3 m near the Construction corner | place recognition accepted matches with only 10 points | RTAB-Map loop-closure log | `Vis/MinInliers 20` |
| 13 | rover reversed into a rock | Nav2's "back up" recovery – but the camera cannot see behind | watched it in Gazebo | removed BackUp from the behaviour tree |
| 14 | metre-long position jumps after the camera lost track | each tracking restart started a NEW map | RTAB-Map log "Increment map id" | RTAB-Map takes odometry from TF |

### Real rover – hardware and camera
| # | symptom | real cause | how we found it | fix |
|---|---|---|---|---|
| 15 | `Cannot open /dev/ttyACM0 ... busy` | the Arduino **Serial Monitor** was open | error text | close it – only one program per USB port |
| 16 | Serial Monitor unusable | 50 `E` lines per second flood it, `P` stops after 0.5 s | – | wrote `firmware/wheel_test.py` |
| 17 | left and right turns swapped | the Arduino's "left" driver was on the rover's right side / a motor wired reversed | `wheel_test.py`: which wheels spin, which counter changes | fixed the wiring (`swap_sides` option exists) |
| 18 | changes to the Arduino code had no effect | the IDE uploaded a DIFFERENT copy of the file | checked which file the IDE compiled | always open `~/rover_ws/firmware/rover_base/rover_base.ino` |
| 19 | NVIDIA card not working | Ubuntu updated the kernel; the driver was built for the old one | `nvidia-smi` failed | install the matching driver package, reboot |
| 20 | ZED "CAMERA NOT DETECTED" | plugged into a **USB 2 hub** | `lsusb -t` showed 480M | directly into a USB 3 port |
| 21 | real maps mostly **black**, paths blocked | camera tilted ~12–19° down, software thought 0° → far floor looked like a wall | fitted a plane to the stored 3-D floor: it "rose" 17° | `camera_mount` measures the tilt at every start (module 7) |
| 22 | rover stopped **short** of where RViz showed it | wheels slip on sand → encoders over-count | compared real distance with RViz | `wheel_scale`: the camera corrects the encoder distance live; `calibrate_distance`: tape-measure check + fix (27-Dec) |
| 23 | a flat brick was not avoided | obstacle detection ignores clusters < 20 points (a brick 2 m away: 5–8) | looked at `/camera/obstacles` in RViz | `pit_detector` also marks low obstacles 5–40 cm |
| 24 | actuator **never moved** | firmware used direction pin **24**, it is wired to pin **42** | compared with the team's working `actuator_test.ino` | pin 42 in `rover_base.ino` |
| 25 | actuator stopped half-way | the 0.5 s "laptop silent" safety stop also stopped the actuator | test with a slowed-down fake Arduino | the safety stop now stops only the wheels |
| 26 | rover **reaches the point, then spins round and round** (once ~450°) | (a) Nav2 could only lower the turn command a little per step, (b) the Arduino PID's "I" kept full power ("wind-up"), (c) a 15 cm arrival circle was missed, (d) it also tried to face the clicked arrow | **read the rover's heading over time from the run's RTAB-Map `.db`** (no recording needed!) | faster turn braking, Arduino anti-windup, arrive within 30 cm facing any way |

**The big lessons:**
* **The simulation proves the logic, not the physics.** Every real-rover problem (21–26) was
  about something the simulation made perfect: camera mount, slip, wiring, motor power.
* **Test pieces alone first** (Arduino → wheels → actuator → camera → manual drive → Nav2 →
  mission). Most problems were found in a small test, not in the full run.
* **Measure, don't guess.** The tilt (21) and the spin (26) were both found by looking at stored
  data, after several wrong guesses.
* **Safety stops must stop the right thing** (25): a stop that is too broad can be as bad as none.

---------------------------------------------------------------------------------------------------
## 11.3 The debugging toolbox
| question | command / tool |
|---|---|
| Which nodes run? | `ros2 node list` |
| Who talks to whom? | `rqt_graph` |
| Is data coming? How fast? | `ros2 topic hz /topic`, `ros2 topic echo /topic` |
| Who publishes / subscribes, which QoS? | `ros2 topic info -v /topic` |
| What does a node think its settings are? | `ros2 param list /node`, `ros2 param get /node name` |
| Where is frame A relative to B? | `ros2 run tf2_ros tf2_echo A B` (simulation: add `--ros-args -p use_sim_time:=true`) |
| The whole frame tree (picture) | `ros2 run tf2_tools view_frames` |
| Errors of the last runs | the terminal, and the log files in `~/.ros/log/` (newest folders) – `grep -ri "error\|warn" ~/.ros/log/<newest>/` |
| Record everything to look at later | `ros2 bag record -a -o my_test` (big!), replay `ros2 bag play my_test` |
| What happened in a real run (path, pictures, map) | `rtabmap-databaseViewer ~/rover_maps/runs/latest.db` |
| Is the Arduino there? | `ls /dev/ttyACM*` |
| Are the wheels and encoders right? | `python3 ~/rover_ws/firmware/wheel_test.py` |
| Is the actuator right? | `ros2 run rover_navigation actuator extend` |
| Is the camera right? | `ros2 launch rover_navigation zed_handheld.launch.py`, `nvidia-smi`, `lsusb -t` |
| Old Gazebo still running? | `pgrep -fa "gz sim"` |
| How far do the encoders think it drove? | `ros2 run rover_hardware odom_check` |

---------------------------------------------------------------------------------------------------
## Hands-on – break it on purpose (simulation)
Start `ros2 launch rover_navigation sim_nav.launch.py world:=arena_test_rocks.sdf`, give a Nav2
Goal, and try each. Before each one, **guess** what will happen, then check.
1. **Make the rover blind to rocks:** stop only the obstacle-detection node:
   `pkill -f obstacles_detection`. Check `ros2 topic hz /camera/obstacles` (nothing comes) and
   watch the costmap in RViz while the rover drives towards a rock. (This is what a broken
   camera cable would do.) Restart the launch afterwards.
2. **Slow it down:** `ros2 run rover_navigation set_speed 0.1` – does it still reach the goal?
   Then `set_speed 0.6`.
3. **Find a node's settings:** what is the global costmap's `robot_radius`?
   (`ros2 param get /global_costmap/global_costmap robot_radius`)
4. **TF detective:** where is the camera relative to `base_footprint`? Where is the rover in
   `map`?
   `ros2 run tf2_ros tf2_echo base_footprint camera_link --ros-args -p use_sim_time:=true`
   (answer: 0.175 m forward, 0.562 m up)
5. **rqt_graph:** find the path of a speed command from `controller_server` to the wheels.
6. **Logs:** after Ctrl+C, open the newest folder in `~/.ros/log/` and find the line where Nav2
   said the goal succeeded.

---------------------------------------------------------------------------------------------------
## Check yourself
<details><summary>1. The real rover turns left when it should turn right. What is your first test?</summary>

`python3 ~/rover_ws/firmware/wheel_test.py` with the wheels in the air: it drives forward, back,
spin left, spin right and shows which wheels turn and which counters change. That separates
wiring/firmware problems from navigation problems.
</details>
<details><summary>2. Why did the simulation never show problem 21 (black maps)?</summary>

In the simulation the camera's position is exactly what the robot model says. On the real rover
the camera was mounted with a tilt the software did not know.
</details>
<details><summary>3. No video was recorded of a strange run. Where can you still see what the rover did?</summary>

In the run's RTAB-Map database (`~/rover_maps/runs/...db`): every snapshot has the rover's
position and time; `rtabmap-databaseViewer` shows them. Also the log files in `~/.ros/log/`.
</details>
