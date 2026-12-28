# Module 9 – Navigation with Nav2: from "go there" to wheel speeds

**Goal:** understand how the rover plans a path, avoids obstacles and steers – and what we changed
in Nav2 for our rover (straight-line paths, only on seen floor, no blind reversing, fast spin turns).
**Time:** ~2 h. **Needs:** your laptop (simulation).

---------------------------------------------------------------------------------------------------
## 9.1 The simple version – Nav2 is a GPS app + a driver
| Nav2 part | GPS-app picture | what it does in our rover |
|---|---|---|
| **costmap** | the **map with the blocked roads** | a grid: where can the rover go, where not, where is it risky |
| **planner** | **"calculate route"** | draws the path (the **blue line** in RViz) from here to the goal |
| **controller** | **the driver** following the route | every 0.1 s: which speed and turn to follow the blue line |
| **velocity smoother** | gentle **gas pedal** | no sudden jumps in speed |
| **behaviours (recoveries)** | "**recalculating…**", turning around | when stuck: clear the map, turn, wait |
| **behaviour tree (BT navigator)** | the **app's logic**: when to recalculate, when to give up | our file `navigate_rover.xml` |
| **lifecycle manager** | the **on/off switch** of all the above | "Managed nodes are active" in the log = Nav2 is ready |

```mermaid
flowchart LR
    G["GOAL<br/>RViz 'Nav2 Goal' / mission<br/>action /navigate_to_pose"] --> BT["bt_navigator<br/>(behaviour tree)"]
    BT -- "plan to the goal, 1× per s" --> PL["planner_server<br/>OUR StraightLinePlanner"]
    GC[("global costmap<br/>map frame<br/>walls + camera map + obstacles")] --> PL
    PL -- "/plan (blue line)" --> BT
    BT -- "follow the path" --> CO["controller_server<br/>Regulated Pure Pursuit"]
    LC[("local costmap<br/>6 × 6 m around the rover<br/>odom frame")] --> CO
    CO -- "cmd_vel_nav" --> VS["velocity_smoother"]
    VS -- "/diff_drive_controller/cmd_vel" --> RB["rover_base → Arduino<br/>(or Gazebo in sim)"]
```

---------------------------------------------------------------------------------------------------
## 9.2 Costmaps – "where may I drive?"
A **costmap** is a grid of 5 cm cells. Each cell has a **cost** 0 – 254:
* **0** = free floor;
* **254** = **lethal**: an obstacle – the rover must never touch it;
* in between = "close to an obstacle – allowed, but avoid if you can".

It is built from **layers**, stacked like transparent sheets:

| layer | what it adds | our source |
|---|---|---|
| **static layer** | the known map | `/nav_map` = arena **walls** (fixed, the camera can't see them) + the **camera map** (from SLAM) |
| **STVL layer** | live obstacles as 3-D boxes that **fade** if not seen again | `/camera/obstacles` + `/camera/hazards` (module 7) |
| **inflation layer** | a "**keep-away zone**" around every obstacle | 0.8 m (local) / 1.0 m (global) |

**Two costmaps:**
* **global** (whole arena, `map` frame) – used by the **planner**. The rover is a circle of
  0.48 m radius (`robot_radius` – half its diagonal + margin, so it does not plan through gaps
  smaller than ~1 m).
* **local** (6 × 6 m that moves with the rover, `odom` frame) – used by the **controller** for
  quick reactions.

In RViz the costmaps are the coloured overlays: the strongest colour = obstacle, the colour
fading out around it = the inflation (keep-away) zone.

---------------------------------------------------------------------------------------------------
## 9.3 Our own planner: straight lines, only on seen floor
Nav2's normal planners make smooth curvy paths. We wrote our own (C++ plugin,
[src/rover_planner/src/straight_line_planner.cpp](../src/rover_planner/src/straight_line_planner.cpp)):
1. **Straight line** to the goal if nothing is in the way.
2. Otherwise: find a route around (A* search on the grid), then pull it tight into a few
   **straight segments** (like a rubber band). At each corner the rover **spins on the spot** –
   good for a skid-steer rover, and easy to predict.
3. **Only on seen floor** (`known_only`): floor the camera has **never seen** counts as an
   obstacle. A rock could be hiding there – we never drive "blind".
4. **Partial paths**: if the goal is on unseen floor (at the start, the camera has only seen a few
   metres), the planner still finds the best route as if unseen floor were OK, and gives Nav2
   **only the part on seen floor**. The blue line ends at the **edge of the seen floor**. The rover
   drives there, the camera sees further, the line **grows**, and so on until the goal.
5. **Start escape**: if the rover is already very close to a rock (inside its keep-away zone),
   it may still drive away from it (otherwise it would be "trapped").

## 9.4 The controller: Regulated Pure Pursuit (RPP)
**Pure pursuit** = "a carrot on a stick": pick a point on the path **0.4 m ahead** (the lookahead)
and steer towards it. As the rover moves, the carrot moves along the path.
**Regulated** = slow down in tight curves. Our extras:
* **Rotate to heading:** if the path points away from where the rover faces (more than ~20°
  on the real rover), it first **spins on the spot**, then drives – up to **2.8 rad/s** on the real
  rover (the motors' limit, module 5).
* **No reversing** (`allow_reversing: false`) – the camera only looks forward.
* **Speed:** 0.25 m/s (change live with `set_speed` or the speed window).
* **Goal checker** = "when have I arrived?": real rover **within 30 cm, facing any direction**
  (simulation: 15 cm and ±20°). The real rover used to also turn to the clicked arrow at the goal
  and overshot that turn – see module 11.
* **Progress checker:** if the rover has not moved 0.2 m or turned 0.3 rad in 30 s, the
  controller gives up and the behaviour tree tries a recovery.

## 9.5 The behaviour tree – the plan of what to do when
A **behaviour tree** (BT) is a flowchart the robot runs again and again. Its boxes:
* **Sequence** = do A, then B, then C (stop if one fails);
* **Fallback** = try A; if it fails, try B;
* **Recovery** = try the main thing; if it fails, do a fix and try again (up to N times).

Our tree ([config/navigate_rover.xml](../src/rover_navigation/config/navigate_rover.xml)) in words:
```
REPEAT (up to 6 recoveries):
    every 1 s: plan a new path to the goal (if planning fails: clear the global costmap, retry)
    FOLLOW-UNTIL-GOAL:
        follow the path to its end
        at the end: am I within 0.4 m of the REAL goal?  yes -> DONE
                                                         no  -> wait 1 s (the camera sees more,
                                                                the path grows) and follow again
IF STUCK: clear the costmaps, spin 90°, wait – then try again
```
* **"One click is enough"**: a goal on unseen floor is followed all the way, piece by piece.
* **No "back up" recovery**: the camera cannot see behind. In testing, the rover reversed into a
  rock it could not see – so we removed it.

---------------------------------------------------------------------------------------------------
## 9.6 Where the settings are
* [config/nav2_params.yaml](../src/rover_navigation/config/nav2_params.yaml) – all Nav2 settings
  (sim and real); lines marked `# <-- TUNE` are the ones to change.
* [config/nav2_real.yaml](../src/rover_navigation/config/nav2_real.yaml) – **real rover only**:
  spin 2.8 rad/s, goal 30 cm any heading, stronger turn braking. `real_nav` merges it over
  `nav2_params.yaml`.
* Change speed live: `ros2 run rover_navigation set_speed 0.3 1.5`.

---------------------------------------------------------------------------------------------------
## Hands-on (simulation)
**A. Watch Nav2 think**
```bash
ros2 launch rover_navigation sim_nav.launch.py world:=arena_test_rocks.sdf
```
Wait for "Managed nodes are active". In RViz click **Nav2 Goal**, then click (and drag for the
direction) in the Excavation zone (right side). Watch:
* the **blue line** (`/plan`): straight segments; it ends at the edge of the seen floor and grows;
* the rover **spins** at each corner, then drives straight;
* the **costmaps**: new rocks appear as the camera sees them.

**B. Send goals from the terminal** (2nd terminal):
```bash
ros2 run rover_navigation go_to_zone excavation
```
```bash
ros2 run rover_navigation go_to_zone 5.0 2.5
```
**C. Change the speed while it drives:**
```bash
ros2 run rover_navigation set_speed 0.4
```
```bash
ros2 param get /controller_server FollowPath.desired_linear_vel
```
**D. Compare with "plan over unseen floor"** – restart with `known_only:=false` and give the same
goal: the blue line now goes all the way at once, through floor nobody has seen.

**E. See the actions** (Nav2 goals are actions – module 1):
```bash
ros2 action list
ros2 action info /navigate_to_pose
```

---------------------------------------------------------------------------------------------------
## Check yourself
<details><summary>1. What is the difference between the planner and the controller?</summary>

The planner draws the whole path (once per second). The controller follows it, deciding speed
and turning 10 times per second.
</details>
<details><summary>2. Why does the blue line sometimes end before the goal?</summary>

Paths are only allowed on floor the camera has seen. If the goal is on unseen floor, the path
ends at the edge of the seen floor and grows as the rover drives and sees more.
</details>
<details><summary>3. What is the inflation layer for?</summary>

A keep-away zone around obstacles: cells near an obstacle get a cost, so paths keep a safe
distance instead of brushing past rocks.
</details>
<details><summary>4. Why was the "back up" recovery removed?</summary>

The depth camera only looks forward; reversing is blind. In testing the rover reversed into a
rock it could not see.
</details>
<details><summary>5. Why do obstacles in the STVL layer fade away?</summary>

So that wrongly seen "ghost" obstacles (glare, noise) disappear by themselves, and rocks that
were moved do not block the map forever. Real rocks keep being re-seen and stay.
</details>
