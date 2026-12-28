# Module 8 – SLAM with RTAB-Map: building a map and knowing where you are in it

**Goal:** understand what SLAM is, how RTAB-Map builds our map from the depth camera, how it removes
drift, and how maps are stored and reused.
**Time:** ~1.5 h. **Needs:** your laptop (simulation).

---------------------------------------------------------------------------------------------------
## 8.1 The simple version
**SLAM = Simultaneous Localisation And Mapping** – "draw the map **and** find yourself on it,
**at the same time**".

It sounds impossible (a chicken-and-egg problem): to know where you are you need a map, and to
draw a map you need to know where you are. People do it all the time:

> You walk through a dark, unknown house with a torch and a notebook. You draw what you see and
> where you walked (**mapping**). Your step counting is a bit off, so the drawing slowly bends.
> Then you come back into the kitchen and **recognise the fridge**: "I've been here! I'm at the
> fridge, not 1 m to the left like my drawing says." You **correct the drawing** – the whole path
> since you were last in the kitchen is straightened. That moment is called a **loop closure**.

That is exactly what RTAB-Map does with the depth camera:
* **odometry** (module 6) = counting steps → smooth but drifts;
* **recognising places** in the camera pictures → removes the drift;
* the depth picture → draws the **map**: where the floor is free, where obstacles are.

---------------------------------------------------------------------------------------------------
## 8.2 How RTAB-Map works (a little deeper)
**RTAB-Map** (Real-Time Appearance-Based Mapping) is a free SLAM program for depth and stereo
cameras. It keeps a **graph** – think of a chain of photos pinned to a wall with strings:

```mermaid
flowchart LR
    N1(("snapshot 1<br/>picture + depth<br/>+ position")) -- "odometry: 0.5 m" --> N2(("snapshot 2"))
    N2 -- "0.5 m" --> N3(("snapshot 3"))
    N3 -- "..." --> N9(("snapshot 9"))
    N9 -. "LOOP CLOSURE:<br/>'this looks like snapshot 2!'" .-> N2
```
1. Every time the rover moved **5 cm or turned ~3°** (`RGBD/LinearUpdate`, `RGBD/AngularUpdate`),
   it stores a **snapshot** ("node"): colour picture + depth + where odometry says it is.
2. Snapshots are linked by the odometry movement between them (the "strings").
3. **2 times per second** (`Rtabmap/DetectionRate 2`) it compares the newest picture with all old
   ones, using **visual features** (a "fingerprint" of small picture spots – like recognising a
   face by its features).
4. If one matches well (at least **20** matching 3-D points, `Vis/MinInliers 20`), it adds a
   **loop-closure** link and **straightens the whole graph** ("graph optimisation") so all strings
   fit as well as possible.
5. The correction is published as the TF **`map → odom`** (module 3): odometry stays smooth, the
   map position is corrected.

**The maps it draws:**
| map | what | RViz display / topic |
|---|---|---|
| **occupancy grid** (2-D) | 5 cm cells: **free** (floor seen), **occupied** (obstacle), **unknown** (never seen) – from the depth points up to 4 m | `/vslam_map` |
| **3-D colour point cloud** | the whole arena in colour 3-D dots | `/cloud_map` ("Camera 3-D map (kept, colour)") |
| **the graph / path** | where the rover drove | in RViz as a line |

**The database:** everything (snapshots, pictures, links) is saved in **one file**, `*.db`
(SQLite). It is a flight recorder: we found the "spinning" bug of 24-Dec by reading the rover's
position over time out of a run's `.db` file (module 11).

### Our important settings ([vslam.launch.py](../src/rover_navigation/launch/vslam.launch.py))
| setting | value | why |
|---|---|---|
| `Vis/MinInliers` | 20 | with 10, wrong matches near the Construction corner made the map **jump 3 m** |
| `Grid/RangeMax` | 4.0 m | far depth is inaccurate (module 7) |
| `Grid/CellSize` | 0.05 m | 5 cm map cells |
| `Rtabmap/DetectionRate` | 2 Hz | enough for 0.25 m/s, saves laptop power |
| `Reg/Force3DoF` | true (rover) | a ground rover: only x, y, heading (not flying) |
| `Grid/RayTracing` | true | floor between the camera and an obstacle is marked **free** |

### Mapping mode vs localisation mode
* **Mapping** (normal): the map grows, new snapshots are added.
* **Localisation** (`stored_map:=...`): the map is **frozen**; RTAB-Map only recognises places to
  know where the rover is. Used to drive on a map from an earlier run.

---------------------------------------------------------------------------------------------------
## 8.3 Our maps on disk
| what | where |
|---|---|
| every real run (stored **live** while driving) | `~/rover_maps/runs/run_<date>_<time>/run_<date>_<time>.db` |
| the newest real run | `~/rover_maps/runs/latest.db` (a link) |
| every simulation run | `~/rover_maps/sim_runs/sim_<date>_<time>/` |
| a map you named | `~/rover_maps/<name>/` (`.db` + `.pgm/.yaml` picture + `_cloud.ply` 3-D) |

* `live_map_saver` exports the 2-D map picture (`.pgm` + `.yaml`) and the 3-D cloud (`.ply`)
  **every 30 s** and at Ctrl+C – so even a crash keeps the map.
* `ros2 run rover_navigation save_map my_map` – give the last run a name.
* `ros2 launch rover_navigation real_nav.launch.py stored_map:=my_map` (or `stored_map:=last`) –
  drive on it (localisation mode).
* `.pgm` = a grey picture of the map (open it with any image viewer); `.yaml` = its scale (5 cm per
  pixel) and where its corner is; `.ply` = 3-D points (open with MeshLab / CloudCompare).

### The arena walls map + the camera map → one navigation map
The camera cannot see the transparent walls, so a **fixed walls map**
([maps/arena_walls.yaml](../src/rover_navigation/maps/arena_walls.yaml), made by `make_arena_map`)
is always used too. The `map_combiner` node merges:
`walls map` + `camera map` → **`/nav_map`** (what Nav2 plans on), and → **`/seen_map`** (which floor
the camera has seen – module 9).

---------------------------------------------------------------------------------------------------
## Hands-on (simulation)
**A. Watch the map grow**
```bash
ros2 launch rover_navigation sim_nav.launch.py
```
In RViz: tick only **/vslam_map** (the camera map) and the robot. At the start you see a small
patch in front of the rover. Click **Nav2 Goal** far away (e.g. the Excavation zone on the right).
Watch: grey = unknown, white = free floor, black = obstacle. Turn on **/cloud_map** for 3-D colour.

**B. Store and look inside a run**
Stop the simulation with **Ctrl+C** (RTAB-Map writes the database when it closes). Then:
```bash
ls ~/rover_maps/sim_runs/
```
```bash
rtabmap-databaseViewer ~/rover_maps/sim_runs/<the newest folder>/<its>.db
```
(Tab key completes the names.) You see every snapshot (picture + depth), the graph, and the loop
closures.

**C. Map, then navigate on the stored map** – give the simulation run from B a name
(`--db` = which run; without it, `save_map` takes the newest REAL rover run):
```bash
ros2 run rover_navigation save_map test_map --db ~/rover_maps/sim_runs/<the newest folder>/<its>.db
```
```bash
ros2 launch rover_navigation sim_nav.launch.py stored_map:=test_map
```
The rover now finds itself on the old map (localisation mode) and plans on it from the start.
On the real rover: `save_map my_map` after a run, then `real_nav.launch.py stored_map:=my_map`
(or `stored_map:=last` for the newest run).

---------------------------------------------------------------------------------------------------
## Check yourself
<details><summary>1. What is a loop closure, in everyday words?</summary>

Coming back to a place, recognising it, and using that to correct the drift of everything
drawn since you were last there.
</details>
<details><summary>2. Which TF does RTAB-Map publish, and why not odom → base_footprint?</summary>

`map → odom`. The smooth `odom → base_footprint` comes from odometry (EKF); SLAM only adds the
correction on top, so steering stays smooth.
</details>
<details><summary>3. What are the 3 kinds of cells in an occupancy grid?</summary>

Free (floor seen), occupied (obstacle), unknown (never seen).
</details>
<details><summary>4. Why was <code>Vis/MinInliers</code> raised from 10 to 20?</summary>

With only 10 matching points, RTAB-Map sometimes "recognised" a place that was really somewhere
else (similar-looking corner) and the map jumped 3 m. Needing 20 points prevents false matches.
</details>
<details><summary>5. Why do we still need a fixed walls map although we do SLAM?</summary>

The real arena walls are transparent; the depth camera sees through them, so SLAM never draws
them.
</details>
