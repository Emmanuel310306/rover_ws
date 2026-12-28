# Module 2 – Workspace, packages, building, launch files, settings (YAML)

**Goal:** know where every piece of the rover's code lives, how it becomes runnable, and how one
command starts the whole rover.
**Time:** ~1.5 h. **Needs:** your laptop.

---------------------------------------------------------------------------------------------------
## 2.1 The simple version
* A **package** is a **toolbox**: a folder with programs that belong together, plus a label that
  says its name and what other toolboxes it needs.
* A **workspace** is the **workshop** that holds all our toolboxes: `~/rover_ws`.
* **Building** (`colcon build`) = taking the toolboxes from the shelf (`src/`), preparing them and
  putting them ready-to-use on the workbench (`install/`). You run programs from `install/`,
  never from `src/` directly.
* A **launch file** = a **"start everything" button**: it starts many programs at once, each with
  its settings.
* A **YAML file** = a **settings sheet**: plain text, `name: value` per line.

---------------------------------------------------------------------------------------------------
## 2.2 The workspace
```
~/rover_ws/
├── src/                      <- the code (what we write, what is in git)
│   ├── rover_description/    robot model (shape, wheels, camera position)           module 3
│   ├── rover_gazebo/         the simulated arena                                     module 4
│   ├── rover_encoders/       wheel-counter tools                                     module 4/5
│   ├── rover_hardware/       laptop <-> Arduino link (rover_base)                    module 5
│   ├── rover_navigation/     camera, SLAM, Nav2, mission, tools ... (the biggest)    modules 6-10
│   └── rover_planner/        our own path planner (C++)                              module 9
├── build/                    <- made by colcon (temporary files)  - never edit
├── install/                  <- made by colcon (the runnable programs) - never edit
├── log/                      <- colcon's build logs
├── firmware/                 Arduino programs (not a ROS package)                    module 5
└── rover_env.sh              the "source me" script                                  module 0
```

## 2.3 Building: colcon
```bash
cd ~/rover_ws && colcon build --symlink-install
```
then, in every open terminal, `source ~/rover_ws/rover_env.sh` again.

* `--symlink-install` = for Python files, `install/` gets a **link** back to `src/` instead of a
  copy, so a change in a `.py` file works **without rebuilding**. (New files, `setup.py`,
  launch/config files that are new, and C++ code still need a rebuild.)
* Only one package (faster): `colcon build --symlink-install --packages-select rover_navigation`
* **When to rebuild:** after `git pull`, after adding a file, after changing C++ (`rover_planner`),
  after changing `setup.py` / `package.xml`. When in doubt: rebuild – it takes ~20 s.

## 2.4 What is inside a package
### Python package (e.g. `rover_navigation`)
| file | what it is |
|---|---|
| `package.xml` | the **label**: name, version, and which other packages it needs (`<exec_depend>rtabmap_slam</exec_depend>` ...) |
| `setup.py` | the **list of programs**: which Python file becomes which command, and which folders (launch, config, rviz, maps) are copied to `install/` |
| `rover_navigation/*.py` | the programs (nodes) |
| `launch/*.launch.py` | launch files |
| `config/*.yaml` | settings |
| `rviz/*.rviz` | saved RViz screen layouts |

**How a command name is made** – open [src/rover_navigation/setup.py](../src/rover_navigation/setup.py):
```python
entry_points={'console_scripts': [
    'actuator = rover_navigation.actuator_cli:main',
    #  ^ command name    ^ file actuator_cli.py   ^ function main() in it
```
So `ros2 run rover_navigation actuator extend` runs the function `main()` in
`src/rover_navigation/rover_navigation/actuator_cli.py`.
`ros2 run <package> <command>` = run ONE node. `ros2 launch <package> <file>` = run a launch file.

### C++ package (e.g. `rover_planner`)
`CMakeLists.txt` (how to compile) + `src/*.cpp` + `plugins.xml`. Our planner is not a program you
run – it is a **plugin**: a piece Nav2 loads into itself (module 9). C++ is used where speed matters.

## 2.5 Settings: YAML files and parameters
Open [src/rover_hardware/config/rover_base.yaml](../src/rover_hardware/config/rover_base.yaml):
```yaml
rover_base:                 # <- for the node called rover_base
  ros__parameters:          # <- always this line
    port: /dev/ttyACM0      # Arduino USB port
    wheel_radius: 0.075     # m
    wheel_separation: 0.52  # m (left wheels to right wheels)
    cmd_timeout: 0.5        # s: no command for 0.5 s -> stop
```
Each `name: value` becomes a **parameter** of that node (module 1). Change a value, rebuild (or
not, with `--symlink-install`), restart the node – done. While a node runs:
```bash
ros2 param list /rover_base
ros2 param get /rover_base wheel_radius
```
The biggest settings file: [src/rover_navigation/config/nav2_params.yaml](../src/rover_navigation/config/nav2_params.yaml)
(all of Nav2). Lines marked `# <-- TUNE` are the ones we changed most.
Real-rover-only changes are in `nav2_real.yaml` – real_nav **merges** it over `nav2_params.yaml`.

**Find where something is set:**
```bash
grep -rn "inflation_radius" ~/rover_ws/src
```

## 2.6 Launch files
A launch file is a small Python program with one function, `generate_launch_description()`, that
returns a list of things to start. The 4 things you see everywhere:

| piece | means | example |
|---|---|---|
| `Node(package=..., executable=..., parameters=[...])` | start one node with settings | `Node(package='rover_hardware', executable='rover_base', ...)` |
| `DeclareLaunchArgument('speed', default_value='0.3')` | an option you can give on the command line as `speed:=0.4` | |
| `IncludeLaunchDescription(...)` | start ANOTHER launch file inside this one | real_nav includes the ZED camera's launch file, `vslam.launch.py`, `navigation.launch.py` |
| `remappings=[('a', 'b')]` | rename a topic for this node | rover_base's odometry → `/wheel/odom` |

**Read a real one:** [src/rover_navigation/launch/manual_drive.launch.py](../src/rover_navigation/launch/manual_drive.launch.py)
is short. It starts `rover_base` (Arduino link), `drive_camera` (the window) and the ZED camera.
Find: the 4 launch arguments, the 2 `Node(...)`, the `IncludeLaunchDescription` of the camera.
`on_exit=Shutdown(...)` = "when the window is closed, stop everything".

**How real_nav is put together** (the full rover, module 10):
```mermaid
flowchart TB
    RN["real_nav.launch.py"] --> RSP["robot_state_publisher<br/>(robot model)"]
    RN --> RB["rover_base<br/>(Arduino)"]
    RN --> ZED["zed_camera.launch.py<br/>(ZED 2 camera)"]
    RN --> EKF["ekf_node<br/>(position fusion)"]
    RN --> CM["camera_mount<br/>(measures camera tilt)"]
    CM -- "'CAMERA MOUNT READY'" --> VS["vslam.launch.py<br/>(RTAB-Map SLAM + obstacle detection)"]
    CM --> NAV["navigation.launch.py<br/>(Nav2, +4 s)"]
    CM --> MIS["mission<br/>(+12 s, if mission:=true)"]
    RN --> RV["RViz + speed window + live map saver"]
```

---------------------------------------------------------------------------------------------------
## Hands-on
**A. Your first launch file** – [examples/my_first.launch.py](examples/my_first.launch.py) starts
turtlesim + the talker + the listener from module 1, with an argument:
```bash
ros2 launch ~/rover_ws/tutorial/examples/my_first.launch.py
```
```bash
ros2 launch ~/rover_ws/tutorial/examples/my_first.launch.py colour:=250
```
One Ctrl+C stops all three. Open the file and match each line to the table in 2.6.

**B. Make your own package** (in a separate practice workspace, so the rover's stays clean):
```bash
mkdir -p ~/learn_ws/src && cd ~/learn_ws/src
```
```bash
ros2 pkg create --build-type ament_python --node-name hello my_first_pkg
```
```bash
cd ~/learn_ws && colcon build --symlink-install && source install/setup.bash
```
```bash
ros2 run my_first_pkg hello
```
→ `Hi from my_first_pkg.` Look at the files it made: `package.xml`, `setup.py` (find the line
`'hello = my_first_pkg.hello:main'`), `my_first_pkg/hello.py`.
**Challenge:** copy `~/rover_ws/tutorial/examples/talker.py` into `~/learn_ws/src/my_first_pkg/my_first_pkg/`,
add `'talker = my_first_pkg.talker:main',` to `setup.py` next to the hello line, rebuild,
`source install/setup.bash`, then `ros2 run my_first_pkg talker`.

**C. Explore our rover's packages:**
```bash
ros2 pkg list | grep rover
ros2 pkg executables rover_navigation
ros2 launch rover_navigation real_nav.launch.py --show-args      # every option with its meaning
```

---------------------------------------------------------------------------------------------------
## Check yourself
<details><summary>1. You changed a number in <code>mission.py</code>. Do you need to rebuild?</summary>

Not if the workspace was built with `--symlink-install` (Python files are linked). Just restart
the program. If you ADD a new file or change `setup.py`, rebuild.
</details>
<details><summary>2. Where do you find which Python file the command <code>ros2 run rover_navigation move</code> runs?</summary>

In `src/rover_navigation/setup.py`: `'move = rover_navigation.move:main'` → file
`src/rover_navigation/rover_navigation/move.py`, function `main`.
</details>
<details><summary>3. What does <code>speed:=0.4</code> after a launch command do?</summary>

It sets the launch ARGUMENT `speed` (declared with `DeclareLaunchArgument`), which the launch
file passes on to the nodes as a parameter.
</details>
<details><summary>4. Why is our planner a C++ "plugin" and not a node?</summary>

Nav2's planner server loads planners as plugins into itself and calls them directly (fast,
no messages in between). Nav2 is written in C++, so the plugin must be C++ too.
</details>
