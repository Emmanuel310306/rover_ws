# Module 0 – Setup + Linux basics

**Goal:** every pair has a working laptop and can move around in the terminal without fear.
**Time:** ~45 min (plus the install itself, 1–2 h – best done before the session).

---------------------------------------------------------------------------------------------------
## 0.1 Why Linux (Ubuntu 24.04)?
ROS 2 **Jazzy** (the robot software we use) is made for **Ubuntu 24.04**. The ZED camera software,
Gazebo (the simulator) and Nav2 (navigation) all run there. So the rover's laptop runs Ubuntu.

## 0.2 Install everything (one script)
Follow [INSTALL.md](../INSTALL.md). In short:
```bash
sudo apt update && sudo apt install -y git
```
```bash
git clone https://github.com/Emmanuel310306/rover_ws.git ~/rover_ws
```
```bash
cd ~/rover_ws && ./install.sh
```
If it says **REBOOT NOW**: `sudo reboot`, then run `./install.sh` again.
No NVIDIA graphics card? `./install.sh --no-zed` (everything except the real camera).

What the script installs (you will meet each of these in the course):

| piece | what it is | module |
|---|---|---|
| ROS 2 Jazzy | the "robot operating system": lets programs talk to each other | 1, 2 |
| Gazebo Harmonic | 3-D physics simulator: a virtual rover in a virtual arena | 4 |
| Nav2 | navigation: plans paths, drives around obstacles | 9 |
| RTAB-Map | SLAM: builds a map from the camera and finds the rover in it | 8 |
| robot_localization | EKF: mixes wheel + camera + gyro movement into one position | 6 |
| STVL | 3-D obstacle "voxels" from the camera that fade with time | 9 |
| NVIDIA driver + CUDA | the graphics card computes the depth picture | 7 |
| ZED SDK + ZED ROS 2 wrapper | the camera's own software + its ROS connection | 7 |
| Arduino IDE | to put the program on the Arduino Mega | 5 |

---------------------------------------------------------------------------------------------------
## 0.3 The terminal – the 15 commands you need
Open a terminal: **Ctrl+Alt+T**.

| command | does | example |
|---|---|---|
| `pwd` | where am I? | `/home/you` |
| `ls` | list files here | `ls ~/rover_ws` |
| `cd folder` | go into a folder | `cd ~/rover_ws/src` |
| `cd ..` | one folder up | |
| `cd` or `cd ~` | back home | `~` = your home folder |
| `cat file` | show a file | `cat ~/rover_ws/rover_env.sh` |
| `less file` | read a long file (q = quit) | `less ~/rover_ws/README.md` |
| `nano file` | edit a file in the terminal (Ctrl+O save, Ctrl+X exit) | |
| `code .` / text editor | edit with a window (if VS Code is installed) | |
| `cp a b`, `mv a b`, `rm a` | copy, move/rename, delete (no recycle bin!) | |
| `mkdir name` | new folder | |
| `grep -rn "word" folder` | find a word in all files | `grep -rn "cmd_timeout" ~/rover_ws/src` |
| `sudo command` | run as administrator (asks your password) | `sudo apt install ...` |
| **Tab** key | completes names – press it all the time | `cd ~/rov` + Tab |
| **Ctrl+C** | STOP the program running in this terminal | stops the rover too |

More:
* **Up arrow** = the last command again.
* **Ctrl+Shift+T** = a new terminal tab, **Ctrl+Shift+C / V** = copy / paste in the terminal
  (Ctrl+C alone means STOP there).
* `ls /dev/ttyACM*` = which USB port is the Arduino on.
* `nvidia-smi` = is the graphics card working.

## 0.4 `source` – the most important habit
Every **new** terminal must first run:
```bash
source ~/rover_ws/rover_env.sh
```
**Why?** A terminal does not know where ROS and our programs are. `source` runs a small script
*inside* this terminal that sets "environment variables" – lists of folders where programs are.
Without it: `ros2: command not found` or `Package 'rover_navigation' not found`.

Look inside it (`cat ~/rover_ws/rover_env.sh`). It:
1. keeps ROS traffic on this laptop only (`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`) – so two
   laptops in the same Wi-Fi do not control each other's rover;
2. loads ROS 2 Jazzy (`/opt/ros/jazzy/setup.bash`);
3. loads the ZED camera driver (`~/zed_ws/install/setup.bash`);
4. loads our own programs (`~/rover_ws/install/setup.bash`).

> Tip: if you only use this laptop for the rover, add the line to the end of `~/.bashrc`, then
> every new terminal does it by itself: `echo "source ~/rover_ws/rover_env.sh" >> ~/.bashrc`

## 0.5 git – how the code is shared
The whole project lives on GitHub: `https://github.com/Emmanuel310306/rover_ws`.

| command (inside `~/rover_ws`) | does |
|---|---|
| `git pull` | get the newest code from GitHub |
| `git status` | what did I change? |
| `git diff` | show my changes line by line |
| `git log --oneline -10` | the last 10 saved versions ("commits") |
| `git checkout -- file` | throw away my changes to that file |

After `git pull`, rebuild (module 2): `cd ~/rover_ws && colcon build --symlink-install`.

## 0.6 Where things are
```
~/rover_ws/                 this repository (the code)
   src/                     the ROS packages (our programs)       -> module 2
   firmware/                Arduino programs                       -> module 5
   calibration/             this rover's camera calibration        -> module 7
   tutorial/                this course
   build/ install/ log/     made by "colcon build" (never edit, not in git)
~/zed_ws/                   the ZED camera ROS driver (built by install.sh)
~/rover_maps/               maps the camera stored during runs (big, not in git)  -> module 8
~/.ros/log/                 log files of every run (for finding problems)          -> module 11
```

---------------------------------------------------------------------------------------------------
## Hands-on
1. Open a terminal, `source ~/rover_ws/rover_env.sh`. It must print
   `rover_ws ready (ROS_DOMAIN_ID=0, local-only DDS)`.
2. `cd ~/rover_ws && ls` – find `README.md`, `COMMANDS.md`, `src`.
3. `grep -rn "max_wheel_speed" ~/rover_ws/src` – which file sets the wheels' top speed? What is it?
4. Open a 2nd tab (Ctrl+Shift+T). Type `ros2` and press Enter. Why does it fail (or not)?
5. Test the whole install (takes ~1 min to appear):
   ```bash
   ros2 launch rover_navigation sim_nav.launch.py
   ```
   Gazebo + RViz open, the rover stands in the arena. Stop it with **Ctrl+C**.

## Check yourself
<details><summary>1. You open a new terminal and type <code>ros2 topic list</code>: "command not found". Why?</summary>

You forgot `source ~/rover_ws/rover_env.sh` in this terminal. Every new terminal needs it.
</details>
<details><summary>2. What does Ctrl+C do in the terminal that runs the rover?</summary>

It stops the program in that terminal: the launch shuts down all its nodes and the rover stops.
(To copy text in a terminal use Ctrl+Shift+C.)
</details>
<details><summary>3. Why are <code>build/</code>, <code>install/</code> and <code>~/rover_maps</code> not on GitHub?</summary>

`build/` and `install/` are made from the source by `colcon build` on each laptop. The maps are
gigabytes of data, too big for GitHub – they are copied with a USB stick if needed.
</details>
