# Install on a NEW laptop (copy of the original setup)

Everything this project needs is installed by **one script**: `install.sh`.

## What you need
* Laptop with **Ubuntu 24.04** (64-bit). ROS 2 Jazzy only runs on 24.04.
* **NVIDIA graphics card** (the ZED 2 camera needs it). No NVIDIA? You can still run the
  simulation: add `--no-zed`.
* **Any NVIDIA card from the GTX 10xx series on** (GTX 1050, 1060, ..., GTX 16xx, RTX ...). The installer
  looks at the card and picks the versions that fit it (table at the end). A GTX 10xx gets the
  last versions NVIDIA and Stereolabs made for it - the rover code works with both.
* Internet (about 10 GB is downloaded) and 1-2 hours.

## Steps (copy-paste)
**1.** Open a terminal (Ctrl+Alt+T) and paste this ONE command. It downloads the whole project
into `~/rover_ws` and installs everything (it asks for your password once):
```bash
bash <(wget -qO- https://raw.githubusercontent.com/Emmanuel310306/rover_ws/main/install.sh)
```
No NVIDIA card / simulation only? Add `--no-zed` at the end:
```bash
bash <(wget -qO- https://raw.githubusercontent.com/Emmanuel310306/rover_ws/main/install.sh) --no-zed
```

**2.** If it stops with **REBOOT NOW** (after installing the NVIDIA driver):
```bash
sudo reboot
```
After the reboot, run this - finished steps are skipped:
```bash
cd ~/rover_ws && ./install.sh
```

**3.** When it prints **DONE**, reboot once more (so the Arduino USB permission is active).
After that every new terminal is ready for the rover by itself.

**Already have `~/rover_ws` on that laptop (an older copy)?** The same one command gets the newest
version from GitHub (`git pull`) and builds it. Or by hand:
```bash
cd ~/rover_ws && git pull && ./install.sh
```

<details><summary>The same without the one command (step by step)</summary>

```bash
sudo apt update && sudo apt install -y git
```
```bash
git clone https://github.com/Emmanuel310306/rover_ws.git ~/rover_ws
```
```bash
cd ~/rover_ws && ./install.sh
```
</details>

### What comes from the original laptop
| What | How it gets to the new laptop |
|---|---|
| All code, launch files, configs, Arduino sketches, maps of the arena walls, guides, team course | the project (GitHub) |
| ROS 2, Gazebo, Nav2, RTAB-Map, NVIDIA driver, CUDA, ZED SDK + driver, Arduino IDE | downloaded by `install.sh` |
| This rover's calibration: distance 1.104 (tape), camera mount (29-Dec), ZED 2 factory file | `calibration/` -> copied into place by `install.sh` |
| Old recorded runs (`~/rover_maps/runs`, `sim_runs`, ~19 GB) | **not copied** (too big, not needed: every run makes a new map). Want them? Copy `~/rover_maps` with a USB drive |
| Which dig point is next (`~/.ros/dig_progress.yaml`) | not copied: the new laptop starts at dig point 1. Continue: add `first_dig:=N` to the dig command |

## Check that it works
New terminals load the rover setup by themselves (install.sh added it to `~/.bashrc`). If a
terminal says `ros2: command not found`, type:
```bash
source ~/rover_ws/rover_env.sh
```
| Test | Command |
|---|---|
| Simulation (Gazebo + RViz, rover drives to the zones) | `ros2 launch rover_navigation sim_nav.launch.py` |
| ZED camera (plug into a **USB 3** port, not a hub) | `ros2 launch rover_navigation zed_handheld.launch.py` |
| Real rover (Arduino + ZED) | `ros2 launch rover_navigation real_nav.launch.py` |

Graphics card check: `nvidia-smi` must show the GPU. The first time the ZED starts it downloads its
calibration file from Stereolabs (needs internet once).

## Arduino
The installer puts the Arduino IDE in `~/Applications/arduino-ide_2.3.9_Linux_64bit.AppImage`
(double-click it, or run it from a terminal). Then:
1. **File -> Open** `~/rover_ws/firmware/rover_base/rover_base.ino`
2. **Tools -> Board -> Arduino AVR Boards -> Arduino Mega or Mega 2560**, **Tools -> Port -> /dev/ttyACM0**
3. **Upload**. Close the Serial Monitor before starting ROS (only one program can use the USB port).

No extra Arduino libraries are needed.

## What gets installed (same versions as the original laptop) - full list: [LIBRARIES.md](LIBRARIES.md)
| Part | Version |
|---|---|
| ROS 2 | Jazzy (desktop) + Gazebo Harmonic, ros2_control |
| Navigation | Nav2, Spatio-Temporal Voxel Layer, RTAB-Map, robot_localization |
| NVIDIA driver | 595 (open) - **GTX 10xx: 580** (the last driver for these cards) |
| CUDA | 12 (12.9) - **GTX 10xx: 12.6** |
| ZED SDK | 5.6.1 (CUDA 12, TensorRT 10.9) - **GTX 10xx: 5.0.7** (CUDA 12, TensorRT 8: the last ZED SDK for them) |
| ZED ROS 2 wrapper | v5.6.1, built in `~/zed_ws` - **GTX 10xx: 5.0.0** (`humble-v5.0.0`, also for Jazzy) |
| Arduino IDE | 2.3.9 |

Options: `./install.sh --no-zed` (simulation only), `./install.sh --no-arduino`, `--no-bashrc`,
`--old-gpu` / `--new-gpu` (force the graphics-card choice; normally not needed).

### GTX 10xx laptop (e.g. GTX 1050) - good to know
* The ZED 2 then runs with the ZED SDK 5.0. Its driver names the colour picture
  `/zed/zed_node/rgb/image_rect_color` (newer: `/zed/zed_node/rgb/color/rect/image`). The rover code
  finds out by itself (`rover_navigation/zed_names.py`); check with
  `python3 -m rover_navigation.zed_names`.
* Its camera tracking is the classic one (GEN_1; the RTX laptop uses GEN_3) - the rover only takes the
  turning from it, the distance comes from the wheels.
* **The very first camera start takes long** (5-15 min): the ZED SDK prepares its depth AI for this
  card once. Do it before the first rover run: `ros2 launch rover_navigation zed_handheld.launch.py`
  and wait until RViz shows the camera picture + depth.
* A GTX 1050 is slower than the RTX 2050: if the camera picture lags, close other programs (Chrome, ...).

## All run commands: [COMMANDS.md](COMMANDS.md)

## Copied by git + put in place by install.sh
* This rover's calibration (`calibration/`): camera mount -> `~/rover_maps/camera_mount.yaml`,
  ZED 2 factory calibration -> `/usr/local/zed/settings/` (so the camera also works offline).

## Not copied by git
* **Saved camera maps** (`~/rover_maps/`, ~19 GB of `.db` files). Only needed for
  `stored_map:=...`. Copy that folder with a USB stick - commands in [COMMANDS.md](COMMANDS.md)
  section 6.
* Arduino board settings are not needed: the firmware is in `firmware/`. Upload `rover_base.ino`
  from the new laptop once (or keep the Arduino as it is - the program stays on it).
