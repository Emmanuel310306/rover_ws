# Install on a NEW laptop (copy of the original setup)

Everything this project needs is installed by **one script**: `install.sh`.

## What you need
* Laptop with **Ubuntu 24.04** (64-bit). ROS 2 Jazzy only runs on 24.04.
* **NVIDIA graphics card** (the ZED 2 camera needs it). No NVIDIA? You can still run the
  simulation: use `./install.sh --no-zed`.
* Internet (about 10 GB is downloaded) and 1-2 hours.

## Steps (copy-paste)
**1.** Open a terminal (Ctrl+Alt+T) and download the project:
```bash
sudo apt update && sudo apt install -y git
```
```bash
git clone https://github.com/Emmanuel310306/rover_ws.git ~/rover_ws
```

**2.** Run the installer (it asks for your password):
```bash
cd ~/rover_ws && ./install.sh
```

**3.** If it stops with **REBOOT NOW** (after installing the NVIDIA driver):
```bash
sudo reboot
```
After the reboot, run the same command again - finished steps are skipped:
```bash
cd ~/rover_ws && ./install.sh
```

**4.** When it prints **DONE**, reboot once more (so the Arduino USB permission is active).

## Check that it works
Every new terminal first needs:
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
| NVIDIA driver | 595 (open) |
| CUDA | 12 (12.9) |
| ZED SDK | 5.6.1 (CUDA 12, TensorRT 10.9) |
| ZED ROS 2 wrapper | v5.6.1, built in `~/zed_ws` |
| Arduino IDE | 2.3.9 |

Options: `./install.sh --no-zed` (simulation only), `./install.sh --no-arduino`.

## All run commands: [COMMANDS.md](COMMANDS.md)

## Copied by git + put in place by install.sh
* This rover's calibration (`calibration/`): camera mount -> `~/rover_maps/camera_mount.yaml`,
  ZED 2 factory calibration -> `/usr/local/zed/settings/` (so the camera also works offline).

## Not copied by git
* **Saved camera maps** (`~/rover_maps/`, ~12 GB of `.db` files). Only needed for
  `stored_map:=...`. Copy that folder with a USB stick - commands in [COMMANDS.md](COMMANDS.md)
  section 6.
* Arduino board settings are not needed: the firmware is in `firmware/`. Upload `rover_base.ino`
  from the new laptop once (or keep the Arduino as it is - the program stays on it).
