#!/usr/bin/env bash
# =====================================================================================
#  install.sh - set up a NEW laptop for the excavation rover (same as the original one)
#
#  Needs: Ubuntu 24.04 (64-bit), internet, an NVIDIA GPU for the ZED 2 camera.
#
#      git clone https://github.com/Emmanuel310306/rover_ws.git ~/rover_ws
#      cd ~/rover_ws
#      ./install.sh                # everything (asks for your password)
#      ./install.sh --no-zed       # simulation only (no NVIDIA / CUDA / ZED camera)
#      ./install.sh --no-arduino   # skip the Arduino IDE
#
#  Safe to run again: finished steps are skipped. If it says REBOOT, reboot and run it again.
#
#  Full list with versions: LIBRARIES.md   (package lists: requirements/*.txt)
#  What it installs (versions used on the original laptop, 22-Dec-2026):
#    1. basic tools (git, curl, zstd, ...)
#    2. ROS 2 Jazzy desktop + Gazebo Harmonic + ros2_control
#    3. Nav2, STVL, RTAB-Map, robot_localization, teleop, serial ...
#    4. rosdep + USB permission for the Arduino (group dialout)
#    5. NVIDIA driver 595 (open)                           [ZED]
#    6. CUDA 12 toolkit (12.9)                             [ZED]
#    7. ZED SDK 5.6 (CUDA 12)                              [ZED]
#    8. ZED ROS 2 wrapper v5.6.1, built in ~/zed_ws        [ZED]
#    9. this workspace (~/rover_ws), built  + this rover's calibration files (calibration/)
#   10. Arduino IDE 2.3.9 (AppImage in ~/Applications)
# =====================================================================================
set -eo pipefail

ZED=1; ARDUINO=1
for a in "$@"; do
  case "$a" in
    --no-zed) ZED=0 ;;
    --no-arduino) ARDUINO=0 ;;
    -h|--help) sed -n 2,30p "$0"; exit 0 ;;
    *) echo "unknown option $a (see ./install.sh --help)"; exit 1 ;;
  esac
done

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"     # this repository (rover_ws)
ZED_WS="$HOME/zed_ws"
ZED_SDK_URL="https://download.stereolabs.com/zedsdk/5.6/cu12/ubuntu24"
ZED_WRAPPER_TAG="v5.6.1"
NVIDIA_DRIVER="595-open"
ARDUINO_VER="2.3.9"
DL="$HOME/rover_install_downloads"
mkdir -p "$DL"

step() { echo; echo "=================================================================="; \
         echo ">>> $*"; echo "=================================================================="; }
ok()   { echo "    [ok] $*"; }
reboot_needed() {
  echo; echo "#################################################################"
  echo "#  REBOOT NOW (sudo reboot), then run ./install.sh again.       #"
  echo "#  $*"; echo "#################################################################"
  exit 0
}

# ---- 0. checks ------------------------------------------------------------------------
. /etc/os-release
if [ "$VERSION_ID" != "24.04" ]; then
  echo "This needs Ubuntu 24.04 (found: $PRETTY_NAME). ROS 2 Jazzy runs on 24.04 only."; exit 1
fi
if [ "$(id -u)" = 0 ]; then echo "Run as your normal user (not sudo): ./install.sh"; exit 1; fi
echo "Workspace: $WS     ZED camera: $([ $ZED = 1 ] && echo yes || echo no)"
sudo -v      # ask for the password once at the start

# ---- 1. basic tools ---------------------------------------------------------------------
step "1/10  Basic tools"
sudo apt-get update
pkgs() { grep -v '^\s*#' "$WS/requirements/$1" | sed 's/#.*//' | tr -s ' \n' ' '; }
# shellcheck disable=SC2046
sudo apt-get install -y $(pkgs apt-system.txt)
ok "basic tools (requirements/apt-system.txt)"

# ---- 2. ROS 2 Jazzy ---------------------------------------------------------------------
step "2/10  ROS 2 Jazzy (desktop) + Gazebo Harmonic"
if ! dpkg -s ros2-apt-source >/dev/null 2>&1 && [ ! -f /etc/apt/sources.list.d/ros2.list ] \
   && [ ! -f /etc/apt/sources.list.d/ros2.sources ]; then
  sudo add-apt-repository -y universe
  V=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
      | grep -F '"tag_name"' | awk -F'"' '{print $4}')
  curl -L -o "$DL/ros2-apt-source.deb" \
    "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${V}/ros2-apt-source_${V}.${UBUNTU_CODENAME}_all.deb"
  sudo dpkg -i "$DL/ros2-apt-source.deb"
  sudo apt-get update
fi
sudo apt-get install -y ros-jazzy-desktop ros-dev-tools
ok "ROS 2 Jazzy"

# ---- 3. ROS packages used by the rover ------------------------------------------------
step "3/10  Rover ROS packages (Gazebo, ros2_control, Nav2, RTAB-Map, STVL, EKF ...)"
# shellcheck disable=SC2046
sudo apt-get install -y $(pkgs apt-ros.txt)
# all ROS packages must be from the same release (mixed versions -> "undefined symbol" crashes)
sudo apt-get install --only-upgrade -y 'ros-jazzy-*'
ok "rover packages (requirements/apt-ros.txt)"

# ---- 4. rosdep + Arduino USB permission ------------------------------------------------
step "4/10  rosdep + USB permission"
[ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || sudo rosdep init
rosdep update
if ! id -nG "$USER" | grep -qw dialout; then
  sudo usermod -aG dialout "$USER"
  echo "    added $USER to group 'dialout' (Arduino USB) - active after the next login/reboot"
fi
ok "rosdep, dialout"

source /opt/ros/jazzy/setup.bash

if [ $ZED = 1 ]; then
  # ---- 5. NVIDIA driver ---------------------------------------------------------------
  step "5/10  NVIDIA driver ($NVIDIA_DRIVER)"
  if nvidia-smi >/dev/null 2>&1; then
    ok "driver running: $(nvidia-smi --query-gpu=name,driver_version --format=csv,noheader)"
  else
    if ! lspci | grep -qi nvidia; then
      echo "No NVIDIA GPU found - the ZED 2 needs one. Use ./install.sh --no-zed"; exit 1
    fi
    sudo apt-get install -y ubuntu-drivers-common
    sudo ubuntu-drivers install "nvidia:$NVIDIA_DRIVER" || sudo ubuntu-drivers install
    reboot_needed "(NVIDIA driver installed; it starts after a reboot)"
  fi

  # ---- 6. CUDA 12 ---------------------------------------------------------------------
  step "6/10  CUDA 12 toolkit"
  if [ -x /usr/local/cuda-12/bin/nvcc ] || ls -d /usr/local/cuda-12.* >/dev/null 2>&1; then
    ok "CUDA 12 already installed"
  else
    wget -q -O "$DL/cuda-keyring.deb" \
      https://developer.download.nvidia.com/compute/cuda/repos/ubuntu2404/x86_64/cuda-keyring_1.1-1_all.deb
    sudo dpkg -i "$DL/cuda-keyring.deb"
    sudo apt-get update
    sudo apt-get install -y cuda-toolkit-12
    ok "CUDA 12"
  fi

  # ---- 7. ZED SDK ---------------------------------------------------------------------
  step "7/10  ZED SDK 5.6 (CUDA 12)"
  if [ -f /usr/local/zed/zed-config-version.cmake ]; then
    ok "ZED SDK $(grep -m1 -o '"[0-9.]*"' /usr/local/zed/zed-config-version.cmake) already installed"
  else
    wget -O "$DL/ZED_SDK.zstd.run" "$ZED_SDK_URL"
    chmod +x "$DL/ZED_SDK.zstd.run"
    "$DL/ZED_SDK.zstd.run" -- silent skip_python skip_drivers
    ok "ZED SDK"
  fi
  # this rover's ZED 2 factory calibration (otherwise downloaded at the first start - needs internet)
  for f in "$WS"/calibration/zed/*.conf; do
    [ -f "$f" ] || continue
    if [ -f "/usr/local/zed/settings/$(basename "$f")" ]; then
      ok "ZED calibration $(basename "$f") already there"
    else
      sudo mkdir -p /usr/local/zed/settings
      sudo cp "$f" /usr/local/zed/settings/ && sudo chmod a+r "/usr/local/zed/settings/$(basename "$f")"
      ok "ZED calibration $(basename "$f") -> /usr/local/zed/settings/"
    fi
  done

  # ---- 8. ZED ROS 2 wrapper -----------------------------------------------------------
  step "8/10  ZED ROS 2 wrapper $ZED_WRAPPER_TAG  (~/zed_ws, takes ~10-20 min)"
  if [ -f "$ZED_WS/install/zed_wrapper/share/zed_wrapper/package.xml" ]; then
    ok "already built in $ZED_WS"
  else
    mkdir -p "$ZED_WS/src"
    [ -d "$ZED_WS/src/zed-ros2-wrapper" ] || git clone --depth 1 --branch "$ZED_WRAPPER_TAG" \
        https://github.com/stereolabs/zed-ros2-wrapper.git "$ZED_WS/src/zed-ros2-wrapper"
    (cd "$ZED_WS" && rosdep install --from-paths src --ignore-src -r -y \
       && colcon build --symlink-install --cmake-args=-DCMAKE_BUILD_TYPE=Release \
          --parallel-workers 4)
    ok "ZED wrapper"
  fi
else
  echo; echo ">>> 5-8/10  skipped (--no-zed): simulation only"
fi

# ---- 9. this workspace ----------------------------------------------------------------
step "9/10  Build the rover workspace ($WS)"
cd "$WS"
rosdep install --from-paths src --ignore-src -r -y \
  --skip-keys "zed_wrapper zed_components zed_ros2" || true
[ -f "$ZED_WS/install/setup.bash" ] && source "$ZED_WS/install/setup.bash"
colcon build --symlink-install
ok "rover_ws built"
# this rover's measured camera mount (real_nav improves it at every start)
mkdir -p "$HOME/rover_maps"
if [ -f "$HOME/rover_maps/camera_mount.yaml" ]; then
  ok "camera mount calibration already in ~/rover_maps"
else
  cp "$WS/calibration/camera_mount.yaml" "$HOME/rover_maps/camera_mount.yaml"
  ok "camera mount calibration -> ~/rover_maps/camera_mount.yaml"
fi
# this rover's distance calibration (tape measure, calibrate_distance) - if it was copied into the repo
if [ -f "$WS/calibration/wheel_scale.yaml" ]; then
  if [ -f "$HOME/rover_maps/wheel_scale.yaml" ]; then
    ok "distance calibration already in ~/rover_maps"
  else
    cp "$WS/calibration/wheel_scale.yaml" "$HOME/rover_maps/wheel_scale.yaml"
    ok "distance calibration -> ~/rover_maps/wheel_scale.yaml"
  fi
fi

# ---- 10. Arduino IDE -------------------------------------------------------------------
if [ $ARDUINO = 1 ]; then
  step "10/10  Arduino IDE $ARDUINO_VER"
  APP="$HOME/Applications/arduino-ide_${ARDUINO_VER}_Linux_64bit.AppImage"
  if [ -f "$APP" ]; then
    ok "already in $APP"
  else
    mkdir -p "$HOME/Applications"
    wget -O "$APP" "https://downloads.arduino.cc/arduino-ide/arduino-ide_${ARDUINO_VER}_Linux_64bit.AppImage"
    chmod +x "$APP"
    ok "Arduino IDE -> $APP"
  fi
fi

# ---- done ------------------------------------------------------------------------------
cat <<EOF

==================================================================
  DONE.  In every new terminal:   source $WS/rover_env.sh

  Test the simulation:
      ros2 launch rover_navigation sim_nav.launch.py
  Test the camera (ZED 2 in a USB 3 port, NOT a hub):
      ros2 launch rover_navigation zed_handheld.launch.py
  Real rover (Arduino + ZED):
      ros2 launch rover_navigation real_nav.launch.py mission:=true     # navigation + your RViz points
      ros2 launch rover_navigation manual_drive.launch.py               # drive + actuator by hand
      ros2 run rover_navigation actuator extend                         # actuator by itself (retract)
  ALL commands: COMMANDS.md

  Arduino: open $( [ $ARDUINO = 1 ] && echo "~/Applications/arduino-ide_${ARDUINO_VER}_Linux_64bit.AppImage" || echo "the Arduino IDE"),
  board "Arduino Mega or Mega 2560", upload firmware/rover_base/rover_base.ino

  If you were just added to group 'dialout': log out and in (or reboot) once.
  Guides: COMMANDS.md, INSTALL.md, README.md, VSLAM_GUIDE.md, HARDWARE_GUIDE.md
==================================================================
EOF
