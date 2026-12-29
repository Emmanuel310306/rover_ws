#!/usr/bin/env bash
# =====================================================================================
#  install.sh - set up a NEW laptop for the excavation rover (same as the original one)
#
#  Needs: Ubuntu 24.04 (64-bit), internet, an NVIDIA GPU for the ZED 2 camera.
#
#  ONE COMMAND (paste into a terminal, Ctrl+Alt+T) - downloads the whole project into ~/rover_ws
#  and installs everything it needs:
#
#      bash <(wget -qO- https://raw.githubusercontent.com/Emmanuel310306/rover_ws/main/install.sh)
#
#  The same command on a laptop that already has ~/rover_ws: gets the newest version from GitHub
#  (git pull) and installs / builds whatever is missing. Or, inside the project:
#      cd ~/rover_ws && ./install.sh
#
#  Options (add them after either command):
#      --no-zed       simulation only (no NVIDIA / CUDA / ZED camera)
#      --no-arduino   skip the Arduino IDE
#      --no-bashrc    don't load rover_env.sh automatically in every new terminal
#      --old-gpu / --new-gpu   force the graphics-card choice below (normally found by itself)
#
#  Graphics card (found by itself, both work with the same rover code):
#    RTX 20xx / GTX 16xx and newer : NVIDIA driver 595 (open), CUDA 12.9, ZED SDK 5.6, ZED driver v5.6.1
#    GTX 10xx and older (e.g. 1050): NVIDIA driver 580 (the last one for these cards), CUDA 12.6,
#                                    ZED SDK 5.0 "TensorRT 8" (the last ZED SDK for them), ZED driver 5.0.0
#
#  Safe to run again: finished steps are skipped. If it says REBOOT, reboot and run it again.
#
#  Full list with versions: LIBRARIES.md   (package lists: requirements/*.txt)
#  What it installs (versions used on the original laptop, 22-Dec-2026):
#    0. the project itself (git clone into ~/rover_ws), when started with the one command
#    1. basic tools (git, curl, zstd, ...)
#    2. ROS 2 Jazzy desktop + Gazebo Harmonic + ros2_control
#    3. Nav2, STVL, RTAB-Map, robot_localization, teleop, serial ...
#    4. rosdep + USB permission for the Arduino (group dialout)
#    5. NVIDIA driver 595 open  (GTX 10xx: 580)            [ZED]
#    6. CUDA 12 toolkit 12.9    (GTX 10xx: 12.6)           [ZED]
#    7. ZED SDK 5.6             (GTX 10xx: 5.0 TensorRT 8) [ZED]
#    8. ZED ROS 2 wrapper v5.6.1 (GTX 10xx: 5.0.0), built in ~/zed_ws   [ZED]
#    9. this workspace (~/rover_ws), built  + this rover's calibration files (calibration/)
#   10. Arduino IDE 2.3.9 (AppImage in ~/Applications)
#   11. ~/.bashrc loads rover_env.sh, so every new terminal is ready for the rover
# =====================================================================================
set -eo pipefail

REPO_URL="${ROVER_REPO_URL:-https://github.com/Emmanuel310306/rover_ws.git}"
WS="$(cd "$(dirname "${BASH_SOURCE[0]:-.}")" 2>/dev/null && pwd || true)"   # this repository (rover_ws)

# ---- 0. started with the one command (straight from GitHub)? -> get the project first -------
if [ ! -f "$WS/rover_env.sh" ] || [ ! -d "$WS/src/rover_navigation" ]; then
  TARGET="$HOME/rover_ws"
  echo ">>> 0/11  Download the rover project into $TARGET"
  if [ "$(id -u)" = 0 ]; then echo "Run it as your normal user (without sudo)."; exit 1; fi
  if ! command -v git >/dev/null 2>&1; then
    echo "    installing git (asks for your password)"
    sudo apt-get update && sudo apt-get install -y git
  fi
  if [ -d "$TARGET/.git" ]; then
    echo "    $TARGET is already there -> getting the newest version (git pull)"
    git -C "$TARGET" pull --ff-only \
      || echo "    !! could not update $TARGET (your own changes there?) - installing it as it is"
  elif [ -e "$TARGET" ]; then
    echo "$TARGET exists but is not the rover project. Rename it, then run the command again:"
    echo "    mv ~/rover_ws ~/rover_ws_old"; exit 1
  else
    git clone "$REPO_URL" "$TARGET"
  fi
  exec bash "$TARGET/install.sh" "$@"
fi

ZED=1; ARDUINO=1; BASHRC=1; GPU=auto
for a in "$@"; do
  case "$a" in
    --no-zed) ZED=0 ;;
    --old-gpu) GPU=old ;;
    --new-gpu) GPU=new ;;
    --no-arduino) ARDUINO=0 ;;
    --no-bashrc) BASHRC=0 ;;
    -h|--help) sed -n '3,/^# =====/p' "$0" | sed '$d'; exit 0 ;;
    *) echo "unknown option $a (see ./install.sh --help)"; exit 1 ;;
  esac
done

ZED_WS="$HOME/zed_ws"
ARDUINO_VER="2.3.9"

# ---- graphics card -> which NVIDIA driver, CUDA, ZED SDK and ZED ROS 2 driver fit it -------
# ZED SDK 5.6 needs "compute capability" 7.5+ (Turing: RTX 20xx / GTX 16xx and newer).
# Older cards (Pascal GTX 10xx, e.g. GTX 1050 = 6.1) get the last versions made for them.
gpu_is_old() {
  local cc id
  cc=$(nvidia-smi --query-gpu=compute_cap --format=csv,noheader 2>/dev/null | head -1 | tr -d ' ')
  if [[ "$cc" =~ ^[0-9]+\.[0-9]+$ ]]; then          # driver running: ask it
    awk -v c="$cc" 'BEGIN { exit !(c + 0 < 7.5) }'; return
  fi
  # no driver yet: NVIDIA PCI device id - all chips before Turing (0x1e00) are older than 7.5
  id=$(lspci -nn -d 10de: 2>/dev/null | grep -E '\[03(00|02)\]' | grep -oiE '10de:[0-9a-f]{4}' | head -1 | cut -d: -f2)
  [ -n "$id" ] && [ $((16#$id)) -lt $((16#1e00)) ]
}
if [ "$GPU" = auto ]; then
  if gpu_is_old; then GPU=old; else GPU=new; fi
fi
if [ "$GPU" = old ]; then
  NVIDIA_DRIVER="580"            # last driver for GTX 9xx/10xx (no "open" variant for them)
  CUDA_PKG="cuda-toolkit-12-6"; CUDA_DIR="/usr/local/cuda-12.6"; CUDA_NAME="CUDA 12.6"
  ZED_SDK_VER="5.0"; ZED_SDK_URL="https://download.stereolabs.com/zedsdk/5.0/cu12_trt8/ubuntu24"
  ZED_SDK_NAME="ZED SDK 5.0 (CUDA 12, TensorRT 8 - for GTX 10xx)"
  ZED_WRAPPER_TAG="humble-v5.0.0"  # ZED ROS 2 driver 5.0 (works on Jazzy too)
else
  NVIDIA_DRIVER="595-open"
  CUDA_PKG="cuda-toolkit-12"; CUDA_DIR="/usr/local/cuda-12"; CUDA_NAME="CUDA 12"
  ZED_SDK_VER="5.6"; ZED_SDK_URL="https://download.stereolabs.com/zedsdk/5.6/cu12/ubuntu24"
  ZED_SDK_NAME="ZED SDK 5.6 (CUDA 12)"
  ZED_WRAPPER_TAG="v5.6.1"
fi
GPU_NAME=$(lspci -nn -d 10de: 2>/dev/null | grep -E '\[03(00|02)\]' | sed 's/.*NVIDIA Corporation //; s/ (rev.*//; s/ \[10de:[0-9a-fA-F]*\]//' | head -1)
DL="$HOME/rover_install_downloads"
mkdir -p "$DL"

step() { echo; echo "=================================================================="; \
         echo ">>> $*"; echo "=================================================================="; }
ok()   { echo "    [ok] $*"; }
reboot_needed() {
  echo; echo "#################################################################"
  echo "#  REBOOT NOW (sudo reboot), then run it again:                 #"
  echo "#      cd ~/rover_ws && ./install.sh                              #"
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
if [ $ZED = 1 ]; then
  echo "Graphics card: ${GPU_NAME:-no NVIDIA card found}"
  echo "  -> $([ $GPU = old ] && echo 'OLDER card (GTX 10xx): versions made for it' || echo 'RTX / newer card'):" \
       "NVIDIA driver $NVIDIA_DRIVER, $CUDA_NAME, ZED SDK $ZED_SDK_VER, ZED ROS 2 driver $ZED_WRAPPER_TAG"
fi
sudo -v      # ask for the password once at the start

# ---- 1. basic tools ---------------------------------------------------------------------
step "1/11  Basic tools"
sudo apt-get update
pkgs() { grep -v '^\s*#' "$WS/requirements/$1" | sed 's/#.*//' | tr -s ' \n' ' '; }
# shellcheck disable=SC2046
sudo apt-get install -y $(pkgs apt-system.txt)
ok "basic tools (requirements/apt-system.txt)"

# ---- 2. ROS 2 Jazzy ---------------------------------------------------------------------
step "2/11  ROS 2 Jazzy (desktop) + Gazebo Harmonic"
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
step "3/11  Rover ROS packages (Gazebo, ros2_control, Nav2, RTAB-Map, STVL, EKF ...)"
# shellcheck disable=SC2046
sudo apt-get install -y $(pkgs apt-ros.txt)
# all ROS packages must be from the same release (mixed versions -> "undefined symbol" crashes)
sudo apt-get install --only-upgrade -y 'ros-jazzy-*'
ok "rover packages (requirements/apt-ros.txt)"

# ---- 4. rosdep + Arduino USB permission ------------------------------------------------
step "4/11  rosdep + USB permission"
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
  step "5/11  NVIDIA driver ($NVIDIA_DRIVER)"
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
  step "6/11  $CUDA_NAME toolkit"
  # any CUDA 12.x is fine for the ZED SDK (it needs CUDA 12, not one exact 12.x)
  if [ -x "$CUDA_DIR/bin/nvcc" ] || ls -d /usr/local/cuda-12.* >/dev/null 2>&1; then
    ok "CUDA 12 already installed ($(ls -d /usr/local/cuda-12.* 2>/dev/null | xargs -n1 basename | tr '\n' ' '))"
  else
    wget -q -O "$DL/cuda-keyring.deb" \
      https://developer.download.nvidia.com/compute/cuda/repos/ubuntu2404/x86_64/cuda-keyring_1.1-1_all.deb
    sudo dpkg -i "$DL/cuda-keyring.deb"
    sudo apt-get update
    sudo apt-get install -y "$CUDA_PKG"
    ok "$CUDA_NAME"
  fi

  # ---- 7. ZED SDK ---------------------------------------------------------------------
  step "7/11  $ZED_SDK_NAME"
  HAVE_SDK=$(grep -m1 -oE '"[0-9]+\.[0-9]+' /usr/local/zed/zed-config-version.cmake 2>/dev/null | tr -d '"' || true)
  if [ "$HAVE_SDK" = "$ZED_SDK_VER" ]; then
    ok "ZED SDK $(grep -m1 -o '"[0-9.]*"' /usr/local/zed/zed-config-version.cmake) already installed"
  else
    [ -n "$HAVE_SDK" ] && echo "    ZED SDK $HAVE_SDK is installed, but this graphics card needs $ZED_SDK_VER -> replacing it"
    RUN="$DL/ZED_SDK_${ZED_SDK_VER}_${GPU}.zstd.run"
    wget -O "$RUN" "$ZED_SDK_URL"
    chmod +x "$RUN"
    "$RUN" -- silent skip_python skip_drivers
    ok "$ZED_SDK_NAME"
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
  step "8/11  ZED ROS 2 wrapper $ZED_WRAPPER_TAG  (~/zed_ws, takes ~10-20 min)"
  WR_SRC="$ZED_WS/src/zed-ros2-wrapper"
  HAVE_TAG=$(git -C "$WR_SRC" describe --tags --exact-match 2>/dev/null || true)
  if [ -f "$ZED_WS/install/zed_wrapper/share/zed_wrapper/package.xml" ] && [ "$HAVE_TAG" = "$ZED_WRAPPER_TAG" ]; then
    ok "already built in $ZED_WS"
  else
    if [ -d "$WR_SRC" ] && [ "$HAVE_TAG" != "$ZED_WRAPPER_TAG" ]; then
      # another version is there (does not fit this graphics card / ZED SDK): keep it aside
      OLD_ZED_WS="${ZED_WS}.old_${HAVE_TAG:-unknown}_$(date +%Y%m%d_%H%M%S)"
      mv "$ZED_WS" "$OLD_ZED_WS"
      echo "    ZED wrapper ${HAVE_TAG:-(unknown version)} moved to $OLD_ZED_WS (delete it later if all works)"
    fi
    mkdir -p "$ZED_WS/src"
    [ -d "$ZED_WS/src/zed-ros2-wrapper" ] || git clone --depth 1 --branch "$ZED_WRAPPER_TAG" \
        https://github.com/stereolabs/zed-ros2-wrapper.git "$ZED_WS/src/zed-ros2-wrapper"
    (cd "$ZED_WS" && rosdep install --from-paths src --ignore-src -r -y \
       && colcon build --symlink-install --cmake-args=-DCMAKE_BUILD_TYPE=Release \
          --parallel-workers 4)
    ok "ZED wrapper"
  fi
else
  echo; echo ">>> 5-8/11  skipped (--no-zed): simulation only"
fi

# ---- 9. this workspace ----------------------------------------------------------------
step "9/11  Build the rover workspace ($WS)"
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
REPO_W="$WS/calibration/wheel_scale.yaml"; HOME_W="$HOME/rover_maps/wheel_scale.yaml"
if [ -f "$REPO_W" ]; then
  if [ ! -f "$HOME_W" ]; then
    cp "$REPO_W" "$HOME_W"
    ok "distance calibration -> ~/rover_maps/wheel_scale.yaml ($(grep -m1 '^distance_scale' "$REPO_W"))"
  elif cmp -s "$REPO_W" "$HOME_W"; then
    ok "distance calibration already in ~/rover_maps"
  elif grep -q '^measured_by: tape' "$REPO_W" && ! grep -q '^measured_by: tape' "$HOME_W"; then
    # the repo has the tape-measured value, this laptop only an older camera-measured one
    cp "$HOME_W" "$HOME_W.bak"
    cp "$REPO_W" "$HOME_W"
    ok "tape-measured distance calibration -> ~/rover_maps/wheel_scale.yaml (old one kept as wheel_scale.yaml.bak)"
  else
    ok "kept this laptop's own ~/rover_maps/wheel_scale.yaml (calibration/README.md: how to share it)"
  fi
fi

# ---- 10. Arduino IDE -------------------------------------------------------------------
if [ $ARDUINO = 1 ]; then
  step "10/11  Arduino IDE $ARDUINO_VER"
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

# ---- 11. every new terminal ready for the rover -----------------------------------------
if [ $BASHRC = 1 ]; then
  step "11/11  Load the rover setup (rover_env.sh) in every new terminal"
  if grep -qF "$WS/rover_env.sh" "$HOME/.bashrc" 2>/dev/null; then
    ok "already in ~/.bashrc"
  else
    {
      echo ""
      echo "# excavation rover: every new terminal is ready (added by $WS/install.sh;"
      echo "# delete these 3 lines to stop it - then type: source $WS/rover_env.sh)"
      echo "[ -f \"$WS/install/setup.bash\" ] && source \"$WS/rover_env.sh\""
    } >> "$HOME/.bashrc"
    ok "added to ~/.bashrc (works in terminals opened from now on)"
  fi
fi

# ---- done ------------------------------------------------------------------------------
if [ $BASHRC = 1 ]; then TERM_HINT="New terminals are ready by themselves (~/.bashrc). In THIS one type once:"
else TERM_HINT="In every new terminal first:"; fi
cat <<EOF

==================================================================
  DONE.  $TERM_HINT
      source $WS/rover_env.sh

  Test the simulation:
      ros2 launch rover_navigation sim_nav.launch.py
  Test the camera (ZED 2 in a USB 3 port, NOT a hub):
      ros2 launch rover_navigation zed_handheld.launch.py
  Real rover (Arduino + ZED):
      ros2 launch rover_navigation real_nav.launch.py tag_align:=true mission:=dig   # FULL automatic dig + dump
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
