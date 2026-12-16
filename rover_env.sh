#!/usr/bin/env bash
# Source this in every terminal used for the rover:   source ~/rover_ws/rover_env.sh
#
# Your ~/.bashrc points Fast DDS at remote peers (172.20.10.x, ~/fastdds_peers.xml) from another
# project. With that profile, nodes on this laptop cannot discover each other, so the rover sim
# (robot_state_publisher -> Gazebo spawner, controllers, RViz) would hang. This undoes it for this
# shell only and keeps all ROS traffic on this machine.
unset FASTRTPS_DEFAULT_PROFILES_FILE ROS_STATIC_PEERS FASTDDS_BUILTIN_TRANSPORTS
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
source /opt/ros/jazzy/setup.bash
# ZED 2 camera driver (separate workspace ~/zed_ws, only if it has been built)
[ -f "$HOME/zed_ws/install/setup.bash" ] && source "$HOME/zed_ws/install/setup.bash"
source "$(dirname "${BASH_SOURCE[0]}")/install/setup.bash"
echo "rover_ws ready (ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}, local-only DDS)"
