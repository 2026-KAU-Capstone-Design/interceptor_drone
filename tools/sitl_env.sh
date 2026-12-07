#!/usr/bin/env bash
# Source this file for command-line clients in the same local-only SITL graph.
SITL_PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export ROS_DOMAIN_ID=81 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export GZ_PARTITION=interceptor_fixed_wing_yaw GZ_IP=127.0.0.1
export FASTRTPS_DEFAULT_PROFILES_FILE="$SITL_PROJECT_DIR/config/sitl_fastdds_loopback.xml"
export FASTDDS_DEFAULT_PROFILES_FILE="$FASTRTPS_DEFAULT_PROFILES_FILE"
export PYTHONDONTWRITEBYTECODE=1
source /opt/ros/humble/setup.bash
source "$SITL_PROJECT_DIR/ros2_ws/install/setup.bash"
