#!/bin/bash
# Writes the ROS 2 environment to .vscode/ros.env so the VS Code debugger
# (launch.json "envFile") can import rclpy and the robot's message packages.
# Run automatically as the preLaunchTask before every F5.
set -e
HERE="$(cd "$(dirname "$0")" && pwd)"
PROJECT="$(dirname "$HERE")"

# The robot's settings (ROS_DOMAIN_ID etc.) - the same file the robot's own software reads at boot.
if [ -f /home/ubuntu/ros2_ws/.typerc ]; then source /home/ubuntu/ros2_ws/.typerc > /dev/null; fi

source /opt/ros/humble/setup.bash
source /home/ubuntu/ros2_ws/install/local_setup.bash
source /home/ubuntu/third_party_ros2/third_party_ws/install/local_setup.bash

# Let scripts anywhere in the project do "from interfaces.clawpiinterface import ClawPi".
export PYTHONPATH="$PROJECT:$PYTHONPATH"

# Flask, Ultralytics, OpenVINO and MediaPipe are installed for the ubuntu user (pip install --user). VS Code runs
# as root, which doesn't look in another user's folder, so add it - last, so system and ROS packages come first.
case ":$PYTHONPATH:" in
    *":/home/ubuntu/.local/lib/python3.10/site-packages:"*) ;;
    *) export PYTHONPATH="$PYTHONPATH:/home/ubuntu/.local/lib/python3.10/site-packages" ;;
esac

env | grep -E '^(PATH|PYTHONPATH|LD_LIBRARY_PATH|AMENT_PREFIX_PATH|COLCON_PREFIX_PATH|CMAKE_PREFIX_PATH|PKG_CONFIG_PATH|ROS_[A-Z_]*|RMW_[A-Z_]*)=' \
    > "$HERE/ros.env"

# Use UDP only: VS Code runs as root here, and Fast DDS shared memory
# between root and the ubuntu-user bringup nodes fails.
echo "FASTRTPS_DEFAULT_PROFILES_FILE=$HERE/fastdds_udp.xml" >> "$HERE/ros.env"
echo "RCUTILS_COLORIZED_OUTPUT=1" >> "$HERE/ros.env"

# Hand files that root created (new files, logs, databases) back to ubuntu, the robot's normal user.
# Only root-owned files, only in this project (under /home/ubuntu) and the app's settings folder.
# -h changes a symbolic link itself, never the file it points to. "|| true": this can never stop F5.
if [ "$(id -u)" -eq 0 ]; then
    case "$PROJECT" in
        /home/ubuntu/*)
            find "$PROJECT" /home/ubuntu/.config/clawpi -xdev -uid 0 -exec chown -h ubuntu:ubuntu {} + 2>/dev/null || true ;;
    esac
fi
