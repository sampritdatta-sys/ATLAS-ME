#!/usr/bin/env bash
set -e

echo "=== ATLAS Raspberry Pi 5 Setup (Ubuntu 24.04 + ROS 2 Jazzy) ==="
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

sudo apt update
sudo apt install -y \
  ros-jazzy-robot-state-publisher \
  ros-jazzy-xacro \
  ros-jazzy-slam-toolbox \
  ros-jazzy-navigation2 \
  ros-jazzy-nav2-bringup \
  ros-jazzy-rplidar-ros \
  ros-jazzy-teleop-twist-keyboard \
  ros-jazzy-tf2-ros \
  python3-serial \
  python3-colcon-common-extensions

# Allow USB serial access to RPLIDAR (/dev/ttyUSB0) and ESP32 (/dev/ttyUSB1)
sudo usermod -aG dialout "$USER"

mkdir -p ~/atlas_ws/src
if [ -d "$SCRIPT_DIR/ros2_ws/src" ]; then
  cp -r "$SCRIPT_DIR/ros2_ws/src/"* ~/atlas_ws/src/
else
  cp -r "$SCRIPT_DIR/atlas_description" "$SCRIPT_DIR/atlas_slam" "$SCRIPT_DIR/atlas_navigation" "$SCRIPT_DIR/atlas_firmware_test" ~/atlas_ws/src/
fi

source /opt/ros/jazzy/setup.bash
cd ~/atlas_ws
colcon build --symlink-install

grep -qxF 'source ~/atlas_ws/install/setup.bash' ~/.bashrc || echo "source ~/atlas_ws/install/setup.bash" >> ~/.bashrc
echo ""
echo "Done! Log out & back in once for USB dialout permissions."
echo "1. Bring up real hardware (RPLIDAR A1M8 + ESP32 + MPU6050 fusion):"
echo "   ros2 launch atlas_navigation real_robot_bringup.launch.py lidar_port:=/dev/ttyUSB0 esp32_port:=/dev/ttyUSB1"
echo "2. Start live SLAM mapping:"
echo "   ros2 launch atlas_slam slam.launch.py use_sim_time:=false"
echo "3. Start Nav2 autonomous navigation:"
echo "   ros2 launch atlas_navigation real_robot_nav.launch.py"
echo "4. Or run collision-free wandering / lidar person follow:"
echo "   ros2 run atlas_firmware_test wander_search_node"
echo "   ros2 run atlas_firmware_test lidar_follow_node"
