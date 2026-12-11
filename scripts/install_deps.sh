#!/usr/bin/env bash
# Project 2 dependencies on top of the base workstation.
set -euo pipefail
cd "$(dirname "$0")/../robot_ws"
sudo apt install -y ros-jazzy-robot-localization ros-jazzy-ros-gz ros-jazzy-xacro \
                    ros-jazzy-rosbag2-storage-mcap ros-jazzy-plotjuggler-ros python3-matplotlib
# rf2o (LiDAR scan-matching odometry) has no Jazzy binary: build from source
[ -d src/rf2o_laser_odometry ] || git clone -b ros2 https://github.com/MAPIRlab/rf2o_laser_odometry.git src/rf2o_laser_odometry
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
echo "Built. Next: bash scripts/start_workstation.sh   or   bash scripts/record_experiment.sh"
