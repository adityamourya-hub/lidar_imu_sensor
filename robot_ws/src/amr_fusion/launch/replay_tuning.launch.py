"""Re-run the EKF on a recorded bag with a different config: the tuning loop.

Why replay instead of re-simulating? The bag freezes the exact sensor data, including the
noise and slip bursts, so the ONLY thing that changes between two runs is the filter config.
That makes "Q/R change X reduced ATE by Y" a fair comparison.

    ros2 launch amr_fusion replay_tuning.launch.py \
        bag:=~/fusion_runs/slip_01 ekf_config:=/path/to/ekf_try2.yaml out:=~/fusion_runs/slip_01_try2
    ros2 run amr_fusion evaluate_bag ~/fusion_runs/slip_01_try2

Only filter INPUTS are played back: the old /odometry/filtered and /tf are excluded, so the
new EKF is the only odom->base_footprint publisher.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PLAY_TOPICS = ['/wheel/odom', '/imu/data', '/scan_odom', '/ground_truth/odom',
               '/wheel/slip_active', '/tf_static']
RECORD_TOPICS = ['/wheel/odom', '/scan_odom', '/odometry/filtered', '/ground_truth/odom',
                 '/wheel/slip_active', '/diagnostics']


def generate_launch_description():
    pkg = get_package_share_directory('amr_fusion')
    bag = LaunchConfiguration('bag')
    out = LaunchConfiguration('out')
    rate = LaunchConfiguration('rate')

    ekf = Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
               output='screen', parameters=[LaunchConfiguration('ekf_config'), {'use_sim_time': True}])

    recorder = ExecuteProcess(
        cmd=['ros2', 'bag', 'record', '--use-sim-time', '-s', 'mcap', '-o', out] + RECORD_TOPICS,
        output='screen')

    # --clock publishes /clock from the bag so every node runs on the recorded timeline.
    # Start playback a little after the recorder and EKF so nothing is missed.
    player = TimerAction(period=3.0, actions=[ExecuteProcess(
        cmd=['ros2', 'bag', 'play', bag, '--clock', '--rate', rate, '--topics'] + PLAY_TOPICS,
        output='screen')])

    return LaunchDescription([
        DeclareLaunchArgument('bag', description='input rosbag2 directory'),
        DeclareLaunchArgument('out', description='output rosbag2 directory'),
        DeclareLaunchArgument('rate', default_value='1.0'),
        DeclareLaunchArgument('ekf_config', default_value=os.path.join(pkg, 'config', 'ekf.yaml')),
        ekf, recorder, player,
    ])
