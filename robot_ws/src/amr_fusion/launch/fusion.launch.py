"""Project 2: LiDAR-IMU-wheel EKF fusion with injected wheel slip.

    ros2 launch amr_fusion fusion.launch.py                       # slip ON, drive pattern, no recording
    ros2 launch amr_fusion fusion.launch.py record:=true run_name:=slip_01
    ros2 launch amr_fusion fusion.launch.py slip:=false run_name:=baseline record:=true

Data flow
  gz DiffDrive  -> /wheel/odom_raw -> wheel_slip_injector -> /wheel/odom  --\
  gz IMU        -> /imu/data_raw   -> covariance_relay    -> /imu/data    ---+--> ekf_filter_node
  gz LiDAR /scan -> rf2o_laser_odometry -> /scan_odom_raw -> covariance_relay -> /scan_odom --/
                                                                  |
                                       /odometry/filtered + TF odom->base_footprint
  gz OdometryPublisher -> /ground_truth/odom   (scoring only)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node

RECORD_TOPICS = [
    '/wheel/odom', '/wheel/odom_raw', '/wheel/slip_active',
    '/imu/data', '/scan', '/scan_odom',
    '/odometry/filtered', '/ground_truth/odom',
    '/tf', '/tf_static', '/cmd_vel', '/diagnostics',
]


def generate_launch_description():
    pkg = get_package_share_directory('amr_fusion')
    desc_pkg = get_package_share_directory('amr_description')
    sim_time = {'use_sim_time': True}

    slip = LaunchConfiguration('slip')
    record = LaunchConfiguration('record')
    run_name = LaunchConfiguration('run_name')
    runs_dir = LaunchConfiguration('runs_dir')
    ekf_config = LaunchConfiguration('ekf_config')
    drive = LaunchConfiguration('drive')

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(desc_pkg, 'launch', 'sim.launch.py')),
        launch_arguments={
            'bridge_config': os.path.join(desc_pkg, 'config', 'gz_bridge_fusion.yaml'),
            'headless': LaunchConfiguration('headless'),
        }.items(),
    )

    slip_injector = Node(
        package='amr_fusion', executable='wheel_slip_injector', output='screen',
        parameters=[sim_time, {
            'enabled': slip,          # 'true'/'false' string is YAML-parsed to a bool
            'seed': 42, 'slip_period_s': 20.0, 'slip_duration_s': 2.5,
            'slip_gain': 1.6, 'yaw_slip_bias': 0.25,
        }],
    )

    imu_relay = Node(
        package='amr_fusion', executable='covariance_relay', name='imu_covariance_relay',
        output='screen',
        parameters=[sim_time, {'msg_type': 'imu', 'only_if_zero': True,
                               'angular_velocity_cov_diag': [4e-4, 4e-4, 4e-4],
                               'linear_acceleration_cov_diag': [4e-3, 4e-3, 4e-3]}],
        remappings=[('in', '/imu/data_raw'), ('out', '/imu/data')],
    )

    # rf2o: dense range-flow scan matching -> 2D odometry from LiDAR alone.
    # publish_tf MUST be false: the EKF is the only odom->base_footprint publisher.
    rf2o = Node(
        package='rf2o_laser_odometry', executable='rf2o_laser_odometry_node',
        name='rf2o_laser_odometry', output='screen',
        parameters=[sim_time, {
            'laser_scan_topic': '/scan',
            'odom_topic': '/scan_odom_raw',
            'publish_tf': False,
            'base_frame_id': 'base_footprint',
            'odom_frame_id': 'odom',
            'init_pose_from_topic': '',
            'freq': 10.0,
        }],
    )

    scan_odom_relay = Node(
        package='amr_fusion', executable='covariance_relay', name='scan_odom_covariance_relay',
        output='screen',
        parameters=[sim_time, {'msg_type': 'odom', 'only_if_zero': False,
                               # per-scan pose noise; differential mode turns this into a
                               # velocity variance of roughly 2*sigma^2/dt^2
                               'pose_cov_diag': [0.0004, 0.0004, 1e6, 1e6, 1e6, 0.0009],
                               'twist_cov_diag': [0.05, 0.05, 1e6, 1e6, 1e6, 0.05]}],
        remappings=[('in', '/scan_odom_raw'), ('out', '/scan_odom')],
    )

    ekf = Node(
        package='robot_localization', executable='ekf_node', name='ekf_filter_node',
        output='screen', parameters=[ekf_config, sim_time],
    )

    driver = Node(package='amr_fusion', executable='drive_pattern', output='screen',
                  parameters=[sim_time, {'laps': 3}], condition=IfCondition(drive))

    bag = ExecuteProcess(
        cmd=['ros2', 'bag', 'record', '--use-sim-time', '-s', 'mcap',
             '-o', PathJoinSubstitution([runs_dir, run_name])] + RECORD_TOPICS,
        output='screen', condition=IfCondition(record),
    )

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('slip', default_value='true', description='inject wheel slip'),
        DeclareLaunchArgument('drive', default_value='true', description='run the rectangle pattern'),
        DeclareLaunchArgument('record', default_value='false'),
        DeclareLaunchArgument('run_name', default_value='slip_01'),
        DeclareLaunchArgument('runs_dir', default_value=os.path.expanduser('~/fusion_runs')),
        DeclareLaunchArgument('ekf_config', default_value=os.path.join(pkg, 'config', 'ekf.yaml')),
        sim, slip_injector, imu_relay, rf2o, scan_odom_relay, ekf, driver, bag,
    ])
