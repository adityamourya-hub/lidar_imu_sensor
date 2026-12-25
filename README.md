# lidar_imu_sensor

Two independent pieces of work on differential-drive robots:

1. `robot_ws/`: a ROS 2 Jazzy experiment that fuses wheel odometry, a gyro and LiDAR scan matching with `robot_localization`, under repeatable injected wheel slip, and scores each estimate against ground truth.
2. `rover/`: a standalone Raspberry Pi controller that drives directly from RPLIDAR C1 points, without ROS or odometry. See [rover/README.md](rover/README.md).

Status: the slip model, metrics and rover controller are unit-tested. The results below come from an offline Python simulation. No recorded Gazebo run or hardware data is included.

## Slip experiment

    Gazebo DiffDrive --> wheel_slip_injector --> /wheel/odom ----+
    Gazebo IMU -------> covariance_relay -----> /imu/data -------+--> ekf_node --> /odometry/filtered
    Gazebo LiDAR -----> rf2o --> covariance_relay --> /scan_odom -+              --> TF odom->base_footprint
    Gazebo ground truth ------------------------------------------> rosbag2 --> evaluate_bag

`SlipModel` multiplies forward speed by 1.6 and adds a yaw-rate error of 0.25 rad/s for 2.5 s in every 20 s, starting one period in. The sign of the yaw error alternates. Noise is seeded, so runs repeat exactly. The advertised covariance stays constant during slip, as it would from a real wheel-odometry driver.

| Input | Fused states | Variance | Gate |
|---|---|---|---|
| Wheels | vx, vy (zero), yaw rate | vx 0.01, yaw rate 0.02 | 4 sigma |
| Gyro | yaw rate | 4e-4 | none |
| LiDAR odometry | x, y, yaw, differential | x, y 4e-4, yaw 9e-4 | 5 sigma |

- Wheel pose is not fused, because it is the integral of the wheel twist.
- LiDAR poses are fused as increments, so drift in rf2o's absolute pose does not pull the filter.
- Covariances are set explicitly upstream. A driver that publishes zeros would otherwise dominate the filter.
- The EKF is the only publisher of `odom -> base_footprint`.

`drift_metrics.py` aligns trajectories at their first pose only. A best-fit alignment would hide heading drift, which is the quantity of interest.

## Offline result

    pip install numpy matplotlib pillow
    python3 demo/fusion_sim.py

A 121 s run of three 2.0 x 1.5 m laps with six slip bursts:

| Estimator | ATE RMSE | Final position error | Final yaw error |
|---|---|---|---|
| Wheel odometry | 0.761 m | 1.588 m | 22.7 deg |
| EKF, wheels and gyro | 0.138 m | 0.149 m | 0.0 deg |
| EKF, wheels, gyro and LiDAR | 0.134 m | 0.146 m | 0.0 deg |

![Position error over time](docs/demo/fusion_vs_slip.png)

The gyro accounts for nearly all of the improvement. LiDAR adds 4 mm of RMSE. The remaining error is forward over-counting during slip, which the gate mostly does not reject: 26 wheel measurements were discarded in the whole run.

The script uses the repository's slip model, drive pattern and metrics, but a small EKF written for the demonstration in place of `robot_localization`. The simulated gyro has the URDF's noise and a bias of 1e-4 rad/s, and LiDAR odometry is modelled as true motion plus noise. Real scan matching fails in ways this does not represent.

## Tests

    (cd robot_ws/src/amr_fusion && python3 -m pytest -q test)     # 10 tests, needs NumPy
    (cd rover && python3 -m unittest)                             # 6 tests
    python3 rover/run.py                                          # scripted controller run

## Running in Gazebo

Requires Ubuntu 24.04, ROS 2 Jazzy and Gazebo Harmonic.

    bash scripts/install_deps.sh             # robot_localization, rf2o from source, workspace build
    source robot_ws/install/setup.bash
    ros2 launch amr_fusion fusion.launch.py record:=true
    bash scripts/record_experiment.sh        # baseline and slip runs, then scoring

`replay_tuning.launch.py` reruns only the EKF on a recorded bag, so a configuration change can be compared on identical input.

## Limitations

- Planar motion only (`two_d_mode`). The accelerometer is not fused, and gyro bias is not estimated.
- Sensor extrinsics are assumed exact, and all sensors share the simulator clock.
- Slip is modelled as a gain and a yaw offset, not from contact physics.
- LiDAR odometry degrades in feature-poor corridors.

The ROS package manifests declare Apache-2.0. No license file is included.
