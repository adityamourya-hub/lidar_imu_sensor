# Project 2: LiDAR–IMU Sensor Fusion for Drift-Free Odometry

> **Deeper interview Q&A.** The workstation walkthrough (setup, screen, step-by-step workflow, commands) is in [README.md](README.md). Paths in the tables below are relative to the workspace `src/` folder.


**Stack:** ROS 2 Jazzy · robot_localization (EKF) · rf2o_laser_odometry · TF2 · rosbag2 (MCAP) · Gazebo Harmonic

## 30-second pitch

> "Wheel odometry is smooth but lies when the wheels slip. The encoders count distance the robot never travelled,
> and one-sided slip looks like a turn, which skews the map. I fused wheel velocities, the IMU gyro and LiDAR
> scan-matching odometry in robot_localization's EKF. During slip the gyro still reports the true yaw rate and the
> scan matcher still sees the true motion, so the filter outvotes the wheels. I injected repeatable slip bursts,
> recorded everything with rosbag2, replayed the same bag with different covariances, and scored each configuration
> against Gazebo ground truth."

## Architecture

```mermaid
flowchart LR
  DD[gz DiffDrive] -- /wheel/odom_raw --> SI[wheel_slip_injector] -- /wheel/odom<br/>vx, vy, vyaw --> EKF
  IMU[gz IMU] -- /imu/data_raw --> CR1[covariance_relay] -- /imu/data<br/>vyaw --> EKF
  L[gz LiDAR] -- /scan --> RF[rf2o] -- /scan_odom_raw --> CR2[covariance_relay] -- /scan_odom<br/>x, y, yaw differential --> EKF
  EKF[robot_localization<br/>ekf_filter_node 50 Hz] -- /odometry/filtered<br/>TF odom→base_footprint --> OUT((Nav2 / SLAM))
  GT[gz OdometryPublisher] -- /ground_truth/odom --> BAG[(rosbag2 MCAP)]
  EKF --> BAG
  SI --> BAG
```

**TF tree:** `odom → base_footprint → base_link → {imu_link, lidar_link, wheels}`
- `odom → base_footprint`: **EKF only**. The DiffDrive TF is deliberately not bridged.
- `base_footprint → …`: robot_state_publisher (static, from URDF)
- If SLAM runs on top: `map → odom` comes from slam_toolbox. The EKF stays in the odom frame (`world_frame: odom`).

## Files and what to say about each

| File | What it does | Talking point |
|---|---|---|
| `config/ekf.yaml` | The filter | What each sensor contributes and why. Differential mode for LiDAR. Mahalanobis gate on wheels. |
| `amr_fusion/slip_model.py` | Slip physics (ROS-free) | Over-reports distance ×1.6 and adds a fake 0.25 rad/s turn in 2.5 s bursts every 20 s. Seeded, so runs repeat. |
| `amr_fusion/wheel_slip_injector.py` | Node wrapper | Advertises **constant** covariance, because a real driver can't tell when it is slipping. |
| `amr_fusion/covariance_relay.py` | Sets R explicitly | Bridged/driver messages often have zero covariance, and the EKF would then trust them completely. |
| `amr_fusion/drive_pattern.py` | Repeatable 2×1.5 m rectangle, 3 laps | Open-loop on purpose: every run gets identical commands. |
| `amr_fusion/drift_metrics.py` | ATE, final error, drift %, yaw error | **Start-aligned, not best-fit aligned.** Best-fit would rotate away the heading error we are trying to measure. |
| `amr_fusion/evaluate_bag.py` | Reads MCAP bag → table, CSV, plot | Uses `rosbag2_py` and `deserialize_message`, no live ROS graph needed. |
| `launch/fusion.launch.py` | Live run (+ optional recording) | `slip:=false` gives the baseline run. |
| `launch/replay_tuning.launch.py` | Re-run only the EKF on a recorded bag | Plays filter **inputs** only, so the new EKF is the only TF publisher. |
| `amr_description/urdf/amr.urdf.xacro` | IMU at chassis centre | Keeps lever-arm (centripetal) acceleration out of the accelerometer. |

## How to run

The quickest path is `bash scripts/install_deps.sh` followed by `bash scripts/start_workstation.sh`. The manual steps are:

```bash
sudo apt install ros-jazzy-robot-localization ros-jazzy-ros-gz ros-jazzy-rosbag2-storage-mcap python3-matplotlib
# rf2o has no Jazzy binary: build from source (ros2 branch)
cd ~/ros2_ws/src && git clone -b ros2 https://github.com/MAPIRlab/rf2o_laser_odometry.git
cd ~/ros2_ws && colcon build --symlink-install && source install/setup.bash

# 1) baseline (no slip) and slip runs, recorded
ros2 launch amr_fusion fusion.launch.py slip:=false record:=true run_name:=baseline
ros2 launch amr_fusion fusion.launch.py slip:=true  record:=true run_name:=slip_01

# 2) score them
ros2 run amr_fusion evaluate_bag ~/fusion_runs/slip_01        # table + CSV + PNG

# 3) tuning loop: copy ekf.yaml, change ONE thing, replay the same bag, re-score
cp $(ros2 pkg prefix amr_fusion)/share/amr_fusion/config/ekf.yaml /tmp/ekf_try2.yaml
ros2 launch amr_fusion replay_tuning.launch.py bag:=$HOME/fusion_runs/slip_01 \
     out:=$HOME/fusion_runs/slip_01_try2 ekf_config:=/tmp/ekf_try2.yaml
ros2 run amr_fusion evaluate_bag ~/fusion_runs/slip_01_try2

# live debugging
ros2 run tf2_tools view_frames            # check there is ONE parent for base_footprint
ros2 topic echo /diagnostics              # robot_localization warnings (rejected measurements etc.)
```

## Design decisions (the "why" questions)

**1. Why an EKF and not a UKF or a factor graph?**
In 2D with nearly linear constant-velocity kinematics, the EKF's linearisation error is tiny and it is cheaper.
A UKF helps when the motion is strongly nonlinear. Factor-graph smoothers (GTSAM) are better when you want to re-linearise
past states, which is what LIO-SAM does for 3D LiDAR-inertial odometry.

**2. Which sensor gives which state, and why?**
- Wheels give `vx, vy(=0), vyaw`. They are smooth and high-rate, but the integrated pose drifts without bound, so the pose is not fused. Fusing `vy = 0` encodes the non-holonomic constraint.
- The IMU gives `vyaw` from the gyro. It is **independent of wheel–ground contact**, which is the entire point for slip.
- rf2o gives `x, y, yaw` in **differential** mode. Consecutive pose differences become velocities, so a jump or drift in rf2o's own absolute pose never makes the filter jump.
- Never fuse wheel pose *and* wheel twist. That is the same information counted twice, and it makes the filter over-confident.

**3. What does `two_d_mode` do?**
It zeroes `z, roll, pitch` and their rates and ignores them in measurements. Without it, IMU noise on roll and pitch leaks into the 2D pose.

**4. Covariances: how did you set Q and R?**
- **R (measurement noise)** is set per sensor, upstream. Gyro σ ≈ 0.02 rad/s → 4e-4. Wheel `vx` variance is 0.01 and `vyaw` is 0.02. rf2o per-scan pose variance is 4e-4 m² and 9e-4 rad².
- The ratio is what matters. Gyro `vyaw` variance (4e-4) is 50× smaller than the wheel `vyaw` variance (0.02), so during slip the gyro dominates heading.
- **Q (process noise)** starts at the upstream defaults. Too small and the filter lags real manoeuvres. Too large and the output is noisy.
- The method: change one value, replay the **same bag**, and compare ATE. Never compare two live sim runs, because their noise differs.

**5. What is the Mahalanobis rejection threshold for?**
`odom0_twist_rejection_threshold: 4.0` drops wheel measurements that are more than 4σ from the prediction. That catches the start of a slip burst.
The risk is that after a long slip the filter state is wrong, the good wheel data now looks like an outlier too, and the wheels get locked out.
Watch `/diagnostics` and don't set it too tight.

**6. Why differential mode for LiDAR odometry instead of absolute?**
Two absolute pose sources that drift differently (wheels/EKF vs rf2o) will fight each other, and the filter jumps between them.
Differential mode uses only the *change* between scans, so it is consistent by construction.

**7. Why bridge DiffDrive TF in Project 1 but not here?**
A frame can only have one parent publisher. Two `odom→base_footprint` publishers make the robot flicker between two poses in RViz,
and SLAM matches scans against a pose that keeps changing. `view_frames` shows it immediately.

**8. Why rosbag2 replay for tuning?**
It isolates the variable. A replay keeps the sensor noise, the slip bursts and the timing identical, so any ATE change comes from the config.
Record with `--use-sim-time` and play with `--clock` so every node runs on the recorded timeline.

**9. How do you score odometry?**
Against Gazebo's physics ground truth (`OdometryPublisher`), which is never fed to the filter. Both trajectories are start-aligned and
resampled onto GT timestamps, then I compute ATE RMSE, final error, drift % of distance, and yaw error.
I don't use a best-fit (Umeyama) alignment, because that would rotate the estimate to hide heading drift.

## Likely follow-up questions

- *Why is the IMU at the chassis centre?* An IMU offset by r from the rotation centre measures centripetal acceleration ω²r. robot_localization doesn't compensate for the lever arm.
- *Gyro bias?* A 1e-4 rad/s bias integrates to about 0.4° over a minute. LiDAR yaw (differential) bounds it. On hardware, average the gyro while stationary at startup.
- *What if LiDAR scan matching fails (long corridor, open field)?* rf2o degenerates along the corridor axis. Its covariance should grow but often doesn't, which is another reason to own R. A better fix is a degeneracy check on the scan-matching Hessian.
- *Where does this sit relative to SLAM?* The EKF gives a smooth, continuous `odom` frame. slam_toolbox corrects it with `map→odom`. Better odometry means fewer and smaller loop-closure corrections.
- *Real hardware differences?* Timestamp sync between sensors, extrinsic calibration (the IMU and LiDAR TF must be right), and encoder quantisation at low speed.

## Your measured results (fill in from `evaluate_bag`)

| Run | Estimator | ATE RMSE [m] | Final error [m] | Drift [%] | Final yaw error [°] |
|---|---|---|---|---|---|
| baseline (no slip) | /wheel/odom | | | | |
| baseline (no slip) | /odometry/filtered | | | | |
| slip_01 | /wheel/odom | | | | |
| slip_01 | /scan_odom | | | | |
| slip_01 | /odometry/filtered | | | | |
| slip_01 replay, tuned | /odometry/filtered | | | | |
