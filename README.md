# LiDAR–IMU Sensor Fusion for Drift-Free Odometry

<!-- portfolio-context -->
**Research track — Perception.** Multisensor state estimation and localization under imperfect measurements. [Research index](https://github.com/adityamourya-hub).
<!-- /portfolio-context -->

A ROS 2 experiment in **state estimation**: fuse wheel odometry, an IMU gyro and LiDAR scan-matching with an Extended Kalman Filter (`robot_localization`) so the robot keeps an accurate pose **even when its wheels slip**. Slip is the classic failure where the encoders report motion that never happened.

A reproducible slip injector corrupts the wheel data on demand, every run is recorded to a rosbag, and every estimator is scored against ground truth. Filter tuning is done by **replaying the same bag** with a changed config, so any change in the score comes from the config alone.

**Stack:** ROS 2 Jazzy · robot_localization (EKF) · TF2 · rf2o_laser_odometry · Gazebo Harmonic · rosbag2 (MCAP) · PlotJuggler · Python

| | |
|---|---|
| **Robot type** | Differential-drive AMR (same robot and world as [exploration_amr](https://github.com/adityamourya-hub/exploration_amr)) |
| **Robotics layers covered** | Sensor modelling · fault injection · Kalman filtering · covariance tuning · TF ownership · data recording · quantitative evaluation |
| **Status** | Fusion core tested (10/10 tests); offline experiment reproduced; Gazebo pipeline and replay tooling complete. See [Status](#status-limits-and-roadmap) |

**Contents:** [Quick demo](#quick-demo-no-ros-needed) · [Results](#results-wheels-slip-the-fused-estimate-holds) · [Concepts](#robotics-concepts-in-this-project) · [Architecture](#architecture) · [How the EKF is wired](#how-the-ekf-is-wired) · [How it's done in industry](#how-professionals-build-this) · [Getting started](#getting-started) · [Tuning by replay](#tune-by-replaying-the-same-data) · [Roadmap](#status-limits-and-roadmap)

---

## Quick demo (no ROS needed)

```bash
git clone https://github.com/adityamourya-hub/lidar_imu_sensor.git
cd lidar_imu_sensor
python3 -m venv .venv && source .venv/bin/activate
pip install numpy matplotlib pillow
python3 demo/fusion_sim.py
```

This runs the offline Python experiment, not Gazebo or hardware. Its limits are described below.

## Results: wheels slip, the fused estimate holds

![Fusion run](docs/demo/fusion_run.gif)

A run of `demo/fusion_sim.py` (2026-12-12), an **offline 2D Python simulation, not Gazebo**. The repo's own `SlipModel` corrupts the wheel odometry (6 bursts, gain 1.6, 0.25 rad/s fake yaw), the motion is `drive_pattern.py`'s 3-lap rectangle, and every trajectory is scored by the repo's `drift_metrics.compare`. The EKF is a compact stand-in for `robot_localization`: it takes the sensor-to-state wiring and every covariance from `ekf.yaml` and `fusion.launch.py`, and gyro noise from the URDF.

| Estimator | ATE RMSE | Final error | Drift | Final yaw error |
|---|---|---|---|---|
| Wheel odometry only | 0.761 m | 1.588 m | 7.6 % | 22.7° |
| EKF: wheel + IMU | 0.138 m | 0.149 m | 0.7 % | 0.0° |
| EKF: wheel + IMU + LiDAR | 0.134 m | 0.146 m | 0.7 % | 0.0° |

![Error vs time](docs/demo/fusion_vs_slip.png)

Each slip burst (shaded) knocks raw wheel odometry off course, and the error compounds to 1.6 m. The EKF follows the gyro, whose measurement variance is 50× smaller than the wheels' yaw-rate variance, so heading never drifts. What remains is distance over-counted while slipping. In this stand-in the differential LiDAR term carries a large converted covariance and adds little; the Gazebo runs with rf2o are where its contribution is measured (`evaluate_bag`).

<details><summary>Unit tests + console output</summary>

![Run log](docs/demo/run_log.png)

</details>

<!-- Gazebo slot: add an RViz/PlotJuggler screen recording of `ros2 launch amr_fusion fusion.launch.py`
     and the evaluate_bag table from a recorded run (docs/demo/gazebo_run.gif) here. -->

The picture below is a drawn **illustration** of the intended workstation layout, not a screenshot:

![Workstation screen (illustration)](docs/screen_layout.png)

---

## Robotics concepts in this project

| Concept | What it means | Where it lives here |
|---|---|---|
| **State** | The numbers that describe the robot right now. robot_localization uses 15: position, orientation, linear and angular velocity, linear acceleration. In 2D mode only x, y, yaw and their rates matter. | `ekf.yaml` |
| **Dead reckoning / odometry** | Estimating position by adding up small motions. Any error in each step accumulates, so drift grows without bound. | `SlipModel.step()` integration |
| **Wheel slip** | Wheels turn but the robot doesn't move as much (or turns when it shouldn't). Encoders can't tell. | `slip_model.py`, `wheel_slip_injector.py` |
| **Gyroscope** | Measures rotation rate directly, independent of the wheels. Has a small bias that integrates into slow heading drift. | `/imu/data`, vyaw only |
| **LiDAR odometry (scan matching)** | Estimate motion by aligning consecutive scans. rf2o uses *range flow*, a dense method; ICP is the classic alternative. Fails in featureless corridors. | `rf2o_laser_odometry` → `/scan_odom` |
| **Kalman filter** | Repeats **predict** (move the estimate with a motion model, grow uncertainty) and **update** (pull towards each measurement, shrink uncertainty). The weight given to a measurement is the Kalman gain. | robot_localization `ekf_node` |
| **Extended KF (EKF)** | A Kalman filter for non-linear models, using a local linearisation (Jacobian) at each step. | `ekf_node` |
| **Covariance: Q and R** | **Q** (process noise) = how much the motion model can be wrong per step. **R** (measurement noise) = how noisy each sensor is. The filter is only as good as these numbers. | `process_noise_covariance`; R set by relays |
| **Mahalanobis gating** | Reject a measurement whose innovation is too many standard deviations away from what the filter expects. Catches gross outliers such as a slip burst. | `odom0_twist_rejection_threshold: 4.0` |
| **Differential mode** | Turn consecutive absolute poses from a sensor into a velocity before fusing. The filter can't jump when that sensor's own absolute pose drifts. | `odom1_differential: true` |
| **TF ownership** | Only one node may publish `odom → base_footprint`. Here it is the EKF; Gazebo's TF is deliberately not bridged. | `publish_tf: true`, `gz_bridge_fusion.yaml` |
| **Ground truth** | The true pose from the simulator, used only for scoring, never fed to the filter. | `/ground_truth/odom` |
| **ATE (absolute trajectory error)** | RMS of position error over the run, after aligning the start poses. Plus final error and drift % of distance travelled. | `drift_metrics.py` |
| **Bag replay** | Record sensor data once, re-run the estimator many times with different configs. Same noise, same slip, fair comparison. | `replay_tuning.launch.py` |

### The Kalman filter in five lines

```text
Predict:   x⁻ = f(x, u)                P⁻ = F·P·Fᵀ + Q
Innovate:  y  = z − h(x⁻)              S  = H·P⁻·Hᵀ + R
Gate:      reject if  yᵀ·S⁻¹·y  >  threshold²         (Mahalanobis distance)
Gain:      K  = P⁻·Hᵀ·S⁻¹
Update:    x  = x⁻ + K·y               P  = (I − K·H)·P⁻
```

For one scalar the gain is `K = P / (P + R)`. A sensor with a small R gets a gain near 1 and dominates. That is the whole trick in this project: during a slip burst, the wheels say "turning at 0.25 rad/s" and the gyro says "not turning"; the gyro's R is 50× smaller, so the filter believes the gyro, and if the wheel reading is far enough out, the 4σ gate drops it entirely.

---

## Architecture

```mermaid
flowchart LR
  subgraph GZ["Gazebo Harmonic"]
    DD["DiffDrive odometry"]
    IMU["IMU 100 Hz<br/>(noise + bias from URDF)"]
    LI["gpu_lidar 10 Hz"]
    GT["OdometryPublisher<br/>(ground truth)"]
  end
  DD -->|/wheel/odom_raw| SI["wheel_slip_injector<br/>SlipModel, seed 42"]
  SI -->|"/wheel/odom (+R)"| EKF
  SI -->|/wheel/slip_active| BAG
  IMU -->|/imu/data_raw| CR1["covariance_relay<br/>(imu)"]
  CR1 -->|"/imu/data (+R)"| EKF
  LI -->|/scan| RF["rf2o_laser_odometry<br/>publish_tf=false"]
  RF -->|/scan_odom_raw| CR2["covariance_relay<br/>(odom)"]
  CR2 -->|"/scan_odom (+R)"| EKF["robot_localization<br/>ekf_filter_node 50 Hz"]
  EKF -->|/odometry/filtered| RV["RViz2 / PlotJuggler"]
  EKF -->|"TF odom→base_footprint"| RV
  GT -->|/ground_truth/odom| BAG["rosbag2 (MCAP)"]
  EKF --> BAG
  SI --> BAG
  BAG --> EV["evaluate_bag<br/>ATE · final error · drift %"]
  DP["drive_pattern<br/>3 laps, 2 × 1.5 m"] -->|/cmd_vel| DD
```

### Which sensor feeds which state

| Sensor | Topic | x | y | yaw | vx | vy | vyaw | Mode | R (variance) | Gate |
|---|---|---|---|---|---|---|---|---|---|---|
| Wheels (after slip injector) | `/wheel/odom` | | | | ✔ | ✔ (=0) | ✔ | absolute twist | vx 0.01, vyaw 0.02 | 4σ |
| IMU gyro | `/imu/data` | | | | | | ✔ | absolute | 4e-4 (σ 0.02 rad/s) | — |
| LiDAR (rf2o) | `/scan_odom` | ✔ | ✔ | ✔ | | | | **differential** | x,y 4e-4, yaw 9e-4 | 5σ |

Design rules from `ekf.yaml`:

- Fuse each quantity from the sensor that measures it best, and never fuse the same information twice (wheel pose and wheel twist are the same data).
- Wheels give body velocities only; their integrated pose drifts without bound.
- The gyro gives yaw rate; it doesn't care whether the wheels slipped.
- LiDAR scan matching enters in differential mode, so rf2o's own drift can't make the filter jump.
- Every sensor's R is set explicitly and version-controlled (`covariance_relay`, slip injector). Drivers that publish all-zero covariances would otherwise be trusted completely.

A diagram of this matrix is in [`docs/sensor_state_matrix.png`](docs/sensor_state_matrix.png); the TF tree is in [`docs/tf_tree.png`](docs/tf_tree.png).

---

## How the EKF is wired

**1. Making the wheels lie (`slip_model.py`).** Starting one period after the first sample (so the filter has settled), a slip burst begins every 20 s and lasts 2.5 s. During a burst the reported forward speed is multiplied by 1.6, and while the robot is driving a fake yaw rate of ±0.25 rad/s is added, alternating sign so heading errors don't cancel. Small Gaussian noise is always added. Runs repeat exactly because the random generator is seeded. The model also integrates a wheel-only pose using midpoint heading, for comparison plots.

**2. Setting R explicitly (`covariance_relay.py`).** One small node, used twice. For the IMU it fills covariances only if the driver left them at zero (`only_if_zero: true`). For rf2o it always overwrites them, because scan-matching odometry ships placeholder values. `1e6` on an axis means "don't use this".

**3. Filtering (`robot_localization`).** 50 Hz, `two_d_mode: true` (z, roll, pitch forced to zero), `world_frame: odom`. The EKF owns the `odom → base_footprint` transform.

**4. Recording.** `fusion.launch.py record:=true` writes inputs, outputs, ground truth, `/tf`, `/cmd_vel` and `/diagnostics` to MCAP with sim time.

**5. Scoring (`drift_metrics.py`, `evaluate_bag.py`).** Each trajectory is re-expressed relative to its own first pose (an SE(2) inverse), the estimate is interpolated onto ground-truth timestamps with yaw unwrapped, and ATE RMSE, final error, max error, drift %, yaw RMSE and final yaw error are reported to CSV with a plot. **No best-fit (Umeyama) alignment, on purpose:** best-fit would rotate the estimate to hide heading drift, which is exactly the error being fixed.

---

## How professionals build this

| Area | This repo | Production practice |
|---|---|---|
| **Filter** | robot_localization EKF (constant-velocity model) | EKF/UKF/error-state KF in C++ on the robot, or **factor graphs** (GTSAM, fuse, Ceres) that handle delayed and out-of-order measurements naturally. robot_localization still ships, but development has slowed and the [fuse](https://index.ros.org/p/fuse_models) project is positioned as its successor |
| **IMU use** | Gyro yaw rate only; accelerometer off | Full IMU pre-integration with online bias estimation (gyro and accel), temperature-calibrated sensors |
| **LiDAR odometry** | rf2o 2D range flow | 3D LiDAR-inertial odometry (FAST-LIO2, LIO-SAM, KISS-ICP) tightly coupled with the IMU; 2D scan-to-map matching for indoor AMRs |
| **Slip handling** | Gating + low-R gyro | Same idea, plus explicit slip detection (wheel vs IMU disagreement), traction-aware motion models, and per-wheel current monitoring |
| **Calibration** | Assumed perfect extrinsics | Calibrated sensor extrinsics and time offsets (e.g. Kalibr-style procedures), IMU bias calibration at every start |
| **Time sync** | Simulator clock | Hardware timestamping / PTP so all sensors share one clock; latency compensation in the filter |
| **Evaluation** | ATE, final error, drift %, from bags | Same metrics plus relative pose error (RPE), on standard datasets and logged field runs; regression gates in CI |
| **Tuning workflow** | Replay one bag, change one value | Same practice: log-and-replay is how industry tunes estimators (PX4's EKF2 replay is a well-known example) |
| **Health monitoring** | Read `/diagnostics` by hand | Innovation and covariance monitored online; estimator health feeds a safety supervisor that slows or stops the robot |

---

## Repository layout

```
├── README.md
├── INTERVIEW_QA.md                       EKF vs UKF vs factor graphs, Q/R tuning, scoring
├── demo/fusion_sim.py                    offline experiment used for the results above
├── docs/                                 pipeline, TF tree, sensor→state matrix, slip plot, demo images
├── scripts/
│   ├── install_deps.sh                   robot_localization, rf2o (source), rosbag2 MCAP, PlotJuggler
│   ├── start_workstation.sh              tmux + PlotJuggler + rqt_plot
│   └── record_experiment.sh              baseline run + slip run + scoring, in one go
└── robot_ws/src/
    ├── amr_description/                  robot URDF, warehouse world, Gazebo bridge configs
    └── amr_fusion/
        ├── config/ekf.yaml               THE file: what each sensor contributes
        ├── launch/fusion.launch.py       sim + slip injector + rf2o + relays + EKF + drive + recorder
        ├── launch/replay_tuning.launch.py   re-run only the EKF on a recorded bag
        ├── amr_fusion/slip_model.py      wheel-slip model + odometry integrator (ROS-free)
        ├── amr_fusion/wheel_slip_injector.py
        ├── amr_fusion/covariance_relay.py   sets sensor noise (R) explicitly
        ├── amr_fusion/drive_pattern.py   repeatable 2 × 1.5 m rectangle, open-loop
        ├── amr_fusion/drift_metrics.py   ATE, final error, drift % (ROS-free)
        ├── amr_fusion/evaluate_bag.py    bag → table, CSV, plot
        ├── scripts/compare_runs.sh
        └── test/test_fusion_core.py      10 tests
```

---

## Getting started

### Install

```bash
bash scripts/install_deps.sh    # robot_localization, rf2o (from source), rosbag2 MCAP, PlotJuggler
cd robot_ws && source install/setup.bash
```

Requires Ubuntu + ROS 2 Jazzy + Gazebo Harmonic (base setup: [workstation](https://github.com/adityamourya-hub/workstation)).

### Run the experiment

```bash
# Everything: sim + slip injector + rf2o + relays + EKF + drive pattern + recorder
ros2 launch amr_fusion fusion.launch.py slip:=true record:=true run_name:=slip_01

# Or the scripted run: baseline (no slip) + slip run + scoring
bash scripts/record_experiment.sh
ros2 bag info ~/fusion_runs/slip_01
```

In RViz (Fixed Frame `odom`) you see ground truth, raw wheel odometry and the EKF output. Every 20 s a slip burst rotates the wheel path away; the fused path stays close to ground truth.

### Tune by replaying the same data

```bash
cp robot_ws/src/amr_fusion/config/ekf.yaml /tmp/ekf_try2.yaml    # change ONE value
ros2 launch amr_fusion replay_tuning.launch.py bag:=$HOME/fusion_runs/slip_01 \
     out:=$HOME/fusion_runs/slip_01_try2 ekf_config:=/tmp/ekf_try2.yaml
ros2 run amr_fusion evaluate_bag ~/fusion_runs/slip_01_try2      # did ATE go down?
```

Only filter *inputs* are played back (old `/odometry/filtered` and `/tf` are excluded), so the new EKF is the only `odom → base_footprint` publisher.

### Score it

```bash
ros2 run amr_fusion evaluate_bag ~/fusion_runs/slip_01   # wheel vs LiDAR vs fused: ATE, final error, drift %
```

### Useful commands

```bash
ros2 topic hz /wheel/odom /imu/data /scan_odom /odometry/filtered
ros2 topic echo /wheel/odom --field twist.covariance --once   # must NOT be all zeros
ros2 run tf2_ros tf2_echo odom base_footprint
ros2 topic echo /diagnostics                     # rejected measurements
ros2 param get /ekf_filter_node odom0_config
ros2 bag play run1 --clock
ros2 run plotjuggler plotjuggler
```

---

## Testing and verification

```bash
cd robot_ws/src/amr_fusion && python3 -m pytest -q test/   # 10 passed (re-checked 2026-12-19)
```

| Level | What is checked |
|---|---|
| Unit | Slip-burst timing and magnitude, seed repeatability, metrics with start offsets, different sample rates and yaw wrap-around |
| Offline experiment | Wheel-only vs EKF variants on identical corrupted data (`demo/fusion_sim.py`) |
| Gazebo | Baseline vs slip runs of the same drive pattern; wheel-only vs fused on the same bag |
| Sanity checks | Exactly one TF parent for `base_footprint`; no all-zero covariances; no endless "measurement rejected" warnings in `/diagnostics` |

---

## Things that bit me

| Symptom | Cause | Fix |
|---|---|---|
| Robot flickers between two poses in RViz | Two nodes publish `odom → base_footprint` | Don't bridge the DiffDrive TF in this project |
| EKF ignores IMU and LiDAR | Wheel odometry has all-zero covariance → treated as perfect | Set R explicitly (slip injector, covariance relay) |
| Filtered pose jumps when LiDAR odom drifts | Two absolute pose sources disagree | Fuse rf2o in **differential** mode |
| After a long slip, wheels ignored for good | Mahalanobis gate too tight + filter drifted | Loosen `odom0_twist_rejection_threshold`; check `/diagnostics` |
| Replay gives different results | Recorded without sim time, or old `/tf` replayed | Record with `--use-sim-time`, play with `--clock`, inputs only |
| Fused yaw drifts slowly | Gyro bias integrates | LiDAR differential yaw bounds it; calibrate gyro at rest on hardware |

---

## Status, limits and roadmap

**Works:** slip model, relays, metrics and replay tooling; offline experiment reproduced; full Gazebo launch.

**Honest limits**

- The published numbers come from the offline stand-in EKF; Gazebo `evaluate_bag` tables are still to be added.
- rf2o needs texture; featureless corridors degrade it.
- A single-hypothesis EKF can still be pulled by a gross LiDAR jump before gating rejects it.
- No gyro bias state, so slow yaw drift is bounded only by LiDAR.
- All values are simulated; real MEMS IMUs have worse bias than Gazebo's model, so covariances would need re-tuning on hardware.

**Roadmap (in order)**

1. Add a recorded Gazebo run and its `evaluate_bag` table and plot to this README.
2. Add relative pose error (RPE) next to ATE in `drift_metrics.py`.
3. A parameter sweep script over `ekf.yaml` values using one bag, with a results table.
4. Compare against a UKF (`ukf_node`) and a small factor-graph back-end on the same bags.
5. Online slip detector: flag when wheel yaw rate and gyro disagree beyond a threshold.
6. Run on the [micro-ROS rover](https://github.com/adityamourya-hub/microros-obstacle-rover) once it has encoders, with real MEMS IMU data.

---

## Where to study each concept

| Topic | Study |
|---|---|
| Probability, Gaussians, covariance, Bayes | Handbook ch. 2.5 |
| State-space models, Kalman filter, EKF/UKF | Handbook ch. 8; *Probabilistic Robotics* ch. 3 |
| IMU drift, sensor calibration, time sync | Handbook ch. 6 |
| Scan matching, LiDAR odometry | Handbook ch. 9.3 |
| Evaluation metrics (ATE/RPE) | Handbook ch. 18.3 |
| robot_localization configuration | [robot_localization docs](https://docs.ros.org/en/jazzy/p/robot_localization/) |

## Related projects

Part of a set that shares one [workstation](https://github.com/adityamourya-hub/workstation): [exploration_amr](https://github.com/adityamourya-hub/exploration_amr) (same robot, SLAM + Nav2) · [gps_spoofing_detection](https://github.com/adityamourya-hub/gps_spoofing_detection) (IMU vs GPS consistency) · [microros-obstacle-rover](https://github.com/adityamourya-hub/microros-obstacle-rover) · [fpga_dvs_event_processing](https://github.com/adityamourya-hub/fpga_dvs_event_processing).

## Docs

- [`INTERVIEW_QA.md`](INTERVIEW_QA.md) — EKF vs UKF vs factor graphs, Q vs R tuning, Mahalanobis gating, differential mode, how drift is scored
- [`docs/`](docs/) — pipeline, TF tree, sensor→state matrix, slip plot
