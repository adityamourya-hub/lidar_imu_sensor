# LiDAR–IMU Sensor Fusion for Drift-Free Odometry

<!-- portfolio-context -->
**Research track — Perception.** Multisensor state estimation and localization under imperfect measurements. [Research index](https://github.com/adityamourya-hub).
<!-- /portfolio-context -->


A ROS 2 experiment in sensor fusion: fuse wheel odometry, IMU and LiDAR scan-matching with an EKF (`robot_localization`) so the robot keeps an accurate pose **even when the wheels slip** — the classic failure mode where odometry reports motion that never happened.

Everything runs in Gazebo simulation with a simulated slip injector, so the "wheels lie" scenario is reproducible on demand.

**Stack:** ROS 2 Jazzy · robot_localization (EKF) · TF2 · rf2o_laser_odometry · rosbag2 (MCAP) · PlotJuggler · Python.

**Start here:** [Offline demo and metrics](#demo-wheels-slip-the-fused-estimate-holds) · [ROS 2 setup](#getting-started) · [EKF tuning by replay](#tune-by-replaying-the-same-data)

### Quick demo (no ROS installation required)

```bash
git clone https://github.com/adityamourya-hub/lidar_imu_sensor.git
cd lidar_imu_sensor
python3 -m venv .venv
source .venv/bin/activate
pip install numpy matplotlib pillow
python3 demo/fusion_sim.py
```

This runs the offline Python experiment, not Gazebo or physical hardware. See the demo below for the documented limitations.

## Demo: wheels slip, the fused estimate holds

![Fusion run](docs/demo/fusion_run.gif)

This is a real run of `demo/fusion_sim.py` (2026-12-12), an **offline 2D Python simulation,
not Gazebo**. The repo's own `SlipModel` corrupts the wheel odometry (6 bursts, gain 1.6,
0.25 rad/s fake yaw), the motion is `drive_pattern.py`'s 3-lap rectangle, and every
trajectory is scored by the repo's `drift_metrics.compare`. The EKF is a compact stand-in for
`robot_localization`: it takes the sensor-to-state wiring and every covariance from
`ekf.yaml` and `fusion.launch.py`, and gyro noise from the URDF.

| estimator | ATE RMSE | final error | drift | final yaw error |
|---|---|---|---|---|
| wheel odometry only | 0.761 m | 1.588 m | 7.6 % | 22.7° |
| EKF: wheel + IMU | 0.138 m | 0.149 m | 0.7 % | 0.0° |
| EKF: wheel + IMU + LiDAR | 0.134 m | 0.146 m | 0.7 % | 0.0° |

![Error vs time](docs/demo/fusion_vs_slip.png)

Each slip burst (shaded) knocks raw wheel odometry off course, and the error compounds to
1.6 m. The EKF follows the gyro, whose R is 50× smaller than the wheels' yaw-rate R, so heading
never drifts. What remains is distance overcounted while slipping. In this stand-in the
differential LiDAR term carries a large converted covariance and adds little; the Gazebo runs
with rf2o are where its contribution is measured (`evaluate_bag`).

<details><summary>Unit tests + console output</summary>

![Run log](docs/demo/run_log.png)

</details>

Reproduce with `pip install numpy matplotlib pillow && python3 demo/fusion_sim.py`.

<!-- Gazebo slot: add an RViz/PlotJuggler screen recording of `ros2 launch amr_fusion fusion.launch.py`
     and the evaluate_bag table from a recorded run (docs/demo/gazebo_run.gif) here. -->

The picture below is a drawn **illustration** of the intended workstation layout, not a screenshot:

![Workstation screen (illustration)](docs/screen_layout.png)

## Why fuse?

| Source | Topic | Measures | Strength | Weakness |
|---|---|---|---|---|
| **Wheel encoders** (→ slip injector) | `/wheel/odom` | Wheel rotation → vx, vyaw | Smooth, high rate | Counts distance never travelled when wheels slip |
| **IMU** | `/imu/data` | Gyro yaw rate, linear accel | Unaffected by wheel slip | Bias drift; can't give position alone |
| **LiDAR scan matching** (rf2o) | `/scan_odom` | Motion between scans | Sees the real world move past | Fails in featureless corridors; noisy per scan |
| **EKF** | `/odometry/filtered` + TF `odom → base_footprint` | Weighted combination via covariances | Smooth *and* robust to slip | Only as good as the covariances you give it |
| Ground truth (Gazebo) | `/ground_truth/odom` | Where the robot really is | Scoring only | Never fed to the filter |

The key insight: during a slip burst the wheel yaw rate spikes but the gyro doesn't. The EKF follows the gyro because its covariance is set ~50× smaller — the filter literally *outvotes* the lying wheels.

![Pipeline](docs/pipeline.png)

```
Wheel encoder ─> slip injector ─> /wheel/odom ──────────────┐
IMU ───────────> covariance relay ─> /imu/data ─────────────┼──> EKF ──> /odometry/filtered ──> RViz2
LiDAR ─> rf2o scan matching ─> covariance relay ─> /scan_odom┘      └──> TF odom → base_footprint
Ground truth ──────────────────────────────────────────────────> rosbag2 ──> evaluate_bag (scores)
```

Which sensor feeds which state: [`docs/sensor_state_matrix.png`](docs/sensor_state_matrix.png). Slip effect on raw odometry: [`docs/slip_effect.png`](docs/slip_effect.png).

## Repository layout

```
├── README.md
├── INTERVIEW_QA.md               ← EKF vs UKF vs factor graphs, Q/R tuning, scoring
├── docs/                         ← screen layout, pipeline, TF tree, sensor→state matrix, slip plot
├── scripts/
│   ├── install_deps.sh
│   ├── start_workstation.sh      ← tmux + PlotJuggler + rqt_plot
│   └── record_experiment.sh      ← baseline run + slip run + scoring, in one go
└── robot_ws/src/
    ├── amr_description/          ← robot URDF/world + Gazebo bridge
    └── amr_fusion/
        ├── config/ekf.yaml                    ← THE file: what each sensor contributes
        ├── launch/fusion.launch.py            ← sim + slip injector + rf2o + relays + EKF + drive + recorder
        ├── launch/replay_tuning.launch.py     ← re-run only the EKF on a recorded bag
        ├── amr_fusion/slip_model.py           ← wheel-slip physics (ROS-free)
        ├── amr_fusion/wheel_slip_injector.py
        ├── amr_fusion/covariance_relay.py     ← sets sensor noise (R) explicitly
        ├── amr_fusion/drive_pattern.py        ← repeatable 2 × 1.5 m rectangle
        ├── amr_fusion/drift_metrics.py        ← ATE, final error, drift %
        ├── amr_fusion/evaluate_bag.py         ← bag → table, CSV, plot
        └── test/test_fusion_core.py           ← 10 tests
```

## Getting started

### Install

```bash
bash scripts/install_deps.sh    # robot_localization, rf2o (from source), rosbag2 MCAP, PlotJuggler
cd robot_ws && source install/setup.bash
```

Requires Ubuntu + ROS 2 Jazzy + Gazebo Harmonic (Humble/Garden also work).

### Run the experiment

```bash
# Everything: sim + slip injector + rf2o + relays + EKF + drive pattern + recorder
ros2 launch amr_fusion fusion.launch.py slip:=true record:=true run_name:=slip_01

# Or the whole scripted run: baseline (no slip) + slip run + scoring
bash scripts/record_experiment.sh
ros2 bag info ~/fusion_runs/slip_01     # duration, topics, message counts
```

In RViz (Fixed Frame `odom`) you'll see three trajectories: ground truth (white), raw wheel odometry (red), EKF output (teal). Every 20 s a slip burst rotates the red path away; the teal path stays honest.

### Tune by replaying the same data

This is the part I liked most — rosbag2 makes tuning scientific:

```bash
cp robot_ws/src/amr_fusion/config/ekf.yaml /tmp/ekf_try2.yaml    # change ONE value
ros2 launch amr_fusion replay_tuning.launch.py bag:=$HOME/fusion_runs/slip_01 \
     out:=$HOME/fusion_runs/slip_01_try2 ekf_config:=/tmp/ekf_try2.yaml
ros2 run amr_fusion evaluate_bag ~/fusion_runs/slip_01_try2      # did ATE go down?
```

Same bag = same noise and same slip bursts, so any change in the score comes from the config. No re-simulating, no "was that run unlucky?"

### Score it

```bash
ros2 run amr_fusion evaluate_bag ~/fusion_runs/slip_01   # wheel vs LiDAR vs fused: ATE, final error, drift %
xdg-open ~/fusion_runs/slip_01/eval_plot.png
```

## Testing

```bash
cd robot_ws/src/amr_fusion && python3 -m pytest -q test/   # 10 tests
```

The tests cover slip-burst timing and magnitude, and that the metrics handle start offsets, different rates and yaw wrap-around. For the full evaluation: baseline vs slip runs of the same drive pattern, wheel-only vs fused on the same bag, and sanity checks — exactly one TF parent for `base_footprint`, no all-zero covariances, no endless "measurement rejected" warnings in `/diagnostics`.

## Things that bit me

| Symptom | Cause | Fix |
|---|---|---|
| Robot flickers between two poses in RViz | Two nodes publish `odom → base_footprint` | Don't bridge the DiffDrive TF in this project |
| EKF ignores IMU and LiDAR | Wheel odometry has all-zero covariance → treated as perfect | Set R explicitly (slip injector, covariance relay) |
| Filtered pose jumps when LiDAR odom drifts | Two absolute pose sources disagree | Fuse rf2o in **differential** mode |
| After long slip, wheels ignored forever | Mahalanobis gate too tight + filter drifted | Loosen `odom0_twist_rejection_threshold`; check `/diagnostics` |
| Replay gives different results | Recorded without sim time, or old `/tf` replayed | Record with `--use-sim-time`, play with `--clock`, inputs only |
| Fused yaw drifts slowly | Gyro bias integrates | LiDAR differential yaw bounds it; calibrate gyro at rest on hardware |

## Useful commands

```bash
ros2 topic hz /wheel/odom /imu/data /scan_odom /odometry/filtered
ros2 topic echo /wheel/odom --field twist.covariance --once   # must NOT be all zeros
ros2 run tf2_tools view_frames
ros2 run tf2_ros tf2_echo odom base_footprint
ros2 topic echo /diagnostics                     # rejected measurements
ros2 param get /ekf_filter_node odom0_config

ros2 bag record --use-sim-time -s mcap -o run1 /wheel/odom /imu/data /scan_odom /odometry/filtered /ground_truth/odom /tf_static
ros2 bag play run1 --clock
ros2 run plotjuggler plotjuggler
ros2 run rqt_plot rqt_plot /wheel/odom/pose/pose/position/x /odometry/filtered/pose/pose/position/x
```

## Status & honest limits

Working end-to-end in simulation with reproducible slip. Limits worth stating: rf2o needs textured environments (featureless corridors degrade it), the EKF is a single-hypothesis filter so a gross LiDAR jump can still pull the estimate before gating rejects it, and all numbers here are sim — real MEMS IMUs have worse bias than Gazebo's idealised model, so covariance values would need retuning on hardware.

## Docs

- [`INTERVIEW_QA.md`](INTERVIEW_QA.md) — EKF vs UKF vs factor graphs, Q vs R tuning, Mahalanobis gating, differential mode, how drift is scored
- [`docs/`](docs/) — screen layout, pipeline, TF tree, sensor→state matrix, slip plot
