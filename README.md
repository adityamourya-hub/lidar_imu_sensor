# 2. LiDAR–IMU Sensor Fusion for Drift-Free Odometry

**ROS 2 · robot_localization (EKF) · TF2 · rosbag2 · Gazebo**

> **This is a technical reconstruction of the workstation.** It shows what the setup, screen and workflow look like
> when this project is built with the code in this folder. Only describe what you have actually run.

![Project 2 workstation screen](docs/screen_layout.png)

## Your workstation

**The same Ubuntu laptop and simulated robot as Project 1, but you watch different things.** Project 1 asks *"where is
unexplored space?"*. This project asks *"where is the robot, and how wrong is that estimate?"*. So the screen is about
trajectories, signals over time, and numbers.

| Area | What you see there | Why you look at it |
|---|---|---|
| **RViz2** (Fixed Frame `odom`) | Three trajectories: ground truth (white), raw wheel odometry (red), EKF output (teal), plus TF axes | Drift is visible immediately: the red path rotates away during slip |
| **PlotJuggler / rqt_plot** | Position x of all three over time; wheel yaw rate vs gyro yaw rate, with slip bursts shaded | Shows *when* and *why* the wheels lie, which RViz can't show |
| **VS Code** | `ekf.yaml` (which sensor feeds which state), the slip injector, the scoring script | Where tuning happens |
| **Terminals** | `ros2 bag record/info/play`, `/diagnostics` (rejected measurements), `evaluate_bag` table | The numbers you quote |

`bash scripts/start_workstation.sh` opens this layout (tmux + PlotJuggler + rqt_plot).

## What was installed?

| Software | Purpose | Installed by |
|---|---|---|
| Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic | Base (same as Project 1) | [`install_ros2_jazzy.sh`](../00_common_workstation/setup/install_ros2_jazzy.sh) |
| robot_localization | EKF sensor fusion | [`scripts/install_deps.sh`](scripts/install_deps.sh) |
| rf2o_laser_odometry | LiDAR scan matching → odometry | same (from source) |
| TF2 tools (`view_frames`, `tf2_echo`) | Check the frame tree | base |
| rosbag2 + MCAP storage | Record and replay sensor data | same |
| PlotJuggler, rqt_plot | Plot signals live or from a bag | same |
| Python: numpy, matplotlib, pytest | Scoring, plots, unit tests | same |
| VS Code, tmux | Editing, terminals | base |

## What did your workspace look like?

```
02_lidar_imu_sensor_fusion/
├── README.md · INTERVIEW_QA.md
├── docs/                         ← screen layout, pipeline, TF tree, sensor→state matrix, slip plot
├── scripts/
│   ├── install_deps.sh
│   ├── start_workstation.sh      ← tmux + PlotJuggler + rqt_plot
│   └── record_experiment.sh      ← baseline run + slip run + scoring, in one go
└── robot_ws/src/
    ├── amr_description/          ← same robot as Project 1 (bridge config: gz_bridge_fusion.yaml)
    └── amr_fusion/
        ├── config/ekf.yaml                    ← THE file: what each sensor contributes
        ├── launch/fusion.launch.py            ← sim + slip injector + rf2o + relays + EKF + drive pattern + recorder
        ├── launch/replay_tuning.launch.py     ← re-run only the EKF on a recorded bag
        ├── amr_fusion/slip_model.py           ← wheel-slip physics (ROS-free)
        ├── amr_fusion/wheel_slip_injector.py
        ├── amr_fusion/covariance_relay.py     ← sets sensor noise (R) explicitly
        ├── amr_fusion/drive_pattern.py        ← repeatable 2 × 1.5 m rectangle
        ├── amr_fusion/drift_metrics.py        ← ATE, final error, drift %
        ├── amr_fusion/evaluate_bag.py         ← bag → table, CSV, plot
        └── test/test_fusion_core.py           ← 10 tests
```

## What data was coming into the system?

| Source | Topic | Measures | Strength | Weakness |
|---|---|---|---|---|
| **Wheel encoders** (Gazebo DiffDrive → slip injector) | `/wheel/odom` | How far the wheels turned → vx, vyaw | Smooth, high rate | Counts distance the robot never travelled when wheels slip |
| **IMU** | `/imu/data` | Angular velocity (gyro), linear acceleration | Unaffected by wheel slip | Bias drift, so it can't give position alone |
| **LiDAR scan matching** (rf2o) | `/scan_odom` | Motion between consecutive scans | Sees the real world move past | Fails in featureless corridors, noisy per scan |
| **EKF** (robot_localization) | `/odometry/filtered` + TF `odom → base_footprint` | Combines the above, weighted by their covariances | Smooth *and* robust to slip | Only as good as the covariances you give it |
| Ground truth (Gazebo physics) | `/ground_truth/odom` | Where the robot really is | Scoring only | Never fed to the filter |

Which sensor feeds which state: [`docs/sensor_state_matrix.png`](docs/sensor_state_matrix.png).

## Your data pipeline

![Project 2 pipeline](docs/pipeline.png)

```
Wheel encoder ─> slip injector ─> /wheel/odom ──────────────┐
IMU ───────────> covariance relay ─> /imu/data ─────────────┼──> EKF ──> /odometry/filtered ──> RViz2
LiDAR ─> rf2o scan matching ─> covariance relay ─> /scan_odom┘      └──> TF odom → base_footprint
Ground truth ──────────────────────────────────────────────────> rosbag2 ──> evaluate_bag (scores)
```

## What did you actually do at the workstation?

**1. Build**
```bash
cd 02_lidar_imu_sensor_fusion && bash scripts/install_deps.sh
cd robot_ws && source install/setup.bash
```

**2. Check each input on its own before fusing anything**
```bash
ros2 launch amr_fusion fusion.launch.py drive:=true
ros2 topic hz /wheel/odom          # ~30 Hz
ros2 topic hz /imu/data            # ~100 Hz
ros2 topic hz /scan_odom           # ~10 Hz
ros2 topic echo /imu/data --field angular_velocity --once
ros2 topic echo /wheel/odom --field twist.covariance --once   # must NOT be all zeros
```

**3. Check the TF tree has exactly one parent for `base_footprint`**
```bash
ros2 run tf2_tools view_frames     # odom -> base_footprint must come from ekf_filter_node only
```

**4. Watch the problem: raw wheel odometry under slip.** In RViz, add Odometry displays for `/wheel/odom` and
`/ground_truth/odom`. Every 20 s a slip burst rotates the red path away from the truth.
Synthetic example: [`docs/slip_effect.png`](docs/slip_effect.png).

**5. Watch the fix: add `/odometry/filtered`** and plot wheel vs gyro yaw rate in PlotJuggler. During slip the wheel yaw rate
spikes but the gyro doesn't. The EKF follows the gyro because its covariance is 50× smaller.

**6. Record repeatable runs**
```bash
bash scripts/record_experiment.sh          # baseline (no slip) + slip_01, both recorded and scored
ros2 bag info ~/fusion_runs/slip_01        # duration, topics, message counts
```

**7. Tune covariances by replaying the same data**
```bash
cp robot_ws/src/amr_fusion/config/ekf.yaml /tmp/ekf_try2.yaml    # change ONE value
ros2 launch amr_fusion replay_tuning.launch.py bag:=$HOME/fusion_runs/slip_01 \
     out:=$HOME/fusion_runs/slip_01_try2 ekf_config:=/tmp/ekf_try2.yaml
ros2 run amr_fusion evaluate_bag ~/fusion_runs/slip_01_try2      # did ATE go down?
```
Same bag means the same noise and the same slip bursts, so any change in the score comes from the config.

**8. Score and compare**
```bash
ros2 run amr_fusion evaluate_bag ~/fusion_runs/slip_01   # wheel vs LiDAR vs fused: ATE, final error, drift %
xdg-open ~/fusion_runs/slip_01/eval_plot.png
```

## Commands you should recognize

```bash
ros2 launch amr_fusion fusion.launch.py slip:=true record:=true run_name:=slip_01
ros2 topic echo /odometry/filtered --field pose.pose.position
ros2 topic echo /diagnostics                     # robot_localization warnings, rejected measurements
ros2 param get /ekf_filter_node odom0_config
ros2 run tf2_ros tf2_echo odom base_footprint

ros2 bag record --use-sim-time -s mcap -o run1 /wheel/odom /imu/data /scan_odom /odometry/filtered /ground_truth/odom /tf_static
ros2 bag info run1
ros2 bag play run1 --clock                       # --clock: nodes run on the recorded timeline

ros2 run plotjuggler plotjuggler                 # live or from a bag
ros2 run rqt_plot rqt_plot /wheel/odom/pose/pose/position/x /odometry/filtered/pose/pose/position/x
```

## How you tested it

- **Unit tests:** `python3 -m pytest -q test/` gives 10 tests. They cover that slip bursts happen on schedule and over-report distance by the expected amount, and that the metrics handle start offsets, different rates and yaw wrap-around.
- **Baseline vs slip:** the same drive pattern with slip off, then on. Wheel-only error should stay small without slip and grow with it.
- **Wheel-only vs fused:** compared on the same bag with `evaluate_bag`.
- **Replay tuning:** one parameter change per replay, scored against the same ground truth.
- **Sanity checks:** a single TF parent, no all-zero covariances, and no endless "measurement rejected" warnings in `/diagnostics`.

## Problems you would have hit

| Symptom | Cause | Fix |
|---|---|---|
| Robot flickers between two poses in RViz | Two nodes publish `odom → base_footprint` (DiffDrive and EKF) | Don't bridge the DiffDrive TF in this project |
| EKF ignores the IMU and LiDAR | Wheel odometry has all-zero covariance, so the EKF treats it as perfect | Set R explicitly (slip injector, covariance relay) |
| Filtered pose jumps when LiDAR odom drifts | Two absolute pose sources disagree | Fuse rf2o in **differential** mode |
| After a long slip, wheels are ignored forever | Mahalanobis gate too tight, and the filter has drifted | Loosen `odom0_twist_rejection_threshold`; check `/diagnostics` |
| Replay gives different results each time | Recorded without sim time, or old `/tf` replayed | Record with `--use-sim-time`, play with `--clock`, play inputs only |
| Fused yaw drifts slowly | Gyro bias integrates | LiDAR differential yaw bounds it; on hardware, calibrate the gyro at rest |

## Interview explanation

> "This project was about localization, meaning how the robot knows where it is. Wheel odometry is smooth but accumulates
> error, and when the wheels slip it reports motion that never happened. I fused wheel velocities, the IMU gyro and LiDAR
> scan-matching odometry with an EKF through robot_localization. The gyro and the scan matcher don't care about wheel slip,
> so the filter outvotes the wheels. TF2 was important for keeping one consistent frame tree, with only the EKF publishing
> odom to base_footprint. rosbag2 made the testing repeatable: I recorded one run and replayed the same data with different
> covariance settings, scoring each against simulator ground truth."

**If they push deeper:** [`INTERVIEW_QA.md`](INTERVIEW_QA.md) covers EKF vs UKF vs factor graphs, Q vs R tuning,
Mahalanobis gating, differential mode and how drift is scored.
