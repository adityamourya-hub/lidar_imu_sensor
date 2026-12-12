#!/usr/bin/env python3
"""Offline demo of the wheel-slip experiment (no ROS, no Gazebo).

What is real here
  * the drive: drive_pattern.py's defaults (3 laps of 2.0 x 1.5 m, 0.25 m/s, -0.6 rad/s, 5 s delay)
  * the wheel slip + wheel-odometry integration: amr_fusion.slip_model.SlipModel with the
    fusion.launch.py settings (seed 42, burst every 20 s for 2.5 s, gain 1.6, yaw bias 0.25 rad/s)
  * the scoring: amr_fusion.drift_metrics.compare / error_series (start-aligned ATE, final error, drift %)
  * which sensor feeds which state and every covariance: ekf.yaml (odom0 = wheel vx, vy, vyaw;
    imu0 = gyro vyaw; odom1 = scan odom x, y, yaw in differential mode) and the R values set in
    fusion.launch.py / wheel_slip_injector.py; wheel-twist Mahalanobis gate 4.0

What is a stand-in (this is NOT Gazebo + robot_localization + rf2o)
  * the EKF below is a compact 2D constant-velocity filter written for this demo
  * gyro = true yaw rate + the URDF's IMU noise (0.002 rad/s stddev, 0.0001 rad/s bias), fused
    with the launch-file R of 4e-4; scan odometry = true motion at
    10 Hz + small per-scan matching noise

Usage:  python3 demo/fusion_sim.py --out docs/demo
"""
import argparse
import math
import os
import random
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "robot_ws/src/amr_fusion"))
from amr_fusion.drift_metrics import Trajectory, compare, error_series  # noqa: E402
from amr_fusion.slip_model import SlipConfig, SlipModel  # noqa: E402

HZ = 50.0
DT = 1.0 / HZ


def drive_segments(a=2.0, b=1.5, laps=3, v=0.25, w=-0.6, delay=5.0):
    turn_t = (math.pi / 2) / abs(w)
    lap = [(a / v, v, 0.0), (turn_t, 0.0, w), (b / v, v, 0.0), (turn_t, 0.0, w)] * 2
    return [(delay, 0.0, 0.0)] + lap * laps + [(1.0, 0.0, 0.0)]


class EKF2D:
    """State [x, y, yaw, vx, wz]; constant-velocity prediction; twist / yaw-rate updates."""

    def __init__(self):
        self.x = np.zeros(5)
        self.P = np.diag([1e-6, 1e-6, 1e-6, 1e-2, 1e-2])
        # ekf.yaml process noise for x, y, yaw, vx, vyaw (diagonal entries 0, 1, 5, 6, 11)
        self.Q = np.diag([0.05, 0.05, 0.06, 0.025, 0.02])
        self.rejected = 0

    def predict(self, dt):
        x, y, th, v, w = self.x
        self.x = np.array([x + v * math.cos(th) * dt, y + v * math.sin(th) * dt, th + w * dt, v, w])
        F = np.eye(5)
        F[0, 2], F[0, 3] = -v * math.sin(th) * dt, math.cos(th) * dt
        F[1, 2], F[1, 3] = v * math.cos(th) * dt, math.sin(th) * dt
        F[2, 4] = dt
        self.P = F @ self.P @ F.T + self.Q * dt

    def update(self, z, H, R, gate=None):
        y = z - H @ self.x
        S = H @ self.P @ H.T + R
        if gate is not None and float(y @ np.linalg.solve(S, y)) > gate * gate:
            self.rejected += 1
            return False
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ y
        self.P = (np.eye(5) - K @ H) @ self.P
        return True


def simulate(seed=42):
    rng = random.Random(seed + 1)
    slip = SlipModel(SlipConfig(enabled=True, seed=seed, period_s=20.0, duration_s=2.5, gain=1.6, yaw_bias=0.25))
    ekf_wi = EKF2D()          # wheel + IMU
    ekf_wil = EKF2D()         # wheel + IMU + scan odometry (the full config)
    H_twist = np.array([[0, 0, 0, 1, 0], [0, 0, 0, 0, 1.0]])
    H_wz = np.array([[0, 0, 0, 0, 1.0]])
    R_wheel = np.diag([0.01, 0.02])                       # wheel_slip_injector twist_cov_diag (vx, vyaw)
    R_imu = np.array([[4e-4]])                            # imu relay angular_velocity_cov_diag
    scan_dt = 0.1
    R_scan = np.diag([2 * 0.0004 / scan_dt ** 2, 2 * 0.0009 / scan_dt ** 2])  # differential pose -> twist
    gx = gy = gth = 0.0
    scan_prev = (0.0, 0.0, 0.0)
    rows = []
    t = 0.0
    for dur, v, w in drive_segments():
        for _ in range(int(round(dur * HZ))):
            # ground truth
            mid = gth + 0.5 * w * DT
            gx += v * math.cos(mid) * DT
            gy += v * math.sin(mid) * DT
            gth += w * DT
            # sensors
            vx_r, wz_r, slipping = slip.step(t, v, w)
            gyro = w + 0.0001 + rng.gauss(0, 0.002)   # amr.urdf.xacro gyro noise: stddev 0.002, bias 0.0001
            for ekf in (ekf_wi, ekf_wil):
                ekf.predict(DT)
                ekf.update(np.array([vx_r, wz_r]), H_twist, R_wheel, gate=4.0)
                ekf.update(np.array([gyro]), H_wz, R_imu)
            if int(round(t * HZ)) % int(round(scan_dt * HZ)) == 0 and t > 0:
                # scan matcher: true pose change since the last scan + matching noise, as a body twist
                px, py, pth = scan_prev
                dxw, dyw = gx - px, gy - py
                c, s = math.cos(-pth), math.sin(-pth)
                dxb = c * dxw - s * dyw + rng.gauss(0, 0.003)
                dth = math.atan2(math.sin(gth - pth), math.cos(gth - pth)) + rng.gauss(0, 0.004)
                ekf_wil.update(np.array([dxb / scan_dt, dth / scan_dt]), H_twist, R_scan)
                scan_prev = (gx, gy, gth)
            rows.append((t, gx, gy, gth, slip.x, slip.y, slip.yaw, *ekf_wi.x[:3], *ekf_wil.x[:3], slipping))
            t += DT
    return np.array(rows, dtype=float), ekf_wi.rejected, ekf_wil.rejected


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=os.path.join(ROOT, "docs/demo"))
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    R, rej_wi, rej_wil = simulate()
    t = R[:, 0]
    gt = Trajectory(t, R[:, 1], R[:, 2], R[:, 3])
    est = {
        "wheel odometry only": Trajectory(t, R[:, 4], R[:, 5], R[:, 6]),
        "EKF: wheel + IMU": Trajectory(t, R[:, 7], R[:, 8], R[:, 9]),
        "EKF: wheel + IMU + LiDAR": Trajectory(t, R[:, 10], R[:, 11], R[:, 12]),
    }
    bursts = int(np.sum(np.diff(R[:, 13]) > 0.5))
    print(f"drive: 3 laps of 2.0 x 1.5 m at 0.25 m/s, {t[-1]:.0f} s; {bursts} slip bursts (gain 1.6, yaw bias 0.25 rad/s)")
    print(f"wheel-twist measurements rejected by the 4.0 Mahalanobis gate: {rej_wi} (wheel+IMU), {rej_wil} (full)")
    print("-" * 92)
    print(f"{'estimator':28s} {'ATE RMSE':>9s} {'final err':>10s} {'max err':>8s} {'drift':>7s} {'final yaw err':>14s}")
    res = {}
    for name, tr in est.items():
        m = compare(tr, gt)
        res[name] = m
        print(f"{name:28s} {m['ate_rmse_m']:8.3f}m {m['final_error_m']:9.3f}m {m['max_error_m']:7.3f}m "
              f"{m['drift_pct']:6.1f}% {m['final_yaw_error_deg']:12.1f} deg")
    print("-" * 92)
    print("(scored with amr_fusion.drift_metrics.compare: start-aligned, no best-fit rotation)")

    cols = {"wheel odometry only": "#e53e3e", "EKF: wheel + IMU": "#d69e2e", "EKF: wheel + IMU + LiDAR": "#319795"}
    fig, ax = plt.subplots(1, 2, figsize=(14, 5.4), gridspec_kw={"width_ratios": [1, 1.25]})
    _, _, _, gt_c = error_series(est["wheel odometry only"], gt)
    ax[0].plot(gt_c.x, gt_c.y, color="black", lw=2.5, label="ground truth")
    for name, tr in est.items():
        _, _, e_c, _ = error_series(tr, gt)
        ax[0].plot(e_c.x, e_c.y, color=cols[name], lw=1.4, label=f"{name} (final err {res[name]['final_error_m']:.2f} m)")
    ax[0].set_aspect("equal"); ax[0].grid(alpha=0.3); ax[0].legend(fontsize=8, loc="upper left")
    ax[0].set_xlabel("x (m)"); ax[0].set_ylabel("y (m)"); ax[0].set_title("Trajectories, start-aligned", loc="left")
    for name, tr in est.items():
        tt, err, _, _ = error_series(tr, gt)
        ax[1].plot(tt, err, color=cols[name], lw=1.5, label=name)
    sl = R[:, 13] > 0.5
    edges = np.flatnonzero(np.diff(np.r_[0, sl.astype(int), 0]))
    for s0, s1 in zip(edges[::2], edges[1::2]):
        ax[1].axvspan(t[s0] - t[0], t[s1 - 1] - t[0], color="#fbd38d", alpha=0.5, lw=0)
    ax[1].text(0.01, 0.97, "shaded = wheel-slip burst", transform=ax[1].transAxes, va="top", fontsize=9)
    ax[1].set_xlabel("time (s)"); ax[1].set_ylabel("position error (m)"); ax[1].grid(alpha=0.3)
    ax[1].legend(fontsize=8, loc="center left"); ax[1].set_title("Position error vs ground truth", loc="left")
    fig.tight_layout()
    fig.savefig(os.path.join(a.out, "fusion_vs_slip.png"), dpi=110)

    # animation
    from PIL import Image
    fig, axg = plt.subplots(figsize=(6.6, 5.2), dpi=85)
    frames = []
    idx = np.arange(0, len(t), int(HZ * 1.0))
    for k in list(idx) + [len(t) - 1]:
        axg.clear()
        axg.plot(R[:k + 1, 1], R[:k + 1, 2], color="black", lw=2.5, label="ground truth")
        axg.plot(R[:k + 1, 4], R[:k + 1, 5], color=cols["wheel odometry only"], lw=1.3, label="wheel odometry (slips)")
        axg.plot(R[:k + 1, 10], R[:k + 1, 11], color=cols["EKF: wheel + IMU + LiDAR"], lw=1.6, label="EKF: wheel + IMU + LiDAR")
        axg.plot(R[k, 1], R[k, 2], "o", color="black", ms=8)
        if R[k, 13] > 0.5:
            axg.text(0.02, 0.06, "WHEELS SLIPPING", transform=axg.transAxes, color="white", fontsize=12,
                     bbox=dict(boxstyle="round", fc="#dd6b20", ec="none"))
        axg.text(0.02, 0.97, f"t = {t[k]:5.1f} s", transform=axg.transAxes, va="top", fontsize=11)
        axg.set_xlim(-1.2, 3.6); axg.set_ylim(-3.2, 1.0); axg.set_aspect("equal"); axg.grid(alpha=0.3)
        axg.legend(loc="upper right", fontsize=8); axg.set_xlabel("x (m)"); axg.set_ylabel("y (m)")
        fig.tight_layout(); fig.canvas.draw()
        frames.append(Image.fromarray(np.asarray(fig.canvas.buffer_rgba())[..., :3].copy()))
    frames += [frames[-1]] * 10
    frames[0].save(os.path.join(a.out, "fusion_run.gif"), save_all=True, append_images=frames[1:], duration=110, loop=0)
    print(f"wrote fusion_vs_slip.png, fusion_run.gif ({len(frames)} frames) -> {a.out}")


if __name__ == "__main__":
    main()
