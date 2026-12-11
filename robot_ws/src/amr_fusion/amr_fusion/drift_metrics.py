"""ROS-free odometry scoring: compare an estimated 2D trajectory with ground truth.

Method
------
1. Start-align both trajectories: express every pose in the frame of that trajectory's first
   pose. Both then start at (0, 0, 0). No best-fit (Umeyama) alignment, on purpose: best-fit
   would rotate the estimate to hide heading drift, and heading drift is the thing we are fixing.
2. Interpolate the estimate onto the ground-truth timestamps (yaw is unwrapped first).
3. Report:
     ate_rmse_m        RMS position error over the whole run
     final_error_m     position error at the end (what you see as a "skewed map")
     max_error_m
     drift_pct         final_error / distance travelled * 100
     yaw_rmse_deg, final_yaw_error_deg
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Dict

import numpy as np


@dataclass
class Trajectory:
    t: np.ndarray      # seconds
    x: np.ndarray
    y: np.ndarray
    yaw: np.ndarray    # radians

    def __post_init__(self):
        order = np.argsort(self.t)
        self.t, self.x, self.y, self.yaw = (np.asarray(a, float)[order]
                                            for a in (self.t, self.x, self.y, self.yaw))

    def __len__(self):
        return len(self.t)


def wrap(a):
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


def quat_to_yaw(x, y, z, w) -> float:
    return float(np.arctan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))


def start_align(tr: Trajectory) -> Trajectory:
    """Re-express the trajectory relative to its own first pose (SE(2) inverse of pose 0)."""
    x0, y0, th0 = tr.x[0], tr.y[0], tr.yaw[0]
    c, s = np.cos(-th0), np.sin(-th0)
    dx, dy = tr.x - x0, tr.y - y0
    return Trajectory(tr.t.copy(), c * dx - s * dy, s * dx + c * dy, wrap(tr.yaw - th0))


def resample(tr: Trajectory, t_query: np.ndarray) -> Trajectory:
    yaw_u = np.unwrap(tr.yaw)
    return Trajectory(t_query.copy(),
                      np.interp(t_query, tr.t, tr.x),
                      np.interp(t_query, tr.t, tr.y),
                      wrap(np.interp(t_query, tr.t, yaw_u)))


def path_length(tr: Trajectory) -> float:
    return float(np.sum(np.hypot(np.diff(tr.x), np.diff(tr.y))))


def compare(est: Trajectory, gt: Trajectory) -> Dict[str, float]:
    if len(est) < 2 or len(gt) < 2:
        raise ValueError('need at least two samples in each trajectory')
    # only score the time window both trajectories cover
    t_lo, t_hi = max(est.t[0], gt.t[0]), min(est.t[-1], gt.t[-1])
    if t_hi <= t_lo:
        raise ValueError('trajectories do not overlap in time')
    gt_w = gt.t[(gt.t >= t_lo) & (gt.t <= t_hi)]
    gt_c = start_align(resample(gt, gt_w))
    est_c = start_align(resample(est, gt_w))

    err = np.hypot(est_c.x - gt_c.x, est_c.y - gt_c.y)
    yaw_err = np.degrees(np.abs(wrap(est_c.yaw - gt_c.yaw)))
    dist = path_length(gt_c)
    return {
        'duration_s': float(gt_w[-1] - gt_w[0]),
        'distance_m': dist,
        'ate_rmse_m': float(np.sqrt(np.mean(err ** 2))),
        'final_error_m': float(err[-1]),
        'max_error_m': float(err.max()),
        'drift_pct': float(100.0 * err[-1] / dist) if dist > 1e-6 else float('nan'),
        'yaw_rmse_deg': float(np.sqrt(np.mean(yaw_err ** 2))),
        'final_yaw_error_deg': float(yaw_err[-1]),
    }


def error_series(est: Trajectory, gt: Trajectory):
    """(t, position_error) on ground-truth timestamps, for plotting."""
    t_lo, t_hi = max(est.t[0], gt.t[0]), min(est.t[-1], gt.t[-1])
    gt_w = gt.t[(gt.t >= t_lo) & (gt.t <= t_hi)]
    gt_c = start_align(resample(gt, gt_w))
    est_c = start_align(resample(est, gt_w))
    return gt_w - gt_w[0], np.hypot(est_c.x - gt_c.x, est_c.y - gt_c.y), est_c, gt_c
