"""Tests for the slip model and drift metrics (no ROS needed).

    cd src/amr_fusion && python3 -m pytest -q test/
"""
import math

import numpy as np
import pytest

from amr_fusion.drift_metrics import Trajectory, compare, quat_to_yaw, start_align
from amr_fusion.slip_model import SlipConfig, SlipModel


def drive(model, seconds=60.0, dt=1 / 30, vx=0.25, wz=0.0):
    """Feed a constant true twist; return (t, x_true, reported pose history, slip flags)."""
    n = int(seconds / dt)
    xs, ys, yaws, slips, ts = [], [], [], [], []
    for i in range(n):
        t = i * dt
        _, _, s = model.step(t, vx, wz)
        ts.append(t)
        xs.append(model.x)
        ys.append(model.y)
        yaws.append(model.yaw)
        slips.append(s)
    return np.array(ts), np.array(xs), np.array(ys), np.array(yaws), np.array(slips)


# ---------------- slip model ----------------

def test_no_slip_tracks_truth():
    m = SlipModel(SlipConfig(enabled=False, vx_noise_std=0.0, wz_noise_std=0.0))
    t, x, y, yaw, s = drive(m, seconds=40)
    assert not s.any()
    assert x[-1] == pytest.approx(0.25 * t[-1], rel=1e-3)
    assert abs(y[-1]) < 1e-9


def test_slip_bursts_happen_on_schedule():
    m = SlipModel(SlipConfig(period_s=20.0, duration_s=2.5))
    t, *_, s = drive(m, seconds=65)
    on = t[s]
    assert on.min() == pytest.approx(20.0, abs=0.05)          # first burst after one period
    assert np.all(((on % 20.0) < 2.5))
    assert 3 * 2.4 < s.sum() / 30.0 < 3 * 2.6                  # ~3 bursts of 2.5 s


def test_slip_makes_wheels_over_report_distance_and_heading():
    m = SlipModel(SlipConfig(vx_noise_std=0.0, wz_noise_std=0.0))
    t, x, y, yaw, _ = drive(m, seconds=25)                       # one burst at 20-22.5 s
    true_dist = 0.25 * t[-1]
    reported = float(np.sum(np.hypot(np.diff(x), np.diff(y))))
    assert reported - true_dist == pytest.approx(0.25 * 2.5 * 0.6, rel=0.05)   # extra 0.375 m
    assert abs(yaw[-1]) == pytest.approx(0.25 * 2.5, rel=0.05)                  # fake 0.625 rad turn


def test_seed_makes_runs_repeatable():
    a = drive(SlipModel(SlipConfig(seed=7)), seconds=30)
    b = drive(SlipModel(SlipConfig(seed=7)), seconds=30)
    assert np.array_equal(a[1], b[1])


# ---------------- metrics ----------------

def make_traj(t, x, y, yaw):
    return Trajectory(np.asarray(t), np.asarray(x), np.asarray(y), np.asarray(yaw))


def test_quat_to_yaw():
    for yaw in (-2.5, -0.3, 0.0, 1.0, 3.0):
        assert quat_to_yaw(0, 0, math.sin(yaw / 2), math.cos(yaw / 2)) == pytest.approx(yaw)


def test_perfect_estimate_has_zero_error():
    t = np.linspace(0, 10, 101)
    gt = make_traj(t, t * 0.3, np.zeros_like(t), np.zeros_like(t))
    m = compare(gt, gt)
    assert m['ate_rmse_m'] == pytest.approx(0.0, abs=1e-12)
    assert m['distance_m'] == pytest.approx(3.0)


def test_start_alignment_removes_constant_offset():
    t = np.linspace(0, 10, 101)
    gt = make_traj(t, t * 0.3, np.zeros_like(t), np.zeros_like(t))
    # same motion, but the estimator started at (5, -2) facing 90 deg
    est = make_traj(t, np.full_like(t, 5.0), -2.0 + t * 0.3, np.full_like(t, math.pi / 2))
    m = compare(est, gt)
    assert m['ate_rmse_m'] == pytest.approx(0.0, abs=1e-9)
    assert m['final_yaw_error_deg'] == pytest.approx(0.0, abs=1e-9)


def test_heading_drift_is_not_hidden():
    """A constant 0.01 rad/s heading drift must show as growing position error."""
    t = np.linspace(0, 60, 601)
    v = 0.25
    gt = make_traj(t, v * t, np.zeros_like(t), np.zeros_like(t))
    yaw = 0.01 * t
    x = np.concatenate([[0], np.cumsum(v * np.cos(yaw[:-1]) * np.diff(t))])
    y = np.concatenate([[0], np.cumsum(v * np.sin(yaw[:-1]) * np.diff(t))])
    m = compare(make_traj(t, x, y, yaw), gt)
    assert m['final_yaw_error_deg'] == pytest.approx(math.degrees(0.6), rel=1e-3)
    assert m['final_error_m'] > 1.0
    assert m['drift_pct'] > 5.0


def test_different_rates_are_resampled():
    t_gt = np.linspace(0, 10, 301)       # 30 Hz
    t_est = np.linspace(0, 10, 501)      # 50 Hz
    gt = make_traj(t_gt, 0.2 * t_gt, 0 * t_gt, 0 * t_gt)
    est = make_traj(t_est, 0.2 * t_est, 0 * t_est, 0 * t_est)
    assert compare(est, gt)['ate_rmse_m'] == pytest.approx(0.0, abs=1e-9)


def test_yaw_wraparound_is_handled():
    t = np.linspace(0, 10, 101)
    yaw = (np.linspace(3.0, 3.4, 101) + np.pi) % (2 * np.pi) - np.pi   # crosses +pi -> -pi
    gt = make_traj(t, 0 * t, 0 * t, yaw)
    assert compare(gt, gt)['yaw_rmse_deg'] == pytest.approx(0.0, abs=1e-6)
    aligned = start_align(gt)
    assert np.all(np.abs(aligned.yaw) < 0.41)
