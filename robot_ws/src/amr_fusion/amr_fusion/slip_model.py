"""ROS-free wheel-slip model + wheel-odometry integrator (used by wheel_slip_injector).

Kept separate from the node so it can be unit-tested and so the exact same model can be
used offline to generate synthetic data.
"""
from __future__ import annotations

import math
import random
from dataclasses import dataclass


@dataclass
class SlipConfig:
    enabled: bool = True
    seed: int = 42
    period_s: float = 20.0          # a burst starts every period...
    duration_s: float = 2.5         # ...and lasts this long
    gain: float = 1.6               # reported / true forward speed while slipping
    yaw_bias: float = 0.25          # rad/s fake turn while slipping (alternates sign)
    vx_noise_std: float = 0.005
    wz_noise_std: float = 0.01


class SlipModel:
    """Corrupts true (vx, wz) and integrates a wheel-odometry pose from the corrupted values."""

    def __init__(self, cfg: SlipConfig):
        self.cfg = cfg
        self.rng = random.Random(cfg.seed)
        self.t0 = None
        self.last_t = None
        self.x = self.y = self.yaw = 0.0

    def slipping(self, t: float) -> bool:
        if not self.cfg.enabled or self.t0 is None:
            return False
        rel = t - self.t0
        # first burst one period in, so the filter has settled before the first fault
        return rel >= self.cfg.period_s and (rel % self.cfg.period_s) < self.cfg.duration_s

    def _bias_sign(self, t: float) -> float:
        # alternate which wheel slips so heading errors do not trivially cancel
        burst = int((t - self.t0) // self.cfg.period_s)
        return 1.0 if burst % 2 == 0 else -1.0

    def step(self, t: float, vx_true: float, wz_true: float):
        """Feed one true twist sample. Returns (vx_reported, wz_reported, slipping)."""
        if self.t0 is None:
            self.t0 = t
        slip = self.slipping(t)
        vx, wz = vx_true, wz_true
        if slip:
            vx *= self.cfg.gain
            if abs(vx_true) > 0.02:               # one-sided slip only shows while driving
                wz += self._bias_sign(t) * self.cfg.yaw_bias
        vx += self.rng.gauss(0.0, self.cfg.vx_noise_std)
        wz += self.rng.gauss(0.0, self.cfg.wz_noise_std)

        if self.last_t is not None:
            dt = t - self.last_t
            if 0.0 < dt < 0.5:                    # ignore clock jumps (bag loop / sim reset)
                mid = self.yaw + 0.5 * wz * dt    # midpoint heading
                self.x += vx * math.cos(mid) * dt
                self.y += vx * math.sin(mid) * dt
                self.yaw = math.atan2(math.sin(self.yaw + wz * dt), math.cos(self.yaw + wz * dt))
        self.last_t = t
        return vx, wz, slip
