"""Angles clockwise from forward, distances in mm, monotonic time in seconds."""
from collections import deque
from math import isfinite

STOP = ("STOP", 0, 0)
STALE = .16


class Controller:
    def __init__(self, warn=700):
        if not isfinite(warn) or warn <= 420:
            raise ValueError("warn must exceed 420 mm")
        self.warn = warn
        self.points = {}
        self.hits = deque()
        self.until = [0., 0., 0.]
        self.phase = None
        self.deadline = 0.
        self.turn = 1

    def point(self, now, angle, distance):
        if not (isfinite(angle) and 50 <= distance <= 12000):
            return
        angle = (angle + 180) % 360 - 180
        self.points[round(angle)] = now, distance
        if abs(angle) > 25:
            return
        while self.hits and now - self.hits[0][0] > .025:
            self.hits.popleft()
        self.hits.append((now, distance))
        for i, (limit, count) in enumerate(((220, 3), (420, 6), (self.warn, 3))):
            if sum(d < limit for _, d in self.hits) >= count:
                self.until[i] = now + STALE

    def sector(self, now, center, width):
        samples = [d for a, (t, d) in self.points.items()
                   if now - t < STALE and abs((a-center+180) % 360-180) <= width]
        return min(samples) if len(samples) >= 5 else 0

    def command(self, now):
        if not self.sector(now, 0, 25):
            self.phase = None
            return STOP
        left = self.sector(now, -65, 35)
        right = self.sector(now, 65, 35)
        critical, blocked, warning = (now < end for end in self.until)
        if self.phase == "backup" and now >= self.deadline:
            self.phase = "pivot"
            self.deadline = now + .35
        if self.phase == "pivot" and now >= self.deadline:
            self.phase = "hold"
        if self.phase == "hold":
            if critical:
                return STOP
            self.phase = None
        if critical and self.phase is None:
            self.phase = "backup"
            self.deadline = now + .25
            self.turn = 1 if left >= right else -1
        if self.phase == "backup":
            if self.sector(now, 180, 35) <= 420:
                self.phase = "hold"
                return STOP
            return "BACKUP", -.32, -.32
        if self.phase is None:
            self.turn = 1 if left >= right else -1
        if self.phase == "pivot" or blocked or warning:
            if (left if self.turn == 1 else right) <= 420:
                return STOP
            if self.phase == "pivot" or blocked:
                return "PIVOT", -.38*self.turn, .38*self.turn
            return ("SWERVE", .30, .55) if self.turn == 1 else ("SWERVE", .55, .30)
        return "CRUISE", .62, .62
