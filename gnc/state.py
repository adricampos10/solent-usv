"""Navigation state for guidance and control: position, heading, speed and
course over the ground, all NED and nautical.

In milestone 2 the position and heading come from the simulator's ground-truth
pose (localisation in docs/sysml/4_physical.sysml): state estimation from GNSS
and IMU comes later. The pose gives no velocity, so I estimate it by
differencing positions over a short window. A longer window smooths out the
swell's sway, at the cost of a delay of about half the window.
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass

from gnc.angles import enu_to_ned, wrap_2pi, yaw_enu_to_heading


@dataclass(frozen=True)
class NavState:
    t: float          # s
    north: float      # m
    east: float       # m
    heading: float    # psi, rad, nautical
    speed: float      # speed over the ground, m/s
    course: float     # course over the ground chi, rad, nautical (heading when stopped)


class PoseVelocityEstimator:
    """ENU poses in, NED navigation state out, with speed and course over the
    ground from the change in position over the last `window` seconds."""

    def __init__(self, window: float = 1.0):
        if window <= 0.0:
            raise ValueError("window must be positive")
        self.window = window
        self._history: deque[tuple[float, float, float]] = deque()

    def update(self, t: float, x_enu: float, y_enu: float, yaw_enu: float) -> NavState:
        north, east, _ = enu_to_ned(x_enu, y_enu)
        heading = yaw_enu_to_heading(yaw_enu)
        if self._history and t < self._history[-1][0]:
            self._history.clear()              # clock went back (simulation reset)
        self._history.append((t, north, east))
        while len(self._history) > 2 and t - self._history[1][0] >= self.window:
            self._history.popleft()            # keep the oldest sample at least `window` old
        t0, n0, e0 = self._history[0]
        dt = t - t0
        if dt <= 0.0:
            return NavState(t, north, east, heading, 0.0, heading)
        vn, ve = (north - n0) / dt, (east - e0) / dt
        speed = math.hypot(vn, ve)
        course = wrap_2pi(math.atan2(ve, vn)) if speed > 0.05 else heading
        return NavState(t, north, east, heading, speed, course)
