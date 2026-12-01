"""Heading and speed control: from desired heading and speed to a surge force
X (N) and a yaw moment N (N·m), for the actuator allocation.

Yaw moment is positive to starboard (clockwise seen from above), as in NED.
Gains are first guesses: they are tuned in simulation in milestone 2.
"""
from __future__ import annotations

from dataclasses import dataclass, field

from gnc.angles import angle_diff


@dataclass
class Pid:
    """PID with output limits and anti-windup.

    The integral only grows while the output is not saturated in the same
    direction (conditional integration), and it is clamped so the integral
    term alone can never exceed the output limits.
    """
    kp: float
    ki: float = 0.0
    kd: float = 0.0
    out_min: float = float("-inf")
    out_max: float = float("inf")
    integral: float = 0.0

    def reset(self) -> None:
        self.integral = 0.0

    def update(self, error: float, dt: float, error_rate: float = 0.0) -> float:
        """error_rate is d(error)/dt; for heading it is minus the yaw rate."""
        unclamped = self.kp * error + self.ki * self.integral + self.kd * error_rate
        saturated_high = unclamped >= self.out_max and error > 0
        saturated_low = unclamped <= self.out_min and error < 0
        if self.ki and dt > 0 and not (saturated_high or saturated_low):
            self.integral += error * dt
            limit = max(abs(self.out_min), abs(self.out_max)) / abs(self.ki)
            self.integral = max(-limit, min(limit, self.integral))
        out = self.kp * error + self.ki * self.integral + self.kd * error_rate
        return max(self.out_min, min(self.out_max, out))


@dataclass(frozen=True)
class GeneralisedForce:
    surge: float   # X, N
    yaw: float     # N, N·m, positive to starboard


@dataclass
class HeadingSpeedController:
    """Two PID loops: heading -> yaw moment, speed -> surge force.

    Zero output when not enabled (mode not autonomous, or arrived), and the
    integrals are reset so the boat doesn't lurch when control resumes.
    """
    heading_pid: Pid = field(default_factory=lambda: Pid(kp=800.0, ki=20.0, kd=1500.0,
                                                          out_min=-2500.0, out_max=2500.0))
    speed_pid: Pid = field(default_factory=lambda: Pid(kp=600.0, ki=100.0,
                                                        out_min=-2000.0, out_max=4700.0))

    def update(self, heading: float, yaw_rate: float, speed: float,
               heading_d: float, speed_d: float, dt: float, enabled: bool = True) -> GeneralisedForce:
        """heading and heading_d in rad (nautical), yaw_rate in rad/s (positive to
        starboard), speeds in m/s."""
        if not enabled:
            self.heading_pid.reset()
            self.speed_pid.reset()
            return GeneralisedForce(0.0, 0.0)
        heading_error = angle_diff(heading_d, heading)      # wrapped: 359° -> 1° is +2°
        n = self.heading_pid.update(heading_error, dt, error_rate=-yaw_rate)
        if speed_d == 0.0:
            # Arrived: thrusters idle, no braking astern. The speed integral is
            # reset rather than left to wind down while the boat coasts to a
            # stop, so the next route starts from a clean state.
            self.speed_pid.reset()
            return GeneralisedForce(0.0, n)
        x = self.speed_pid.update(speed_d - speed, dt)
        return GeneralisedForce(x, n)
