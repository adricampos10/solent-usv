"""Actuator allocation for the WAM-V: surge force X and yaw moment N -> one
thrust command per thruster (requirement R2.7).

This is the only part of the gnc package that knows which boat it drives. A
monohull with a steerable outboard (optional milestone 9) would replace it.

Body axes are NED-style: x forward, y to starboard. The thrusters sit at
y = -b (port, left) and y = +b (starboard, right), so
    X = T_left + T_right
    N = b * (T_left - T_right)       (more thrust on the left turns to starboard)
which gives
    T_left  = X/2 + N/(2b)
    T_right = X/2 - N/(2b)
"""
from __future__ import annotations

from dataclasses import dataclass

# VRX's WAM-V: thrusters at y = ±1.027 m; Gazebo's thruster accepts up to
# 2354 N ahead (VRX's max_thrust_cmd) but only 1000 N astern (Gazebo's default
# min_thrust_cmd).
HALF_BEAM = 1.027
MAX_THRUST = 2354.0
MIN_THRUST = -1000.0


@dataclass(frozen=True)
class ThrustCommand:
    left: float    # N
    right: float   # N
    saturated: bool


def allocate(surge: float, yaw: float, half_beam: float = HALF_BEAM,
             t_min: float = MIN_THRUST, t_max: float = MAX_THRUST) -> ThrustCommand:
    """Split X and N between the two thrusters, within [t_min, t_max].

    On saturation the yaw moment wins: holding the heading matters more for
    safety than holding the speed, so the surge part is reduced first. Only if
    the yaw moment alone is beyond reach is it reduced too.
    """
    mean = surge / 2.0                    # common thrust
    diff = yaw / (2.0 * half_beam)        # differential thrust
    max_diff = (t_max - t_min) / 2.0
    diff_c = max(-max_diff, min(max_diff, diff))
    lo, hi = t_min + abs(diff_c), t_max - abs(diff_c)
    mean_c = max(lo, min(hi, mean))
    saturated = diff_c != diff or mean_c != mean
    return ThrustCommand(mean_c + diff_c, mean_c - diff_c, saturated)
