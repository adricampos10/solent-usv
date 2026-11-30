"""Angles and frames: wrapping, ENU <-> NED, and bearings between points.

Inside the gnc package: NED positions and nautical angles (from north,
clockwise). ROS/Gazebo: ENU positions and yaw anticlockwise from east.
"""
from __future__ import annotations

import math

TWO_PI = 2.0 * math.pi


def wrap_pi(a: float) -> float:
    """Wrap an angle to [-pi, pi). From 359° to 1° is +2°, not -358°."""
    return (a + math.pi) % TWO_PI - math.pi


def wrap_2pi(a: float) -> float:
    """Wrap an angle to [0, 2*pi), the range of a compass bearing."""
    return a % TWO_PI


def angle_diff(a: float, b: float) -> float:
    """Smallest signed difference a - b, in [-pi, pi)."""
    return wrap_pi(a - b)


# ---------- ENU (ROS) <-> NED (guidance) ----------

def enu_to_ned(east: float, north: float, up: float = 0.0) -> tuple[float, float, float]:
    """Position in ENU -> NED: swap the horizontal axes, flip the vertical one."""
    return north, east, -up


def ned_to_enu(north: float, east: float, down: float = 0.0) -> tuple[float, float, float]:
    """Position in NED -> ENU."""
    return east, north, -down


def yaw_enu_to_heading(yaw_enu: float) -> float:
    """ROS yaw (anticlockwise from east) -> nautical heading (clockwise from north).

    A boat pointing north-east has yaw 45° in ENU and heading 045°; one pointing
    north-north-east (heading 030°) has yaw 60°.
    """
    return wrap_2pi(math.pi / 2.0 - yaw_enu)


def heading_to_yaw_enu(heading: float) -> float:
    """Nautical heading -> ROS yaw, in [-pi, pi)."""
    return wrap_pi(math.pi / 2.0 - heading)


def yaw_rate_enu_to_ned(r_enu: float) -> float:
    """Yaw rate: anticlockwise positive in ENU, clockwise (to starboard) in NED."""
    return -r_enu


def yaw_from_quaternion(qx: float, qy: float, qz: float, qw: float) -> float:
    """Yaw (rotation about z) of a unit quaternion, in the frame it is expressed in."""
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


# ---------- Bearings ----------

def bearing(north_a: float, east_a: float, north_b: float, east_b: float) -> float:
    """Nautical bearing from point A to point B, in [0, 2*pi).

    atan2(Δeast, Δnorth), east first: plain atan of the ratio would lose the
    signs and could not tell a leg heading north-east from one heading
    south-west.
    """
    return wrap_2pi(math.atan2(east_b - east_a, north_b - north_a))
