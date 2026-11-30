import math

import pytest

from gnc.angles import (
    angle_diff, bearing, enu_to_ned, heading_to_yaw_enu, ned_to_enu, wrap_2pi,
    wrap_pi, yaw_enu_to_heading, yaw_from_quaternion, yaw_rate_enu_to_ned,
)

d = math.radians


def test_wrap_pi_and_2pi():
    assert wrap_pi(d(190)) == pytest.approx(d(-170))
    assert wrap_pi(d(-190)) == pytest.approx(d(170))
    assert wrap_2pi(d(-10)) == pytest.approx(d(350))
    assert wrap_2pi(d(370)) == pytest.approx(d(10))


def test_angle_diff_across_north():
    # From 359° to 1° is +2°, not -358° (R2.1)
    assert angle_diff(d(1), d(359)) == pytest.approx(d(2))
    assert angle_diff(d(359), d(1)) == pytest.approx(d(-2))


def test_position_round_trip():
    assert enu_to_ned(3.0, 5.0, 1.0) == (5.0, 3.0, -1.0)
    assert ned_to_enu(*enu_to_ned(3.0, 5.0, 1.0)) == (3.0, 5.0, 1.0)


@pytest.mark.parametrize("yaw_enu_deg, heading_deg", [
    (0, 90),      # pointing east
    (90, 0),      # pointing north
    (180, 270),   # pointing west
    (-90, 180),   # pointing south
    (60, 30),     # the ENU/NED example in the README conversation: 060 nautical is 30° in ENU
    (30, 60),
])
def test_yaw_enu_to_heading(yaw_enu_deg, heading_deg):
    assert yaw_enu_to_heading(d(yaw_enu_deg)) == pytest.approx(d(heading_deg))
    assert angle_diff(heading_to_yaw_enu(d(heading_deg)), d(yaw_enu_deg)) == pytest.approx(0, abs=1e-12)


def test_yaw_rate_flips_sign():
    # Turning to starboard is clockwise: negative in ENU, positive in NED
    assert yaw_rate_enu_to_ned(-0.1) == pytest.approx(0.1)


def test_yaw_from_quaternion():
    h = d(45) / 2
    assert yaw_from_quaternion(0, 0, math.sin(h), math.cos(h)) == pytest.approx(d(45))


@pytest.mark.parametrize("dn, de, expected", [
    (10, 0, 0), (0, 10, 90), (-10, 0, 180), (0, -10, 270),
    (10, 10, 45), (-10, -10, 225),   # same ratio, opposite directions: atan2 tells them apart
])
def test_bearing(dn, de, expected):
    assert bearing(0, 0, dn, de) == pytest.approx(d(expected))
