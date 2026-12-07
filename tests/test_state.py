import math

import pytest

from gnc.state import PoseVelocityEstimator

d = math.radians


def test_converts_enu_pose_to_ned_and_heading():
    est = PoseVelocityEstimator()
    s = est.update(0.0, x_enu=10.0, y_enu=20.0, yaw_enu=0.0)   # pointing east in ROS
    assert (s.north, s.east) == (20.0, 10.0)
    assert s.heading == pytest.approx(d(90))
    assert s.speed == 0.0


def test_speed_and_course_over_the_ground():
    est = PoseVelocityEstimator(window=1.0)
    for i in range(31):                       # 3 s at 10 Hz, 2 m/s north-east
        t = i * 0.1
        v = 2.0 / math.sqrt(2)
        s = est.update(t, x_enu=v * t, y_enu=v * t, yaw_enu=d(45))
    assert s.speed == pytest.approx(2.0)
    assert s.course == pytest.approx(d(45))
    assert s.heading == pytest.approx(d(45))


def test_crabbing_course_differs_from_heading():
    # Bow north, but carried east as well: course 045°, heading 000°
    est = PoseVelocityEstimator()
    for i in range(21):
        t = i * 0.1
        s = est.update(t, x_enu=t, y_enu=t, yaw_enu=d(90))
    assert s.heading == pytest.approx(0.0)
    assert s.course == pytest.approx(d(45))


def test_window_averages_out_sway():
    # 1 m/s east plus a ±0.3 m sway north at 5 s period, sampled at 50 Hz
    est = PoseVelocityEstimator(window=1.0)
    for i in range(500):
        t = i * 0.02
        s = est.update(t, x_enu=t, y_enu=0.3 * math.sin(2 * math.pi * t / 5), yaw_enu=0.0)
    assert s.speed == pytest.approx(1.0, abs=0.2)


def test_stopped_boat_keeps_heading_as_course():
    est = PoseVelocityEstimator()
    for i in range(20):
        s = est.update(i * 0.1, 5.0, 5.0, d(30))
    assert s.speed == 0.0
    assert s.course == pytest.approx(s.heading)


def test_clock_going_back_resets():
    est = PoseVelocityEstimator()
    est.update(10.0, 0.0, 0.0, 0.0)
    est.update(11.0, 5.0, 0.0, 0.0)
    s = est.update(0.0, 100.0, 0.0, 0.0)
    assert s.speed == 0.0
