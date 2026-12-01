import math

import pytest

from gnc.allocation import HALF_BEAM, MAX_THRUST, MIN_THRUST, allocate
from gnc.control import HeadingSpeedController, Pid
from gnc.guidance import RouteFollower

d = math.radians


# ---------- PID ----------

def test_pid_proportional_and_limits():
    pid = Pid(kp=2.0, out_min=-5, out_max=5)
    assert pid.update(1.0, 0.1) == pytest.approx(2.0)
    assert pid.update(10.0, 0.1) == 5          # clamped


def test_pid_integral_stops_while_saturated():
    pid = Pid(kp=1.0, ki=1.0, out_min=-1, out_max=1)
    for _ in range(100):
        pid.update(10.0, 0.1)                   # saturated high with positive error
    assert pid.integral == 0.0                  # no windup
    assert pid.update(-0.5, 0.1) < 0            # responds at once when the error flips


def test_pid_integral_removes_steady_error():
    pid = Pid(kp=0.0, ki=1.0)
    for _ in range(10):
        pid.update(0.5, 0.1)
    assert pid.integral == pytest.approx(0.5)


# ---------- Heading and speed ----------

def test_heading_error_is_wrapped():
    c = HeadingSpeedController()
    # Heading 359°, desired 001°: a small turn to starboard, not 358° to port
    f = c.update(heading=d(359), yaw_rate=0.0, speed=2.0, heading_d=d(1), speed_d=2.0, dt=0.1)
    assert f.yaw > 0
    c2 = HeadingSpeedController()
    f2 = c2.update(heading=d(1), yaw_rate=0.0, speed=2.0, heading_d=d(359), speed_d=2.0, dt=0.1)
    assert f2.yaw < 0
    assert abs(f.yaw) == pytest.approx(abs(f2.yaw), rel=0.05)


def test_yaw_rate_damps_the_turn():
    a, b = HeadingSpeedController(), HeadingSpeedController()
    still = a.update(d(0), 0.0, 2.0, d(10), 2.0, 0.1)
    turning = b.update(d(0), 0.2, 2.0, d(10), 2.0, 0.1)   # already turning to starboard
    assert turning.yaw < still.yaw


def test_speed_loop_and_disabled_output():
    c = HeadingSpeedController()
    assert c.update(0, 0, 1.0, 0, 2.0, 0.1).surge > 0     # too slow: push
    assert c.update(0, 0, 3.0, 0, 2.0, 0.1).surge < 0     # too fast: back off
    off = c.update(0, 0, 1.0, d(90), 2.0, 0.1, enabled=False)
    assert (off.surge, off.yaw) == (0.0, 0.0)
    assert c.speed_pid.integral == 0.0 and c.heading_pid.integral == 0.0


def test_zero_speed_setpoint_is_not_arrival():
    # With control enabled, a speed setpoint of 0 brakes; only enabled=False idles
    c = HeadingSpeedController()
    assert c.update(0, 0, 1.0, 0, 0.0, 0.1).surge < 0


def test_arrival_stops_both_thrusters():
    # R2.4: at the last waypoint thrust is zero, even if the boat is off the
    # final heading, and nothing is left in the integrals for the next route.
    route = RouteFollower(waypoints=[(0, 0), (0, 200)], speed=2.0, delta=20)
    c = HeadingSpeedController()
    for e in range(0, 190, 10):                      # cruising along the leg
        g = route.update((0, e), 0.1)
        c.update(d(90), 0.0, 1.8, g.heading, g.speed, 0.1, enabled=not g.arrived)
    for _ in range(3):
        g = route.update((0, 199), 0.1)              # arrived, heading 060° off the final 090°
        assert g.arrived
        f = c.update(d(60), 0.0, 1.5, g.heading, g.speed, 0.1, enabled=not g.arrived)
        cmd = allocate(f.surge, f.yaw)
        assert (cmd.left, cmd.right) == (0.0, 0.0)
    assert c.speed_pid.integral == 0.0 and c.heading_pid.integral == 0.0


# ---------- Allocation (R2.7) ----------

def test_allocation_without_saturation():
    cmd = allocate(surge=800.0, yaw=200.0)
    assert cmd.left + cmd.right == pytest.approx(800.0)
    assert HALF_BEAM * (cmd.left - cmd.right) == pytest.approx(200.0)
    assert not cmd.saturated
    assert cmd.left > cmd.right          # positive yaw (to starboard): more thrust on the left


@pytest.mark.parametrize("surge, yaw", [
    (10_000, 0), (-10_000, 0), (0, 10_000), (0, -10_000), (5_000, 3_000), (-3_000, -4_000),
])
def test_allocation_stays_within_limits(surge, yaw):
    cmd = allocate(surge, yaw)
    for t in (cmd.left, cmd.right):
        assert MIN_THRUST - 1e-9 <= t <= MAX_THRUST + 1e-9


def test_saturation_keeps_yaw_and_cuts_surge():
    cmd = allocate(surge=4_500.0, yaw=1_000.0)        # full ahead and a turn: too much
    assert cmd.saturated
    assert HALF_BEAM * (cmd.left - cmd.right) == pytest.approx(1_000.0)   # yaw kept exactly
    assert cmd.left + cmd.right < 4_500.0                                # surge reduced
    assert cmd.left == pytest.approx(MAX_THRUST)


def test_asymmetric_limits_astern():
    cmd = allocate(surge=-3_000.0, yaw=0.0)    # astern: only 1000 N per thruster
    assert cmd.left == pytest.approx(MIN_THRUST)
    assert cmd.right == pytest.approx(MIN_THRUST)
