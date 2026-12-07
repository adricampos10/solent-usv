import math

from route_metrics import (
    Sample, check_convergence, check_heading, check_sequencing, check_speed,
    check_thrust_limits, check_track_following,
)


def run(crosses, leg=0, start_along=0.0, step=2.0, heading_err=0.0, speed=2.0,
        thrust=(300.0, 300.0), arrived_tail=0):
    """Samples along a 300 m eastbound leg, one every `step` metres."""
    out = []
    for i, e in enumerate(crosses):
        out.append(Sample(
            t=i * 1.0, north=-e, east=start_along + i * step,
            heading=math.radians(90 + heading_err), heading_d=math.radians(90),
            speed=speed, speed_d=2.0, leg=leg, along=start_along + i * step, cross=e,
            leg_length=300.0, left=thrust[0], right=thrust[1], arrived=False))
    for j in range(arrived_tail):
        last = out[-1]
        out.append(Sample(last.t + j + 1, last.north, last.east, last.heading, last.heading_d,
                          0.5, 0.0, leg, last.along, last.cross, 300.0, 0.0, 0.0, True))
    return out


def test_track_following_pass_and_fail():
    ok, _ = check_track_following(run([0.5 * math.sin(i / 5) for i in range(150)]))
    assert ok
    bad = run([0.0] * 50 + [5.0] + [0.0] * 99)       # one 5 m excursion past 60 m
    ok, msg = check_track_following(bad)
    assert not ok and "max 5.00" in msg


def test_track_following_ignores_the_first_60_m():
    ok, _ = check_track_following(run([20.0] * 25 + [0.5] * 125))   # 25 samples = 50 m
    assert ok


def test_convergence_from_30_m():
    approach = [30.0 * math.exp(-i / 15) for i in range(150)]      # decays, no overshoot
    ok, msg = check_convergence(run(approach))
    assert ok, msg
    slow = [30.0 * math.exp(-i / 60) for i in range(150)]          # too slow
    assert not check_convergence(run(slow))[0]
    overshoot = [30.0 * math.exp(-i / 10) * math.cos(i / 6) for i in range(150)]
    ok, msg = check_convergence(run(overshoot))
    assert not ok and "overshoot" in msg


def test_sequencing_needs_order_and_zero_thrust_at_the_end():
    s = run([0.0] * 10) + run([0.0] * 10, leg=1, arrived_tail=5)
    assert check_sequencing(s, n_legs=2)[0]
    assert not check_sequencing(s, n_legs=3)[0]                     # a leg missed
    still_pushing = run([0.0] * 10, arrived_tail=3)
    still_pushing[-1] = still_pushing[-1].__class__(**{**still_pushing[-1].__dict__, "left": 50.0})
    assert not check_sequencing(still_pushing, n_legs=1)[0]


def test_heading_and_speed():
    assert check_heading(run([0.0] * 100, heading_err=2.0))[0]
    assert not check_heading(run([0.0] * 100, heading_err=4.0))[0]
    assert check_speed(run([0.0] * 100, speed=2.15))[0]
    assert not check_speed(run([0.0] * 100, speed=1.7))[0]


def test_thrust_limits():
    assert check_thrust_limits(run([0.0] * 5, thrust=(2354.0, -1000.0)))[0]
    assert not check_thrust_limits(run([0.0] * 5, thrust=(2400.0, 0.0)))[0]
