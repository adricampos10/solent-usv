import math
from array import array

from gnc.chart import ChartGrid, GridSpec
from route_metrics import (
    Sample, check_convergence, check_heading, check_no_route, check_planned_route,
    check_sequencing, check_speed, check_thrust_limits, check_track_following,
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


# ----- milestone 3 -----
def deep_water_with_a_shoal(shoal_north):
    """1 km square of deep water, 25 m cells, from (-500, -100), with one shallow
    cell whose south edge is at shoal_north."""
    rows, cols = 40, 40
    depth = array("d", [20.0] * (rows * cols))
    r = int((shoal_north + 500.0) // 25.0)
    depth[r * cols + 10] = 0.5
    return ChartGrid(GridSpec(-500.0, -100.0, 25.0, rows, cols), depth, 1.5)


def test_planned_route_passes():
    samples = run([0.3 * math.sin(i / 5) for i in range(150)], arrived_tail=5)
    ok, msg = check_planned_route(samples, grid=deep_water_with_a_shoal(300.0))
    assert ok, msg
    assert "stopped" in msg


def test_planned_route_fails_too_close_to_shoal():
    # The track runs along north = 0; the shoal's edge is 50 m away.
    samples = run([0.0] * 150, arrived_tail=5)
    ok, msg = check_planned_route(samples, grid=deep_water_with_a_shoal(50.0))
    assert not ok and "50.0 m from forbidden water" in msg


def test_planned_route_fails_without_arrival_or_far_from_the_goal():
    samples = run([0.0] * 150)
    ok, msg = check_planned_route(samples, grid=deep_water_with_a_shoal(300.0))
    assert not ok and "never arrived" in msg
    short = run([0.0] * 140, arrived_tail=5)       # stops 20 m short of the 300 m leg
    ok, msg = check_planned_route(short, grid=deep_water_with_a_shoal(300.0))
    assert not ok and "stopped 22.0 m" in msg


def test_planned_route_skips_short_legs():
    samples = run([0.0] * 150, arrived_tail=5)
    ok, msg = check_planned_route(samples, min_leg=400.0, grid=deep_water_with_a_shoal(300.0))
    assert not ok and "no leg of 400 m" in msg


def test_no_route():
    idle = run([0.0] * 30, step=0.02, thrust=(0.0, 0.0))     # drifts 0.6 m
    ok, msg = check_no_route(idle, planned=False)
    assert ok, msg
    ok, _ = check_no_route(idle, planned=True)
    assert not ok
    ok, _ = check_no_route(run([0.0] * 30, step=0.02, thrust=(5.0, 0.0)), planned=False)
    assert not ok
