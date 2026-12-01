import math

import pytest

from gnc.guidance import (
    IntegralLos, RouteFollower, course_to_steer, track_position,
)

d = math.radians


def test_track_position_eastbound_leg():
    # Leg A(0,0) -> B(0,100): heading east. A boat 10 m south is to starboard.
    t = track_position((0, 0), (0, 100), (-10, 30))
    assert t.angle == pytest.approx(d(90))
    assert t.along == pytest.approx(30)
    assert t.cross == pytest.approx(10)
    assert t.length == pytest.approx(100)


def test_los_angle_is_arctan_e_over_delta():
    # README worked example: 10 m to starboard, Δ = 40 m -> 14.0° back towards the line
    los = IntegralLos(delta=40)
    chi_d = los.course(track_position((0, 0), (0, 100), (-10, 0)), dt=0.1, speed=2.0)
    assert math.degrees(chi_d) == pytest.approx(90 - 14.04, abs=0.01)


def test_los_never_turns_back():
    los = IntegralLos(delta=40)
    for off in (100, 1_000, 100_000):
        chi_d = los.course(track_position((0, 0), (0, 100), (-off, 0)), dt=0.0, speed=2.0)
        assert 0 < math.degrees(chi_d) < 90 + 1e-9  # always ahead, never past 90°


def test_ilos_integral_grows_with_a_steady_offset_and_resets():
    los = IntegralLos(delta=40, kappa=1.0)
    track = track_position((0, 0), (0, 100), (-5, 0))
    first = los.course(track, dt=1.0, speed=2.0)
    for _ in range(200):
        later = los.course(track, dt=1.0, speed=2.0)
    assert los.y_int > 0
    assert later < first          # it turns further towards the track as it learns
    los.reset()
    assert los.y_int == 0


def test_ilos_integral_rate_is_small_far_from_the_track():
    near, far = IntegralLos(delta=40, kappa=1.0), IntegralLos(delta=40, kappa=1.0)
    near.course(track_position((0, 0), (0, 100), (-5, 0)), dt=1.0, speed=2.0)
    far.course(track_position((0, 0), (0, 100), (-500, 0)), dt=1.0, speed=2.0)
    assert far.y_int < near.y_int  # Børhaug's rate shrinks with distance: built-in anti-windup


def test_ilos_integral_is_in_metres():
    # Rate U·Δ·e / (Δ² + e²): with y_int = 0, Δ = 40, e = 5 and U = 2 m/s, one
    # second adds 2·40·5 / (1600 + 25) = 0.246 m, and twice the speed twice that.
    slow, fast = IntegralLos(delta=40, kappa=1.0), IntegralLos(delta=40, kappa=1.0)
    track = track_position((0, 0), (0, 100), (-5, 0))
    slow.course(track, dt=1.0, speed=2.0)
    fast.course(track, dt=1.0, speed=4.0)
    assert slow.y_int == pytest.approx(400 / 1625)
    assert fast.y_int == pytest.approx(2 * slow.y_int)


def test_course_to_steer_readme_example():
    # Course 076.0°, 1 m/s stream setting south, U = 3 m/s -> heading 057.1°
    cts = course_to_steer(d(75.96), current_north=-1.0, current_east=0.0, speed_through_water=3.0)
    assert cts.cross_current == pytest.approx(0.970, abs=1e-3)
    assert math.degrees(cts.beta) == pytest.approx(18.87, abs=0.01)
    assert math.degrees(cts.heading) == pytest.approx(57.10, abs=0.01)
    assert cts.feasible


def test_course_to_steer_makes_good_the_course():
    # With that heading, the velocity over the ground points exactly along the course
    chi = d(75.96)
    cts = course_to_steer(chi, -1.0, 0.0, 3.0)
    vn = 3.0 * math.cos(cts.heading) - 1.0
    ve = 3.0 * math.sin(cts.heading)
    assert math.atan2(ve, vn) == pytest.approx(chi, abs=1e-9)


def test_course_to_steer_on_the_line_and_infeasible():
    on_line = course_to_steer(d(90), -1.0, 0.0, 3.0)
    assert math.degrees(on_line.heading) == pytest.approx(70.53, abs=0.01)
    too_strong = course_to_steer(d(90), -3.5, 0.0, 3.0)
    assert not too_strong.feasible
    assert math.degrees(too_strong.beta) == pytest.approx(90)


def test_no_current_means_heading_equals_course():
    cts = course_to_steer(d(123), 0.0, 0.0, 2.0)
    assert cts.heading == pytest.approx(d(123))


def route():
    # East 200 m, then north 200 m (a dog-leg)
    return RouteFollower(waypoints=[(0, 0), (0, 200), (200, 200)], speed=2.0, delta=20, kappa=0.5)


def test_route_switches_inside_acceptance_circle():
    r = route()
    assert r.update((0, 100), 0.1).leg == 0
    out = r.update((0, 195), 0.1)        # 5 m from the corner
    assert out.leg == 1
    assert out.track.angle == pytest.approx(d(0))   # now heading north


def test_route_switches_when_passing_the_perpendicular():
    r = route()
    out = r.update((-30, 210), 0.1)      # 30 m off, already past the corner: no turning back
    assert out.leg == 1


def test_route_resets_integral_on_new_leg():
    r = route()
    for _ in range(50):
        r.update((-5, 100), 1.0)
    assert r.los.y_int != 0
    r.update((0, 195), 1.0)
    assert r.leg == 1
    assert abs(r.los.y_int) < 1.0       # reset at the switch, then one small step


def test_route_arrives_and_stops():
    r = route()
    r.update((0, 199), 0.1)
    out = r.update((195, 200), 0.1)
    assert out.arrived
    assert out.speed == 0.0
    assert r.update((300, 300), 0.1).arrived   # stays arrived


def test_route_needs_two_waypoints():
    with pytest.raises(ValueError):
        RouteFollower(waypoints=[(0, 0)], speed=1, delta=20)
