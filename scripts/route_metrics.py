"""Pure-Python checks for the milestone 2 and 3 scenarios (no ROS imports).

Each check takes the samples a scenario run recorded, one per control step, and
decides whether a requirement in docs/sysml/verification.sysml is met. The
thresholds default to the requirement's numbers; a scenario file only says
which checks apply and on which legs.
"""
from __future__ import annotations

import math
import os
from dataclasses import dataclass
from functools import lru_cache

from gnc.allocation import MAX_THRUST, MIN_THRUST


@dataclass(frozen=True)
class Sample:
    t: float               # s
    north: float           # m
    east: float
    heading: float         # rad, nautical
    heading_d: float
    speed: float           # m/s over the ground
    speed_d: float
    leg: int
    along: float           # m along the current leg
    cross: float           # cross-track error, m, positive to starboard
    leg_length: float      # m
    left: float            # thrust, N
    right: float
    arrived: bool


Result = tuple[bool, str]


def _wrap(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def settled(samples: list[Sample], leg: int, settle_m: float = 60.0) -> list[Sample]:
    """Samples on a leg once the boat has run settle_m along it, before arrival."""
    return [s for s in samples if s.leg == leg and s.along >= settle_m and not s.arrived]


def check_track_following(samples: list[Sample], leg: int = 0, settle_m: float = 60.0,
                          max_rms: float = 2.0, max_error: float = 4.0) -> Result:
    """R2.2: cross-track error below max_rms RMS and max_error at most."""
    s = settled(samples, leg, settle_m)
    if not s:
        return False, f"no samples on leg {leg} past {settle_m:.0f} m"
    rms = math.sqrt(sum(x.cross ** 2 for x in s) / len(s))
    worst = max(abs(x.cross) for x in s)
    ok = rms < max_rms and worst < max_error
    return ok, f"RMS {rms:.2f} m (< {max_rms}), max {worst:.2f} m (< {max_error})"


def check_convergence(samples: list[Sample], leg: int = 0, threshold: float = 2.0,
                      within: float = 150.0, max_overshoot: float = 2.0) -> Result:
    """R2.3: from an offset start, |e| < threshold within `within` metres run
    along the leg, overshooting to the other side by no more than max_overshoot."""
    s = [x for x in samples if x.leg == leg and not x.arrived]
    if not s:
        return False, f"no samples on leg {leg}"
    side = 1.0 if s[0].cross >= 0 else -1.0
    start = s[0].along
    reached = next((x.along - start for x in s if abs(x.cross) < threshold), None)
    overshoot = max(0.0, max(-side * x.cross for x in s))
    if reached is None:
        return False, f"never within {threshold} m (start {s[0].cross:+.1f} m)"
    ok = reached <= within and overshoot <= max_overshoot
    return ok, (f"start {s[0].cross:+.1f} m, within {threshold} m after {reached:.0f} m "
                f"(<= {within:.0f}), overshoot {overshoot:.2f} m (<= {max_overshoot})")


def check_sequencing(samples: list[Sample], n_legs: int) -> Result:
    """R2.4: legs in order, every leg visited, arrival at the end with zero thrust."""
    legs = [x.leg for x in samples]
    in_order = all(b - a in (0, 1) for a, b in zip(legs, legs[1:]))
    visited = sorted(set(legs)) == list(range(n_legs))
    after = [x for x in samples if x.arrived]
    stopped = bool(after) and all(x.left == 0.0 and x.right == 0.0 for x in after)
    ok = in_order and visited and stopped
    return ok, (f"legs {sorted(set(legs))} of {n_legs}, in order: {in_order}, "
                f"arrived with zero thrust: {stopped}")


def check_heading(samples: list[Sample], leg: int = 0, settle_m: float = 60.0,
                  tolerance_deg: float = 3.0) -> Result:
    """R2.5: once settled, heading within tolerance of the desired heading."""
    s = settled(samples, leg, settle_m)
    if not s:
        return False, f"no samples on leg {leg} past {settle_m:.0f} m"
    worst = max(abs(math.degrees(_wrap(x.heading_d - x.heading))) for x in s)
    return worst <= tolerance_deg, f"max heading error {worst:.2f}° (<= {tolerance_deg}°)"


def check_speed(samples: list[Sample], leg: int = 0, settle_m: float = 60.0,
                tolerance: float = 0.2) -> Result:
    """R2.6: once settled, speed over the ground within tolerance of the setpoint."""
    s = settled(samples, leg, settle_m)
    if not s:
        return False, f"no samples on leg {leg} past {settle_m:.0f} m"
    worst = max(abs(x.speed - x.speed_d) for x in s)
    mean = sum(x.speed for x in s) / len(s)
    return worst <= tolerance, (f"max speed error {worst:.2f} m/s (<= {tolerance}), "
                                f"mean {mean:.2f} m/s")


def check_thrust_limits(samples: list[Sample]) -> Result:
    """R2.7: every thruster command between MIN_THRUST and MAX_THRUST."""
    lo = min(min(x.left, x.right) for x in samples)
    hi = max(max(x.left, x.right) for x in samples)
    ok = lo >= MIN_THRUST - 1e-6 and hi <= MAX_THRUST + 1e-6
    return ok, f"thrust {lo:.0f} to {hi:.0f} N (limits {MIN_THRUST:.0f} to {MAX_THRUST:.0f})"


# ---------- Milestone 3: routes from the planner ----------

DEFAULT_CHART = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                             "data", "emodnet_solent_dtm2024.csv.gz")


@lru_cache(maxsize=4)
def chart_grid(path: str = DEFAULT_CHART, draft: float = 0.5, margin: float = 1.0,
               cell: float = 25.0):
    """The planning grid the planner node builds, for checking the real track."""
    from gnc.chart import SOLENT_ORIGIN, ChartGrid, LocalFrame, load_emodnet
    return ChartGrid.from_bathymetry(load_emodnet(path), LocalFrame(*SOLENT_ORIGIN),
                                     draft=draft, margin=margin, cell=cell)


def check_planned_route(samples: list[Sample], min_leg: float = 300.0,
                        settle_m: float = 60.0, max_rms: float = 2.0, max_error: float = 4.0,
                        min_clearance: float = 100.0, arrival_radius: float = 10.0,
                        chart: str = DEFAULT_CHART, grid=None) -> Result:
    """R3.7: on a route from the planner, R2.2 on every leg of at least min_leg,
    the track made good at least min_clearance from forbidden water, and a stop
    within arrival_radius of the destination. `grid` replaces the chart in tests."""
    notes, ok = [], True

    legs = sorted({x.leg for x in samples if x.leg_length >= min_leg})
    if not legs:
        return False, f"no leg of {min_leg:.0f} m or more"
    for leg in legs:
        leg_ok, detail = check_track_following(samples, leg, settle_m, max_rms, max_error)
        ok &= leg_ok
        notes.append(f"leg {leg}: {detail}")

    grid = grid or chart_grid(chart)
    limit = min_clearance + 100.0
    clearance = min(grid.distance_to_forbidden(x.north, x.east, limit) for x in samples)
    ok &= clearance >= min_clearance
    notes.append(f"track {clearance:.1f} m from forbidden water (>= {min_clearance:.0f})")

    stop = next((x for x in samples if x.arrived), None)
    if stop is None:
        ok = False
        notes.append("never arrived")
    else:
        # At the last waypoint: what is left of the last leg, and the offset from it.
        miss = math.hypot(stop.leg_length - stop.along, stop.cross)
        ok &= miss <= arrival_radius
        notes.append(f"stopped {miss:.1f} m from the destination (<= {arrival_radius:.0f})")
    return ok, "; ".join(notes)


def check_no_route(samples: list[Sample], planned: bool, max_drift: float = 2.0) -> Result:
    """R3.6: with no route, the planner says so and the boat does not start:
    thrust stays zero and it drifts no more than max_drift (swell only)."""
    if planned:
        return False, "the planner returned a route"
    if not samples:
        return False, "no samples while waiting"
    thrust = max(max(abs(x.left), abs(x.right)) for x in samples)
    first = samples[0]
    drift = max(math.hypot(x.north - first.north, x.east - first.east) for x in samples)
    ok = thrust == 0.0 and drift <= max_drift
    span = samples[-1].t - first.t
    return ok, (f"no route; over {span:.0f} s thrust {thrust:.0f} N (= 0), "
                f"drift {drift:.2f} m (<= {max_drift})")


CHECKS = {
    "R2.2": check_track_following,
    "R2.3": check_convergence,
    "R2.4": check_sequencing,
    "R2.5": check_heading,
    "R2.6": check_speed,
    "R2.7": check_thrust_limits,
    "R3.6": check_no_route,
    "R3.7": check_planned_route,
}
