"""Pure-Python checks for the milestone 2 scenarios (no ROS imports).

Each check takes the samples a scenario run recorded, one per control step, and
decides whether a requirement in docs/sysml/verification.sysml is met. The
thresholds default to the requirement's numbers; a scenario file only says
which checks apply and on which legs.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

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


CHECKS = {
    "R2.2": check_track_following,
    "R2.3": check_convergence,
    "R2.4": check_sequencing,
    "R2.5": check_heading,
    "R2.6": check_speed,
    "R2.7": check_thrust_limits,
}
