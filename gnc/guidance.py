"""Guidance: from the boat's position and the route to a desired heading and speed.

Two steps, as in the README ("The physics behind the navigation"):
1. Integral line-of-sight (ILOS) guidance sets the desired course over ground
   chi_d, bringing the boat back onto the track.
2. The course to steer (feedforward) turns chi_d into a desired heading psi_d,
   allowing for the predicted current.
RouteFollower strings the legs of a route together (requirement R2.4).

All positions NED in metres; all angles nautical, in radians.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

from gnc.angles import bearing, wrap_2pi


@dataclass(frozen=True)
class TrackPosition:
    """Where the boat is relative to a leg from A to B."""
    along: float   # distance along the leg from A, m (negative before A)
    cross: float   # cross-track error e, m, positive to starboard of the track
    length: float  # length of the leg, m
    angle: float   # track angle chi_p, rad


def track_position(a: tuple[float, float], b: tuple[float, float],
                   p: tuple[float, float]) -> TrackPosition:
    """Along-track distance and cross-track error of point p on the leg a -> b.

    For a leg heading east, a boat south of it is to starboard: e > 0.
    """
    chi_p = bearing(a[0], a[1], b[0], b[1])
    dn, de = p[0] - a[0], p[1] - a[1]
    along = dn * math.cos(chi_p) + de * math.sin(chi_p)
    cross = -dn * math.sin(chi_p) + de * math.cos(chi_p)
    return TrackPosition(along, cross, math.hypot(b[0] - a[0], b[1] - a[1]), chi_p)


@dataclass
class IntegralLos:
    """Integral line-of-sight guidance (Børhaug, Pavlov and Pettersen, 2008), in
    the form of Caharija et al. (2016) that scales the integral rate by the
    speed U:

        chi_d = chi_p - atan((e + kappa * y_int) / delta)
        dy_int/dt = U * delta * e / (delta^2 + (e + kappa * y_int)^2)

    With U in the rate, y_int is in metres and kappa has no units, so a gain
    tuned at one speed still means the same at another. The integral grows
    slowly when the boat is far from the track, so it winds up much less after
    a big error than a plain integral of e would. With kappa = 0 it is plain LOS.
    """
    delta: float          # look-ahead distance, m
    kappa: float = 0.0    # integral gain, dimensionless
    y_int: float = 0.0    # integral state, m

    def reset(self) -> None:
        self.y_int = 0.0

    def course(self, track: TrackPosition, dt: float, speed: float) -> float:
        """Desired course over ground for this step, and integrate.

        speed is the boat's speed U in m/s; it only scales the integral rate."""
        e = track.cross
        e_eff = e + self.kappa * self.y_int
        chi_d = track.angle - math.atan(e_eff / self.delta)
        self.y_int += dt * speed * self.delta * e / (self.delta ** 2 + e_eff ** 2)
        return wrap_2pi(chi_d)


@dataclass(frozen=True)
class CourseToSteer:
    """Desired heading for a desired course, allowing for the predicted current."""
    heading: float       # psi_d, rad
    beta: float          # angle into the current, rad (positive: heading to port of the course)
    cross_current: float  # current across the course, m/s, positive pushing to starboard
    feasible: bool       # False when the cross current is at least as fast as the boat


def course_to_steer(chi_d: float, current_north: float, current_east: float,
                    speed_through_water: float) -> CourseToSteer:
    """psi_d = chi_d - asin(v_perp / U), the tidal vector triangle.

    v_perp is the current across the desired course chi_d (not across the
    track), so the boat makes good exactly chi_d. If |v_perp| >= U no heading
    can hold the course: the angle saturates at 90° into the current and
    `feasible` is False, so the caller can flag it.
    """
    v_perp = -current_north * math.sin(chi_d) + current_east * math.cos(chi_d)
    u = max(speed_through_water, 1e-6)
    ratio = v_perp / u
    feasible = abs(ratio) < 1.0
    beta = math.asin(max(-1.0, min(1.0, ratio)))
    return CourseToSteer(wrap_2pi(chi_d - beta), beta, v_perp, feasible)


@dataclass(frozen=True)
class GuidanceOutput:
    heading: float          # desired heading psi_d, rad
    course: float           # desired course over ground chi_d, rad
    speed: float            # desired speed, m/s
    leg: int                # index of the current leg (from waypoint leg to leg + 1)
    track: TrackPosition    # where the boat is on that leg
    arrived: bool           # True once the last waypoint is reached: the caller
                            # then disables the controller, so thrust is zero
    feasible: bool          # False if the current is too strong for this course


@dataclass
class RouteFollower:
    """Follows a route leg by leg (state machine RouteFollowing in SysML).

    A leg ends when the boat enters the acceptance circle around its end
    waypoint, or passes the line through that waypoint perpendicular to the
    leg, so it never turns back for a waypoint it has already passed. The ILOS
    integral is reset at each new leg. After the last waypoint `arrived`
    is True and the caller disables the controller, so thrust is zero (R2.4).
    """
    waypoints: list[tuple[float, float]]
    speed: float                      # cruise speed setpoint, m/s
    delta: float                      # LOS look-ahead, m
    kappa: float = 0.0                # ILOS integral gain
    acceptance_radius: float = 10.0   # m
    leg: int = 0
    arrived: bool = False
    los: IntegralLos = field(init=False)

    def __post_init__(self) -> None:
        if len(self.waypoints) < 2:
            raise ValueError("a route needs at least two waypoints")
        self.los = IntegralLos(self.delta, self.kappa)

    def _leg_done(self, p: tuple[float, float], track: TrackPosition) -> bool:
        end = self.waypoints[self.leg + 1]
        close = math.hypot(p[0] - end[0], p[1] - end[1]) <= self.acceptance_radius
        return close or track.along >= track.length

    def update(self, p: tuple[float, float], dt: float, current_north: float = 0.0,
               current_east: float = 0.0, speed_through_water: float | None = None) -> GuidanceOutput:
        """One guidance step at position p (NED), with the predicted current."""
        a, b = self.waypoints[self.leg], self.waypoints[self.leg + 1]
        track = track_position(a, b, p)
        while not self.arrived and self._leg_done(p, track):
            if self.leg + 2 < len(self.waypoints):
                self.leg += 1
                self.los.reset()
                a, b = self.waypoints[self.leg], self.waypoints[self.leg + 1]
                track = track_position(a, b, p)
            else:
                self.arrived = True
        u = self.speed if speed_through_water is None else speed_through_water
        chi_d = self.los.course(track, 0.0 if self.arrived else dt, u)
        cts = course_to_steer(chi_d, current_north, current_east, u)
        return GuidanceOutput(
            heading=cts.heading, course=chi_d,
            speed=0.0 if self.arrived else self.speed,
            leg=self.leg, track=track, arrived=self.arrived, feasible=cts.feasible)
