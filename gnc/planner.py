"""Route planner of milestone 3: A* on the chart grid, then waypoints.

Requirements R3.2-R3.6 in docs/sysml/verification.sysml.

1. Which cells the search may use. R3.2 asks for every point of the route,
   not only the cell centres, to be at least `clearance` from forbidden
   water. A point on the step between two neighbouring centres (even a
   diagonal one) is never more than cell/sqrt(2) from one of them, so if
   every centre on the path is at least clearance + cell/sqrt(2) from
   forbidden water, the whole grid path meets R3.2. The search therefore
   uses only those cells. It is a little conservative: a gap that only just
   meets R3.2 may be closed.

2. A* on that grid. Eight neighbours, step cost equal to its length (cell or
   cell*sqrt(2)), and the octile distance as heuristic: the length of the
   shortest 8-connected path with no obstacles. It never overestimates
   (admissible), and it changes by no more than the cost of each step
   (consistent), so A* returns a path of the same cost as Dijkstra's
   (R3.3) while expanding far fewer cells.

3. Simplification (R3.4). The grid path zigzags in 45-degree steps. From the
   start, I go along the path as far as a straight leg stays clear, put a
   waypoint there, and start again from it. Then I drop any waypoint that
   turns by less than `min_turn` if the merged leg is still clear. Every leg
   is checked at points no more than half a cell apart. A straight leg
   between two points of the path is never longer than the path between
   them, so the route is never longer than the grid path.

Positions are (north, east) in metres in the world frame, as in gnc.chart.
"""
from __future__ import annotations

import heapq
import math
from dataclasses import dataclass, field

SQRT2 = math.sqrt(2.0)
NEIGHBOURS = [(-1, -1, SQRT2), (-1, 0, 1.0), (-1, 1, SQRT2), (0, -1, 1.0),
              (0, 1, 1.0), (1, -1, SQRT2), (1, 0, 1.0), (1, 1, SQRT2)]


def octile(r1, c1, r2, c2):
    """Length, in cells, of the shortest 8-connected path with no obstacles."""
    dr, dc = abs(r1 - r2), abs(c1 - c2)
    return (dr + dc) + (SQRT2 - 2.0) * min(dr, dc)


def grid_search(passable, rows, cols, start, goal, heuristic=True):
    """Shortest 8-connected path between two cells, or None.

    passable: bytearray, row-major, 1 where the search may go.
    heuristic: True for A* with the octile distance; False for Dijkstra.
    Returns (cells from start to goal, cost in cells, cells expanded).
    """
    if not (passable[start[0] * cols + start[1]] and passable[goal[0] * cols + goal[1]]):
        return None
    gr, gc = goal
    start_i, goal_i = start[0] * cols + start[1], gr * cols + gc
    cost = {start_i: 0.0}
    parent = {start_i: -1}
    closed = bytearray(rows * cols)
    h0 = octile(start[0], start[1], gr, gc) if heuristic else 0.0
    # Ties on f are broken by the larger g, which goes deeper first.
    heap = [(h0, 0.0, start_i)]
    expanded = 0
    while heap:
        _, neg_g, i = heapq.heappop(heap)
        if closed[i]:
            continue
        closed[i] = 1
        expanded += 1
        if i == goal_i:
            break
        g = cost[i]
        r, c = divmod(i, cols)
        for dr, dc, step in NEIGHBOURS:
            rr, cc = r + dr, c + dc
            if not (0 <= rr < rows and 0 <= cc < cols):
                continue
            j = rr * cols + cc
            if closed[j] or not passable[j]:
                continue
            new = g + step
            if new < cost.get(j, math.inf):
                cost[j] = new
                parent[j] = i
                h = octile(rr, cc, gr, gc) if heuristic else 0.0
                heapq.heappush(heap, (new + h, -new, j))
    else:
        return None
    path = []
    i = goal_i
    while i != -1:
        path.append(divmod(i, cols))
        i = parent[i]
    path.reverse()
    return path, cost[goal_i], expanded


def path_length(points):
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))


def turn_angle(a, b, c):
    """Change of direction at b, in degrees, going a -> b -> c."""
    h1 = math.atan2(b[1] - a[1], b[0] - a[0])
    h2 = math.atan2(c[1] - b[1], c[0] - b[0])
    d = (h2 - h1 + math.pi) % (2 * math.pi) - math.pi
    return abs(math.degrees(d))


@dataclass
class PlanResult:
    """The answer of the planner: a route, or why there is none (R3.6)."""
    ok: bool
    reason: str = ""
    waypoints: list = field(default_factory=list)   # (north, east), start to goal
    grid_path: list = field(default_factory=list)   # start, cell centres, goal
    grid_cost: float = 0.0                          # A* cost, m
    expanded: int = 0                               # cells A* expanded

    @property
    def length(self):
        return path_length(self.waypoints)


class RoutePlanner:
    """Plans routes on one chart grid; build once, plan many times."""

    def __init__(self, grid, clearance=120.0, min_turn=5.0):
        self.grid = grid
        self.clearance = clearance
        self.min_turn = min_turn
        s = grid.spec
        self.check_spacing = s.cell / 2
        # Cells the search may use (point 1 of the module docstring).
        self.passable = grid.clear_cells(clearance + s.cell / SQRT2)
        # Cells where every point is clear for sure: a fast path for the leg
        # checks, before the exact distance.
        self._surely_clear = self.passable

    # ----- R3.2 checks -----
    def point_clear(self, p):
        cell = self.grid.index(*p)
        if cell is not None and self._surely_clear[cell[0] * self.grid.spec.cols + cell[1]]:
            return True
        return self.grid.distance_to_forbidden(p[0], p[1], self.clearance) >= self.clearance

    def leg_clear(self, a, b):
        """Every point of the straight leg a-b checked at most half a cell apart."""
        n = max(1, math.ceil(math.dist(a, b) / self.check_spacing))
        for k in range(n + 1):
            t = k / n
            if not self.point_clear((a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)):
                return False
        return True

    # ----- planning -----
    def plan(self, start, goal):
        grid, s = self.grid, self.grid.spec
        for name, p in (("start", start), ("destination", goal)):
            cell = grid.index(*p)
            if cell is None:
                return PlanResult(False, f"{name} is outside the chart")
            if grid.is_forbidden(*cell):
                return PlanResult(False, f"{name} is in forbidden water")
            if not self.passable[cell[0] * s.cols + cell[1]]:
                return PlanResult(False, f"{name} is within the clearance of forbidden water")

        found = grid_search(self.passable, s.rows, s.cols,
                            grid.index(*start), grid.index(*goal))
        if found is None:
            return PlanResult(False, "no route keeps the clearance from forbidden water")
        cells, cost, expanded = found
        # The start and goal points replace the centres of their own cells:
        # both lie within cell/sqrt(2) of those centres, so the legs to them
        # stay clear.
        points = [tuple(start)] + [grid.centre(r, c) for r, c in cells[1:-1]] + [tuple(goal)]
        waypoints = self.simplify(points)
        return PlanResult(True, waypoints=waypoints, grid_path=points,
                          grid_cost=cost * s.cell, expanded=expanded)

    def simplify(self, points):
        # Greedy line of sight: from each waypoint, the farthest point of the
        # path that a clear straight leg reaches. Searched by doubling, then
        # halving, so long open legs cost a few checks instead of hundreds.
        route = [points[0]]
        i, last = 0, len(points) - 1
        while i < last:
            step, best = 1, i + 1
            while best + step <= last and self.leg_clear(points[i], points[best + step]):
                best += step
                step *= 2
            while step > 1:
                step //= 2
                if best + step <= last and self.leg_clear(points[i], points[best + step]):
                    best += step
            route.append(points[best])
            i = best

        # Drop waypoints that barely turn, when the merged leg stays clear.
        changed = True
        while changed and len(route) > 2:
            changed = False
            for k in range(1, len(route) - 1):
                if (turn_angle(route[k - 1], route[k], route[k + 1]) < self.min_turn
                        and self.leg_clear(route[k - 1], route[k + 1])):
                    del route[k]
                    changed = True
                    break
        return route
