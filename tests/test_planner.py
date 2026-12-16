"""Route planner (R3.2-R3.6)."""
import math
import random
import time
from array import array
from pathlib import Path

import pytest

from gnc.chart import (
    SOLENT_ORIGIN, ChartGrid, GridSpec, LocalFrame, load_emodnet,
)
from gnc.planner import RoutePlanner, grid_search, octile, path_length, turn_angle

DATA = Path(__file__).resolve().parents[1] / "data" / "emodnet_solent_dtm2024.csv.gz"
CLEARANCE = 120.0


def make_grid(depths, cell=25.0, min_depth=1.5):
    rows, cols = len(depths), len(depths[0])
    depth = array("d", [d for row in depths for d in row])
    return ChartGrid(GridSpec(0.0, 0.0, cell, rows, cols), depth, min_depth)


def min_clearance(grid, waypoints, spacing=5.0):
    """Independent check of R3.2: the route sampled every 5 m, exact distance."""
    worst = math.inf
    for a, b in zip(waypoints, waypoints[1:]):
        n = max(1, math.ceil(math.dist(a, b) / spacing))
        for k in range(n + 1):
            t = k / n
            p = (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)
            worst = min(worst, grid.distance_to_forbidden(p[0], p[1], 1000.0))
    return worst


def check_route(planner, result, start, goal):
    """R3.2 and R3.4 on a planned route."""
    w = result.waypoints
    assert w[0] == tuple(start) and w[-1] == tuple(goal)
    assert min_clearance(planner.grid, w) >= CLEARANCE - 1e-6            # R3.2
    for a, b in zip(w, w[1:]):
        assert planner.leg_clear(a, b)                                    # R3.4
    for k in range(1, len(w) - 1):
        assert turn_angle(w[k - 1], w[k], w[k + 1]) >= planner.min_turn   # R3.4
    assert result.length <= path_length(result.grid_path) + 1e-6          # R3.4


# ----- A* (R3.3) -----
def test_octile_is_the_open_water_shortest_path():
    assert octile(0, 0, 0, 5) == 5
    assert octile(0, 0, 3, 3) == pytest.approx(3 * math.sqrt(2))
    assert octile(0, 0, 2, 5) == pytest.approx(3 + 2 * math.sqrt(2))
    open_water = bytearray([1]) * (20 * 20)
    _, cost, _ = grid_search(open_water, 20, 20, (1, 2), (13, 7))
    assert cost == pytest.approx(octile(1, 2, 13, 7))


@pytest.mark.parametrize("seed", range(8))
def test_a_star_cost_equals_dijkstra(seed):
    rng = random.Random(seed)
    rows, cols = 40, 60
    passable = bytearray(1 if rng.random() > 0.3 else 0 for _ in range(rows * cols))
    start, goal = (0, 0), (rows - 1, cols - 1)
    passable[0] = passable[-1] = 1
    a_star = grid_search(passable, rows, cols, start, goal)
    dijkstra = grid_search(passable, rows, cols, start, goal, heuristic=False)
    assert (a_star is None) == (dijkstra is None)
    if a_star:
        assert a_star[1] == pytest.approx(dijkstra[1], rel=1e-9)
        assert a_star[2] <= dijkstra[2]                 # never expands more
        path = a_star[0]
        assert path[0] == start and path[-1] == goal
        for (r1, c1), (r2, c2) in zip(path, path[1:]):
            assert max(abs(r1 - r2), abs(c1 - c2)) == 1
            assert passable[r2 * cols + c2]


# ----- simplification on a synthetic chart (R3.2, R3.4) -----
def test_route_goes_through_the_gap_in_a_wall():
    # 3 km by 3 km of deep water with a shallow wall across the middle and a
    # 400 m gap at its east end.
    n = 120
    depths = [[20.0] * n for _ in range(n)]
    for c in range(0, 96):
        for r in range(58, 62):
            depths[r][c] = 0.5
    grid = make_grid(depths)
    planner = RoutePlanner(grid, clearance=CLEARANCE)
    start, goal = (500.0, 500.0), (2500.0, 500.0)
    result = planner.plan(start, goal)
    assert result.ok, result.reason
    check_route(planner, result, start, goal)
    assert len(result.waypoints) >= 3
    # Through the gap: some waypoint east of the end of the wall.
    assert max(e for _, e in result.waypoints) > 96 * 25.0


def test_straight_leg_in_open_water():
    grid = make_grid([[20.0] * 80 for _ in range(80)])
    planner = RoutePlanner(grid)
    start, goal = (300.0, 300.0), (1700.0, 1600.0)
    result = planner.plan(start, goal)
    assert result.ok
    assert result.waypoints == [start, goal]


# ----- no route (R3.6) -----
@pytest.fixture
def lake():
    """Deep water, and a deep pond enclosed by a shallow ring."""
    depths = [[20.0] * 100 for _ in range(100)]
    for r in range(30, 70):
        for c in range(30, 70):
            ring = r in (30, 31, 68, 69) or c in (30, 31, 68, 69)
            depths[r][c] = 0.5 if ring else 20.0
    depths[90][90] = float("nan")       # a rock with no sounding: no data
    return RoutePlanner(make_grid(depths))


@pytest.mark.parametrize("goal, reason", [
    ((1250.0, 1250.0), "no route"),                 # inside the pond
    ((775.0, 1250.0), "forbidden water"),           # on the shallow ring
    ((2262.0, 2262.0), "forbidden water"),          # on the rock
    ((2262.0, 2400.0), "within the clearance"),     # 100 m from the rock
    ((5000.0, 100.0), "outside the chart"),
])
def test_no_route_is_reported(lake, goal, reason):
    result = lake.plan((300.0, 300.0), goal)
    assert not result.ok
    assert reason in result.reason
    assert result.waypoints == []


def test_start_in_forbidden_water_is_reported(lake):
    result = lake.plan((775.0, 1250.0), (300.0, 300.0))
    assert not result.ok and "start" in result.reason


# ----- the Solent (R3.2-R3.5) -----
SPITHEAD = (50.765, -1.100)
OFF_COWES = (50.775, -1.295)
SOUTHAMPTON_WATER = (50.8265, -1.3098)     # off Calshot, 16 m
BRAMBLE_BANK = (50.7911, -1.2901)          # dries at low water springs
RYDE_MIDDLE = (50.7745, -1.1320)           # 0.6 m


@pytest.fixture(scope="module")
def solent():
    frame = LocalFrame(*SOLENT_ORIGIN)
    grid = ChartGrid.from_bathymetry(load_emodnet(DATA), frame, draft=0.5, margin=1.0)
    return frame, RoutePlanner(grid, clearance=CLEARANCE)


def distance_to_cell(grid, waypoints, cell, spacing=5.0):
    worst = math.inf
    for a, b in zip(waypoints, waypoints[1:]):
        n = max(1, math.ceil(math.dist(a, b) / spacing))
        for k in range(n + 1):
            t = k / n
            p = (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)
            worst = min(worst, grid._box_distance(p[0], p[1], *cell))
    return worst


@pytest.mark.parametrize("destination", [OFF_COWES, SOUTHAMPTON_WATER])
def test_spithead_routes(solent, destination):
    frame, planner = solent
    start, goal = frame.to_ned(*SPITHEAD), frame.to_ned(*destination)
    began = time.perf_counter()
    result = planner.plan(start, goal)
    elapsed = time.perf_counter() - began
    assert result.ok, result.reason
    assert elapsed < 5.0                                                   # R3.5
    check_route(planner, result, start, goal)
    for shoal in (BRAMBLE_BANK, RYDE_MIDDLE):
        cell = planner.grid.index(*frame.to_ned(*shoal))
        assert planner.grid.is_forbidden(*cell)
        assert distance_to_cell(planner.grid, result.waypoints, cell) >= CLEARANCE


def test_solent_a_star_matches_dijkstra(solent):
    frame, planner = solent
    s = planner.grid.spec
    start = planner.grid.index(*frame.to_ned(*SPITHEAD))
    goal = planner.grid.index(*frame.to_ned(*SOUTHAMPTON_WATER))
    a_star = grid_search(planner.passable, s.rows, s.cols, start, goal)
    dijkstra = grid_search(planner.passable, s.rows, s.cols, start, goal, heuristic=False)
    assert a_star[1] == pytest.approx(dijkstra[1], rel=1e-9)               # R3.3
    assert a_star[2] < dijkstra[2] / 2


def test_destination_on_the_bramble_bank_has_no_route(solent):
    frame, planner = solent
    result = planner.plan(frame.to_ned(*SPITHEAD), frame.to_ned(*BRAMBLE_BANK))
    assert not result.ok and "forbidden water" in result.reason          # R3.6
