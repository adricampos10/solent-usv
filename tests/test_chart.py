"""Chart model (R3.1, and the clearance measure of R3.2)."""
import gzip
import math
import random
from array import array
from pathlib import Path

import pytest

from gnc.chart import (
    NO_DATA, SOLENT_ORIGIN, Bathymetry, ChartGrid, GridSpec, LocalFrame,
    ecef_to_geodetic, geodetic_to_ecef, load_emodnet,
)

DATA = Path(__file__).resolve().parents[1] / "data" / "emodnet_solent_dtm2024.csv.gz"


# ----- geodesy -----
def test_ecef_round_trip():
    for lat, lon in [(50.77, -1.10), (0.0, 0.0), (-33.8, 151.2), (89.0, 45.0)]:
        back = ecef_to_geodetic(*geodetic_to_ecef(lat, lon, 12.0))
        assert back[0] == pytest.approx(lat, abs=1e-9)
        assert back[1] == pytest.approx(lon, abs=1e-9)
        assert back[2] == pytest.approx(12.0, abs=1e-3)


def test_local_frame_scale_at_the_solent():
    frame = LocalFrame(*SOLENT_ORIGIN)
    assert frame.to_ned(*SOLENT_ORIGIN) == pytest.approx((0.0, 0.0), abs=1e-6)
    # One arc-minute of latitude at 50.77 N is 1854.06 m on WGS84 (meridian
    # radius of curvature, 6.374e6 m); one of longitude is 1175.74 m (prime
    # vertical radius, 6.391e6 m, times cos(lat)).
    north, east = frame.to_ned(SOLENT_ORIGIN[0] + 1 / 60, SOLENT_ORIGIN[1])
    assert north == pytest.approx(1854.06, abs=0.01)
    assert east == pytest.approx(0.0, abs=0.01)
    north, east = frame.to_ned(SOLENT_ORIGIN[0], SOLENT_ORIGIN[1] + 1 / 60)
    assert east == pytest.approx(1175.74, abs=0.01)
    assert north == pytest.approx(0.13, abs=0.01)   # the parallel curves away


def test_local_frame_round_trip_across_the_tile():
    frame = LocalFrame(*SOLENT_ORIGIN)
    for north, east in [(0, 0), (8000, -18000), (-3000, 4000), (5000, -9000)]:
        lat, lon = frame.to_geodetic(north, east)
        assert frame.to_ned(lat, lon) == pytest.approx((north, east), abs=0.001)


# ----- the source chart -----
def test_bathymetry_cell_lookup():
    chart = Bathymetry(50.0, -1.0, 0.1, 0.2, [[1.0, 2.0], [3.0, 4.0]])
    assert chart.cell_at(50.0, -1.0) == (0, 0)
    assert chart.cell_at(50.049, -0.901) == (0, 0)
    assert chart.cell_at(50.051, -0.899) == (1, 1)
    assert chart.depth_at(50.1, -0.8) == 4.0
    assert chart.cell_at(49.9, -1.0) is None
    assert math.isnan(chart.depth_at(49.9, -1.0))


def test_load_uses_the_shallowest_sounding_and_drops_interpolated_cells(tmp_path):
    path = tmp_path / "tile.csv.gz"
    with gzip.open(path, "wt", encoding="utf-8") as handle:
        handle.write("latitude,longitude,elevation,elevation_max,interpolation_flag\n")
        handle.write("50.0,-1.0,-10.0,-2.5,NaN\n")   # mean 10 m, shallowest 2.5 m
        handle.write("50.0,-0.9,-8.0,-7.0,1\n")      # interpolated: no soundings
        handle.write("50.1,-1.0,NaN,NaN,NaN\n")      # land
        handle.write("50.1,-0.9,-20.0,-19.0,0\n")
    chart = load_emodnet(path)
    assert (chart.rows, chart.cols) == (2, 2)
    assert chart.depth_at(50.0, -1.0) == 2.5
    assert math.isnan(chart.depth_at(50.0, -0.9))
    assert math.isnan(chart.depth_at(50.1, -1.0))
    assert chart.depth_at(50.1, -0.9) == 19.0


# ----- the planning grid -----
def make_grid(depths, cell=10.0, min_depth=1.5):
    """A grid straight from a list of rows (row 0 = south), origin at (0, 0)."""
    rows, cols = len(depths), len(depths[0])
    depth = array("d", [d for row in depths for d in row])
    return ChartGrid(GridSpec(0.0, 0.0, cell, rows, cols), depth, min_depth)


def test_forbidden_cells_follow_r3_1():
    grid = make_grid([[NO_DATA, 1.49, 1.5, 30.0]])
    assert [grid.is_forbidden(0, c) for c in range(4)] == [True, True, False, False]
    # Outside the grid counts as forbidden.
    assert grid.is_forbidden(-1, 2) and grid.is_forbidden(0, 4)


def test_resampling_onto_square_cells():
    # A 2x2 chart of 0.01 degree cells around the origin; the grid takes the
    # depth of the chart cell each of its cell centres falls in.
    lat0, lon0 = SOLENT_ORIGIN
    chart = Bathymetry(lat0 - 0.005, lon0 - 0.005, 0.01, 0.01,
                       [[5.0, 1.0], [NO_DATA, 9.0]])
    frame = LocalFrame(lat0, lon0)
    grid = ChartGrid.from_bathymetry(chart, frame, draft=0.5, margin=1.0, cell=50.0)
    for r in range(grid.spec.rows):
        for c in range(grid.spec.cols):
            lat, lon = frame.to_geodetic(*grid.centre(r, c))
            expected = chart.depth_at(lat, lon)
            got = grid.depth_of(r, c)
            assert (math.isnan(got) and math.isnan(expected)) or got == expected
    # South-west deep, south-east too shallow, north-west land, north-east deep.
    n, e = 400.0, 300.0
    assert not grid.is_forbidden(*grid.index(-n, -e))
    assert grid.is_forbidden(*grid.index(-n, e))
    assert grid.is_forbidden(*grid.index(n, -e))
    assert not grid.is_forbidden(*grid.index(n, e))


def test_distance_is_to_the_nearest_edge_of_a_forbidden_cell():
    # One shallow cell, (5, 5), covering north 50-60 and east 50-60.
    depths = [[30.0] * 11 for _ in range(11)]
    depths[5][5] = 0.5
    grid = make_grid(depths)
    assert grid.distance_to_forbidden(55.0, 30.0, 40.0) == pytest.approx(20.0)
    assert grid.distance_to_forbidden(40.0, 40.0, 40.0) == pytest.approx(math.hypot(10, 10))
    assert grid.distance_to_forbidden(55.0, 55.0, 40.0) == 0.0
    # Searched only up to the limit; the grid edge (outside) also counts.
    assert grid.distance_to_forbidden(55.0, 15.0, 30.0) == pytest.approx(15.0)
    assert grid.distance_to_forbidden(55.0, 25.0, 20.0) == pytest.approx(20.0)


def test_clear_cells_match_a_brute_force_search():
    rng = random.Random(3)
    depths = [[30.0 if rng.random() > 0.08 else 0.0 for _ in range(40)]
              for _ in range(30)]
    grid = make_grid(depths)
    clearance = 27.0
    clear = grid.clear_cells(clearance)
    s = grid.spec
    for r in range(s.rows):
        for c in range(s.cols):
            north, east = grid.centre(r, c)
            brute = grid.distance_to_forbidden(north, east, clearance + 50) >= clearance
            assert bool(clear[r * s.cols + c]) == brute, (r, c)


# ----- the real chart (R3.1) -----
@pytest.fixture(scope="module")
def solent():
    chart = load_emodnet(DATA)
    frame = LocalFrame(*SOLENT_ORIGIN)
    grid = ChartGrid.from_bathymetry(chart, frame, draft=0.5, margin=1.0, cell=25.0)
    return chart, frame, grid


def test_emodnet_tile_shape(solent):
    chart, _, grid = solent
    assert chart.dlat * 60 == pytest.approx(1 / 16, rel=1e-4)
    assert chart.dlon * 60 == pytest.approx(1 / 16, rel=1e-4)
    # About 22 km east-west and 11 km north-south in 25 m cells.
    assert grid.spec.cols > 850 and grid.spec.rows > 400


@pytest.mark.parametrize("name, lat, lon, forbidden", [
    ("Bramble Bank, dries at low water springs", 50.7911, -1.2901, True),
    ("Isle of Wight, inland of Cowes", 50.7500, -1.2800, True),
    ("Southsea, on land", 50.7850, -1.0850, True),
    ("Off Cowes, in the fairway", 50.7750, -1.2950, False),
    ("Mid-Solent, off Gilkicker", 50.7700, -1.1700, False),
])
def test_known_places_fall_in_the_right_cells(solent, name, lat, lon, forbidden):
    chart, frame, grid = solent
    cell = grid.index(*frame.to_ned(lat, lon))
    assert cell is not None, name
    assert grid.is_forbidden(*cell) == forbidden, name
    # Within half a chart cell: the chart cell under the planning cell's
    # centre is the chart cell of the point, or its neighbour.
    lat_c, lon_c = frame.to_geodetic(*grid.centre(*cell))
    i, j = chart.cell_at(lat, lon)
    ic, jc = chart.cell_at(lat_c, lon_c)
    assert abs(i - ic) <= 1 and abs(j - jc) <= 1, name
