"""The chart model of milestone 3: from bathymetry to a planning grid.

Three steps (requirement R3.1 in docs/sysml/verification.sysml):

1. Geodesy. Latitude and longitude become metres north and east of the world
   origin the same way Gazebo does it: through Earth-centred, Earth-fixed
   (ECEF) coordinates on the WGS84 ellipsoid, then rotated into the local
   tangent plane at the origin. So a point on the chart and the same point in
   the simulation agree.

2. The source chart. EMODnet gives a regular latitude/longitude grid of cells
   of 1/16 arc-minute, which at 50.8 N is about 116 m north-south but only
   73 m east-west. For each cell I use the shallowest sounding, not the mean:
   a shoal smaller than the cell pulls the mean deeper and would hide it.
   Cells with no soundings of their own (filled in from their neighbours) are
   treated as having no data.

3. The planning grid. Square cells in metres (25 m by default), each taking
   the depth of the chart cell its centre falls in. A cell is forbidden when
   it is land, has no data, is outside the chart, or its depth is less than
   the draft plus the safety margin.

Clearance (R3.2) is measured from a point to the nearest edge of a forbidden
cell, so it does not depend on where the point sits inside its own cell.

Depths here are positive down, in metres below chart datum (about LAT).
"""
from __future__ import annotations

import csv
import gzip
import math
from array import array
from dataclasses import dataclass
from pathlib import Path

# ---------------------------------------------------------------------------
# Geodesy: WGS84, as Gazebo's spherical coordinates use it.
# ---------------------------------------------------------------------------
WGS84_A = 6378137.0                    # semi-major axis, m
WGS84_F = 1.0 / 298.257223563          # flattening
WGS84_E2 = WGS84_F * (2.0 - WGS84_F)   # first eccentricity squared
WGS84_B = WGS84_A * (1.0 - WGS84_F)    # semi-minor axis, m
WGS84_EP2 = WGS84_E2 / (1.0 - WGS84_E2)  # second eccentricity squared


def geodetic_to_ecef(lat_deg, lon_deg, height=0.0):
    lat, lon = math.radians(lat_deg), math.radians(lon_deg)
    sin_lat = math.sin(lat)
    # Radius of curvature in the prime vertical.
    n = WGS84_A / math.sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat)
    x = (n + height) * math.cos(lat) * math.cos(lon)
    y = (n + height) * math.cos(lat) * math.sin(lon)
    z = (n * (1.0 - WGS84_E2) + height) * sin_lat
    return x, y, z


def ecef_to_geodetic(x, y, z):
    """Bowring's method; below a millimetre for points near the surface."""
    lon = math.atan2(y, x)
    p = math.hypot(x, y)
    theta = math.atan2(z * WGS84_A, p * WGS84_B)
    st, ct = math.sin(theta), math.cos(theta)
    lat = math.atan2(z + WGS84_EP2 * WGS84_B * st ** 3,
                     p - WGS84_E2 * WGS84_A * ct ** 3)
    sin_lat = math.sin(lat)
    n = WGS84_A / math.sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat)
    height = p / math.cos(lat) - n
    return math.degrees(lat), math.degrees(lon), height


class LocalFrame:
    """North-east metres in the tangent plane at an origin on the ellipsoid."""

    def __init__(self, lat0_deg, lon0_deg):
        self.lat0, self.lon0 = lat0_deg, lon0_deg
        self._origin = geodetic_to_ecef(lat0_deg, lon0_deg)
        lat, lon = math.radians(lat0_deg), math.radians(lon0_deg)
        sl, cl = math.sin(lat), math.cos(lat)
        so, co = math.sin(lon), math.cos(lon)
        # Rows: the east, north and up unit vectors in ECEF.
        self._east = (-so, co, 0.0)
        self._north = (-sl * co, -sl * so, cl)
        self._up = (cl * co, cl * so, sl)

    def to_ned(self, lat_deg, lon_deg):
        """(north, east) in metres of a point on the ellipsoid surface."""
        x, y, z = geodetic_to_ecef(lat_deg, lon_deg)
        dx = x - self._origin[0]
        dy = y - self._origin[1]
        dz = z - self._origin[2]
        north = self._north[0] * dx + self._north[1] * dy + self._north[2] * dz
        east = self._east[0] * dx + self._east[1] * dy + self._east[2] * dz
        return north, east

    def to_geodetic(self, north, east):
        """(lat, lon) in degrees of the point at (north, east) in the plane.

        The point is taken on the tangent plane (up = 0) and dropped onto the
        ellipsoid along its normal. Over the 20 km of the Solent the plane is
        up to about 30 m above the surface, and dropping it moves the point
        sideways by up to about 10 cm; one correction step, with the error
        of the forward conversion, brings that below a millimetre.
        """
        lat, lon = self._drop(north, east)
        n2, e2 = self.to_ned(lat, lon)
        return self._drop(2 * north - n2, 2 * east - e2)

    def _drop(self, north, east):
        o, n, e = self._origin, self._north, self._east
        x = o[0] + n[0] * north + e[0] * east
        y = o[1] + n[1] * north + e[1] * east
        z = o[2] + n[2] * north + e[2] * east
        lat, lon, _ = ecef_to_geodetic(x, y, z)
        return lat, lon


# World origin of worlds/solent_open_water.sdf (Spithead).
SOLENT_ORIGIN = (50.77, -1.10)


# ---------------------------------------------------------------------------
# The source chart: a regular latitude/longitude grid.
# ---------------------------------------------------------------------------
NO_DATA = float("nan")


class Bathymetry:
    """Depth (positive down, metres below chart datum) on a regular lat/lon grid.

    `depth[i][j]` is the cell centred at lat0 + i * dlat, lon0 + j * dlon;
    NaN where there is no usable depth (land or no soundings).
    """

    def __init__(self, lat0, lon0, dlat, dlon, depth):
        self.lat0, self.lon0 = lat0, lon0
        self.dlat, self.dlon = dlat, dlon
        self.depth = depth
        self.rows = len(depth)
        self.cols = len(depth[0]) if depth else 0

    def cell_at(self, lat, lon):
        """(i, j) of the cell containing the point, or None outside the chart."""
        i = math.floor((lat - self.lat0) / self.dlat + 0.5)
        j = math.floor((lon - self.lon0) / self.dlon + 0.5)
        if 0 <= i < self.rows and 0 <= j < self.cols:
            return i, j
        return None

    def depth_at(self, lat, lon):
        cell = self.cell_at(lat, lon)
        if cell is None:
            return NO_DATA
        return self.depth[cell[0]][cell[1]]

    def ned_bounds(self, frame):
        """The largest north/east rectangle inside the chart's outer edges."""
        south = self.lat0 - self.dlat / 2
        north = self.lat0 + (self.rows - 0.5) * self.dlat
        west = self.lon0 - self.dlon / 2
        east = self.lon0 + (self.cols - 0.5) * self.dlon
        sw, se = frame.to_ned(south, west), frame.to_ned(south, east)
        nw, ne = frame.to_ned(north, west), frame.to_ned(north, east)
        return (max(sw[0], se[0]), min(nw[0], ne[0]),   # north from, to
                max(sw[1], nw[1]), min(se[1], ne[1]))   # east from, to


def load_emodnet(path):
    """Read the CSV written by scripts/fetch_emodnet.py (gzipped or not).

    Uses the shallowest sounding of each cell (elevation_max). Land, cells
    with no value and interpolated cells become NaN.
    """
    path = Path(path)
    opener = gzip.open if path.suffix == ".gz" else open
    with opener(path, "rt", encoding="utf-8", newline="") as handle:
        reader = csv.DictReader(handle)
        cells = {}
        for row in reader:
            lat, lon = float(row["latitude"]), float(row["longitude"])
            shallowest = float(row["elevation_max"])
            interpolated = row["interpolation_flag"] == "1"
            usable = not math.isnan(shallowest) and not interpolated
            # Elevation is negative below datum: depth is its opposite.
            cells[(lat, lon)] = -shallowest if usable else NO_DATA

    lats = sorted({lat for lat, _ in cells})
    lons = sorted({lon for _, lon in cells})
    dlat = (lats[-1] - lats[0]) / (len(lats) - 1)
    dlon = (lons[-1] - lons[0]) / (len(lons) - 1)
    depth = [[NO_DATA] * len(lons) for _ in lats]
    for (lat, lon), value in cells.items():
        i = round((lat - lats[0]) / dlat)
        j = round((lon - lons[0]) / dlon)
        depth[i][j] = value
    return Bathymetry(lats[0], lons[0], dlat, dlon, depth)


# ---------------------------------------------------------------------------
# The planning grid: square cells in metres.
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class GridSpec:
    """Where the grid sits: the south-west corner and the size of its cells."""
    north0: float      # north of the south-west corner of cell (0, 0), m
    east0: float       # east of that corner, m
    cell: float        # side of a cell, m
    rows: int          # cells along north
    cols: int          # cells along east


class ChartGrid:
    """Planning grid: depth per cell, and which cells are forbidden.

    Cell (r, c) covers north in [north0 + r*cell, north0 + (r+1)*cell) and
    east in [east0 + c*cell, east0 + (c+1)*cell). Everything outside the grid
    counts as forbidden.
    """

    def __init__(self, spec, depth, min_depth):
        self.spec = spec
        self.min_depth = min_depth
        self.depth = depth           # array('d'), row-major, NaN = no data
        self.forbidden = bytearray(
            0 if (d == d and d >= min_depth) else 1 for d in depth)

    # ----- construction -----
    @classmethod
    def from_bathymetry(cls, bathymetry, frame, draft, margin, cell=25.0,
                        bounds=None):
        """Resample the chart onto square cells and mark the forbidden ones.

        bounds: (north_from, north_to, east_from, east_to) in metres; by
        default the largest rectangle inside the chart.
        """
        n_from, n_to, e_from, e_to = bounds or bathymetry.ned_bounds(frame)
        rows = int((n_to - n_from) // cell)
        cols = int((e_to - e_from) // cell)
        spec = GridSpec(n_from, e_from, cell, rows, cols)
        depth = array("d", [NO_DATA]) * (rows * cols)
        for r in range(rows):
            north = n_from + (r + 0.5) * cell
            for c in range(cols):
                east = e_from + (c + 0.5) * cell
                lat, lon = frame.to_geodetic(north, east)
                depth[r * cols + c] = bathymetry.depth_at(lat, lon)
        return cls(spec, depth, draft + margin)

    # ----- indexing -----
    def index(self, north, east):
        """(r, c) of the cell containing the point, or None outside the grid."""
        s = self.spec
        r = math.floor((north - s.north0) / s.cell)
        c = math.floor((east - s.east0) / s.cell)
        if 0 <= r < s.rows and 0 <= c < s.cols:
            return r, c
        return None

    def centre(self, r, c):
        s = self.spec
        return s.north0 + (r + 0.5) * s.cell, s.east0 + (c + 0.5) * s.cell

    def is_forbidden(self, r, c):
        s = self.spec
        if 0 <= r < s.rows and 0 <= c < s.cols:
            return bool(self.forbidden[r * s.cols + c])
        return True

    def depth_of(self, r, c):
        s = self.spec
        if 0 <= r < s.rows and 0 <= c < s.cols:
            return self.depth[r * s.cols + c]
        return NO_DATA

    # ----- clearance (R3.2) -----
    def _box_distance(self, north, east, r, c):
        """Distance from a point to the nearest point of cell (r, c)."""
        s = self.spec
        n_lo = s.north0 + r * s.cell
        e_lo = s.east0 + c * s.cell
        dn = max(n_lo - north, 0.0, north - (n_lo + s.cell))
        de = max(e_lo - east, 0.0, east - (e_lo + s.cell))
        return math.hypot(dn, de)

    def distance_to_forbidden(self, north, east, limit):
        """Distance from a point to the nearest edge of a forbidden cell.

        Exact, but only searched up to `limit`: returns `limit` when nothing
        forbidden is closer. A point inside a forbidden cell, or outside the
        grid, is at distance 0.
        """
        s = self.spec
        r0 = math.floor((north - s.north0) / s.cell)
        c0 = math.floor((east - s.east0) / s.cell)
        if self.is_forbidden(r0, c0):
            return 0.0
        k = math.ceil(limit / s.cell) + 1
        best = limit
        for r in range(r0 - k, r0 + k + 1):
            for c in range(c0 - k, c0 + k + 1):
                if self.is_forbidden(r, c):
                    d = self._box_distance(north, east, r, c)
                    if d < best:
                        best = d
        return best

    def clear_cells(self, clearance):
        """Cells whose centre is at least `clearance` from any forbidden cell.

        Returns a bytearray, 1 = clear. Only forbidden cells next to a free
        one (and the ring just outside the grid) can be the nearest forbidden
        cell to a free point, so I stamp a disc around each of those instead
        of searching around every free cell.
        """
        s = self.spec
        rows, cols, size = s.rows, s.cols, s.cell
        clear = bytearray(1 - f for f in self.forbidden)

        # Offsets (dr, dc) whose cell centre is closer than `clearance` to the
        # box of cell (0, 0).
        k = math.ceil(clearance / size)
        stencil = []
        for dr in range(-k, k + 1):
            for dc in range(-k, k + 1):
                dn = max(abs(dr) * size - size / 2, 0.0)
                de = max(abs(dc) * size - size / 2, 0.0)
                if math.hypot(dn, de) < clearance:
                    stencil.append((dr, dc))

        def has_free_neighbour(r, c):
            for dr in (-1, 0, 1):
                for dc in (-1, 0, 1):
                    rr, cc = r + dr, c + dc
                    if (0 <= rr < rows and 0 <= cc < cols
                            and not self.forbidden[rr * cols + cc]):
                        return True
            return False

        sources = [(r, c) for r in range(rows) for c in range(cols)
                   if self.forbidden[r * cols + c] and has_free_neighbour(r, c)]
        # The ring of cells just outside the grid: outside counts as forbidden.
        sources += [(r, c) for r in (-1, rows) for c in range(-1, cols + 1)]
        sources += [(r, c) for r in range(rows) for c in (-1, cols)]

        for r, c in sources:
            for dr, dc in stencil:
                rr, cc = r + dr, c + dc
                if 0 <= rr < rows and 0 <= cc < cols:
                    clear[rr * cols + cc] = 0
        return clear
