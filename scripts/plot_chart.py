#!/usr/bin/env python3
"""Draw the planning grid of milestone 3 as a PNG, north up, one pixel a cell.

- dark grey: land or no data;
- sand: forbidden water, shallower than the draft plus the safety margin;
- orange: navigable, but within the clearance of a forbidden cell (R3.2);
- blue, darker with depth: where the planner may go;
- with --route or --route-ned, the planned route in magenta, waypoints in white;
- with --track, the track a scenario recorded (results/<name>.csv), in cyan;
- with --crop, only part of the grid, enlarged --scale times.

Pure Python: the PNG is written with zlib, no imaging library.

Usage:
    python3 scripts/plot_chart.py [--out docs/img/milestone3_chart.png]
    python3 scripts/plot_chart.py --route 50.765,-1.100 50.8265,-1.3098 \\
        --out docs/img/milestone3_route.png
    python3 scripts/plot_chart.py --route-ned -700,0 500,300 \\
        --track results/round_spitbank_fort.csv --crop -900,700,-500,800 --scale 6 \\
        --out docs/img/milestone3_spitbank_fort.png
"""
import argparse
import csv
import math
import struct
import sys
import zlib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from gnc.chart import SOLENT_ORIGIN, ChartGrid, LocalFrame, load_emodnet  # noqa: E402
from gnc.planner import RoutePlanner  # noqa: E402

NO_DATA = (38, 38, 42)
FORBIDDEN = (196, 168, 96)
NEAR = (226, 120, 60)
ROUTE, WAYPOINT, TRACK = (255, 40, 220), (255, 255, 255), (60, 230, 255)
SHALLOW, DEEP = (160, 205, 255), (20, 60, 150)


def colour(depth, forbidden, clear):
    if depth != depth:
        return NO_DATA
    if forbidden:
        return FORBIDDEN
    if not clear:
        return NEAR
    t = min(depth / 30.0, 1.0)
    return tuple(round(a + (b - a) * t) for a, b in zip(SHALLOW, DEEP))


def write_png(path, width, height, rows):
    def chunk(kind, data):
        body = kind + data
        return struct.pack(">I", len(data)) + body + struct.pack(">I", zlib.crc32(body))

    raw = b"".join(b"\x00" + bytes(row) for row in rows)
    png = (b"\x89PNG\r\n\x1a\n"
           + chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0))
           + chunk(b"IDAT", zlib.compress(raw, 9))
           + chunk(b"IEND", b""))
    Path(path).write_bytes(png)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--data", default=str(ROOT / "data/emodnet_solent_dtm2024.csv.gz"))
    parser.add_argument("--out", default=str(ROOT / "docs/img/milestone3_chart.png"))
    parser.add_argument("--draft", type=float, default=0.5)
    parser.add_argument("--margin", type=float, default=1.0)
    parser.add_argument("--clearance", type=float, default=120.0)
    parser.add_argument("--route", nargs=2, metavar="LAT,LON",
                        help="plan from the first point to the second and draw it")
    parser.add_argument("--route-ned", nargs=2, metavar="N,E",
                        help="the same, with points in metres north and east of the origin")
    parser.add_argument("--track", help="CSV with north and east columns to draw")
    parser.add_argument("--crop", metavar="N_FROM,N_TO,E_FROM,E_TO",
                        help="draw only this rectangle, in metres north and east")
    parser.add_argument("--scale", type=int, default=1, help="pixels per cell")
    args = parser.parse_args()

    frame = LocalFrame(*SOLENT_ORIGIN)
    grid = ChartGrid.from_bathymetry(load_emodnet(args.data), frame,
                                     draft=args.draft, margin=args.margin)
    clear = grid.clear_cells(args.clearance)
    s = grid.spec
    rows = []
    for r in range(s.rows - 1, -1, -1):          # north at the top
        row = bytearray()
        for c in range(s.cols):
            i = r * s.cols + c
            row += bytes(colour(grid.depth[i], grid.forbidden[i], clear[i]))
        rows.append(row)

    def put(north, east, rgb, size):
        r0 = int((north - s.north0) // s.cell)
        c0 = int((east - s.east0) // s.cell)
        for r in range(r0 - size, r0 + size + 1):
            for c in range(c0 - size, c0 + size + 1):
                if 0 <= r < s.rows and 0 <= c < s.cols:
                    rows[s.rows - 1 - r][3 * c:3 * c + 3] = bytes(rgb)

    if args.route or args.route_ned:
        if args.route:
            start, goal = (frame.to_ned(*map(float, p.split(","))) for p in args.route)
        else:
            start, goal = (tuple(map(float, p.split(","))) for p in args.route_ned)
        result = RoutePlanner(grid, clearance=args.clearance).plan(start, goal)
        if not result.ok:
            raise SystemExit(f"no route: {result.reason}")
        w = result.waypoints
        for a, b in zip(w, w[1:]):
            n = max(1, int(math.dist(a, b) / (s.cell / 2)))
            for k in range(n + 1):
                put(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n, ROUTE, 1)
        for p in w:
            put(*p, WAYPOINT, 3 if args.scale == 1 else 1)
        print(f"route: {len(w)} waypoints, {result.length:.0f} m")

    if args.track:
        # One cell wide, on top of the route, so both show where they differ.
        with open(args.track, newline="") as f:
            for row in csv.DictReader(f):
                put(float(row["north"]), float(row["east"]), TRACK, 0)

    width, height = s.cols, s.rows
    if args.crop:
        n_from, n_to, e_from, e_to = map(float, args.crop.split(","))
        r_lo = max(0, int((n_from - s.north0) // s.cell))
        r_hi = min(s.rows, int((n_to - s.north0) // s.cell) + 1)
        c_lo = max(0, int((e_from - s.east0) // s.cell))
        c_hi = min(s.cols, int((e_to - s.east0) // s.cell) + 1)
        rows = [row[3 * c_lo:3 * c_hi] for row in rows[s.rows - r_hi:s.rows - r_lo]]
        width, height = c_hi - c_lo, r_hi - r_lo
    if args.scale > 1:
        k = args.scale
        rows = [bytearray(b"".join(bytes(row[3 * c:3 * c + 3]) * k for c in range(width)))
                for row in rows for _ in range(k)]
        width, height = width * k, height * k

    Path(args.out).parent.mkdir(parents=True, exist_ok=True)
    write_png(args.out, width, height, rows)
    print(f"{width}x{height} pixels, cells of {s.cell:g} m -> {args.out}")


if __name__ == "__main__":
    main()
