#!/usr/bin/env python3
"""Draw the planning grid of milestone 3 as a PNG, north up, one pixel a cell.

- dark grey: land or no data;
- sand: forbidden water, shallower than the draft plus the safety margin;
- orange: navigable, but within the clearance of a forbidden cell (R3.2);
- blue, darker with depth: where the planner may go;
- with --route, the planned route in magenta, waypoints in white.

Pure Python: the PNG is written with zlib, no imaging library.

Usage:
    python3 scripts/plot_chart.py [--out docs/img/milestone3_chart.png]
    python3 scripts/plot_chart.py --route 50.765,-1.100 50.8265,-1.3098 \
        --out docs/img/milestone3_route.png
"""
import argparse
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
ROUTE, WAYPOINT = (255, 40, 220), (255, 255, 255)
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

    if args.route:
        start, goal = (frame.to_ned(*map(float, p.split(","))) for p in args.route)
        result = RoutePlanner(grid, clearance=args.clearance).plan(start, goal)
        if not result.ok:
            raise SystemExit(f"no route: {result.reason}")

        def put(north, east, rgb, size):
            r0 = int((north - s.north0) // s.cell)
            c0 = int((east - s.east0) // s.cell)
            for r in range(r0 - size, r0 + size + 1):
                for c in range(c0 - size, c0 + size + 1):
                    if 0 <= r < s.rows and 0 <= c < s.cols:
                        rows[s.rows - 1 - r][3 * c:3 * c + 3] = bytes(rgb)

        w = result.waypoints
        for a, b in zip(w, w[1:]):
            n = max(1, int(math.dist(a, b) / (s.cell / 2)))
            for k in range(n + 1):
                put(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n, ROUTE, 1)
        for p in w:
            put(*p, WAYPOINT, 3)
        print(f"route: {len(w)} waypoints, {result.length:.0f} m")
    Path(args.out).parent.mkdir(parents=True, exist_ok=True)
    write_png(args.out, s.cols, s.rows, rows)
    print(f"{s.cols}x{s.rows} cells of {s.cell:g} m -> {args.out}")


if __name__ == "__main__":
    main()
