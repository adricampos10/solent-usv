#!/usr/bin/env python3
"""Draw the planning grid of milestone 3 as a PNG, north up, one pixel a cell.

- dark grey: land or no data;
- sand: forbidden water, shallower than the draft plus the safety margin;
- orange: navigable, but within the clearance of a forbidden cell (R3.2);
- blue, darker with depth: where the planner may go.

Pure Python: the PNG is written with zlib, no imaging library.

Usage:
    python3 scripts/plot_chart.py [--out docs/img/milestone3_chart.png]
"""
import argparse
import struct
import sys
import zlib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from gnc.chart import SOLENT_ORIGIN, ChartGrid, LocalFrame, load_emodnet  # noqa: E402

NO_DATA = (38, 38, 42)
FORBIDDEN = (196, 168, 96)
NEAR = (226, 120, 60)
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
    args = parser.parse_args()

    grid = ChartGrid.from_bathymetry(load_emodnet(args.data), LocalFrame(*SOLENT_ORIGIN),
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
    Path(args.out).parent.mkdir(parents=True, exist_ok=True)
    write_png(args.out, s.cols, s.rows, rows)
    print(f"{s.cols}x{s.rows} cells of {s.cell:g} m -> {args.out}")


if __name__ == "__main__":
    main()
