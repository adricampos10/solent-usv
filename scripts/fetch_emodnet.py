#!/usr/bin/env python3
"""Download the EMODnet bathymetry for the Solent and save it for the planner.

Source: the EMODnet Digital Terrain Model 2024 (bathymetry_dtm_2024) on the
EMODnet ERDDAP server. Cells of 1/16 arc-minute; depths in metres relative
to Lowest Astronomical Tide, negative below it. Land has no value.

For each cell I keep:
- elevation: the mean of the soundings in the cell;
- elevation_max: the shallowest sounding in the cell, which the planner uses;
- interpolation_flag: 1 where the cell was filled from its neighbours
  because it has no soundings of its own.

The result is a small gzipped CSV, committed with its attribution in
data/README.md, so the tests and CI do not depend on the network.

Usage:
    python3 scripts/fetch_emodnet.py [--out data/emodnet_solent_dtm2024.csv.gz]
"""
import argparse
import csv
import gzip
import io
import urllib.request
from pathlib import Path

ERDDAP = "https://erddap.emodnet.eu/erddap/griddap/bathymetry_dtm_2024.csv"
VARIABLES = ("elevation", "elevation_max", "interpolation_flag")

# Spithead to west of Cowes, and from the Isle of Wight shore to Portsmouth.
SOUTH, NORTH = 50.74, 50.84
WEST, EAST = -1.36, -1.04


def query_url(south, north, west, east):
    box = f"[({south}):({north})][({west}):({east})]"
    return ERDDAP + "?" + ",".join(name + box for name in VARIABLES)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--out", default="data/emodnet_solent_dtm2024.csv.gz")
    args = parser.parse_args()

    request = urllib.request.Request(
        query_url(SOUTH, NORTH, WEST, EAST),
        headers={"User-Agent": "solent-usv chart download"},
    )
    with urllib.request.urlopen(request, timeout=120) as response:
        text = response.read().decode("utf-8")

    rows = list(csv.reader(io.StringIO(text)))
    header, units, cells = rows[0], rows[1], rows[2:]
    expected = ["latitude", "longitude", *VARIABLES]
    if header != expected:
        raise SystemExit(f"unexpected columns {header}, wanted {expected}")

    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    # mtime=0 so the same data always gives the same file.
    with open(out, "wb") as raw, gzip.GzipFile(fileobj=raw, mode="wb", mtime=0) as gz:
        with io.TextIOWrapper(gz, encoding="utf-8", newline="") as handle:
            writer = csv.writer(handle)
            writer.writerow(header)
            for lat, lon, mean, shallowest, flag in cells:
                # Round to what the source resolves: 1e-7 degrees is about
                # 1 cm, and depths are given to the centimetre.
                writer.writerow([
                    f"{float(lat):.7f}", f"{float(lon):.7f}",
                    mean, shallowest, flag,
                ])
    print(f"{len(cells)} cells -> {out} ({out.stat().st_size // 1024} KB)")


if __name__ == "__main__":
    main()
