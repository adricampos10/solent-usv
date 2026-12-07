"""Plots milestone 2 scenario runs for the README, as SVG with a dark
background (no plotting library needed).

- offset start: cross-track error against distance along the track, next to
  what the LOS geometry predicts for a boat that turns instantly,
  e(s) = e0 * exp(-s / Δ);
- dog-leg: the boat's path over the ground on the planned route.

    python3 scripts/plot_scenarios.py [RESULTS_DIR] [OUTPUT_DIR] [--delta 20]
"""
from __future__ import annotations

import argparse
import csv
import math
from pathlib import Path

FONT = "-apple-system, 'Segoe UI', Helvetica, Arial, sans-serif"
BG, GRID, TEXT, MUTED = "#1f1f1e", "#5f5e5a", "#e8e6dc", "#a8a69e"
TEAL, BLUE, AMBER, CORAL = "#5DCAA5", "#85B7EB", "#EF9F27", "#F0997B"


def read(path: Path) -> list[dict]:
    with open(path) as f:
        return [{k: (v == "True" if v in ("True", "False") else float(v)) for k, v in row.items()}
                for row in csv.DictReader(f)]


def svg(w: int, h: int, body: str) -> str:
    return (f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" viewBox="0 0 {w} {h}">\n'
            f'<style>text {{ font-family: {FONT}; font-size: 13px; fill: {TEXT}; }} '
            f'.h {{ font-size: 15px; font-weight: 600; }} .m {{ fill: {MUTED}; }}</style>\n'
            f'<rect width="{w}" height="{h}" rx="10" fill="{BG}"/>\n{body}\n</svg>\n')


def polyline(points, colour, width=2.0, dash=None) -> str:
    d = " ".join(f"{x:.1f},{y:.1f}" for x, y in points)
    dash_attr = f' stroke-dasharray="{dash}"' if dash else ""
    return (f'<polyline points="{d}" fill="none" stroke="{colour}" stroke-width="{width}" '
            f'stroke-linejoin="round"{dash_attr}/>')


def offset_start(rows: list[dict], delta: float) -> str:
    w, h = 760, 380
    x0, x1, y0, y1 = 70, w - 30, 60, h - 60          # plot area
    s_max, e_min, e_max = 150.0, -5.0, 32.0
    rows = [r for r in rows if not r["arrived"] and r["along"] <= s_max]
    start, e0 = rows[0]["along"], abs(rows[0]["cross"])
    sx = lambda s: x0 + (s / s_max) * (x1 - x0)                      # noqa: E731
    sy = lambda e: y1 - (e - e_min) / (e_max - e_min) * (y1 - y0)    # noqa: E731

    body = [f'<text class="h" x="{x0}" y="32">Joining the track from 30 m off: simulation vs LOS geometry</text>']
    for s in range(0, 151, 25):
        body.append(f'<line x1="{sx(s):.1f}" y1="{y0}" x2="{sx(s):.1f}" y2="{y1}" stroke="{GRID}" stroke-width="0.5"/>')
        body.append(f'<text class="m" x="{sx(s):.1f}" y="{y1 + 18}" text-anchor="middle">{s}</text>')
    for e in range(0, 31, 10):
        body.append(f'<line x1="{x0}" y1="{sy(e):.1f}" x2="{x1}" y2="{sy(e):.1f}" stroke="{GRID}" stroke-width="0.5"/>')
        body.append(f'<text class="m" x="{x0 - 8}" y="{sy(e) + 4:.1f}" text-anchor="end">{e}</text>')
    # R2.3 band: |e| < 2 m, overshoot <= 2 m
    body.append(f'<rect x="{x0}" y="{sy(2):.1f}" width="{x1 - x0}" height="{sy(-2) - sy(2):.1f}" '
                f'fill="{TEAL}" opacity="0.12"/>')
    body.append(f'<line x1="{x0}" y1="{sy(0):.1f}" x2="{x1}" y2="{sy(0):.1f}" stroke="{MUTED}" stroke-width="1"/>')
    body.append(f'<text class="m" x="{x1 - 4}" y="{sy(2) - 6:.1f}" text-anchor="end">R2.3: within ±2 m by 150 m</text>')

    ideal = [(sx(s), sy(e0 * math.exp(-s / delta))) for s in [i * 0.5 for i in range(301)]]
    body.append(polyline(ideal, AMBER, 2.0, dash="6 5"))
    sim = [(sx(r["along"] - start), sy(-r["cross"])) for r in rows]   # distance from the track, toward it
    body.append(polyline(sim, BLUE, 2.5))

    body.append(f'<text x="{(x0 + x1) / 2}" y="{h - 18}" text-anchor="middle" class="m">distance run along the track (m)</text>')
    body.append(f'<text x="18" y="{(y0 + y1) / 2}" class="m" text-anchor="middle" '
                f'transform="rotate(-90 18 {(y0 + y1) / 2})">distance off the track (m)</text>')
    lx, ly = sx(52), sy(29)
    body.append(f'<line x1="{lx}" y1="{ly}" x2="{lx + 26}" y2="{ly}" stroke="{BLUE}" stroke-width="2.5"/>'
                f'<text x="{lx + 34}" y="{ly + 4}">WAM-V in VRX (Δ = {delta:g} m)</text>')
    body.append(f'<line x1="{lx}" y1="{ly + 22}" x2="{lx + 26}" y2="{ly + 22}" stroke="{AMBER}" stroke-width="2" stroke-dasharray="6 5"/>'
                f'<text x="{lx + 34}" y="{ly + 26}">LOS geometry, instant turn: e₀·exp(−s/Δ)</text>')
    return svg(w, h, "\n".join(body))


def dog_leg(rows: list[dict], waypoints: list[tuple[float, float]]) -> str:
    w, h = 520, 520
    pad = 70
    lo, hi = -20.0, 270.0
    sc = (w - 2 * pad) / (hi - lo)
    px = lambda east: pad + (east - lo) * sc                  # noqa: E731
    py = lambda north: h - pad - (north - lo) * sc            # noqa: E731

    body = [f'<text class="h" x="{pad - 40}" y="32">Dog-leg route: path over the ground</text>']
    for v in range(0, 251, 50):
        body.append(f'<line x1="{px(v):.1f}" y1="{py(lo):.1f}" x2="{px(v):.1f}" y2="{py(hi):.1f}" stroke="{GRID}" stroke-width="0.5"/>')
        body.append(f'<line x1="{px(lo):.1f}" y1="{py(v):.1f}" x2="{px(hi):.1f}" y2="{py(v):.1f}" stroke="{GRID}" stroke-width="0.5"/>')
        body.append(f'<text class="m" x="{px(v):.1f}" y="{h - pad + 20}" text-anchor="middle">{v}</text>')
        body.append(f'<text class="m" x="{pad - 10}" y="{py(v) + 4:.1f}" text-anchor="end">{v}</text>')
    body.append(polyline([(px(e), py(n)) for n, e in waypoints], AMBER, 2.0, dash="6 5"))
    corner = waypoints[1]
    body.append(f'<circle cx="{px(corner[1]):.1f}" cy="{py(corner[0]):.1f}" r="{10 * sc:.1f}" fill="none" '
                f'stroke="{TEAL}" stroke-width="1.2"/>')
    for n, e in waypoints:
        body.append(f'<circle cx="{px(e):.1f}" cy="{py(n):.1f}" r="4" fill="{AMBER}"/>')
    body.append(polyline([(px(r["east"]), py(r["north"])) for r in rows], BLUE, 2.5))
    body.append(f'<text class="m" x="{w / 2}" y="{h - 22}" text-anchor="middle">east (m)</text>')
    body.append(f'<text class="m" x="20" y="{h / 2}" text-anchor="middle" transform="rotate(-90 20 {h / 2})">north (m)</text>')
    lx, ly = px(20), py(200)
    body.append(f'<line x1="{lx}" y1="{ly}" x2="{lx + 26}" y2="{ly}" stroke="{AMBER}" stroke-width="2" stroke-dasharray="6 5"/>'
                f'<text x="{lx + 34}" y="{ly + 4}">planned route</text>')
    body.append(f'<line x1="{lx}" y1="{ly + 22}" x2="{lx + 26}" y2="{ly + 22}" stroke="{BLUE}" stroke-width="2.5"/>'
                f'<text x="{lx + 34}" y="{ly + 26}">WAM-V in VRX</text>')
    body.append(f'<circle cx="{lx + 13}" cy="{ly + 44}" r="7" fill="none" stroke="{TEAL}" stroke-width="1.2"/>'
                f'<text x="{lx + 34}" y="{ly + 48}">10 m acceptance circle</text>')
    return svg(w, h, "\n".join(body))


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("results", nargs="?", default="results")
    ap.add_argument("out", nargs="?", default="docs/img")
    ap.add_argument("--delta", type=float, default=20.0)
    a = ap.parse_args()
    res, out = Path(a.results), Path(a.out)
    (out / "milestone2_offset_start.svg").write_text(offset_start(read(res / "offset_start.csv"), a.delta))
    (out / "milestone2_dog_leg.svg").write_text(
        dog_leg(read(res / "dog_leg.csv"), [(0.0, 0.0), (250.0, 0.0), (250.0, 250.0)]))
    print(f"wrote {out}/milestone2_offset_start.svg and milestone2_dog_leg.svg")


if __name__ == "__main__":
    main()
