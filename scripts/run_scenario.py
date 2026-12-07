"""Runs a milestone 2 scenario against the simulation and checks its requirements.

It runs inside the container while the simulation is up (see
scripts/run_scenario.sh). It starts the motion controller with the scenario's
route, records every control step, stops once the boat has arrived and come
to rest (or at the timeout), writes the samples to results/<name>.csv, prints
PASS/FAIL per requirement and writes them to results/<name>.json. It exits
with status 1 if any check fails.

    python3 scripts/run_scenario.py scenarios/straight_leg.yaml [-p name:=value ...]
    python3 scripts/run_scenario.py --spawn-args scenarios/straight_leg.yaml
"""
from __future__ import annotations

import argparse
import csv
import dataclasses
import json
import math
import os
import sys
import time

import yaml

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO)
sys.path.insert(0, os.path.join(REPO, "nodes"))

from gnc.angles import heading_to_yaw_enu  # noqa: E402
from route_metrics import CHECKS, Sample  # noqa: E402

AFTER_ARRIVAL_S = 10.0      # keep recording this long after arrival (zero thrust)
WAIT_TIMEOUT_S = 180.0      # wall-clock seconds to wait for the simulation


def load(path: str) -> dict:
    with open(path) as f:
        return yaml.safe_load(f)


def spawn_args(scenario: dict) -> str:
    """Launch arguments for sim.launch.py: x east, y north, yaw ENU."""
    s = scenario["spawn"]
    yaw = heading_to_yaw_enu(math.radians(s["heading_deg"]))
    return f"x:={s['east']} y:={s['north']} yaw:={yaw:.6f}"


def parse_overrides(items: list[str]) -> dict:
    out = {}
    for item in items:
        name, value = item.split(":=", 1)
        out[name] = yaml.safe_load(value)
    return out


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("scenario")
    ap.add_argument("--spawn-args", action="store_true",
                    help="print the launch arguments for the spawn pose and exit")
    ap.add_argument("-p", dest="params", action="append", default=[],
                    help="override a controller parameter, e.g. -p heading_kp:=600")
    args = ap.parse_args()
    scenario = load(args.scenario)
    if args.spawn_args:
        print(spawn_args(scenario))
        return 0

    import rclpy
    from motion_controller import MotionController

    route = scenario["route"]
    flat = [float(v) for wp in route["waypoints"] for v in (wp["north"], wp["east"])]
    params = {"waypoints": flat, "speed": float(route["speed"])}
    params.update(scenario.get("controller", {}))
    params.update(parse_overrides(args.params))

    samples: list[Sample] = []

    def record(st):
        g = st.guidance
        samples.append(Sample(
            t=st.state.t, north=st.state.north, east=st.state.east,
            heading=st.state.heading, heading_d=g.heading,
            speed=st.state.speed, speed_d=g.speed, leg=g.leg,
            along=g.track.along, cross=g.track.cross, leg_length=g.track.length,
            left=st.left, right=st.right, arrived=g.arrived))

    rclpy.init()
    node = MotionController(on_step=record, **params)
    try:
        deadline = time.monotonic() + WAIT_TIMEOUT_S
        while not samples and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        if not samples:
            print("FAIL: no pose from the simulation; is it running?")
            return 1
        t0 = samples[0].t
        arrived_at = None
        while True:
            rclpy.spin_once(node, timeout_sec=0.1)
            last = samples[-1]
            if last.arrived and arrived_at is None:
                arrived_at = last.t
            if arrived_at is not None and last.t - arrived_at >= AFTER_ARRIVAL_S:
                break
            if last.t - t0 > scenario["timeout_s"]:
                print(f"timeout after {scenario['timeout_s']} s")
                break
    finally:
        node.publish_thrust(0.0, 0.0)
        node.destroy_node()
        rclpy.try_shutdown()

    os.makedirs(os.path.join(REPO, "results"), exist_ok=True)
    out = os.path.join(REPO, "results", f"{scenario['name']}.csv")
    with open(out, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow([fl.name for fl in dataclasses.fields(Sample)])
        for s in samples:
            w.writerow(dataclasses.astuple(s))

    print(f"{scenario['name']}: {len(samples)} samples, "
          f"{samples[-1].t - samples[0].t:.0f} s simulated -> results/{scenario['name']}.csv")
    results = {req: CHECKS[req](samples, **(kw or {}))
               for req, kw in scenario["checks"].items()}
    for req, (ok, detail) in results.items():
        print(f"{req}: {'PASS' if ok else 'FAIL'} ({detail})")
    passed = all(ok for ok, _ in results.values())
    with open(os.path.join(REPO, "results", f"{scenario['name']}.json"), "w") as f:
        json.dump({"name": scenario["name"], "description": scenario.get("description", ""),
                   "passed": passed, "simulated_s": round(samples[-1].t - samples[0].t, 1),
                   "checks": [{"requirement": r, "passed": ok, "detail": d}
                              for r, (ok, d) in results.items()]}, f, indent=2)
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
