"""Writes the CI summary: one Markdown table row per requirement check, from
the results/<name>.json files that scripts/run_scenario.py writes.

    python3 scripts/report.py results/*.json >> "$GITHUB_STEP_SUMMARY"
"""
import json
import os
import sys


def main(paths: list[str]) -> None:
    runs = [json.load(open(p)) for p in sorted(paths) if os.path.exists(p)]
    print("| Scenario | Requirement | Result | Detail |")
    print("|---|---|---|---|")
    for run in runs:
        for i, c in enumerate(run["checks"]):
            name = f"**{run['name']}** ({run['simulated_s']:.0f} s)" if i == 0 else ""
            print(f"| {name} | {c['requirement']} | {'PASS' if c['passed'] else 'FAIL'} | {c['detail']} |")
    if not runs:
        print("| no results | | | |")


if __name__ == "__main__":
    main(sys.argv[1:])
