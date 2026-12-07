"""Captures Lichtblick frames while a scenario runs, for the README recordings.

It runs in Microsoft's Playwright image (headless Chromium), next to the
simulation and the Lichtblick container on one Docker network (see
scripts/record_scenario.sh). It opens Lichtblick connected to the
simulation's foxglove_bridge and saves a screenshot every `--every` seconds
(or as fast as the software renderer allows) until `--seconds` have passed,
as numbered JPEGs, with the time each one was taken in times.txt, so the
video can play them back at a steady speed-up.

    python3 capture_lichtblick.py --url URL --out /frames --seconds 75 --every 0.5
"""
import argparse
import os
import time

from playwright.sync_api import sync_playwright


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--url", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--seconds", type=float, default=240.0)
    ap.add_argument("--every", type=float, default=0.5)
    ap.add_argument("--width", type=int, default=1280)
    ap.add_argument("--height", type=int, default=720)
    ap.add_argument("--settle", type=float, default=12.0,
                    help="seconds to let Lichtblick connect and load before the first frame")
    ap.add_argument("--close-sidebar", type=int, nargs=2, default=(304, 58),
                    help="where the sidebar's close button is, in pixels")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)

    with sync_playwright() as p:
        browser = p.chromium.launch(args=["--use-gl=angle", "--use-angle=swiftshader",
                                          "--enable-unsafe-swiftshader"])
        page = browser.new_page(viewport={"width": a.width, "height": a.height})
        # Dark theme, as in the README's other figures (Lichtblick keeps its
        # settings in the browser's local storage).
        page.add_init_script(
            'localStorage.setItem("studio.app-configuration.colorScheme", \'"dark"\')')
        page.goto(a.url)
        page.wait_for_timeout(a.settle * 1000)
        page.mouse.click(*a.close_sidebar)       # close the empty settings sidebar
        page.wait_for_timeout(1000)
        start = time.monotonic()
        n = 0
        with open(os.path.join(a.out, "times.txt"), "w") as times:
            while time.monotonic() - start < a.seconds:
                t = time.monotonic()
                page.screenshot(path=os.path.join(a.out, f"frame_{n:05d}.jpg"),
                                type="jpeg", quality=90)
                times.write(f"frame_{n:05d}.jpg {t - start:.3f}\n")
                n += 1
                time.sleep(max(0.0, a.every - (time.monotonic() - t)))
        browser.close()
    print(f"saved {n} frames to {a.out}")


if __name__ == "__main__":
    main()
