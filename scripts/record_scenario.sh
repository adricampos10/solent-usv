#!/usr/bin/env bash
# Records a scenario in Lichtblick as a GIF and an MP4 for the README, without
# touching the screen: the simulation, the Lichtblick web viewer (with
# viz/lichtblick_recording_layout.json: top-down 3D view with the route and the
# track, map, cross-track and heading error) and a headless Chromium
# (Microsoft's Playwright image) run on one Docker network. Chromium takes a
# screenshot every half second while the motion controller drives the route,
# then ffmpeg turns the frames into a video at SPEEDUP times real time.
# Chromium renders in software and shares the CPU with Gazebo, so it manages
# about one frame a second. To get smooth video, the simulation runs at
# RECORD_RTF of real time while recording (a quarter by default): the
# controller runs on simulation time, so the boat behaves exactly the same.
#
# Usage (from the repo root, after building the image):
#     scripts/record_scenario.sh scenarios/offset_start.yaml [seconds]   # simulated, default 75 s
#     CAPTION="..." SPEEDUP=4 scripts/record_scenario.sh ...
# Output: results/<name>.gif and results/<name>.mp4
set -euo pipefail

IMAGE="${IMAGE:-solent-usv-vrx}"
VIEWER_IMAGE="${VIEWER_IMAGE:-ghcr.io/lichtblick-suite/lichtblick:latest}"
BROWSER_IMAGE="${BROWSER_IMAGE:-mcr.microsoft.com/playwright/python:v1.49.0-noble}"
SCENARIO="$1"
SECONDS_TO_RECORD="${2:-75}"
SPEEDUP="${SPEEDUP:-4}"
RECORD_RTF="${RECORD_RTF:-0.25}"
WORLD="${WORLD:-solent_open_water}"
WALL_SECONDS=$(python3 -c "print(round($SECONDS_TO_RECORD / $RECORD_RTF))")
NAME="$(basename "$SCENARIO" .yaml)"
NET="usv-rec-$$"
SIM="usv-rec-sim-$$"
VIEWER="usv-rec-viewer-$$"
FRAMES="results/frames_$NAME"

cleanup() {
  docker stop "$SIM" "$VIEWER" >/dev/null 2>&1 || true
  docker network rm "$NET" >/dev/null 2>&1 || true
}
trap cleanup EXIT

mkdir -p "$FRAMES"
docker network create "$NET" >/dev/null
docker run -d --rm --name "$VIEWER" --network "$NET" \
  -v "$PWD/viz/lichtblick_recording_layout.json":/lichtblick/default-layout.json:ro \
  "$VIEWER_IMAGE" >/dev/null
echo "Starting VRX headless for $SCENARIO..."
docker run -d --rm --name "$SIM" --network "$NET" -v "$PWD":/ws "$IMAGE" bash -c \
  "ros2 launch /ws/launch/sim.launch.py viz:=true \$(python3 /ws/scripts/run_scenario.py --spawn-args /ws/$SCENARIO)" \
  >/dev/null
until docker exec "$SIM" bash -c "timeout 2 ros2 topic echo --once /wamv/pose >/dev/null 2>&1"; do sleep 2; done
docker exec "$SIM" bash -c "gz service -s /world/$WORLD/set_physics --reqtype gz.msgs.Physics \
  --reptype gz.msgs.Boolean --timeout 5000 --req 'max_step_size: 0.004, real_time_factor: $RECORD_RTF'" >/dev/null

echo "Opening Lichtblick in headless Chromium and recording ${SECONDS_TO_RECORD} s of simulation (${WALL_SECONDS} s)..."
CAPTURE=$(docker run -d --network "$NET" -v "$PWD/scripts":/scripts:ro -v "$PWD/$FRAMES":/frames \
  "$BROWSER_IMAGE" bash -c "pip install -q --break-system-packages playwright==1.49.0 >/dev/null 2>&1 && \
  python3 /scripts/capture_lichtblick.py --out /frames --seconds $WALL_SECONDS --every 0.5 \
    --url 'http://$VIEWER:8080/?ds=foxglove-websocket&ds.url=ws://$SIM:8765'")
sleep 20   # let the page connect and load the layout before the boat moves
echo "Running the scenario..."
docker exec -d "$SIM" bash -c "python3 /ws/scripts/run_scenario.py /ws/$SCENARIO"
docker wait "$CAPTURE" >/dev/null
docker logs "$CAPTURE" | tail -1
docker rm "$CAPTURE" >/dev/null

echo "Making the GIF and the MP4 (${SPEEDUP}x real time)..."
# ffmpeg's concat list: each frame shown for its simulated interval / SPEEDUP.
python3 - "$FRAMES" "$SPEEDUP" "$RECORD_RTF" <<'PY'
import sys
frames, speedup = sys.argv[1], float(sys.argv[2]) / float(sys.argv[3])   # per wall-clock second
rows = [line.split() for line in open(f"{frames}/times.txt")]
with open(f"{frames}/list.txt", "w") as out:
    for (name, t), (_, t_next) in zip(rows, rows[1:] + [(None, str(float(rows[-1][1]) + 0.5))]):
        out.write(f"file '{name}'\nduration {(float(t_next) - float(t)) / speedup:.4f}\n")
    out.write(f"file '{rows[-1][0]}'\n")
PY
# A caption at the bottom of the video: plain ASCII, with no commas or colons
# (ffmpeg's filter syntax uses them, and it cut the caption short after a Δ).
CAPTION="${CAPTION:-WAM-V in VRX - scenario $NAME - ${SPEEDUP}x speed}"
docker run --rm -v "$PWD/results":/results "$BROWSER_IMAGE" bash -c "\
  apt-get update -qq >/dev/null && apt-get install -y -qq ffmpeg fonts-dejavu-core >/dev/null 2>&1 && cd /results/frames_$NAME && \
  TEXT=\"drawtext=fontfile=/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf:text='$CAPTION':fontcolor=white:fontsize=16:box=1:boxcolor=black@0.6:boxborderw=8:x=12:y=h-th-16\" && \
  ffmpeg -loglevel error -y -f concat -i list.txt -vf \"\$TEXT,fps=12,scale=1280:-2\" \
    -c:v libx264 -pix_fmt yuv420p ../$NAME.mp4 && \
  ffmpeg -loglevel error -y -f concat -i list.txt \
    -vf \"\$TEXT,fps=10,scale=960:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=96[p];[b][p]paletteuse=dither=bayer\" \
    ../$NAME.gif"
ls -lh "results/$NAME.gif" "results/$NAME.mp4"
