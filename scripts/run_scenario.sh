#!/usr/bin/env bash
# Milestone 2 scenario: starts the VRX simulation headless in Docker with the
# boat at the scenario's spawn pose, runs the motion controller along the
# scenario's route, and checks its requirements. Exits with status 1 if a
# check fails, so it can run in CI. Samples go to results/<name>.csv.
#
# Usage (from the repo root, after building the image):
#     scripts/run_scenario.sh scenarios/straight_leg.yaml [-p heading_kp:=600 ...]
#     VIZ=true scripts/run_scenario.sh ...     # also start foxglove_bridge on :8765
set -euo pipefail

IMAGE="${IMAGE:-solent-usv-vrx}"
SCENARIO="$1"; shift
NAME="usv-scenario-$$"
VIZ="${VIZ:-false}"
PORTS=()
[[ "$VIZ" == "true" ]] && PORTS=(-p "${PORT:-8765}:8765")

cleanup() { docker stop "$NAME" >/dev/null 2>&1 || true; }
trap cleanup EXIT

echo "Starting VRX headless for $SCENARIO..."
docker run -d --rm --name "$NAME" ${PORTS[@]+"${PORTS[@]}"} -v "$PWD":/ws "$IMAGE" bash -c \
  "ros2 launch /ws/launch/sim.launch.py viz:=$VIZ \$(python3 /ws/scripts/run_scenario.py --spawn-args /ws/$SCENARIO)" \
  >/dev/null

docker exec "$NAME" bash -c "python3 /ws/scripts/run_scenario.py /ws/$SCENARIO $*"
