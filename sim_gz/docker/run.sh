#!/usr/bin/env bash
# Run the pickup mission in Gazebo Sim 8 inside Docker (no local Gazebo/ROS needed).
#
#   sim_gz/docker/run.sh                       # headless, simulated DUM-E arm
#   sim_gz/docker/run.sh --no-arm              # drum only
#   sim_gz/docker/run.sh --gui                 # Gazebo GUI on your X server
#   sim_gz/docker/run.sh --test                # Gazebo integration tests only
#   BASE=nexus/gz-harmonic:1 sim_gz/docker/run.sh   # build on an image that already has gz
#
# Files are copied in with `docker cp` rather than bind-mounted, so it also works
# with snap-confined Docker and repos under hidden directories.
# Extra arguments go to `python -m dock_server.mission.run_pickup --gz`.
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$HERE/../.." && pwd)"
SME="${SME_CORE:-$REPO/../Semantic-Mapping-Engine/packages/semantic_mapping_core}"
IMAGE="${IMAGE:-screw-bot/gz}"
BASE="${BASE:-ubuntu:24.04}"

[ -d "$SME/src/semantic_mapping_core" ] || { echo "Semantic Mapping Engine core not found at $SME (set SME_CORE)"; exit 1; }
if ! docker image inspect "$IMAGE" >/dev/null 2>&1; then
  docker build -t "$IMAGE" --build-arg BASE="$BASE" -f "$HERE/Dockerfile" "$HERE"
fi

RUN_ARGS=(--rm -d)
CMD=(python3 -m dock_server.mission.run_pickup --gz -v --map-out /out/pickup_map.json)
if [ "${1:-}" = "--test" ]; then
  shift
  CMD=(python3 -m pytest -q tests/test_gz_sim.py "$@")
  set --
fi
for a in "$@"; do
  if [ "$a" = "--gui" ]; then
    RUN_ARGS+=(-e "DISPLAY=${DISPLAY:-:0}" -e QT_X11_NO_MITSHM=1 --net=host -v /tmp/.X11-unix:/tmp/.X11-unix:ro)
    xhost +local: >/dev/null 2>&1 || true
  fi
done

CID=$(docker run "${RUN_ARGS[@]}" "$IMAGE" sleep infinity)
trap 'docker rm -f "$CID" >/dev/null 2>&1 || true' EXIT
docker exec -w / "$CID" mkdir -p /work/screw-bot /work/sme /out
docker cp -q "$REPO/." "$CID:/work/screw-bot"
docker cp -q "$SME/src" "$CID:/work/sme/src"
set +e
docker exec -w /work/screw-bot "$CID" "${CMD[@]}" "$@"
STATUS=$?
set -e
docker cp -q "$CID:/out/pickup_map.json" "$REPO/pickup_map.json" 2>/dev/null && echo "semantic map copied to $REPO/pickup_map.json"
exit $STATUS
