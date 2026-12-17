#!/usr/bin/env bash
# Builds and runs the simulations on a Linux PC. No phone or Android SDK needed.
#   tests/run.sh            everything except drawing
#   tests/run.sh house      one test: surface, house, light, walk_sim, walk_run, sonar, draw
#   SANITIZE=1 tests/run.sh with memory and undefined-behaviour checks
set -euo pipefail
cd "$(dirname "$0")/.."
S=app/src/main/cpp
OUT=$(mktemp -d)
trap 'rm -rf "$OUT"' EXIT
FLAGS=(-std=c++17 -O3 -Wall "-I$S")
[ -n "${SANITIZE:-}" ] && FLAGS+=(-fsanitize=address,undefined -fno-sanitize-recover=all)
ROOM="$S/recon.cpp $S/fusion.cpp $S/far.cpp $S/places.cpp $S/light.cpp $S/surfaces.cpp $S/objects.cpp"
WALK="$S/recon.cpp $S/places.cpp $S/track.cpp $S/far.cpp $S/geo.cpp $S/jpeg.cpp $S/survey.cpp"

build_and_run() {  # name, then sources and libraries
  local name=$1; shift
  echo "== $name"
  g++ "${FLAGS[@]}" "$@" -o "$OUT/$name"
  (cd "$OUT" && "./$name")
}
run() {
  case $1 in
    surface)  build_and_run surface tests/surface_sim.cpp $S/fusion.cpp $S/recon.cpp $S/far.cpp $S/places.cpp ;;
    house)    build_and_run house tests/house_sim.cpp $ROOM $S/mapper.cpp $S/autopilot.cpp ;;
    light)    build_and_run light tests/light_sim.cpp $ROOM $S/mapper.cpp $S/prepare.cpp ;;
    walk_sim) build_and_run walk_sim tests/walk_sim.cpp $WALK ;;
    walk_run) build_and_run walk_run tests/walk_run.cpp $WALK $S/walk.cpp -lpthread ;;
    sonar)    build_and_run sonar tests/sonar_sim.cpp $S/sonar.cpp ;;
    draw)     build_and_run draw tests/host_sim.cpp $ROOM $S/scene.cpp -lEGL -lGLESv2 ;;
    *) echo "unknown test: $1" >&2; exit 2 ;;
  esac
}
for t in "${@:-surface house light walk_sim walk_run sonar}"; do for one in $t; do run "$one"; done; done
echo "All requested tests passed."
