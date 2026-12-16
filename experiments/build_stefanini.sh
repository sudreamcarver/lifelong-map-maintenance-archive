#!/usr/bin/env bash
# Build once before starting experiment workers; do not build concurrently.
set -Eeuo pipefail
WORKSPACE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
podman run --rm --network none --security-opt label=disable \
  -v "$WORKSPACE:/root/2D_lifelong_map_matain:rw" \
  -w /root/2D_lifelong_map_matain "${IMAGE:-bba9dc4d2413}" \
  zsh -lc 'source /opt/ros/noetic/setup.zsh && catkin_make --build build_comparison -j3 -DCMAKE_BUILD_TYPE=Release'
