#!/usr/bin/env bash
# Shared launcher. Public entry points select one method; three isolated workers
# each replay only the selected sequence (three runs).
set -Eeuo pipefail
METHOD="${1:?method required}"
[[ "$METHOD" == proposed || "$METHOD" == stefanini ]] || exit 2
SEQUENCE="${2:?sequence required: static_0 or dynamics_0}"
[[ "$SEQUENCE" == static_0 || "$SEQUENCE" == dynamics_0 ]] || exit 2
WORKSPACE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
IMAGE="${IMAGE:-bba9dc4d2413}"
BATCH="${BATCH:-lilocbench_comparison_$(date +%Y%m%d_%H%M%S)}"
[[ "$BATCH" =~ ^[a-zA-Z0-9_]+$ ]] || { echo 'Invalid BATCH' >&2; exit 2; }
for value in "${PLAYBACK_RATE:-0.25}" "${SESSION_DURATION:-5}" "${RUN_TIMEOUT:-14400}"; do
  python3 -c 'import math,sys; x=float(sys.argv[1]); assert math.isfinite(x) and x>0' "$value"
done
command -v podman >/dev/null
podman image exists "$IMAGE"
for path in devel/setup.zsh "bag/${SEQUENCE}.bag" lilocbench/map/reference.yaml lilocbench/map/reference.pgm; do
  [[ -f "$WORKSPACE/$path" ]] || { echo "Missing $path" >&2; exit 1; }
done
# Reject missing executables before creating any result directory or worker.
if [[ "$METHOD" == stefanini ]]; then
  for node in map_change_detection_node map_change_detection_processer_node; do
    [[ -x "$WORKSPACE/devel/lib/map_change_detection/$node" ]] || {
      echo "Missing external executable: $node. Run bash experiments/build_stefanini.sh first." >&2
      exit 1
    }
  done
fi
CONTAINERS=()
for seed in 1 2 3; do
  name="${BATCH}_${METHOD}_${SEQUENCE}_seed${seed}"
  if podman container exists "$name"; then echo "Container exists: $name" >&2; exit 1; fi
  for sequence in "$SEQUENCE"; do
    printf -v padded '%04d' "$seed"
    path="$WORKSPACE/experiments/results/${BATCH}_${METHOD}_${sequence}_seed${padded}"
    [[ ! -e "$path" ]] || { echo "Result exists: $path" >&2; exit 1; }
  done
done
stop_workers() {
  for name in "${CONTAINERS[@]}"; do podman kill --signal INT "$name" >/dev/null 2>&1 || true; done
}
trap 'stop_workers; exit 130' INT
trap 'stop_workers; exit 143' TERM
trap 'code=$?; if ((code)); then stop_workers; fi' EXIT
for seed in 1 2 3; do
  name="${BATCH}_${METHOD}_${SEQUENCE}_seed${seed}"
  # Same image, mount and SELinux option as pod-runner/runros.sh. Separate
  # network/IPC namespaces keep each ROS master and /clock independent.
  podman run -d --name "$name" --network none --security-opt label=disable \
    -e ROS_HOSTNAME=localhost -e ROS_MASTER_URI=http://localhost:11311 \
    -e PLAYBACK_RATE="${PLAYBACK_RATE:-0.25}" -e SESSION_DURATION="${SESSION_DURATION:-5.0}" \
    -e RUN_TIMEOUT="${RUN_TIMEOUT:-14400}" -e ODOM_TOPIC="${ODOM_TOPIC:-/dingo_velocity_controller/odom}" \
    -v "$WORKSPACE:/root/2D_lifelong_map_matain:rw" \
    -w /root/2D_lifelong_map_matain "$IMAGE" \
    zsh -lc 'source /opt/ros/noetic/setup.zsh && source devel/setup.zsh && exec python3 experiments/lilocbench_comparison_worker.py "$@"' \
    comparison --method "$METHOD" --seed "$seed" --batch "$BATCH" --sequence "$SEQUENCE"
  CONTAINERS+=("$name")
done
printf 'Batch: %s; method: %s; sequence: %s. Three workers started; containers retained for audit.\n' "$BATCH" "$METHOD" "$SEQUENCE"
failed=0
for name in "${CONTAINERS[@]}"; do
  code="$(podman wait "$name")"
  echo "$name: exit=$code"
  if [[ "$code" != 0 ]]; then
    failed=1
    echo "Worker failed; inspect podman logs $name and its comparison_status.json" >&2
    podman logs --tail 12 "$name" >&2 || true
  fi
done
exit "$failed"
