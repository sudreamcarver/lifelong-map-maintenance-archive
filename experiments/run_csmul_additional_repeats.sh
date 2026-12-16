#!/usr/bin/env bash
# Add seed 2 and 3 to both archived CSMUL sequence experiments.
set -Eeuo pipefail
WORKSPACE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$WORKSPACE"
BATCH="${BATCH:-csmul_repeat_$(date +%Y%m%d_%H%M%S)}"
[[ "$BATCH" =~ ^[a-zA-Z0-9_]+$ ]] || exit 2
IMAGE=bba9dc4d2413
podman image exists "$IMAGE"
python3 - <<'PY'
from pathlib import Path
import hashlib,json,re
for sequence,date in [('static_0','20261202'),('dynamics_0','20261203')]:
    old=Path(f'experiments/results/csmul_full_{date}_csmul_{sequence}_seed0001')
    manifest=(old/'manifest.yaml').read_text()
    for path,digest in re.findall(r'  path: (.+)\n  sha256: ([a-f0-9]+)',manifest):
        assert hashlib.sha256(Path(path).read_bytes()).hexdigest()==digest, f'Archived input/config changed: {path}'
    status=json.loads((old/'comparison_status.json').read_text())
    assert status['success']
print('Both archived input, map, config and launch hashes match.')
PY
for sequence in static_0 dynamics_0; do
  for seed in 2 3; do
    name="${BATCH}_csmul_${sequence}_seed${seed}"
    printf -v padded '%04d' "$seed"
    [[ ! -e "experiments/results/${BATCH}_csmul_${sequence}_seed${padded}" ]] || exit 1
    if podman container exists "$name"; then echo "Container exists: $name" >&2; exit 1; fi
  done
done
for sequence in static_0 dynamics_0; do
  for seed in 2 3; do
    name="${BATCH}_csmul_${sequence}_seed${seed}"
    podman run -d --name "$name" --network none --security-opt label=disable \
      -e ROS_HOSTNAME=localhost -e ROS_MASTER_URI=http://localhost:11311 \
      -e PLAYBACK_RATE=0.25 -e SESSION_DURATION=5.0 -e RUN_TIMEOUT=14400 \
      -e ODOM_TOPIC=/dingo_velocity_controller/odom \
      -v "$WORKSPACE:/root/2D_lifelong_map_matain:rw" \
      -w /root/2D_lifelong_map_matain "$IMAGE" \
      zsh -lc 'source /opt/ros/noetic/setup.zsh && source devel/setup.zsh && exec python3 experiments/lilocbench_comparison_worker.py "$@"' \
      comparison --method csmul --seed "$seed" --batch "$BATCH" --sequence "$sequence"
    echo "Started: $name"
  done
done
printf 'Batch: %s. Four detached workers started; each saves status and evaluates at bag EOF.\n' "$BATCH"
