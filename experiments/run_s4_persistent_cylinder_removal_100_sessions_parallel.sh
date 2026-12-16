#!/usr/bin/env bash
# 并行执行 S4 永久移除圆柱的 seed 1/2/3 正式实验。
#
# 实验流程：
#   1. 每个容器独立启动 ROS/Gazebo，关闭 Gazebo GUI 和 RViz；
#   2. 机器人使用 formal_patrol.yaml 执行全地图四点巡航；
#   3. world 中的 unit_cylinder 在 150 s 后被删除并永久保持缺失；
#   4. 前2个为基线，第3个是删除边界，随后覆盖100个完整session；
#   5. 每个 run 共记录103个session，再向容器 PID 1 发送 SIGINT；
#   6. wrapper 正常生成离线评估、运行状态和完整性报告。
#
# 正式结果不允许覆盖；已有同名结果时，请先将旧目录归档。

set -Eeuo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
HOST_WORKSPACE="$(cd -- "${SCRIPT_DIR}/.." && pwd)"
CONTAINER_WORKSPACE="/root/2D_lifelong_map_matain"

IMAGE="${IMAGE:-bba9dc4d2413}"
# 150 s 删除时刻位于第3个session中部；运行到session 103时，
# session 4..103 恰好提供100个完整的永久移除观测窗口。
TARGET_SESSIONS="${TARGET_SESSIONS:-103}"
POLL_SECONDS="${POLL_SECONDS:-2}"
NAME_PREFIX="${NAME_PREFIX:-lifelong_s4_persistent_cylinder_removal}"
REMOVE_AFTER="${REMOVE_AFTER:-150.0}"

SEEDS=(1 2 3)
CONTAINERS=()
RUN_IDS=()

die() {
  echo "ERROR: $*" >&2
  exit 1
}

command -v podman >/dev/null || die "podman is not installed"
podman image exists "${IMAGE}" || die "container image not found: ${IMAGE}"
[[ "${TARGET_SESSIONS}" =~ ^[1-9][0-9]*$ ]] || \
  die "TARGET_SESSIONS must be a positive integer"
[[ "${REMOVE_AFTER}" =~ ^[0-9]+([.][0-9]+)?$ ]] || \
  die "REMOVE_AFTER must be a non-negative number"
[[ -f "${HOST_WORKSPACE}/devel/setup.zsh" ]] || \
  die "workspace is not built: devel/setup.zsh is missing"
[[ -f "${HOST_WORKSPACE}/experiments/configs/formal_v1_accelerated.yaml" ]] || \
  die "formal experiment matrix is missing"
[[ -f "${HOST_WORKSPACE}/src/lifelong_map_maintain/config/formal_patrol.yaml" ]] || \
  die "whole-map patrol configuration is missing"
[[ -f "${HOST_WORKSPACE}/src/lifelong_map_maintain/launch/tb3_persistent_cylinder_removal_test.launch" ]] || \
  die "S4 launch file is missing"

# 所有正式 run 必须绑定到同一个干净、可追溯的 Git 版本。
if [[ -n "$(git -C "${HOST_WORKSPACE}" status --porcelain=v1)" ]]; then
  git -C "${HOST_WORKSPACE}" status --short >&2
  die "Git worktree is dirty; commit or remove the listed changes first"
fi

COMMIT="$(git -C "${HOST_WORKSPACE}" rev-parse --short HEAD)"
echo "Starting parallel S4 persistent-removal experiments from commit ${COMMIT}"
echo "Image: ${IMAGE}; target sessions per run: ${TARGET_SESSIONS}"
echo "Protocol: 2 baseline + 1 removal-boundary + 100 complete removal sessions"
echo "Object: unit_cylinder; remove=${REMOVE_AFTER}s; patrol=formal_patrol.yaml"

shutdown_workers() {
  echo
  echo "Requesting graceful shutdown of active S4 workers..."
  if (( ${#CONTAINERS[@]} == 0 )); then
    return
  fi
  local container
  for container in "${CONTAINERS[@]}"; do
    if podman container exists "${container}" && \
       [[ "$(podman inspect --format '{{.State.Running}}' "${container}")" == true ]]; then
      podman kill --signal INT "${container}" >/dev/null || true
    fi
  done
}
trap shutdown_workers INT TERM

cleanup_on_error() {
  local status="$?"
  if (( status != 0 )); then
    shutdown_workers
  fi
}
trap cleanup_on_error EXIT

prepare_container_name() {
  local container="$1"
  if ! podman container exists "${container}"; then
    return
  fi

  local running=false
  running="$(podman inspect --format '{{.State.Running}}' \
    "${container}" 2>/dev/null || echo false)"
  if [[ "${running}" == true ]]; then
    die "container is already running: ${container}"
  fi

  echo "Removing stopped or stale container record: ${container}"
  podman rm --force --ignore "${container}" >/dev/null 2>&1 || \
    die "cannot remove stale container record: ${container}"
  if podman container exists "${container}"; then
    die "container name is still reserved after cleanup: ${container}"
  fi
}

# 先检查全部名称和结果路径，避免只启动一部分 seed。
for seed in "${SEEDS[@]}"; do
  seed_padded="$(printf '%04d' "${seed}")"
  run_id="formal_v1a_S04_P_seed${seed_padded}"
  container="${NAME_PREFIX}_seed${seed}"
  result_dir="${HOST_WORKSPACE}/experiments/results/${run_id}"
  [[ ! -e "${result_dir}" ]] || die "result already exists: ${result_dir}"
  prepare_container_name "${container}"
done

start_worker() {
  local seed="$1"
  local seed_padded
  seed_padded="$(printf '%04d' "${seed}")"
  local run_id="formal_v1a_S04_P_seed${seed_padded}"
  local container="${NAME_PREFIX}_seed${seed}"

  # 不使用 --net=host：三个容器的 ROS master 和 Gazebo 端口彻底隔离。
  # 不使用 cpuset：兼容未开放 cpuset controller 的 rootless Podman。
  if ! podman run -d \
    --name "${container}" \
    --security-opt label=disable \
    --volume "${HOST_WORKSPACE}:${CONTAINER_WORKSPACE}:rw" \
    --workdir "${CONTAINER_WORKSPACE}" \
    --env TURTLEBOT3_MODEL=burger \
    "${IMAGE}" \
    zsh -lc "source devel/setup.zsh && exec python3 \
src/lifelong_map_maintain/scripts/run_experiment.py \
--run-id ${run_id} \
--method proposed \
--scenario S04_persistent_removal \
--seed ${seed} \
--config src/lifelong_map_maintain/config/default.yaml \
--scenario-config experiments/configs/formal_v1_accelerated.yaml \
--launch-file tb3_persistent_cylinder_removal_test.launch \
--strict-integrity \
--launch-arg gui:=false \
--launch-arg rviz:=false \
--launch-arg run_auto_patrol:=true \
--launch-arg patrol_config:=${CONTAINER_WORKSPACE}/src/lifelong_map_maintain/config/formal_patrol.yaml \
--launch-arg removal_model_name:=unit_cylinder \
--launch-arg remove_after:=${REMOVE_AFTER}" >/dev/null; then
    podman rm -f "${container}" >/dev/null 2>&1 || true
    die "failed to start worker container: ${container}"
  fi

  CONTAINERS+=("${container}")
  RUN_IDS+=("${run_id}")
  echo "Started ${container}: seed=${seed}, run=${run_id}"
}

monitor_worker() {
  local container="$1"
  local run_id="$2"
  local sessions_file="${HOST_WORKSPACE}/experiments/results/${run_id}/session_log/sessions.jsonl"
  local previous=-1

  while true; do
    local running=false
    if podman container exists "${container}"; then
      running="$(podman inspect --format '{{.State.Running}}' "${container}")"
    fi
    local count=0
    [[ -f "${sessions_file}" ]] && count="$(wc -l < "${sessions_file}")"
    if (( count != previous )); then
      echo "[${run_id}] sessions ${count}/${TARGET_SESSIONS}"
      previous="${count}"
    fi

    if (( count >= TARGET_SESSIONS )); then
      echo "[${run_id}] target reached; requesting graceful shutdown"
      podman kill --signal INT "${container}" >/dev/null
      break
    fi
    if [[ "${running}" != true ]]; then
      echo "[${run_id}] worker exited early at ${count} sessions" >&2
      break
    fi
    sleep "${POLL_SECONDS}"
  done

  while podman container exists "${container}" && \
        [[ "$(podman inspect --format '{{.State.Running}}' "${container}")" == true ]]; do
    sleep 1
  done
}

for seed in "${SEEDS[@]}"; do
  start_worker "${seed}"
done

MONITOR_PIDS=()
for index in "${!CONTAINERS[@]}"; do
  monitor_worker "${CONTAINERS[index]}" "${RUN_IDS[index]}" &
  MONITOR_PIDS+=("$!")
done
for pid in "${MONITOR_PIDS[@]}"; do
  wait "${pid}"
done

echo
echo "Final S4 verification"
FAILED=0
for index in "${!CONTAINERS[@]}"; do
  container="${CONTAINERS[index]}"
  run_id="${RUN_IDS[index]}"
  run_dir="${HOST_WORKSPACE}/experiments/results/${run_id}"
  sessions=0
  [[ -f "${run_dir}/session_log/sessions.jsonl" ]] && \
    sessions="$(wc -l < "${run_dir}/session_log/sessions.jsonl")"
  integrity="MISSING"
  if [[ -f "${run_dir}/integrity_report.json" ]]; then
    integrity="$(python3 -c \
      'import json,sys; print(json.load(open(sys.argv[1]))["status"])' \
      "${run_dir}/integrity_report.json")"
  fi
  exit_code="$(podman inspect --format '{{.State.ExitCode}}' \
    "${container}" 2>/dev/null || echo unknown)"
  echo "${run_id}: sessions=${sessions}, integrity=${integrity}, container_exit=${exit_code}"
  if (( sessions < TARGET_SESSIONS )) || [[ "${integrity}" != PASS ]] || \
     [[ "${exit_code}" != 0 ]]; then
    FAILED=1
  fi
done

if (( FAILED )); then
  echo "One or more S4 runs failed; containers were retained for logs." >&2
  exit 1
fi

echo "All three S4 runs passed; containers were retained for audit."
