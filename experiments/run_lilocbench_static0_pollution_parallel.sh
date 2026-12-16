#!/usr/bin/env bash
# 并行执行 LILocBench static_0 静态地图污染实验（seed 1/2/3）。
#
# 实验流程：
#   1. 三个容器分别启动独立的 ROS master，不共享 host 网络；
#   2. 每个容器加载同一张 LILocBench reference.yaml；
#   3. 回放同一个 static_0.bag，并通过 AMCL 生成 map -> odom；
#   4. 地图维护算法每 5 秒形成一个 Session；
#   5. bag 到达 EOF 后 launch 自动退出，统一 runner 生成离线评估与
#      完整性报告；
#   6. 三个 seed 使用完全相同的实测数据，作用是验证算法重复性，不应
#      在论文中描述成三个独立采集序列。
#
# 默认以 0.25 倍墙钟速度回放。ROS 时间戳不会被缩放，算法仍看到原始
# 5 秒 Session 和真实采集间隔；降低回放速度只是避免三个并行容器因
# CPU 竞争积压扫描。
#
# 正式结果不允许覆盖。启动前应提交实验代码和 reference map；bag 文件
# 由 manifest 记录 SHA-256，不提交到 Git。

set -Eeuo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
HOST_WORKSPACE="$(cd -- "${SCRIPT_DIR}/.." && pwd)"
CONTAINER_WORKSPACE="/root/2D_lifelong_map_matain"

IMAGE="${IMAGE:-bba9dc4d2413}"
PLAYBACK_RATE="${PLAYBACK_RATE:-0.25}"
SESSION_DURATION="${SESSION_DURATION:-5.0}"
EXPECTED_MIN_SESSIONS="${EXPECTED_MIN_SESSIONS:-115}"
POLL_SECONDS="${POLL_SECONDS:-5}"
NAME_PREFIX="${NAME_PREFIX:-lifelong_lilocbench_static0_pollution}"
BAG_BASENAME="${BAG_BASENAME:-static_0.bag}"
SCENARIO_ID="${SCENARIO_ID:-LILOC_STATIC_0}"
RUN_ID_PREFIX="${RUN_ID_PREFIX:-lilocbench_static0_P}"
EXPERIMENT_LABEL="${EXPERIMENT_LABEL:-LILocBench static_0 pollution}"
CONFIG_BASENAME="${CONFIG_BASENAME:-default.yaml}"
ALGORITHM_VERSION="${ALGORITHM_VERSION:-v1.0.0}"

HOST_BAG="${HOST_WORKSPACE}/bag/${BAG_BASENAME}"
HOST_MAP="${HOST_WORKSPACE}/lilocbench/map/reference.yaml"
HOST_CONFIG="${HOST_WORKSPACE}/src/lifelong_map_maintain/config/${CONFIG_BASENAME}"
CONTAINER_BAG="${CONTAINER_WORKSPACE}/bag/${BAG_BASENAME}"
CONTAINER_MAP="${CONTAINER_WORKSPACE}/lilocbench/map/reference.yaml"
CONTAINER_CONFIG="${CONTAINER_WORKSPACE}/src/lifelong_map_maintain/config/${CONFIG_BASENAME}"
LAUNCH_FILE="${LAUNCH_FILE:-lilocbench_static_map_pollution_test.launch}"

SEEDS=(1 2 3)
CONTAINERS=()
RUN_IDS=()

die() {
  echo "ERROR: $*" >&2
  exit 1
}

is_nonnegative_number() {
  [[ "$1" =~ ^[0-9]+([.][0-9]+)?$ ]]
}

command -v podman >/dev/null || die "podman is not installed"
podman image exists "${IMAGE}" || die "container image not found: ${IMAGE}"
[[ -f "${HOST_WORKSPACE}/devel/setup.zsh" ]] || \
  die "workspace is not built: devel/setup.zsh is missing"
[[ -f "${HOST_BAG}" ]] || die "input bag is missing: ${HOST_BAG}"
[[ -f "${HOST_MAP}" ]] || die "reference map YAML is missing: ${HOST_MAP}"
[[ -f "${HOST_CONFIG}" ]] || die "config file is missing: ${HOST_CONFIG}"
[[ -f "${HOST_WORKSPACE}/lilocbench/map/reference.pgm" ]] || \
  die "reference map image is missing"
[[ -f "${HOST_WORKSPACE}/src/lifelong_map_maintain/launch/${LAUNCH_FILE}" ]] || \
  die "launch file is missing: ${LAUNCH_FILE}"
is_nonnegative_number "${PLAYBACK_RATE}" || \
  die "PLAYBACK_RATE must be a positive number"
is_nonnegative_number "${SESSION_DURATION}" || \
  die "SESSION_DURATION must be a positive number"
[[ "${PLAYBACK_RATE}" != 0 && "${PLAYBACK_RATE}" != 0.0 ]] || \
  die "PLAYBACK_RATE must be greater than zero"
[[ "${SESSION_DURATION}" != 0 && "${SESSION_DURATION}" != 0.0 ]] || \
  die "SESSION_DURATION must be greater than zero"
[[ "${EXPECTED_MIN_SESSIONS}" =~ ^[1-9][0-9]*$ ]] || \
  die "EXPECTED_MIN_SESSIONS must be a positive integer"
[[ "${POLL_SECONDS}" =~ ^[1-9][0-9]*$ ]] || \
  die "POLL_SECONDS must be a positive integer"

# 正式实验必须绑定到唯一且干净的 Git 版本。bag/*.bag 已被忽略，但
# launch、脚本和参考地图必须先提交。
if [[ -n "$(git -C "${HOST_WORKSPACE}" status --porcelain=v1)" ]]; then
  git -C "${HOST_WORKSPACE}" status --short >&2
  die "Git worktree is dirty; commit or remove the listed changes first"
fi

COMMIT="$(git -C "${HOST_WORKSPACE}" rev-parse --short HEAD)"
echo "Starting parallel ${EXPERIMENT_LABEL} experiments"
echo "Commit: ${COMMIT}; image: ${IMAGE}"
echo "Config: ${CONFIG_BASENAME}; algorithm version: ${ALGORITHM_VERSION}"
echo "Session: ${SESSION_DURATION}s; playback rate: ${PLAYBACK_RATE}x"
echo "Minimum expected sessions per run: ${EXPECTED_MIN_SESSIONS}"

shutdown_workers() {
  echo
  echo "Requesting graceful shutdown of active LILocBench workers..."
  local container
  for container in "${CONTAINERS[@]}"; do
    if podman container exists "${container}" && \
       [[ "$(podman inspect --format '{{.State.Running}}' \
          "${container}" 2>/dev/null || echo false)" == true ]]; then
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

# 在创建第一个容器前检查全部名称和输出路径，防止只启动部分 seed。
for seed in "${SEEDS[@]}"; do
  seed_padded="$(printf '%04d' "${seed}")"
  run_id="${RUN_ID_PREFIX}_seed${seed_padded}"
  container="${NAME_PREFIX}_seed${seed}"
  result_dir="${HOST_WORKSPACE}/experiments/results/${run_id}"
  [[ ! -e "${result_dir}" ]] || die "result already exists: ${result_dir}"
  prepare_container_name "${container}"
done

start_worker() {
  local seed="$1"
  local seed_padded
  seed_padded="$(printf '%04d' "${seed}")"
  local run_id="${RUN_ID_PREFIX}_seed${seed_padded}"
  local container="${NAME_PREFIX}_seed${seed}"

  # 不使用 --net=host，三个容器内部可各自使用 ROS 默认端口。
  # 不使用 cpuset，以兼容未开放 cpuset controller 的 rootless Podman。
  if ! podman run -d \
    --name "${container}" \
    --security-opt label=disable \
    --volume "${HOST_WORKSPACE}:${CONTAINER_WORKSPACE}:rw" \
    --workdir "${CONTAINER_WORKSPACE}" \
    "${IMAGE}" \
    zsh -lc "source devel/setup.zsh && exec python3 \
src/lifelong_map_maintain/scripts/run_experiment.py \
--run-id ${run_id} \
--method proposed \
--scenario ${SCENARIO_ID} \
--seed ${seed} \
--config ${CONTAINER_CONFIG} \
--algorithm-version ${ALGORITHM_VERSION} \
--input ${CONTAINER_BAG} \
--ground-truth ${CONTAINER_MAP} \
--launch-file ${LAUNCH_FILE} \
--strict-integrity \
--launch-arg bag_file:=${CONTAINER_BAG} \
--launch-arg map_file:=${CONTAINER_MAP} \
--launch-arg session_duration:=${SESSION_DURATION} \
--launch-arg playback_rate:=${PLAYBACK_RATE} \
--launch-arg rviz:=false" >/dev/null; then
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
      running="$(podman inspect --format '{{.State.Running}}' \
        "${container}" 2>/dev/null || echo false)"
    fi
    local count=0
    [[ -f "${sessions_file}" ]] && count="$(wc -l < "${sessions_file}")"
    if (( count != previous )); then
      echo "[${run_id}] sessions=${count}"
      previous="${count}"
    fi
    if [[ "${running}" != true ]]; then
      break
    fi
    sleep "${POLL_SECONDS}"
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
echo "Final ${EXPERIMENT_LABEL} verification"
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
  if (( sessions < EXPECTED_MIN_SESSIONS )) || \
     [[ "${integrity}" != PASS ]] || [[ "${exit_code}" != 0 ]]; then
    FAILED=1
  fi
done

if (( FAILED )); then
  echo "One or more ${EXPERIMENT_LABEL} runs failed; containers were retained for logs." >&2
  exit 1
fi

echo "All three ${EXPERIMENT_LABEL} runs passed; containers were retained for audit."
