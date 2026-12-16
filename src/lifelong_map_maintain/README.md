# lifelong_map_maintain

ROS Noetic / C++14 implementation of multi-scale temporal occupancy memory for
lifelong 2D map maintenance. The package separates a ROS-independent algorithm
core from the ROS adapter and an offline experiment pipeline.

## What it does

- Accumulates laser evidence over fixed-duration sessions instead of updating the
  map scan by scan.
- Maintains short-, mid-, and long-horizon Beta memories per cell with true-time
  confidence decay.
- Distinguishes observed occupied/free, occluded, unvisited, and uncertain
  cells, so missing observations are not treated as free space.
- Proposes addition and removal regions and advances them through a reversible
  hysteresis finite-state machine.
- Publishes a localization map, a planning map, and a stability mask;
  reference-map changes are committed atomically and recorded as versioned
  semantic deltas.
- Exports session results, deltas, and optional versioned PGM/YAML maps for
  offline evaluation.

## Build

From the catkin workspace root:

```bash
source /opt/ros/noetic/setup.bash
catkin_make
source devel/setup.bash
```

## Run

Run the maintenance node against an existing map and scan topic:

```bash
roslaunch lifelong_map_maintain lifelong_map_update.launch \
  map_topic:=map scan_topic:=scan map_frame:=map session_duration:=60.0
```

Run the fixed-reference TurtleBot3/Gazebo temporal test (AMCL on `/map`,
move_base on the planning map):

```bash
export TURTLEBOT3_MODEL=burger
roslaunch lifelong_map_maintain tb3_temporal_test.launch \
  run_id:=temporal_test_seed0001
```

Run the fixed-duration transient-box experiment:

```bash
roslaunch lifelong_map_maintain tb3_transient_box_test.launch \
  run_id:=transient_box_seed0001 \
  box_spawn_after:=20.0 box_lifetime:=60.0
```

Build or validate the static reference map without starting the maintenance
node:

```bash
roslaunch lifelong_map_maintain tb3_static_benchmark.launch run_algorithm:=false
```

Use `gui:=false rviz:=false` for headless runs. LILocBench and external-method
entries are `lilocbench_proposed_comparison.launch`,
`lilocbench_stefanini_comparison.launch`, and
`lilocbench_csmul_comparison.launch`; see `experiments/LILOCBENCH_COMPARISON.md`.

## ROS interface

Subscriptions:

- `map` (`nav_msgs/OccupancyGrid`) — initial reference map
- `scan` (`sensor_msgs/LaserScan`) — input scans
- `/tf` — scan frame to `map` frame at scan time

Private publications:

- `~localization_map` — localization view, updated only when a reference-map
  change is committed
- `~planning_map` — maintained map for planning
- `~reference_map` — current reference map
- `~stability_mask` — per-cell confidence/stability (`std_msgs/Float32MultiArray`)
- `~semantic_delta` — JSON delta for each committed change
- `~session_result` — JSON summary for each processed session
- `~save_map` — `std_srvs/Trigger` that writes the current map as PGM/YAML

The node uses TF for the robot pose. It does not subscribe to `/amcl_pose`; the
registration quality is supplied by the `registration_quality` parameter.

## Configuration

`config/default.yaml` contains the complete algorithm parameter set.
Additional profiles:

| File | Purpose |
|---|---|
| `default.yaml` | conservative baseline used by the paper's proposed runs |
| `fast_demo.yaml` | compressed-time demo profile |
| `formal_patrol.yaml` | waypoint patrol definition for formal runs |
| `box_patrol.yaml` | patrol definition for the transient-box experiment |
| `lilocbench_compressed_time.yaml` | compressed-time LILocBench profile |
| `lilocbench_fast_promotion.yaml` | fast-promotion LILocBench profile |
| `stefanini_original.yaml` | Stefanini (2022) external baseline |
| `stefanini_tb3_compatible.yaml` | Stefanini baseline with TB3 motion gating |
| `csmul.yaml` | reconstructed CSMUL backend |

Validate a configuration before a run:

```bash
python3 src/lifelong_map_maintain/scripts/validate_algorithm_config.py \
  src/lifelong_map_maintain/config/default.yaml
```

## Experiments

Formal runs go through the workspace-level wrapper, which writes an immutable
manifest, captures effective parameters, archives process status, and invokes
the offline evaluator:

```bash
python3 src/lifelong_map_maintain/scripts/run_experiment.py \
  --run-id S00_P_seed0001 \
  --method proposed \
  --scenario S00_static \
  --seed 1 \
  --config src/lifelong_map_maintain/config/default.yaml \
  --launch-file tb3_temporal_test.launch
```

See `experiments/README.md` and
`docs/UNIFIED_EXPERIMENT_PIPELINE.md` for the full data flow and artifact
checks.

## Documentation

- `docs/CORE_ALGORITHM_REFERENCE.md` — data structures, API, and execution flow
- `docs/UNIFIED_EXPERIMENT_PIPELINE.md` — logging, evaluation, and integrity
  checks
- `docs/BOX_EXPERIMENT_METRICS.md` — fixed-duration transient-box metrics
- `docs/CSMUL_REPRODUCTION.md` — reconstructed CSMUL backend and its limits
- `docs/MAP_COMPARISON_TOOL.md` — map diff tool
- `docs/EXPERIMENTAL_VALIDATION_PLAN.md` — claims and experimental protocol
- `docs/RESEARCH_ROADMAP.md` — original R0–R9 research plan

The research conception document is the workspace-root symlink
`multi_scale_temporal_memory_maps_idea.md` (target outside this repository).

## Tests

```bash
catkin_make run_tests_lifelong_map_maintain
python3 -m pytest src/lifelong_map_maintain/test
```

## License

MIT. See the workspace `LICENSE` file.
