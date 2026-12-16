# Experiment workspace

This directory holds experiment protocols, launch wrappers, and generated run
artifacts.

```text
experiments/
  configs/                    # protocol and method/scenario configuration
    formal_v1_accelerated.yaml
  results/                    # one directory per run; formal artifacts retained
  tests/                      # experiment-level tests
  run_*.sh                    # batch entry points
```

Selected formal results are versioned in place under `results/`. Local
development and exploratory runs may remain untracked; do not assume that every
result directory is committed or reproducible without checking its manifest.

## Create a run

Create a manifest only:

```bash
python3 src/lifelong_map_maintain/scripts/create_run_manifest.py \
  --run-id S00_P_seed0001 \
  --method proposed \
  --scenario S00_static \
  --seed 1 \
  --config src/lifelong_map_maintain/config/default.yaml
```

Prefer the wrapper for ROS runs. It creates the immutable manifest, validates
the configuration, captures effective ROS parameters, archives the process
status, and runs the offline evaluator and integrity check:

```bash
python3 src/lifelong_map_maintain/scripts/run_experiment.py \
  --run-id S00_P_seed0001 \
  --method proposed \
  --scenario S00_static \
  --seed 1 \
  --config src/lifelong_map_maintain/config/default.yaml \
  --launch-file tb3_temporal_test.launch
```

The wrapper refuses to overwrite an existing run ID. See
`src/lifelong_map_maintain/docs/UNIFIED_EXPERIMENT_PIPELINE.md` for the data
flow and artifact contract.

## Validate a run

```bash
python3 src/lifelong_map_maintain/scripts/validate_run_artifacts.py \
  --run-dir experiments/results/S00_P_seed0001
```

Use `--strict` for paper runs so reproducibility warnings, including a dirty Git
worktree, produce a non-zero exit status.

## Formal protocol

`configs/formal_v1_accelerated.yaml` is the frozen protocol referenced by the
formal run manifests. LILocBench and external-method procedures are documented
in `LILOCBENCH_COMPARISON.md`.
