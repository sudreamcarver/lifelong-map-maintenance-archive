
# Paper experiment data bundle

This directory is a derived paper-data bundle. It only copies reports, tables,
and selected figures from `experiments/results`; original experiment results are
not deleted, moved, or modified.

## Contents

- `tables/run_metrics.csv`: one row per selected formal run.
- `tables/group_summary.csv`: aggregate statistics by experiment group.
- `tables/group_summary.md`: compact table for manuscript drafting.
- `figures/`: selected heatmaps and final planning-map diff overlays.
- `figures/figure_sources.csv`: source path for each copied figure.
- `run_records/<run_id>/`: copied manifest, run status, integrity report,
  unified report, effective params, session metrics, and selected per-run
  analysis summaries.

## Interpretation notes

- LILocBench real-data experiments use the reference map as the baseline. For
  `lt_changes_0` and `lt_changes_dynamics_0`, dense hand-labeled long-term
  change masks are not included yet. Relative additions/removals against the
  reference map should therefore be interpreted as update magnitude, not as
  strict true/false positives.
- Boundary-associated updates in `static_0` Compressed-Time Profile are retained
  because they illustrate the time-compression trade-off. Conservative Profile
  is the primary static-safety result.
- Three seeds for the same rosbag are repeatability checks under identical input
  data, not independent data collection sequences.
- `lilocbench_lt_changes0_conservative_P_seed0001` is included in the paper
  aggregates with a logger warning. Its original integrity report remains
  `FAIL` because of a discontinuous/duplicated session ID and an orphan delta;
  its algorithm-level zero-update conclusion agrees with seeds 2 and 3.

## Selected experiment groups

- `sim_static_baseline`: `formal_v1a_S00_P_seed*`
- `sim_transient_D01`: `formal_v1a_S02_D01_P_seed*`
- `sim_transient_D03`: `formal_v1a_S02_D03_P_seed*`
- `sim_transient_D10`: `formal_v1a_S02_D10_P_seed*`
- `sim_transient_D50`: `formal_v1a_S02_D50_P_seed*`
- `sim_permanent_addition`: `formal_v1a_S03_P_seed*`
- `sim_permanent_removal`: `formal_v1a_S04_P_seed*`
- `lilocbench_static0_conservative`: `lilocbench_static0_P_seed*`
- `lilocbench_static0_compressed_time`: `lilocbench_static0_compressed_time_P_seed*`
- `lilocbench_dynamics0_heavy_dynamic`: `lilocbench_dynamics0_heavy_dynamic_P_seed*`
- `lilocbench_lt_changes0_conservative`: `lilocbench_lt_changes0_conservative_P_seed*`
- `lilocbench_lt_changes0_compressed_time`: `lilocbench_lt_changes0_compressed_time_P_seed*`
- `lilocbench_lt_changes_dynamics0_conservative`: `lilocbench_lt_changes_dynamics0_conservative_P_seed*`
- `lilocbench_lt_changes_dynamics0_compressed_time`: `lilocbench_lt_changes_dynamics0_compressed_time_P_seed*`

Generated at: 2026-09-15T07:37:06.742111+00:00
Workspace: /home/carver/Documents/2-d_map_matain
