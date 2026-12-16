# Reproducibility archive

**Manuscript:** *Multi-Scale Temporal Memory for Lifelong 2D Occupancy Map Maintenance*
(prepared for submission to *Robotica*)

This folder is a self-contained archive of the implementation, experiment
configuration, derived data bundle, figure-generation scripts, and manuscript
source. It is intended to be uploaded to GitHub and archived at a persistent
repository (for example, Zenodo) to obtain a DOI.

## Repository layout

| Path | Description |
| --- | --- |
| `src/` | ROS Noetic / C++14 maintenance library (`lifelong_map_maintain`) and supporting packages |
| `experiments/` | Experiment launch/analysis scripts, configuration files, manifests, and raw result directories |
| `paper_data/experiment_data_bundle/` | Derived paper data bundle: aggregate tables, per-run reports, session metrics, manifests, integrity reports, selected figure sources |
| `paper_data/experiment_data_bundle/tables/external_comparison_runs.csv` | Per-run external-comparison metrics for Proposed, Stefanini (2022), and CSMUL backend (three repeats per sequence) |
| `paper/figures/` | Generated figure PDF/PNG files and alignment metadata |
| `paper/scripts/` | Figure-generation and restyling scripts |
| `paper/ROB/paper/` | English manuscript LaTeX source, figures, bibliography, Robotica class/style files, and compiled PDF |
| `LICENSE` | GNU General Public License v2.0 (software license inherited from the project) |

## Software environment

- Ubuntu 20.04 (containers), ROS Noetic, C++14
- Python 3.8.10; Python packages used by analysis/figure scripts include `numpy`, `matplotlib`, `pyyaml`, and `Pillow`
- Gazebo and TurtleBot3 simulation assets (contained in `src/lifelong_map_maintain`)
- The archived runs were executed in Linux x86-64 containers via `podman`; see the manuscript §4.2 for hardware details

## Building and reproduction

1. **Maintenance library and ROS adapter**

   The catkin packages live in `src/`. On a ROS Noetic workstation, place or
   symlink `src/` as the `src/` directory of a catkin workspace and build with
   `catkin build` (or `catkin_make`). See
   `src/lifelong_map_maintain/README.md` for package-specific instructions.

2. **Re-run experiments**

   Experiment driver scripts and configuration files are under `experiments/`.
   Formal configurations use `experiments/configs/formal_v1_accelerated.yaml`.
   The external comparison includes three Stefanini replays and three CSMUL
   backend replays per sequence. Raw run outputs are preserved in
   `experiments/results/`.

3. **Derived metrics and tables**

   The paper-ready tables and per-run records are in
   `paper_data/experiment_data_bundle/`. In particular:
   - `tables/group_summary.csv` — aggregate statistics by experiment group;
   - `tables/run_metrics.csv` — one row per selected formal run;
   - `tables/integrity.csv` — artifact-integrity status;
   - `run_records/<run_id>/` — manifest, run status, integrity report,
     unified report, effective parameters, session metrics, and selected
     per-run summaries.

4. **Rebuild the manuscript**

   ```bash
   cd paper/ROB/paper
   ./build.sh
   ```

   The script runs pdfLaTeX and BibTeX four times and writes `main.pdf` using
   the Robotica `ROB-New.cls` template and `roblike.bst` style.

5. **Regenerate Figure 7 (external comparison)**

   ```bash
   python3 paper/scripts/generate_external_comparison_robotica.py
   ```

   This reads `paper_data/experiment_data_bundle/tables/external_comparison_runs.csv` and writes the
   gray-scale, print-safe comparison figure to
   `paper/ROB/paper/figures/fig09_external_comparison.pdf` (plus PNG and SVG).
   Other publication figures can be regenerated from the archived data using
   `paper/scripts/generate_publication_figures.py`; the styling used for the
   final manuscript figures is implemented in
   `paper/scripts/restyle_ras_all_figures.py`.

## Data notes

- The formal archive contains 42 runs across 14 groups (seven controlled
  groups and seven LILocBench profile configurations), with three repeats per
  group. The external comparison adds 12 runs, giving 54 runs in total.
- `lilocbench_lt_changes0_conservative_P_seed0001` has a logged integrity
  warning (discontinuous/duplicated session identifiers and one orphan
  semantic delta); its algorithm-level zero-update result agrees with seeds 2
  and 3. See `paper_data/experiment_data_bundle/README.md`.
- LILocBench raw ROS bags are not redistributed in this archive. Obtain them
  from the benchmark authors under their stated license:
  N. Trekel, T. Guadagnino, T. Läbe, L. Wiesmann, P. Aguiar, J. Behley, and
  C. Stachniss, “Benchmark for evaluating long-term localization in indoor
  environments under substantial static and dynamic scene changes,”
  *IROS* 2025, pp. 10770–10777.
- Reference-relative additions/removals on `lt_changes_0` and
  `lt_changes_dynamics_0` measure update magnitude rather than dense
  object-level ground truth.

## Licensing

The repository includes the project's GNU General Public License v2.0
(`LICENSE`) for the software. Before public release, add an explicit data
license if the derived data and result bundle are intended to be distributed
under different terms (for example, CC BY 4.0).
