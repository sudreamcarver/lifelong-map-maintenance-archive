# Fixed-duration box experiment

This is the first end-to-end metric pipeline for the temporal benchmark. It is
an integration experiment, not a final paper parameterization.

## Run

Use a unique run ID. The dedicated launch derives the result directory from
that ID, enables navigation and the evaluator, and loads `fast_demo.yaml`.

```bash
roslaunch lifelong_map_maintain tb3_transient_box_test.launch \
  run_id:=transient_box_seed0001 \
  box_spawn_after:=20.0 \
  box_lifetime:=60.0
```

Drive the robot so that the laser observes the box before, during, and after
the event. A session that straddles a spawn/delete event is marked as a boundary
session and excluded from event-level latency/maximum calculations.

## Ground truth

The controller publishes `/experiment/ground_truth_event` only after Gazebo
reports a successful spawn/delete operation. The evaluator rasterizes the
configured 0.5 m square footprint using the exact reference-map geometry.

For each completed session:

- prediction: cells free in `/map` and occupied in `planning_map`;
- stable commit: cells free in `/map` and occupied in `localization_map`;
- strict truth: cell centers inside the configured box footprint;
- evaluation ROI: footprint expanded by 0.5 m.

The transient experiment reports planning-map precision, recall, F1 and IoU
while the box exists, and ghost area after it is deleted. Any stable committed
cell in the box footprint sets `false_stable_commit=true`.

Every session also compares the complete maintained localization map with the
immutable `/map`. For the static/transient scenarios, any changed reference
cell or nonzero map version is unexpected. The exported global fields are:

- `global_added_cells`;
- `global_removed_cells`;
- `global_modified_area_m2`;
- `unexpected_map_version_change`.

### One-cell reference-boundary tolerance

The evaluator keeps every raw difference above, then classifies differences
within one grid cell of a free/occupied reference boundary separately. The
default is evaluation-only and does not alter evidence, maps, FSM state or map
versions:

```text
boundary_tolerance_cells = 1
effective change = raw change - boundary-side change
```

Per-session output additionally contains:

- `boundary_added_cells`, `boundary_removed_cells`;
- `effective_global_added_cells`, `effective_global_removed_cells`;
- `effective_global_modified_area_m2`.

The experiment summary contains the corresponding maximum values as well as
`boundary_tolerance_cells` and `boundary_tolerance_m`. Raw and effective values
must both be reported; the tolerance is not permission to discard the original
map-version event. Override it only for a predeclared sensitivity analysis:

```bash
roslaunch lifelong_map_maintain tb3_transient_box_test.launch \
  run_id:=transient_box_no_tolerance_seed0001 \
  boundary_tolerance_cells:=0
```

`box_hit_endpoints` and `box_hit_scans` are computed directly from `/scan` and
the `map -> laser` transform. They distinguish an algorithmic miss from a box
that was never actually observed.

### Same-surface revisit overlap

Laser endpoints inside the box footprint are rasterized with the reference-map
geometry and classified as west, east, south or north box-surface cells. A
revisit compares the current session with the most recent non-empty observation
of the same surface; switching to a different surface does not create an
artificial zero-IoU comparison.

Per-session fields are:

- `box_observed_cells`: unique box-surface cells hit in this session;
- `revisit_surface_count`: surfaces with an earlier observation to compare;
- `revisited_cells`: cells shared with the previous same-surface observation;
- `new_observed_cells`: cells not in that previous observation;
- `revisit_cell_iou`: micro IoU across all same-surface comparisons in the
  session; empty for a surface's first observation.

`event_metrics.json` reports `revisit_comparisons`,
`mean_revisit_cell_iou`, `median_revisit_cell_iou`, and
`surface_mean_revisit_cell_iou`. These metrics measure rasterized observation
repeatability; they do not change temporal memory or promotion decisions.

## Output

```text
<result_dir>/
  events.json
  session_metrics.csv
  semantic_deltas.jsonl
  event_metrics.json
  maps/planning_NNNN.pgm
  maps/localization_NNNN.pgm
  truth/box_NNNN.pgm
```

`fast_demo.yaml` compresses temporal thresholds into minutes. Results from this
configuration demonstrate software behavior only and must not be used as the
paper's primary quantitative result.

## Export the maintained reference map

The node publishes the current formal version on
`/lifelong_map_update/reference_map`. Save it at any time using the private
service configured by `map_output_prefix`:

```bash
rosservice call /lifelong_map_update/save_map "{}"
```

The service writes `<prefix>.pgm` and `<prefix>.yaml`. Set
`auto_save_map_versions:=true` to additionally write
`<prefix>_v000001.{pgm,yaml}` whenever the formal map version changes.
