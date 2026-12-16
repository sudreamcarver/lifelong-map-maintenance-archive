#!/usr/bin/env python3
"""Offline, method-agnostic evaluation of recorded session artifacts."""

import argparse
import csv
import json
import pathlib
import statistics
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from experiment_common import (
    atomic_json, boundary_bands, classification_counts, compatible,
    dilate, read_grid)


COLUMNS = [
    "session_id", "start_time", "end_time", "active_event_count",
    "addition_target_cells", "removal_target_cells",
    "predicted_addition_cells", "predicted_removal_cells",
    "strict_add_tp", "strict_add_fp", "strict_add_fn",
    "strict_add_precision", "strict_add_recall", "strict_add_f1",
    "strict_add_iou",
    "tolerant_add_tp", "tolerant_add_fp", "tolerant_add_fn",
    "tolerant_add_precision", "tolerant_add_recall", "tolerant_add_f1",
    "tolerant_add_iou",
    "strict_remove_tp", "strict_remove_fp", "strict_remove_fn",
    "strict_remove_precision", "strict_remove_recall", "strict_remove_f1",
    "strict_remove_iou",
    "tolerant_remove_tp", "tolerant_remove_fp", "tolerant_remove_fn",
    "tolerant_remove_precision", "tolerant_remove_recall",
    "tolerant_remove_f1", "tolerant_remove_iou",
    "global_false_addition_cells", "global_false_removal_cells",
    "effective_false_addition_cells", "effective_false_removal_cells",
    "modified_area_m2", "map_version", "delta_entries", "update_ms",
]


def load_jsonl(path):
    values = []
    with pathlib.Path(path).open(encoding="utf-8") as stream:
        for line_number, line in enumerate(stream, 1):
            if not line.strip():
                continue
            try:
                values.append(json.loads(line))
            except ValueError as exception:
                raise RuntimeError(
                    "invalid JSON at {}:{}: {}".format(
                        path, line_number, exception))
    return values


def active_events(events, timestamp):
    return [
        event for event in events
        if float(event["start_time"]) <= timestamp
        and (event.get("end_time") is None
             or timestamp < float(event["end_time"]))
    ]


def occupancy_changes(reference, output):
    additions, removals = set(), set()
    for cell_id, (old, new) in enumerate(
            zip(reference["data"], output["data"])):
        if 0 <= old < 50 and new >= 65:
            additions.add(cell_id)
        elif old >= 65 and 0 <= new < 50:
            removals.add(cell_id)
    return additions, removals


def prefix_metrics(prefix, values):
    return {
        "{}_{}".format(prefix, key): value
        for key, value in values.items()
    }


def mean_or_none(values):
    values = list(values)
    return statistics.mean(values) if values else None


def validate_snapshot_stamp(snapshot, end_time, tolerance, kind, session_id):
    if abs(float(snapshot["stamp"]) - end_time) > tolerance:
        raise RuntimeError(
            "{} snapshot is not synchronized in session {}: "
            "stamp={} end_time={}".format(
                kind, session_id, snapshot["stamp"], end_time))


def semantic_milestones(events, deltas, sessions, width, height,
                        tolerance_cells, candidate_min_cells=3):
    """Reconstruct event-local FSM milestones from recorded semantic deltas."""
    session_end = {
        int(session["session_id"]): float(session["end_time"])
        for session in sessions
    }
    states = {event["event_id"]: {} for event in events}
    result = {
        event["event_id"]: {
            "candidate_detected": False,
            "candidate_detection_latency_s": None,
            "semi_static_promoted": False,
            "planning_promotion_latency_s": None,
            "reference_committed": False,
            "reference_commit_latency_s": None,
        }
        for event in events
    }
    regions = {
        event["event_id"]: dilate(
            set(event.get("cell_ids", [])), width, height, tolerance_cells)
        for event in events
    }
    for delta in sorted(
            deltas, key=lambda value: int(value.get("source_session_id", -1))):
        session_id = int(delta.get("source_session_id", -1))
        if session_id not in session_end:
            continue
        timestamp = session_end[session_id]
        for event in events:
            start = float(event["start_time"])
            end = event.get("end_time")
            if timestamp < start or (end is not None
                                     and timestamp >= float(end)):
                continue
            event_id = event["event_id"]
            polarity = event["polarity"]
            candidate_state = 1 if polarity == "ADDITION" else 4
            semi_static_state = 2 if polarity == "ADDITION" else 5
            committed_state = 3 if polarity == "ADDITION" else 0
            expected_reference = 1 if polarity == "ADDITION" else 0
            matching = [
                entry for entry in delta.get("entries", [])
                if int(entry["cell_id"]) in regions[event_id]
            ]
            if not matching:
                continue
            for entry in matching:
                states[event_id][int(entry["cell_id"])] = int(
                    entry["new_publish_state"])
            milestone = result[event_id]
            candidate_count = sum(
                value == candidate_state
                for value in states[event_id].values())
            if (not milestone["candidate_detected"]
                    and candidate_count >= candidate_min_cells):
                milestone["candidate_detected"] = True
                milestone["candidate_detection_latency_s"] = timestamp - start
            if (not milestone["semi_static_promoted"]
                    and any(int(entry["new_publish_state"])
                            == semi_static_state for entry in matching)):
                milestone["semi_static_promoted"] = True
                milestone["planning_promotion_latency_s"] = timestamp - start
            if (not milestone["reference_committed"]
                    and any(int(entry["new_publish_state"])
                            == committed_state
                            and int(entry["new_reference_state"])
                            == expected_reference
                            and int(entry["old_reference_state"])
                            != expected_reference for entry in matching)):
                milestone["reference_committed"] = True
                milestone["reference_commit_latency_s"] = timestamp - start
    return result


def evaluate_run(result_dir, tolerance_cells=1, detection_recall=0.5,
                 snapshot_sync_tolerance=0.05, candidate_min_cells=3):
    result_dir = pathlib.Path(result_dir).expanduser().resolve()
    truth_dir = result_dir / "ground_truth"
    session_dir = result_dir / "session_log"
    truth = json.loads(
        (truth_dir / "ground_truth.json").read_text(encoding="utf-8"))
    reference = read_grid(truth_dir / truth["reference_snapshot"])
    sessions = load_jsonl(session_dir / "sessions.jsonl")
    if not sessions:
        raise RuntimeError("session log is empty")
    width, height = int(reference["width"]), int(reference["height"])
    resolution = float(reference["resolution"])
    free_boundary, occupied_boundary = boundary_bands(
        reference, tolerance_cells)
    rows = []
    event_state = {
        event["event_id"]: {
            "detected_at": None,
            "recovered_at": None,
            "max_tolerant_recall": 0.0,
        }
        for event in truth["events"]
    }
    delta_path = session_dir / "algorithm_deltas.jsonl"
    deltas = load_jsonl(delta_path) if delta_path.is_file() else []
    milestones = semantic_milestones(
        truth["events"], deltas, sessions, width, height, tolerance_cells,
        candidate_min_cells=max(1, int(candidate_min_cells)))
    semantic_available = all(session.get("semantic_stages_available", True)
                             for session in sessions)
    if not semantic_available:
        for milestone in milestones.values():
            for key in milestone:
                milestone[key] = None

    for session in sessions:
        planning = read_grid(
            session_dir / session["artifacts"]["planning"])
        localization = read_grid(
            session_dir / session["artifacts"]["localization"])
        end_time = float(session["end_time"])
        for kind, snapshot in (
                ("planning", planning),
                ("localization", localization),
                ("reference", read_grid(
                    session_dir / session["artifacts"]["reference"]))):
            validate_snapshot_stamp(
                snapshot, end_time, snapshot_sync_tolerance, kind,
                session["session_id"])
        if not compatible(reference, planning):
            raise RuntimeError(
                "planning geometry mismatch in session {}".format(
                    session["session_id"]))
        if not compatible(reference, localization):
            raise RuntimeError(
                "localization geometry mismatch in session {}".format(
                    session["session_id"]))
        active = active_events(truth["events"], end_time)
        addition_target, removal_target = set(), set()
        for event in active:
            cells = set(event.get(
                "observable_cell_ids", event["cell_ids"]))
            if event["polarity"] == "ADDITION":
                addition_target.update(cells)
            else:
                removal_target.update(cells)
        predicted_add, predicted_remove = occupancy_changes(
            reference, planning)
        strict_add = classification_counts(
            predicted_add, addition_target, width, height, 0)
        tolerant_add = classification_counts(
            predicted_add, addition_target, width, height, tolerance_cells)
        strict_remove = classification_counts(
            predicted_remove, removal_target, width, height, 0)
        tolerant_remove = classification_counts(
            predicted_remove, removal_target, width, height, tolerance_cells)

        for event in truth["events"]:
            state = event_state[event["event_id"]]
            target = set(event.get(
                "observable_cell_ids", event["cell_ids"]))
            predicted = (predicted_add if event["polarity"] == "ADDITION"
                         else predicted_remove)
            event_metrics = classification_counts(
                predicted, target, width, height, tolerance_cells)
            start = float(event["start_time"])
            end = event.get("end_time")
            if start <= end_time and (end is None or end_time < float(end)):
                state["max_tolerant_recall"] = max(
                    state["max_tolerant_recall"],
                    event_metrics["recall"])
                if (state["detected_at"] is None
                        and event_metrics["recall"] >= detection_recall):
                    state["detected_at"] = end_time
            elif end is not None and end_time >= float(end):
                event_band = dilate(
                    target, width, height, tolerance_cells)
                if (state["detected_at"] is not None
                        and state["recovered_at"] is None
                        and not (predicted & event_band)):
                    state["recovered_at"] = end_time

        false_add = predicted_add - addition_target
        false_remove = predicted_remove - removal_target
        row = {
            "session_id": int(session["session_id"]),
            "start_time": float(session["start_time"]),
            "end_time": end_time,
            "active_event_count": len(active),
            "addition_target_cells": len(addition_target),
            "removal_target_cells": len(removal_target),
            "predicted_addition_cells": len(predicted_add),
            "predicted_removal_cells": len(predicted_remove),
            **prefix_metrics("strict_add", strict_add),
            **prefix_metrics("tolerant_add", tolerant_add),
            **prefix_metrics("strict_remove", strict_remove),
            **prefix_metrics("tolerant_remove", tolerant_remove),
            "global_false_addition_cells": len(false_add),
            "global_false_removal_cells": len(false_remove),
            "effective_false_addition_cells":
                len(false_add - free_boundary),
            "effective_false_removal_cells":
                len(false_remove - occupied_boundary),
            "modified_area_m2":
                (len(predicted_add) + len(predicted_remove))
                * resolution * resolution,
            "map_version": int(session["map_version"]),
            "delta_entries": int(session["delta_entries"]),
            "update_ms": float(session["timing_ms"]["total"]),
        }
        rows.append(row)

    output_csv = result_dir / "unified_session_metrics.csv"
    with output_csv.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=COLUMNS)
        writer.writeheader()
        writer.writerows(rows)

    event_metrics = []
    last_end_time = float(sessions[-1]["end_time"])
    for event in truth["events"]:
        state = event_state[event["event_id"]]
        milestone = milestones[event["event_id"]]
        detected_at = state["detected_at"]
        recovered_at = state["recovered_at"]
        event_end = event.get("end_time")
        event_metrics.append({
            "event_id": event["event_id"],
            "polarity": event["polarity"],
            "expected_class": event["expected_class"],
            "start_time": float(event["start_time"]),
            "end_time": event_end,
            "detection_latency_s": (
                detected_at - float(event["start_time"])
                if detected_at is not None else None),
            "detection_right_censored": detected_at is None,
            "detection_observation_s": (
                last_end_time - float(event["start_time"])
                if detected_at is None else None),
            "recovery_latency_s": (
                recovered_at - float(event_end)
                if recovered_at is not None and event_end is not None
                else None),
            "recovery_evaluable": (
                event_end is not None and detected_at is not None),
            "recovery_right_censored": (
                event_end is not None and detected_at is not None
                and recovered_at is None),
            "max_tolerant_recall": state["max_tolerant_recall"],
            **milestone,
        })
    active_addition_rows = [
        row for row in rows if row["addition_target_cells"] > 0]
    active_removal_rows = [
        row for row in rows if row["removal_target_cells"] > 0]
    report = {
        "schema_version": "1.0",
        "run_id": truth["run_id"],
        "scenario_id": truth["scenario_id"],
        "method_id": sessions[0]["method_id"],
        "semantic_stages_available": semantic_available,
        "output_layers_are_aliases": not semantic_available,
        "timing_scope": ("algorithm_session_total" if semantic_available
                         else "detectChanges_sum_per_sampling_window"),
        "session_count": len(rows),
        "event_count": len(event_metrics),
        "boundary_tolerance_cells": tolerance_cells,
        "detection_recall_threshold": detection_recall,
        "events": event_metrics,
        "aggregate": {
            # Event accuracy is undefined when a run contains no active
            # ground-truth cells. Static runs are described by false-change
            # counts below instead of assigning a perfect or zero F1.
            "mean_tolerant_add_f1": mean_or_none(
                row["tolerant_add_f1"] for row in active_addition_rows),
            "mean_tolerant_add_iou": mean_or_none(
                row["tolerant_add_iou"] for row in active_addition_rows),
            "mean_tolerant_remove_f1": mean_or_none(
                row["tolerant_remove_f1"] for row in active_removal_rows),
            "mean_tolerant_remove_iou": mean_or_none(
                row["tolerant_remove_iou"] for row in active_removal_rows),
            "max_global_false_addition_cells": max(
                row["global_false_addition_cells"] for row in rows),
            "max_global_false_removal_cells": max(
                row["global_false_removal_cells"] for row in rows),
            "mean_global_false_addition_cells": statistics.mean(
                row["global_false_addition_cells"] for row in rows),
            "mean_global_false_removal_cells": statistics.mean(
                row["global_false_removal_cells"] for row in rows),
            "max_effective_false_addition_cells": max(
                row["effective_false_addition_cells"] for row in rows),
            "max_effective_false_removal_cells": max(
                row["effective_false_removal_cells"] for row in rows),
            "sessions_with_planning_changes": sum(
                row["predicted_addition_cells"] > 0
                or row["predicted_removal_cells"] > 0 for row in rows),
            "mean_update_ms": statistics.mean(
                row["update_ms"] for row in rows),
            "max_update_ms": max(row["update_ms"] for row in rows),
            "final_map_version": rows[-1]["map_version"],
        },
        "artifacts": {
            "session_metrics": output_csv.name,
        },
    }
    atomic_json(result_dir / "unified_report.json", report)
    return report


def parse_args():
    parser = argparse.ArgumentParser()
    parser.add_argument("--result-dir", required=True)
    parser.add_argument("--boundary-tolerance-cells", type=int, default=1)
    parser.add_argument("--detection-recall", type=float, default=0.5)
    parser.add_argument("--snapshot-sync-tolerance", type=float, default=0.05)
    parser.add_argument("--candidate-min-cells", type=int, default=3)
    return parser.parse_args()


def main():
    args = parse_args()
    report = evaluate_run(
        args.result_dir,
        tolerance_cells=max(0, args.boundary_tolerance_cells),
        detection_recall=args.detection_recall,
        snapshot_sync_tolerance=max(0.0, args.snapshot_sync_tolerance),
        candidate_min_cells=max(1, args.candidate_min_cells))
    print(json.dumps(report, indent=2, sort_keys=True))


if __name__ == "__main__":
    main()
