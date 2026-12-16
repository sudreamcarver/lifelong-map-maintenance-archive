#!/usr/bin/env python3
"""Unit tests for the ROS-independent experiment evaluator."""

import gzip
import json
import pathlib
import sys
import tempfile
import unittest

SCRIPT_DIR = pathlib.Path(__file__).resolve().parents[1] / "scripts"
sys.path.insert(0, str(SCRIPT_DIR))

from experiment_common import (  # noqa: E402
    classification_counts,
    reference_state_counts,
)
from offline_evaluator import (  # noqa: E402
    evaluate_run, semantic_milestones, validate_snapshot_stamp,
)


def write_grid(path, data, stamp=0.0):
    value = {
        "frame_id": "map",
        "stamp": stamp,
        "resolution": 1.0,
        "width": 5,
        "height": 5,
        "origin": [0.0, 0.0, 0.0],
        "data": data,
    }
    with gzip.open(str(path), "wt", encoding="utf-8") as stream:
        json.dump(value, stream)


class MetricsTest(unittest.TestCase):
    def test_frozen_reference_state_counts(self):
        self.assertEqual(
            reference_state_counts([-1, 0, 64, 65, 100]),
            [2, 0, 0, 2, 0, 0, 0])

    def test_strict_and_tolerant_counts(self):
        strict = classification_counts({6, 7}, {7, 8}, 5, 5, 0)
        self.assertEqual(strict["tp"], 1)
        self.assertEqual(strict["fp"], 1)
        self.assertEqual(strict["fn"], 1)
        tolerant = classification_counts({6, 7}, {7, 8}, 5, 5, 1)
        self.assertEqual(tolerant["fp"], 0)
        self.assertEqual(tolerant["fn"], 0)
        self.assertEqual(tolerant["precision"], 1.0)
        self.assertEqual(tolerant["recall"], 1.0)
        self.assertEqual(tolerant["iou"], 1.0)

    def test_synthetic_event_latency_and_recovery(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = pathlib.Path(temporary)
            truth_dir = root / "ground_truth"
            session_dir = root / "session_log"
            snapshot_dir = session_dir / "snapshots"
            truth_dir.mkdir()
            snapshot_dir.mkdir(parents=True)
            reference = [0] * 25
            write_grid(truth_dir / "reference_map.json.gz", reference)
            truth = {
                "schema_version": "1.0",
                "run_id": "test",
                "scenario_id": "synthetic",
                "reference_snapshot": "reference_map.json.gz",
                "events": [{
                    "event_id": "box",
                    "polarity": "ADDITION",
                    "expected_class": "transient",
                    "start_time": 10.0,
                    "end_time": 30.0,
                    "cell_ids": [12],
                    "observable_cell_ids": [12],
                }],
            }
            (truth_dir / "ground_truth.json").write_text(
                json.dumps(truth), encoding="utf-8")
            sessions = []
            for session_id, end_time, occupied in (
                    (1, 5.0, False), (2, 15.0, True), (3, 35.0, False)):
                planning = list(reference)
                if occupied:
                    planning[12] = 100
                artifacts = {}
                for kind, data in (
                        ("planning", planning),
                        ("localization", reference),
                        ("reference", reference)):
                    name = "snapshots/s{}_{}.json.gz".format(
                        session_id, kind)
                    write_grid(session_dir / name, data, end_time)
                    artifacts[kind] = name
                sessions.append({
                    "schema_version": "1.0",
                    "run_id": "test",
                    "scenario_id": "synthetic",
                    "method_id": "proposed",
                    "session_id": session_id,
                    "start_time": end_time - 2.0,
                    "end_time": end_time,
                    "map_version": 0,
                    "delta_entries": 0,
                    "timing_ms": {"total": 1.0},
                    "artifacts": artifacts,
                })
            with (session_dir / "sessions.jsonl").open(
                    "w", encoding="utf-8") as stream:
                for session in sessions:
                    stream.write(json.dumps(session) + "\n")
            report = evaluate_run(root, tolerance_cells=0)
            event = report["events"][0]
            self.assertEqual(event["detection_latency_s"], 5.0)
            self.assertEqual(event["recovery_latency_s"], 5.0)
            self.assertFalse(event["detection_right_censored"])
            self.assertEqual(report["session_count"], 3)
            self.assertIsNotNone(
                report["aggregate"]["mean_tolerant_add_f1"])
            # Single-layer baselines retain common map metrics but must not
            # acquire fabricated candidate/commit FSM milestones.
            for session in sessions:
                session["method_id"] = "stefanini_iros2022"
                session["semantic_stages_available"] = False
            (session_dir / "sessions.jsonl").write_text(
                "".join(json.dumps(session) + "\n" for session in sessions))
            external = evaluate_run(root, tolerance_cells=0)
            self.assertFalse(external["semantic_stages_available"])
            self.assertEqual(external["events"][0]["detection_latency_s"], 5.0)
            self.assertIsNone(external["events"][0]["candidate_detected"])
            self.assertIsNone(external["events"][0]["reference_committed"])

    def test_static_run_does_not_report_event_f1(self):
        self.assertIsNone(__import__(
            "offline_evaluator").mean_or_none([]))

    def test_semantic_milestones_are_event_local(self):
        events = [{
            "event_id": "box", "polarity": "ADDITION",
            "start_time": 10.0, "end_time": None,
            "cell_ids": [12],
        }]
        sessions = [
            {"session_id": 1, "end_time": 20.0},
            {"session_id": 2, "end_time": 30.0},
            {"session_id": 3, "end_time": 40.0},
        ]
        def entry(cell_id, old_state, new_state, old_ref=0, new_ref=0):
            return {
                "cell_id": cell_id,
                "old_publish_state": old_state,
                "new_publish_state": new_state,
                "old_reference_state": old_ref,
                "new_reference_state": new_ref,
            }
        deltas = [
            {"source_session_id": 1, "entries": [
                entry(7, 0, 1), entry(11, 0, 1), entry(12, 0, 1)]},
            {"source_session_id": 2, "entries": [
                entry(7, 1, 2), entry(11, 1, 2), entry(12, 1, 2)]},
            {"source_session_id": 3, "entries": [
                entry(7, 2, 3, 0, 1), entry(11, 2, 3, 0, 1),
                entry(12, 2, 3, 0, 1)]},
        ]
        result = semantic_milestones(
            events, deltas, sessions, 5, 5, 1, candidate_min_cells=3)["box"]
        self.assertTrue(result["candidate_detected"])
        self.assertEqual(result["candidate_detection_latency_s"], 10.0)
        self.assertTrue(result["semi_static_promoted"])
        self.assertEqual(result["planning_promotion_latency_s"], 20.0)
        self.assertTrue(result["reference_committed"])
        self.assertEqual(result["reference_commit_latency_s"], 30.0)

    def test_rejects_unsynchronized_snapshot(self):
        with self.assertRaises(RuntimeError):
            validate_snapshot_stamp(
                {"stamp": 10.0}, 12.0, 0.05, "planning", 7)


if __name__ == "__main__":
    unittest.main()
