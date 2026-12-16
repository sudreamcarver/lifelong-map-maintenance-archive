#!/usr/bin/env python3
"""Integration tests for the experiment archive integrity gate."""

import csv
import gzip
import hashlib
import json
import pathlib
import sys
import tempfile
import unittest

import yaml

SCRIPT_DIR = pathlib.Path(__file__).resolve().parents[1] / "scripts"
sys.path.insert(0, str(SCRIPT_DIR))

from experiment_common import grid_payload_hash  # noqa: E402
from validate_run_artifacts import IntegrityChecker  # noqa: E402


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def write_grid(path, payload):
    with gzip.open(str(path), "wt", encoding="utf-8") as stream:
        json.dump(payload, stream)


class IntegrityCheckerTest(unittest.TestCase):
    def make_run(self, root):
        workspace = root / "workspace"
        run = workspace / "experiments/results/test_run"
        truth_dir = run / "ground_truth"
        snapshot_dir = run / "session_log/snapshots"
        truth_dir.mkdir(parents=True)
        snapshot_dir.mkdir(parents=True)
        config = workspace / "config.yaml"
        config.parent.mkdir(parents=True, exist_ok=True)
        config.write_text("session_duration: 2.0\n", encoding="utf-8")
        (run / "method_config.yaml").write_bytes(config.read_bytes())
        manifest = {
            "schema_version": "1.0",
            "run_id": "test_run",
            "method": "proposed",
            "scenario": "static",
            "seed": 1,
            "algorithm_version": "test",
            "created_utc": "2026-01-01T00:00:00+00:00",
            "git": {"commit": "0" * 40, "dirty": False},
            "build": {"type": "Release"},
            "host": {
                "hostname": "test", "system": "Linux",
                "machine": "x86_64", "python": "3"},
            "files": [{
                "role": "method_config",
                "path": "config.yaml",
                "sha256": sha256(config),
                "bytes": config.stat().st_size,
            }],
            "notes": "",
        }
        (run / "manifest.yaml").write_text(
            yaml.safe_dump(manifest), encoding="utf-8")
        params = run / "effective_ros_params.yaml"
        params.write_text("run_id: test_run\n", encoding="utf-8")
        (run / "effective_ros_params.sha256").write_text(
            "{}  effective_ros_params.yaml\n".format(sha256(params)),
            encoding="utf-8")
        grid = {
            "frame_id": "map", "stamp": 2.0, "resolution": 1.0,
            "width": 2, "height": 2, "origin": [0.0, 0.0, 0.0],
            "data": [0, 0, 100, 100],
        }
        reference = dict(grid)
        reference["stamp"] = 0.0
        write_grid(truth_dir / "reference_map.json.gz", reference)
        (truth_dir / "events.jsonl").write_text("", encoding="utf-8")
        (truth_dir / "ground_truth.json").write_text(json.dumps({
            "schema_version": "1.0", "run_id": "test_run",
            "scenario_id": "static", "frame_id": "map",
            "reference_snapshot": "reference_map.json.gz",
            "map": {key: reference[key] for key in (
                "frame_id", "stamp", "resolution", "width", "height",
                "origin")},
            "events": [],
        }), encoding="utf-8")
        artifacts, hashes = {}, {}
        for kind in ("planning", "localization", "reference"):
            relative = "snapshots/session_000001_{}.json.gz".format(kind)
            write_grid(run / "session_log" / relative, grid)
            artifacts[kind] = relative
            hashes[kind] = grid_payload_hash(grid)
        session = {
            "schema_version": "1.0", "run_id": "test_run",
            "scenario_id": "static", "method_id": "proposed",
            "session_id": 1, "start_time": 0.0, "end_time": 2.0,
            "quality": 0, "scan_count": 1, "cells": {},
            "observations": {}, "candidates": {}, "regions": {},
            "transitions": {}, "delta_entries": 0, "map_version": 0,
            "timing_ms": {"total": 1.0}, "resources": {},
            "hashes": hashes, "artifacts": artifacts,
        }
        (run / "session_log/sessions.jsonl").write_text(
            json.dumps(session) + "\n", encoding="utf-8")
        (run / "session_log/algorithm_deltas.jsonl").write_text(
            "", encoding="utf-8")
        (run / "run_status.yaml").write_text(yaml.safe_dump({
            "schema_version": "1.0", "run_id": "test_run",
            "exit_code": 0, "effective_params_captured": True,
            "offline_evaluation": {"attempted": True, "success": True},
        }), encoding="utf-8")
        (run / "unified_report.json").write_text(json.dumps({
            "run_id": "test_run", "scenario_id": "static",
            "method_id": "proposed", "session_count": 1,
            "event_count": 0,
        }), encoding="utf-8")
        with (run / "unified_session_metrics.csv").open(
                "w", newline="", encoding="utf-8") as stream:
            writer = csv.DictWriter(stream, fieldnames=["session_id"])
            writer.writeheader()
            writer.writerow({"session_id": 1})
        return workspace, run

    def test_valid_archive_passes(self):
        with tempfile.TemporaryDirectory() as temporary:
            workspace, run = self.make_run(pathlib.Path(temporary))
            report = IntegrityChecker(run, workspace).run()
            self.assertEqual(report["status"], "PASS")
            self.assertEqual(report["error_count"], 0)

    def test_modified_snapshot_fails_hash_check(self):
        with tempfile.TemporaryDirectory() as temporary:
            workspace, run = self.make_run(pathlib.Path(temporary))
            path = run / (
                "session_log/snapshots/session_000001_planning.json.gz")
            with gzip.open(str(path), "rt", encoding="utf-8") as stream:
                grid = json.load(stream)
            grid["data"][0] = 100
            write_grid(path, grid)
            report = IntegrityChecker(run, workspace).run()
            self.assertEqual(report["status"], "FAIL")
            self.assertIn(
                "snapshot_hash_mismatch",
                {error["code"] for error in report["errors"]})


if __name__ == "__main__":
    unittest.main()
