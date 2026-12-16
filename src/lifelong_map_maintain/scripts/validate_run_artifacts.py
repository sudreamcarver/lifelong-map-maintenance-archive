#!/usr/bin/env python3
"""Validate one experiment run as a complete, internally consistent archive."""

import argparse
import collections
import csv
import hashlib
import json
import os
import pathlib
import sys

import yaml

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from experiment_common import (  # noqa: E402
    atomic_json, compatible, grid_payload_hash, read_grid)


class IntegrityChecker:
    def __init__(self, run_dir, workspace, sync_tolerance=0.05):
        self.run_dir = pathlib.Path(run_dir).expanduser().resolve()
        self.workspace = pathlib.Path(workspace).expanduser().resolve()
        self.sync_tolerance = float(sync_tolerance)
        self.errors = []
        self.warnings = []
        self.checks = collections.Counter()
        self.summary = {}

    def issue(self, severity, code, message, **context):
        value = {"code": code, "message": message}
        if context:
            value["context"] = context
        (self.errors if severity == "error" else self.warnings).append(value)

    def error(self, code, message, **context):
        self.issue("error", code, message, **context)

    def warn(self, code, message, **context):
        self.issue("warning", code, message, **context)

    def check(self, condition, code, message, **context):
        self.checks["executed"] += 1
        if condition:
            self.checks["passed"] += 1
            return True
        self.error(code, message, **context)
        return False

    def required_path(self, relative):
        path = self.run_dir / relative
        self.check(
            path.is_file(), "missing_file",
            "required artifact is missing", path=str(relative))
        return path if path.is_file() else None

    @staticmethod
    def sha256(path):
        digest = hashlib.sha256()
        with pathlib.Path(path).open("rb") as stream:
            for block in iter(lambda: stream.read(1024 * 1024), b""):
                digest.update(block)
        return digest.hexdigest()

    @staticmethod
    def load_jsonl(path):
        result = []
        with pathlib.Path(path).open(encoding="utf-8") as stream:
            for line_number, line in enumerate(stream, 1):
                if not line.strip():
                    continue
                try:
                    result.append(json.loads(line))
                except ValueError as exception:
                    raise RuntimeError(
                        "{}:{}: {}".format(path, line_number, exception))
        return result

    def safe_artifact_path(self, base, relative, session_id, kind):
        candidate = (base / relative).resolve()
        try:
            candidate.relative_to(base.resolve())
        except ValueError:
            self.error(
                "artifact_path_escape",
                "snapshot path escapes session_log",
                session_id=session_id, kind=kind, path=relative)
            return None
        if not candidate.is_file():
            self.error(
                "missing_snapshot", "snapshot file is missing",
                session_id=session_id, kind=kind, path=relative)
            return None
        return candidate

    def check_manifest(self):
        path = self.required_path("manifest.yaml")
        if path is None:
            return None
        try:
            manifest = yaml.safe_load(path.read_text(encoding="utf-8"))
        except (OSError, yaml.YAMLError) as exception:
            self.error("invalid_manifest", str(exception))
            return None
        required = (
            "schema_version", "run_id", "method", "scenario", "seed",
            "algorithm_version", "git", "files")
        self.check(
            all(key in manifest for key in required),
            "manifest_fields", "manifest is missing required fields")
        if manifest.get("git", {}).get("dirty"):
            self.warn(
                "dirty_git", "run was recorded from a dirty worktree",
                commit=manifest.get("git", {}).get("commit"))
        for entry in manifest.get("files", []):
            relative = pathlib.Path(entry["path"])
            source = (self.workspace / relative).resolve()
            if not source.is_file():
                self.error(
                    "manifest_source_missing",
                    "manifest source file no longer exists",
                    role=entry.get("role"), path=str(relative))
                continue
            self.check(
                source.stat().st_size == int(entry["bytes"]),
                "manifest_size_mismatch",
                "manifest source size differs", path=str(relative))
            self.check(
                self.sha256(source) == entry["sha256"],
                "manifest_checksum_mismatch",
                "manifest source checksum differs", path=str(relative))
            if entry.get("role") == "method_config":
                copy = self.run_dir / "method_config.yaml"
                if self.check(
                        copy.is_file(), "method_config_missing",
                        "run-local method config is missing"):
                    self.check(
                        self.sha256(copy) == entry["sha256"],
                        "method_config_checksum_mismatch",
                        "run-local method config differs from manifest")
        return manifest

    def check_effective_parameters(self):
        params = self.required_path("effective_ros_params.yaml")
        checksum = self.required_path("effective_ros_params.sha256")
        if params is None or checksum is None:
            return
        expected = checksum.read_text(encoding="utf-8").split()[0]
        self.check(
            len(expected) == 64 and self.sha256(params) == expected,
            "effective_params_checksum_mismatch",
            "effective ROS parameter checksum differs")

    def check_truth(self, manifest):
        path = self.required_path("ground_truth/ground_truth.json")
        reference_path = self.required_path(
            "ground_truth/reference_map.json.gz")
        events_path = self.required_path("ground_truth/events.jsonl")
        if path is None or reference_path is None or events_path is None:
            return None, None
        try:
            truth = json.loads(path.read_text(encoding="utf-8"))
            reference = read_grid(reference_path)
            raw_events = self.load_jsonl(events_path)
        except (OSError, ValueError, RuntimeError) as exception:
            self.error("invalid_ground_truth", str(exception))
            return None, None
        if manifest:
            self.check(
                truth.get("run_id") == manifest.get("run_id"),
                "truth_run_mismatch", "truth run_id differs from manifest")
            self.check(
                truth.get("scenario_id") == manifest.get("scenario"),
                "truth_scenario_mismatch",
                "truth scenario differs from manifest")
        self.check(
            compatible(truth["map"], reference),
            "truth_geometry_mismatch",
            "truth metadata differs from reference snapshot")
        cell_count = int(reference["width"]) * int(reference["height"])
        event_ids, previous_start = set(), None
        for event in truth.get("events", []):
            event_id = event.get("event_id")
            self.check(
                event_id not in event_ids, "duplicate_event_id",
                "ground-truth event_id is duplicated", event_id=event_id)
            event_ids.add(event_id)
            start, end = event.get("start_time"), event.get("end_time")
            self.check(
                isinstance(start, (int, float)), "invalid_event_time",
                "event start_time is invalid", event_id=event_id)
            if end is not None:
                self.check(
                    isinstance(end, (int, float)) and end > start,
                    "invalid_event_interval",
                    "event end_time must be after start_time",
                    event_id=event_id)
            if previous_start is not None:
                self.check(
                    start >= previous_start, "unsorted_events",
                    "ground-truth events are not time ordered")
            previous_start = start
            cells = event.get("cell_ids", [])
            observable = event.get("observable_cell_ids", [])
            self.check(
                len(cells) == len(set(cells))
                and all(0 <= int(cell) < cell_count for cell in cells),
                "invalid_event_cells",
                "event cells are duplicated or out of bounds",
                event_id=event_id)
            self.check(
                set(observable).issubset(cells),
                "invalid_observable_cells",
                "observable cells are not a subset of event cells",
                event_id=event_id)
        self.summary["ground_truth_events"] = len(truth.get("events", []))
        self.summary["raw_ground_truth_messages"] = len(raw_events)
        return truth, reference

    def check_sessions(self, manifest, reference):
        path = self.required_path("session_log/sessions.jsonl")
        delta_path = self.required_path(
            "session_log/algorithm_deltas.jsonl")
        if path is None or delta_path is None or reference is None:
            return [], []
        try:
            sessions = self.load_jsonl(path)
            deltas = self.load_jsonl(delta_path)
        except RuntimeError as exception:
            self.error("invalid_jsonl", str(exception))
            return [], []
        self.check(bool(sessions), "empty_session_log", "session log is empty")
        delta_by_session = collections.defaultdict(list)
        transaction_ids = []
        for delta in deltas:
            session_id = int(delta.get("source_session_id", -1))
            delta_by_session[session_id].append(delta)
            transaction_ids.append(int(delta.get("transaction_id", -1)))
            entries = delta.get("entries", [])
            self.check(
                int(delta.get("entry_count", -1)) == len(entries),
                "delta_entry_count_mismatch",
                "semantic delta entry_count differs from entries",
                session_id=session_id)
            reference_changed = any(
                entry["old_reference_state"]
                != entry["new_reference_state"] for entry in entries)
            parent = int(delta.get("parent_map_version", -1))
            new = int(delta.get("new_map_version", -1))
            self.check(
                new == parent + (1 if reference_changed else 0),
                "delta_version_mismatch",
                "delta map-version change disagrees with reference changes",
                session_id=session_id, parent=parent, new=new)
        if transaction_ids:
            self.check(
                transaction_ids == sorted(set(transaction_ids)),
                "transaction_sequence",
                "transaction IDs are duplicated or non-monotonic")

        session_ids = [int(item.get("session_id", -1)) for item in sessions]
        if session_ids:
            self.check(
                session_ids == list(range(session_ids[0],
                                          session_ids[-1] + 1)),
                "session_sequence",
                "session IDs are duplicated or discontinuous")
        session_id_set = set(session_ids)
        self.check(
            set(delta_by_session).issubset(session_id_set),
            "orphan_delta", "a semantic delta has no matching session")
        previous_end = None
        previous_version = None
        version_hashes = {}
        session_log_dir = self.run_dir / "session_log"
        snapshot_count = 0
        for session in sessions:
            session_id = int(session["session_id"])
            start, end = float(session["start_time"]), float(session["end_time"])
            self.check(
                start <= end, "invalid_session_interval",
                "session start_time is after end_time",
                session_id=session_id)
            if previous_end is not None:
                self.check(
                    end > previous_end, "nonmonotonic_session_time",
                    "session end times are not strictly increasing",
                    session_id=session_id)
            previous_end = end
            if manifest:
                for field, expected in (
                        ("run_id", manifest.get("run_id")),
                        ("scenario_id", manifest.get("scenario")),
                        ("method_id", manifest.get("method"))):
                    self.check(
                        session.get(field) == expected,
                        "session_identity_mismatch",
                        "session identity differs from manifest",
                        session_id=session_id, field=field)
            version = int(session["map_version"])
            if previous_version is not None:
                self.check(
                    version >= previous_version,
                    "map_version_decreased",
                    "map version decreased", session_id=session_id)
            previous_version = version
            expected_entries = sum(
                len(delta.get("entries", []))
                for delta in delta_by_session.get(session_id, []))
            self.check(
                int(session["delta_entries"]) == expected_entries,
                "session_delta_count_mismatch",
                "session delta count differs from semantic delta log",
                session_id=session_id)
            expected_transitions = collections.Counter()
            for delta in delta_by_session.get(session_id, []):
                for entry in delta["entries"]:
                    expected_transitions["{}->{}".format(
                        entry["old_publish_state"],
                        entry["new_publish_state"])] += 1
            self.check(
                dict(expected_transitions)
                == session.get("transitions", {}),
                "transition_count_mismatch",
                "session transition summary differs from delta entries",
                session_id=session_id)
            snapshots = {}
            for kind in ("planning", "localization", "reference"):
                relative = session.get("artifacts", {}).get(kind)
                if not relative:
                    self.error(
                        "snapshot_not_declared",
                        "session does not declare a snapshot",
                        session_id=session_id, kind=kind)
                    continue
                artifact = self.safe_artifact_path(
                    session_log_dir, relative, session_id, kind)
                if artifact is None:
                    continue
                try:
                    snapshot = read_grid(artifact)
                except (OSError, ValueError) as exception:
                    self.error(
                        "invalid_snapshot", str(exception),
                        session_id=session_id, kind=kind)
                    continue
                snapshots[kind] = snapshot
                snapshot_count += 1
                self.check(
                    len(snapshot.get("data", []))
                    == int(snapshot["width"]) * int(snapshot["height"]),
                    "snapshot_size_mismatch",
                    "snapshot data size differs from geometry",
                    session_id=session_id, kind=kind)
                self.check(
                    compatible(reference, snapshot),
                    "snapshot_geometry_mismatch",
                    "snapshot geometry differs from reference",
                    session_id=session_id, kind=kind)
                self.check(
                    abs(float(snapshot["stamp"]) - end)
                    <= self.sync_tolerance,
                    "snapshot_time_mismatch",
                    "snapshot is not synchronized to session end",
                    session_id=session_id, kind=kind,
                    stamp=snapshot["stamp"], end_time=end)
                self.check(
                    grid_payload_hash(snapshot)
                    == session.get("hashes", {}).get(kind),
                    "snapshot_hash_mismatch",
                    "snapshot content hash differs from session record",
                    session_id=session_id, kind=kind)
            if "reference" in snapshots:
                ref_hash = session["hashes"]["reference"]
                if version in version_hashes:
                    self.check(
                        version_hashes[version] == ref_hash,
                        "version_hash_mismatch",
                        "one map version has multiple reference hashes",
                        session_id=session_id, map_version=version)
                else:
                    version_hashes[version] = ref_hash
        self.summary["sessions"] = len(sessions)
        self.summary["semantic_deltas"] = len(deltas)
        self.summary["snapshots"] = snapshot_count
        self.summary["map_versions"] = len(version_hashes)
        return sessions, deltas

    def check_outputs(self, manifest, truth, sessions):
        status_path = self.required_path("run_status.yaml")
        report_path = self.required_path("unified_report.json")
        metrics_path = self.required_path("unified_session_metrics.csv")
        if status_path:
            try:
                status = yaml.safe_load(
                    status_path.read_text(encoding="utf-8"))
                if manifest:
                    self.check(
                        status.get("run_id") == manifest.get("run_id"),
                        "status_run_mismatch",
                        "run_status run_id differs from manifest")
                self.check(
                    int(status.get("exit_code", -1)) == 0,
                    "launch_failed", "ROS launch exit code is non-zero",
                    exit_code=status.get("exit_code"))
                self.check(
                    bool(status.get("effective_params_captured")),
                    "params_not_captured",
                    "effective ROS parameters were not captured")
                evaluation = status.get("offline_evaluation", {})
                self.check(
                    evaluation.get("attempted")
                    and evaluation.get("success"),
                    "offline_evaluation_failed",
                    "offline evaluation did not complete successfully")
            except (OSError, yaml.YAMLError, TypeError, ValueError) as exception:
                self.error("invalid_run_status", str(exception))
        if report_path:
            try:
                report = json.loads(
                    report_path.read_text(encoding="utf-8"))
                if manifest:
                    for field, expected in (
                            ("run_id", manifest.get("run_id")),
                            ("scenario_id", manifest.get("scenario")),
                            ("method_id", manifest.get("method"))):
                        self.check(
                            report.get(field) == expected,
                            "report_identity_mismatch",
                            "unified report identity differs from manifest",
                            field=field)
                self.check(
                    int(report.get("session_count", -1)) == len(sessions),
                    "report_session_count_mismatch",
                    "unified report session count differs from log")
                if truth is not None:
                    self.check(
                        int(report.get("event_count", -1))
                        == len(truth.get("events", [])),
                        "report_event_count_mismatch",
                        "unified report event count differs from truth")
            except (OSError, ValueError, TypeError) as exception:
                self.error("invalid_unified_report", str(exception))
        if metrics_path:
            try:
                with metrics_path.open(newline="", encoding="utf-8") as stream:
                    rows = list(csv.DictReader(stream))
                metric_ids = [int(row["session_id"]) for row in rows]
                self.check(
                    metric_ids == [int(item["session_id"])
                                   for item in sessions],
                    "metric_session_mismatch",
                    "unified metric rows differ from session log")
            except (OSError, ValueError, KeyError) as exception:
                self.error("invalid_metric_csv", str(exception))

    def run(self):
        self.check(
            self.run_dir.is_dir(), "missing_run_directory",
            "run directory does not exist", run_dir=str(self.run_dir))
        if not self.run_dir.is_dir():
            return self.report()
        manifest = self.check_manifest()
        self.check_effective_parameters()
        truth, reference = self.check_truth(manifest)
        sessions, _ = self.check_sessions(manifest, reference)
        self.check_outputs(manifest, truth, sessions)
        return self.report()

    def report(self):
        status = ("FAIL" if self.errors
                  else "WARN" if self.warnings else "PASS")
        return {
            "schema_version": "1.0",
            "run_id": self.run_dir.name,
            "status": status,
            "checks_executed": int(self.checks["executed"]),
            "checks_passed": int(self.checks["passed"]),
            "error_count": len(self.errors),
            "warning_count": len(self.warnings),
            "errors": self.errors,
            "warnings": self.warnings,
            "summary": self.summary,
        }


def parse_args():
    script = pathlib.Path(__file__).resolve()
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-dir", required=True, type=pathlib.Path)
    parser.add_argument(
        "--workspace", type=pathlib.Path, default=script.parents[3])
    parser.add_argument("--snapshot-sync-tolerance", type=float, default=0.05)
    parser.add_argument("--strict", action="store_true")
    parser.add_argument(
        "--output", type=pathlib.Path,
        help="Defaults to <run-dir>/integrity_report.json")
    return parser.parse_args()


def main():
    args = parse_args()
    checker = IntegrityChecker(
        args.run_dir, args.workspace,
        sync_tolerance=max(0.0, args.snapshot_sync_tolerance))
    report = checker.run()
    output = (args.output or
              pathlib.Path(args.run_dir) / "integrity_report.json")
    atomic_json(output, report)
    print(json.dumps(report, indent=2, sort_keys=True))
    if report["error_count"] or (args.strict and report["warning_count"]):
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
