#!/usr/bin/env python3
"""Record each map-maintenance session without evaluating the algorithm."""

import collections
import json
import os
import pathlib
import sys
import threading
import time

import rospy
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import String

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from experiment_common import append_jsonl, grid_hash, write_grid


class SessionLogger:
    STATE_NAMES = {
        0: "stable_free",
        1: "add_candidate",
        2: "semi_static_occupied",
        3: "stable_occupied",
        4: "remove_candidate",
        5: "semi_static_free",
        6: "uncertain",
    }

    def __init__(self):
        self.lock = threading.Lock()
        self.reference = None
        self.maps = {
            "planning": collections.deque(maxlen=20),
            "localization": collections.deque(maxlen=20),
            "reference": collections.deque(maxlen=20),
        }
        self.deltas = collections.defaultdict(list)
        self.pending = []
        self.cell_states = {}
        self.result_dir = pathlib.Path(
            rospy.get_param("~result_dir")).expanduser().resolve()
        self.session_dir = self.result_dir / "session_log"
        self.snapshot_dir = self.session_dir / "snapshots"
        self.snapshot_dir.mkdir(parents=True, exist_ok=True)
        self.sessions_path = self.session_dir / "sessions.jsonl"
        self.deltas_path = self.session_dir / "algorithm_deltas.jsonl"
        if self.sessions_path.exists() or self.deltas_path.exists():
            raise RuntimeError(
                "session log already exists: {}".format(self.session_dir))
        self.sessions_path.touch()
        self.deltas_path.touch()
        self.run_id = rospy.get_param("~run_id", "development")
        self.scenario_id = rospy.get_param("~scenario_id", "manual")
        self.method_id = rospy.get_param("~method_id", "proposed")
        self.map_sync_tolerance = max(
            0.0, float(rospy.get_param("~map_sync_tolerance", 0.05)))
        self.map_sync_timeout = max(
            0.25, float(rospy.get_param("~map_sync_timeout", 2.0)))
        rospy.Subscriber("/map", OccupancyGrid, self.initial_map_callback,
                         queue_size=1)
        rospy.Subscriber("/lifelong_map_update/planning_map", OccupancyGrid,
                         self.map_callback, callback_args="planning",
                         queue_size=10)
        rospy.Subscriber("/lifelong_map_update/localization_map",
                         OccupancyGrid, self.map_callback,
                         callback_args="localization", queue_size=10)
        rospy.Subscriber("/lifelong_map_update/reference_map", OccupancyGrid,
                         self.map_callback, callback_args="reference",
                         queue_size=10)
        rospy.Subscriber("/lifelong_map_update/semantic_delta", String,
                         self.delta_callback, queue_size=100)
        rospy.Subscriber("/lifelong_map_update/session_result", String,
                         self.session_callback, queue_size=100)
        self.timer = rospy.Timer(rospy.Duration(0.1), self.flush_callback)
        rospy.on_shutdown(self.shutdown)
        rospy.loginfo("Session logger output: %s", self.session_dir)

    def initial_map_callback(self, message):
        with self.lock:
            if self.reference is not None:
                return
            self.reference = message
            for cell_id, value in enumerate(message.data):
                if value >= 65:
                    self.cell_states[cell_id] = 3
                elif 0 <= value < 50:
                    self.cell_states[cell_id] = 0

    def map_callback(self, message, kind):
        with self.lock:
            self.maps[kind].append(message)

    def delta_callback(self, message):
        try:
            delta = json.loads(message.data)
        except (TypeError, ValueError) as exception:
            rospy.logerr("Invalid semantic delta: %s", exception)
            return
        with self.lock:
            session_id = int(delta["source_session_id"])
            self.deltas[session_id].append(delta)
            append_jsonl(self.deltas_path, delta)

    def session_callback(self, message):
        try:
            result = json.loads(message.data)
        except (TypeError, ValueError) as exception:
            rospy.logerr("Invalid session result: %s", exception)
            return
        with self.lock:
            self.pending.append((time.monotonic(), result))

    def closest(self, messages, stamp):
        if not messages:
            return None
        result = min(
            messages,
            key=lambda item: abs(item.header.stamp.to_sec() - stamp))
        if abs(result.header.stamp.to_sec() - stamp) > self.map_sync_tolerance:
            return None
        return result

    def flush_callback(self, _event):
        with self.lock:
            now = time.monotonic()
            ready = [entry for entry in self.pending
                     if now - entry[0] >= 0.25]
            self.pending = [entry for entry in self.pending
                            if now - entry[0] < 0.25]
            for received_at, result in ready:
                if self.write_session(result):
                    continue
                if now - received_at < self.map_sync_timeout:
                    self.pending.append((received_at, result))
                else:
                    rospy.logerr(
                        "Session %d map synchronization timed out",
                        int(result["session_id"]))

    def write_session(self, result):
        session_id = int(result["session_id"])
        end_time = float(result["end_time"])
        planning = self.closest(self.maps["planning"], end_time)
        localization = self.closest(self.maps["localization"], end_time)
        reference = self.closest(self.maps["reference"], end_time)
        if planning is None or localization is None or reference is None:
            rospy.logerr("Session %d has incomplete map snapshots", session_id)
            return False

        transitions = collections.Counter()
        delta_entries = []
        for delta in self.deltas.pop(session_id, []):
            for entry in delta.get("entries", []):
                cell_id = int(entry["cell_id"])
                old_state = int(entry["old_publish_state"])
                new_state = int(entry["new_publish_state"])
                transitions["{}->{}".format(old_state, new_state)] += 1
                self.cell_states[cell_id] = new_state
                delta_entries.append(entry)
        counts = collections.Counter(self.cell_states.values())
        reported_counts = result.get("publish_state_counts")
        if (isinstance(reported_counts, list)
                and len(reported_counts) == len(self.STATE_NAMES)):
            counts = collections.Counter({
                state: int(reported_counts[state])
                for state in self.STATE_NAMES
            })
        stem = "session_{:06d}".format(session_id)
        artifacts = {}
        for kind, grid in (
                ("planning", planning),
                ("localization", localization),
                ("reference", reference)):
            relative = "snapshots/{}_{}.json.gz".format(stem, kind)
            write_grid(self.session_dir / relative, grid)
            artifacts[kind] = relative

        rss_bytes = 0
        try:
            with open("/proc/{}/statm".format(os.getpid()),
                      encoding="ascii") as stream:
                rss_bytes = (int(stream.read().split()[1])
                             * os.sysconf("SC_PAGE_SIZE"))
        except (OSError, IndexError, ValueError):
            pass
        record = {
            "schema_version": "1.0",
            "semantic_stages_available": result.get("semantic_stages_available", True),
            "source_output_stamp": result.get("source_output_stamp", end_time),
            "sampling_only": result.get("sampling_only", False),
            "run_id": result.get("run_id", self.run_id),
            "scenario_id": result.get("scenario_id", self.scenario_id),
            "method_id": result.get("method_id", self.method_id),
            "session_id": session_id,
            "start_time": float(result["start_time"]),
            "end_time": end_time,
            "quality": int(result["quality"]),
            "scan_count": int(result["scan_count"]),
            "observations": result.get("observations", {}),
            "candidates": result.get("candidates", {}),
            "regions": result.get("regions", {}),
            "cells": None if not result.get("semantic_stages_available", True) else {
                name: int(counts[state])
                for state, name in self.STATE_NAMES.items()
            },
            "transitions": (dict(sorted(transitions.items()))
                            if result.get("semantic_stages_available", True) else None),
            "delta_entries": len(delta_entries),
            "map_version": int(result["map_version"]),
            "timing_ms": {"total": float(result["update_ms"])},
            "resources": {
                "algorithm_rss_bytes":
                    int(result.get("algorithm_rss_bytes", 0)),
                "logger_rss_bytes": rss_bytes,
            },
            "hashes": {
                "planning": grid_hash(planning),
                "localization": grid_hash(localization),
                "reference": grid_hash(reference),
            },
            "artifacts": artifacts,
        }
        append_jsonl(self.sessions_path, record)
        rospy.loginfo(
            "SESSION_LOG session=%d transitions=%d version=%d",
            session_id, len(delta_entries), record["map_version"])
        return True

    def shutdown(self):
        with self.lock:
            for _, result in list(self.pending):
                if not self.write_session(result):
                    rospy.logerr(
                        "Dropping unsynchronized session %d during shutdown",
                        int(result["session_id"]))
            self.pending = []


def main():
    rospy.init_node("session_logger")
    SessionLogger()
    rospy.spin()


if __name__ == "__main__":
    main()
