#!/usr/bin/env python3
"""Persist deterministic Gazebo change events as occupancy-grid truth."""

import json
import pathlib
import sys
import threading

import rospy
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import String

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from experiment_common import (
    append_jsonl, atomic_json, boundary_cells, footprint_cells,
    grid_metadata, write_grid)


class GroundTruthLogger:
    def __init__(self):
        self.lock = threading.Lock()
        self.reference = None
        self.pending_events = []
        self.intervals = {}
        self.result_dir = pathlib.Path(
            rospy.get_param("~result_dir")).expanduser().resolve()
        self.truth_dir = self.result_dir / "ground_truth"
        self.mask_dir = self.truth_dir / "masks"
        self.mask_dir.mkdir(parents=True, exist_ok=True)
        self.event_path = self.truth_dir / "events.jsonl"
        self.truth_path = self.truth_dir / "ground_truth.json"
        if self.event_path.exists() or self.truth_path.exists():
            raise RuntimeError(
                "ground truth result already exists: {}".format(
                    self.truth_dir))
        self.event_path.touch()
        self.run_id = rospy.get_param("~run_id", "development")
        self.scenario_id = rospy.get_param("~scenario_id", "manual")
        self.reference_map = rospy.get_param("~reference_map", "")
        rospy.Subscriber(
            rospy.get_param("~map_topic", "/map"), OccupancyGrid,
            self.map_callback, queue_size=1)
        rospy.Subscriber(
            rospy.get_param(
                "~event_topic", "/experiment/ground_truth_event"),
            String, self.event_callback, queue_size=100)
        rospy.loginfo("Ground-truth logger output: %s", self.truth_dir)

    def map_callback(self, message):
        with self.lock:
            if self.reference is not None:
                return
            self.reference = message
            write_grid(self.truth_dir / "reference_map.json.gz", message)
            queued, self.pending_events = self.pending_events, []
            for event in queued:
                self.process_event(event)
            self.write_truth()

    def event_callback(self, message):
        try:
            event = json.loads(message.data)
        except (TypeError, ValueError) as exception:
            rospy.logerr("Invalid ground-truth event: %s", exception)
            return
        if not event.get("success", False):
            rospy.logwarn("Ignoring unsuccessful truth event: %s", event)
            return
        with self.lock:
            append_jsonl(self.event_path, event)
            if self.reference is None:
                self.pending_events.append(event)
                return
            self.process_event(event)
            self.write_truth()

    def process_event(self, event):
        model_name = str(event["model_name"])
        operation = str(event["operation"]).lower()
        if operation in ("spawn", "remove"):
            metadata = grid_metadata(self.reference)
            cells = footprint_cells(metadata, event["pose"], event["size"])
            reference_data = self.reference.data
            default_polarity = "removal" if operation == "remove" else "addition"
            polarity = str(event.get("polarity", default_polarity)).upper()
            if polarity == "ADDITION":
                cells = {cell for cell in cells
                         if 0 <= reference_data[cell] < 50}
            else:
                cells = {cell for cell in cells
                         if reference_data[cell] >= 65}
            observable = boundary_cells(
                cells, int(metadata["width"]), int(metadata["height"]))
            event_id = str(event["event_id"])
            interval = {
                "event_id": event_id,
                "model_name": model_name,
                "polarity": polarity,
                "expected_class": "persistent",
                "start_time": float(event["event_time"]),
                "end_time": None,
                "pose": event["pose"],
                "size": event["size"],
                "cell_ids": sorted(cells),
                "cell_count": len(cells),
                "observable_cell_ids": sorted(observable),
                "observable_cell_count": len(observable),
            }
            self.intervals[model_name] = interval
            atomic_json(self.mask_dir / (event_id + ".json"), {
                "schema_version": "1.0",
                "event_id": event_id,
                "cell_ids": sorted(cells),
                "observable_cell_ids": sorted(observable),
            })
        elif operation == "delete":
            interval = self.intervals.get(model_name)
            if interval is None:
                rospy.logwarn("Delete event has no matching spawn: %s",
                              model_name)
                return
            interval["end_time"] = float(event["event_time"])
            interval["expected_class"] = "transient"
        else:
            rospy.logwarn("Unsupported ground-truth operation: %s", operation)

    def write_truth(self):
        if self.reference is None:
            return
        atomic_json(self.truth_path, {
            "schema_version": "1.0",
            "run_id": self.run_id,
            "scenario_id": self.scenario_id,
            "frame_id": self.reference.header.frame_id or "map",
            "reference_map_source": self.reference_map,
            "reference_snapshot": "reference_map.json.gz",
            "map": grid_metadata(self.reference),
            "events": sorted(
                self.intervals.values(), key=lambda item: item["start_time"]),
        })


def main():
    rospy.init_node("ground_truth_logger")
    GroundTruthLogger()
    rospy.spin()


if __name__ == "__main__":
    main()
