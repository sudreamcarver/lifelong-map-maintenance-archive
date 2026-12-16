#!/usr/bin/env python3
"""Sample external maps; sampling windows do not affect algorithm decisions."""
import copy
import json
import pathlib
import sys
import threading
import rospy
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import String

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from experiment_common import append_jsonl, grid_hash


class OutputAdapter:
    def __init__(self):
        self.lock = threading.Lock()
        self.output = None
        self.start = None
        self.session_id = self.version = self.count = self.last_count = 0
        self.digest = None
        self.elapsed_ms = 0.0
        self.duration = float(rospy.get_param("~session_duration", 60.0))
        if self.duration <= 0:
            raise ValueError("session_duration must be positive")
        result_dir = pathlib.Path(rospy.get_param("~result_dir"))
        result_dir.mkdir(parents=True, exist_ok=True)
        self.path = result_dir / "processed_scan_diagnostics.jsonl"
        if self.path.exists():
            raise RuntimeError("diagnostics already exist")
        self.publishers = {kind: rospy.Publisher(
            "/lifelong_map_update/{}_map".format(kind), OccupancyGrid,
            queue_size=2, latch=True) for kind in ("planning", "localization", "reference")}
        self.results = rospy.Publisher("/lifelong_map_update/session_result", String, queue_size=10)
        rospy.Subscriber("/processed_map", OccupancyGrid, self.map_callback, queue_size=1)
        rospy.Subscriber("/map_updater/diagnostics", String, self.diagnostic_callback, queue_size=100)
        self.timer = rospy.Timer(rospy.Duration(0.1), self.tick)

    def map_callback(self, message):
        with self.lock:
            self.output = message
            if self.start is None:
                self.start = rospy.Time.now().to_sec()
            digest = grid_hash(message)
            if self.digest is not None and digest != self.digest:
                self.version += 1
            self.digest = digest

    def diagnostic_callback(self, message):
        diagnostic = json.loads(message.data)
        with self.lock:
            self.count = int(diagnostic["processed_scans"])
            self.elapsed_ms += float(diagnostic["detect_ms"])
            append_jsonl(self.path, diagnostic)

    def tick(self, _event):
        with self.lock:
            now = rospy.Time.now().to_sec()
            if self.start is None or now - self.start < self.duration:
                return
            snapshot = copy.deepcopy(self.output)
            source_stamp = snapshot.header.stamp.to_sec()
            snapshot.header.stamp = rospy.Time.from_sec(now)
            for publisher in self.publishers.values():
                publisher.publish(snapshot)
            record = {
                "run_id": rospy.get_param("~run_id"),
                "scenario_id": rospy.get_param("~scenario_id"),
                "method_id": rospy.get_param("~method_id", "stefanini_iros2022"),
                "session_id": self.session_id, "start_time": self.start,
                "end_time": now, "quality": 0,
                "scan_count": self.count - self.last_count,
                "map_version": self.version, "update_ms": self.elapsed_ms,
                "semantic_stages_available": False, "sampling_only": True,
                "source_output_stamp": source_stamp,
            }
            self.results.publish(String(data=json.dumps(record)))
            self.session_id += 1
            self.start = now
            self.last_count = self.count
            self.elapsed_ms = 0.0


if __name__ == "__main__":
    rospy.init_node("stefanini_output_adapter")
    OutputAdapter()
    rospy.spin()
