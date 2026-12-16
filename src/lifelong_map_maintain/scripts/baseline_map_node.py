#!/usr/bin/env python3
"""Method-compatible map publisher for simple experiment baselines."""

import json
import os
import time

import rospy
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32MultiArray, String

from experiment_common import reference_state_counts


class BaselineMapNode:
    """Expose baseline outputs through the same interface as the C++ method."""

    def __init__(self):
        self.mode = str(rospy.get_param("~baseline_mode", "frozen"))
        if self.mode != "frozen":
            raise ValueError(
                "unsupported baseline_mode '{}'; expected frozen".format(
                    self.mode))
        self.run_id = rospy.get_param("~run_id", "development")
        self.scenario_id = rospy.get_param("~scenario_id", "manual")
        self.method_id = rospy.get_param("~method_id", "frozen")
        self.algorithm_version = rospy.get_param(
            "~algorithm_version", "B0-frozen-v1")
        self.map_topic = rospy.get_param("~map_topic", "map")
        self.scan_topic = rospy.get_param("~scan_topic", "scan")
        self.session_duration = max(
            0.01, float(rospy.get_param("~session_duration", 60.0)))
        self.reference = None
        self.session_start = None
        self.latest_scan_time = None
        self.scan_count = 0
        self.next_session_id = 1
        self.state_counts = [0] * 7
        self.localization_pub = rospy.Publisher(
            "~localization_map", OccupancyGrid, queue_size=1, latch=True)
        self.reference_pub = rospy.Publisher(
            "~reference_map", OccupancyGrid, queue_size=1, latch=True)
        self.planning_pub = rospy.Publisher(
            "~planning_map", OccupancyGrid, queue_size=1, latch=True)
        self.stability_pub = rospy.Publisher(
            "~stability_mask", Float32MultiArray, queue_size=1, latch=True)
        # Advertise the complete method interface. Frozen Map never emits a
        # semantic delta because neither publish state nor reference changes.
        self.delta_pub = rospy.Publisher(
            "~semantic_delta", String, queue_size=10)
        self.session_pub = rospy.Publisher(
            "~session_result", String, queue_size=10)
        rospy.Subscriber(
            self.map_topic, OccupancyGrid, self.map_callback, queue_size=1)
        rospy.Subscriber(
            self.scan_topic, LaserScan, self.scan_callback, queue_size=100)
        self.timer = rospy.Timer(
            rospy.Duration(0.1), self.timer_callback)
        rospy.loginfo(
            "Baseline map node started: mode=%s run=%s scenario=%s "
            "session_duration=%.3f",
            self.mode, self.run_id, self.scenario_id,
            self.session_duration)

    def map_callback(self, message):
        if self.reference is not None:
            return
        if len(message.data) != message.info.width * message.info.height:
            rospy.logerr("Initial occupancy-grid dimensions are invalid")
            return
        self.reference = message
        self.state_counts = reference_state_counts(message.data)
        stable_free = self.state_counts[0]
        stable_occupied = self.state_counts[3]
        self.publish_maps(rospy.Time.now())
        rospy.loginfo(
            "Frozen baseline initialized with %d known cells",
            stable_free + stable_occupied)

    def scan_callback(self, message):
        if self.reference is None:
            return
        timestamp = message.header.stamp.to_sec()
        if self.session_start is None:
            self.session_start = timestamp
        self.latest_scan_time = timestamp
        self.scan_count += 1

    def timer_callback(self, _event):
        if (self.reference is None or self.session_start is None
                or self.latest_scan_time is None):
            return
        if self.latest_scan_time - self.session_start < self.session_duration:
            return
        wall_start = time.monotonic()
        session_id = self.next_session_id
        self.next_session_id += 1
        start_time = self.session_start
        end_time = self.latest_scan_time
        scan_count = self.scan_count
        stamp = rospy.Time.from_sec(end_time)
        self.publish_maps(stamp)
        elapsed_ms = (time.monotonic() - wall_start) * 1000.0
        self.publish_session(
            session_id, start_time, end_time, scan_count, elapsed_ms)
        rospy.loginfo(
            "Processed frozen session: scans=%d map_version=0",
            scan_count)
        self.session_start = None
        self.latest_scan_time = None
        self.scan_count = 0

    def publish_maps(self, stamp):
        for publisher in (
                self.reference_pub, self.localization_pub,
                self.planning_pub):
            message = OccupancyGrid()
            message.header = self.reference.header
            message.header.stamp = stamp
            message.info = self.reference.info
            message.data = self.reference.data
            publisher.publish(message)
        mask = Float32MultiArray()
        mask.data = [1.0] * len(self.reference.data)
        self.stability_pub.publish(mask)

    @staticmethod
    def rss_bytes():
        try:
            with open("/proc/{}/statm".format(os.getpid()),
                      encoding="ascii") as stream:
                pages = int(stream.read().split()[1])
            return pages * os.sysconf("SC_PAGE_SIZE")
        except (OSError, IndexError, ValueError):
            return 0

    def publish_session(self, session_id, start_time, end_time,
                        scan_count, update_ms):
        payload = {
            "schema_version": "1.0",
            "run_id": self.run_id,
            "scenario_id": self.scenario_id,
            "method_id": self.method_id,
            "algorithm_version": self.algorithm_version,
            "session_id": session_id,
            "start_time": start_time,
            "end_time": end_time,
            "scan_count": scan_count,
            "quality": 0,
            "observations": {
                "observed_cells": 0,
                "occupied_cells": 0,
                "free_cells": 0,
                "uncertain_cells": 0,
                "occluded_cells": 0,
            },
            "candidates": {"addition_cells": 0, "removal_cells": 0},
            "regions": {"addition": 0, "removal": 0},
            "publish_state_counts": self.state_counts,
            "delta_entries": 0,
            "map_version": 0,
            "update_ms": update_ms,
            "algorithm_rss_bytes": self.rss_bytes(),
        }
        self.session_pub.publish(String(
            data=json.dumps(payload, sort_keys=True)))


def main():
    rospy.init_node("lifelong_map_update")
    try:
        BaselineMapNode()
    except (TypeError, ValueError) as exception:
        rospy.logfatal("Invalid baseline configuration: %s", exception)
        return 2
    rospy.spin()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
